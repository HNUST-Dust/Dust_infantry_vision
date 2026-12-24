#!/usr/bin/env python3
"""纯净相机测试与 Foxglove 可视化脚本（直接读取海康相机，图像无任何叠加文字/标注）。

特性：
  - 直接通过海康 MVS Python SDK (/opt/MVS/Samples/64/Python/MvImport) 采图，不依赖 capture / 云台 / OpenCV。
  - 从指定 YAML（默认 configs/calibration.yaml）读取 exposure_ms / gain / frame_rate / camera_upside_down。
  - 内置标准 Foxglove WebSocket Server (foxglove.websocket.v1)，推送 100% 纯净无文字图像：
      * /camera/image/compressed (foxglove.CompressedImage, JPEG) -> Foxglove Image 面板
      * /camera/status           (JSON)                           -> Foxglove Raw Messages / Plot 面板
  - 支持两种用法：
      1) 默认持续推流，供 Foxglove Studio 实时可视化查看与调焦（Ctrl+C 退出）
      2) 指定 --duration <秒> 自动完成相机健康自检并输出 PASS/FAIL 报告

用法：
  ./scripts/camera_foxglove_test.py                                # 持续运行，Foxglove 连 ws://<IP>:8765 观看
  ./scripts/camera_foxglove_test.py --config configs/sentry.yaml   # 使用指定配置文件参数
  ./scripts/camera_foxglove_test.py --scale 1.0                    # 推送 1440x1080 全分辨率原图
  ./scripts/camera_foxglove_test.py --duration 4.0                 # 运行 4s 自动自检并保存纯净预览图后退出
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import ctypes
import hashlib
import io
import json
import math
import re
import signal
import struct
import sys
import threading
import time
from pathlib import Path
from typing import Any

from PIL import Image

MVS_IMPORT_DIR = "/opt/MVS/Samples/64/Python/MvImport"
if MVS_IMPORT_DIR not in sys.path:
    sys.path.insert(0, MVS_IMPORT_DIR)

from MvCameraControl_class import (  # type: ignore  # noqa: E402
    MV_ACCESS_Exclusive,
    MV_CC_DEVICE_INFO,
    MV_CC_DEVICE_INFO_LIST,
    MV_CC_PIXEL_CONVERT_PARAM,
    MV_FRAME_OUT,
    MV_GIGE_DEVICE,
    MV_TRIGGER_MODE_OFF,
    MV_USB_DEVICE,
    MvCamera,
)
from PixelType_header import PixelType_Gvsp_RGB8_Packed  # type: ignore  # noqa: E402

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

COMPRESSED_IMAGE_SCHEMA = json.dumps({
    "title": "foxglove.CompressedImage",
    "type": "object",
    "properties": {
        "timestamp": {
            "type": "object",
            "properties": {
                "sec": {"type": "integer"},
                "nsec": {"type": "integer"},
            },
            "required": ["sec", "nsec"],
        },
        "frame_id": {"type": "string"},
        "data": {"type": "string", "contentEncoding": "base64"},
        "format": {"type": "string"},
    },
    "required": ["timestamp", "frame_id", "data", "format"],
})

STATUS_SCHEMA = json.dumps({
    "title": "CameraStatus",
    "type": "object",
    "properties": {
        "width": {"type": "integer"},
        "height": {"type": "integer"},
        "capture_fps": {"type": "number"},
        "publish_fps": {"type": "number"},
        "mean_luma": {"type": "number"},
        "std_luma": {"type": "number"},
        "jpeg_bytes": {"type": "integer"},
        "frames_total": {"type": "integer"},
        "errors_total": {"type": "integer"},
        "exposure_ms": {"type": "number"},
        "gain": {"type": "number"},
        "upside_down": {"type": "boolean"},
    },
})


def load_camera_yaml(path: str) -> dict[str, Any]:
    """轻量读取 YAML 中的相机参数，避免依赖外部 PyYAML。"""
    cfg: dict[str, Any] = {
        "exposure_ms": 5.0,
        "gain": 16.9,
        "frame_rate": 250.0,
        "camera_upside_down": False,
        "vid_pid": "",
    }
    p = Path(path)
    if not p.exists():
        return cfg
    for raw_line in p.read_text(encoding="utf-8", errors="ignore").splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        key, val = [x.strip() for x in line.split(":", 1)]
        val = val.strip('"').strip("'")
        if key in ("exposure_ms", "gain", "frame_rate"):
            try:
                cfg[key] = float(val)
            except ValueError:
                pass
        elif key == "camera_upside_down":
            cfg[key] = val.lower() in ("true", "1", "yes", "on")
        elif key == "vid_pid":
            cfg[key] = val.lower()
    return cfg


class HikCameraReader:
    """海康工业相机同步采集封装（直接输出纯净 RGB8 图像）。"""

    def __init__(self, exposure_ms: float, gain: float, frame_rate: float, vid_pid: str = "") -> None:
        self.exposure_ms = exposure_ms
        self.gain = gain
        self.frame_rate = frame_rate
        self.vid_pid = vid_pid.lower()
        self.cam: MvCamera | None = None
        self.device_label = ""
        self._rgb_buf: Any = None
        self._rgb_size = 0

    def open(self) -> None:
        dev_list = MV_CC_DEVICE_INFO_LIST()
        ret = MvCamera.MV_CC_EnumDevices(MV_USB_DEVICE | MV_GIGE_DEVICE, dev_list)
        if ret != 0 or dev_list.nDeviceNum == 0:
            raise RuntimeError(f"未检测到海康相机 (ret=0x{ret:x}, count={dev_list.nDeviceNum})")

        chosen_idx = 0
        target_vid = target_pid = None
        if ":" in self.vid_pid:
            parts = self.vid_pid.split(":", 1)
            try:
                target_vid = int(parts[0], 16)
                target_pid = int(parts[1], 16)
            except ValueError:
                pass

        for i in range(dev_list.nDeviceNum):
            info = ctypes.cast(dev_list.pDeviceInfo[i], ctypes.POINTER(MV_CC_DEVICE_INFO)).contents
            if info.nTLayerType == MV_USB_DEVICE:
                usb = info.SpecialInfo.stUsb3VInfo
                if target_vid is not None and usb.idVendor == target_vid and usb.idProduct == target_pid:
                    chosen_idx = i
                    break

        st_dev = ctypes.cast(dev_list.pDeviceInfo[chosen_idx], ctypes.POINTER(MV_CC_DEVICE_INFO)).contents
        if st_dev.nTLayerType == MV_USB_DEVICE:
            usb = st_dev.SpecialInfo.stUsb3VInfo
            model = bytes(usb.chModelName).split(b"\x00", 1)[0].decode(errors="replace")
            sn = bytes(usb.chSerialNumber).split(b"\x00", 1)[0].decode(errors="replace")
            self.device_label = f"{model} (SN={sn}, USB {usb.idVendor:04x}:{usb.idProduct:04x})"
        else:
            self.device_label = f"HikRobot GigE/Device #{chosen_idx}"

        cam = MvCamera()
        ret = cam.MV_CC_CreateHandle(st_dev)
        if ret != 0:
            raise RuntimeError(f"MV_CC_CreateHandle 失败: 0x{ret:x}")
        ret = cam.MV_CC_OpenDevice(MV_ACCESS_Exclusive, 0)
        if ret != 0:
            cam.MV_CC_DestroyHandle()
            raise RuntimeError(f"MV_CC_OpenDevice 失败: 0x{ret:x}（请确认相机未被其他进程占用）")

        self.cam = cam
        cam.MV_CC_SetEnumValue("TriggerMode", MV_TRIGGER_MODE_OFF)
        cam.MV_CC_SetEnumValue("ExposureAuto", 0)
        cam.MV_CC_SetEnumValue("GainAuto", 0)
        cam.MV_CC_SetFloatValue("ExposureTime", float(self.exposure_ms * 1000.0))
        cam.MV_CC_SetFloatValue("Gain", float(self.gain))
        cam.MV_CC_SetBoolValue("AcquisitionFrameRateEnable", True)
        cam.MV_CC_SetFloatValue("AcquisitionFrameRate", float(self.frame_rate))

        ret = cam.MV_CC_StartGrabbing()
        if ret != 0:
            self.close()
            raise RuntimeError(f"MV_CC_StartGrabbing 失败: 0x{ret:x}")

    def read_rgb(self, timeout_ms: int = 1000) -> tuple[int, int, bytes] | None:
        if self.cam is None:
            return None
        out_frame = MV_FRAME_OUT()
        ctypes.memset(ctypes.byref(out_frame), 0, ctypes.sizeof(out_frame))
        ret = self.cam.MV_CC_GetImageBuffer(out_frame, timeout_ms)
        if ret != 0:
            return None
        try:
            w = out_frame.stFrameInfo.nWidth
            h = out_frame.stFrameInfo.nHeight
            need = w * h * 3
            if self._rgb_buf is None or self._rgb_size != need:
                self._rgb_buf = (ctypes.c_ubyte * need)()
                self._rgb_size = need

            conv = MV_CC_PIXEL_CONVERT_PARAM()
            ctypes.memset(ctypes.byref(conv), 0, ctypes.sizeof(conv))
            conv.nWidth = w
            conv.nHeight = h
            conv.pSrcData = out_frame.pBufAddr
            conv.nSrcDataLen = out_frame.stFrameInfo.nFrameLen
            conv.enSrcPixelType = out_frame.stFrameInfo.enPixelType
            conv.enDstPixelType = PixelType_Gvsp_RGB8_Packed
            conv.pDstBuffer = self._rgb_buf
            conv.nDstBufferSize = need
            ret_c = self.cam.MV_CC_ConvertPixelType(conv)
            if ret_c != 0:
                return None
            return w, h, ctypes.string_at(self._rgb_buf, need)
        finally:
            self.cam.MV_CC_FreeImageBuffer(out_frame)

    def close(self) -> None:
        if self.cam is not None:
            try:
                self.cam.MV_CC_StopGrabbing()
            except Exception:
                pass
            try:
                self.cam.MV_CC_CloseDevice()
            except Exception:
                pass
            try:
                self.cam.MV_CC_DestroyHandle()
            except Exception:
                pass
            self.cam = None


class WsClientSession:
    """单个 Foxglove WebSocket 客户端连接会话。"""

    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        self.reader = reader
        self.writer = writer
        self.subs: dict[int, int] = {}  # channel_id -> subscription_id
        self.closed = False
        self._send_lock = asyncio.Lock()

    async def send_frame(self, opcode: int, payload: bytes) -> None:
        if self.closed:
            return
        length = len(payload)
        header = bytearray([0x80 | (opcode & 0x0F)])
        if length < 126:
            header.append(length)
        elif length < 65536:
            header.append(126)
            header.extend(struct.pack("!H", length))
        else:
            header.append(127)
            header.extend(struct.pack("!Q", length))
        async with self._send_lock:
            if self.closed:
                return
            try:
                self.writer.write(bytes(header) + payload)
                await self.writer.drain()
            except OSError:
                self.closed = True

    async def send_json(self, obj: dict[str, Any]) -> None:
        await self.send_frame(0x1, json.dumps(obj, separators=(",", ":")).encode("utf-8"))

    async def send_channel_data(self, channel_id: int, timestamp_ns: int, body: bytes) -> None:
        sub_id = self.subs.get(channel_id)
        if sub_id is None or self.closed:
            return
        frame = struct.pack("<BIQ", 0x01, sub_id, timestamp_ns) + body
        await self.send_frame(0x2, frame)


class FoxgloveRawCameraServer:
    """标准 foxglove.websocket.v1 服务端（仅使用 Python 标准库 asyncio）。"""

    CH_IMAGE = 1
    CH_STATUS = 2

    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = port
        self.clients: set[WsClientSession] = set()
        self.server: asyncio.AbstractServer | None = None

    async def start(self) -> None:
        self.server = await asyncio.start_server(self._handle_client, self.host, self.port)

    async def stop(self) -> None:
        for c in list(self.clients):
            c.closed = True
            try:
                c.writer.close()
            except OSError:
                pass
        self.clients.clear()
        if self.server is not None:
            self.server.close()
            await self.server.wait_closed()

    async def _recv_ws_message(self, reader: asyncio.StreamReader) -> tuple[int, bytes] | None:
        fragments: list[bytes] = []
        msg_op = -1
        while True:
            try:
                hdr = await reader.readexactly(2)
            except (asyncio.IncompleteReadError, ConnectionError, OSError):
                return None
            b1, b2 = hdr[0], hdr[1]
            fin = (b1 & 0x80) != 0
            op = b1 & 0x0F
            masked = (b2 & 0x80) != 0
            length = b2 & 0x7F
            if length == 126:
                length = struct.unpack("!H", await reader.readexactly(2))[0]
            elif length == 127:
                length = struct.unpack("!Q", await reader.readexactly(8))[0]
            mask = await reader.readexactly(4) if masked else b""
            payload = await reader.readexactly(length)
            if masked:
                payload = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
            if op == 0x8:
                return 0x8, payload
            if op == 0x9:
                return 0x9, payload
            if op == 0xA:
                continue
            if op != 0x0:
                msg_op = op
            fragments.append(payload)
            if fin:
                return msg_op, b"".join(fragments)

    async def _handle_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        session = WsClientSession(reader, writer)
        try:
            req_bytes = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout=5.0)
        except Exception:
            writer.close()
            return

        lines = req_bytes.decode("latin1").split("\r\n")
        headers: dict[str, str] = {}
        for line in lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()

        ws_key = headers.get("sec-websocket-key")
        if not ws_key:
            writer.write(b"HTTP/1.1 400 Bad Request\r\n\r\n")
            await writer.drain()
            writer.close()
            return

        accept = base64.b64encode(hashlib.sha1((ws_key + WS_GUID).encode("ascii")).digest()).decode("ascii")
        proto_hdr = headers.get("sec-websocket-protocol", "")
        chosen_proto = ""
        for cand in ("foxglove.sdk.v1", "foxglove.websocket.v1"):
            if cand in proto_hdr:
                chosen_proto = cand
                break

        resp = (
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept}\r\n"
        )
        if chosen_proto:
            resp += f"Sec-WebSocket-Protocol: {chosen_proto}\r\n"
        resp += "\r\n"
        writer.write(resp.encode("ascii"))
        await writer.drain()

        self.clients.add(session)
        try:
            await session.send_json({
                "op": "serverInfo",
                "name": "dust-raw-camera-test",
                "capabilities": [],
                "supportedEncodings": ["json"],
                "metadata": {},
                "sessionId": str(int(time.time())),
            })
            await session.send_json({
                "op": "advertise",
                "channels": [
                    {
                        "id": self.CH_IMAGE,
                        "topic": "/camera/image/compressed",
                        "encoding": "json",
                        "schemaName": "foxglove.CompressedImage",
                        "schema": COMPRESSED_IMAGE_SCHEMA,
                        "schemaEncoding": "jsonschema",
                    },
                    {
                        "id": self.CH_STATUS,
                        "topic": "/camera/status",
                        "encoding": "json",
                        "schemaName": "CameraStatus",
                        "schema": STATUS_SCHEMA,
                        "schemaEncoding": "jsonschema",
                    },
                ],
            })

            while not session.closed:
                res = await self._recv_ws_message(reader)
                if res is None:
                    break
                op, payload = res
                if op == 0x8:
                    break
                if op == 0x9:
                    await session.send_frame(0xA, payload)
                    continue
                if op == 0x1:
                    try:
                        msg = json.loads(payload.decode("utf-8", errors="replace"))
                    except json.JSONDecodeError:
                        continue
                    mop = msg.get("op")
                    if mop == "subscribe":
                        for sub in msg.get("subscriptions", []):
                            cid = int(sub["channelId"])
                            sid = int(sub["id"])
                            session.subs[cid] = sid
                    elif mop == "unsubscribe":
                        drop = set(int(x) for x in msg.get("subscriptionIds", []))
                        session.subs = {k: v for k, v in session.subs.items() if v not in drop}
        finally:
            session.closed = True
            self.clients.discard(session)
            try:
                writer.close()
            except OSError:
                pass

    def has_image_subscribers(self) -> bool:
        return any((not c.closed) and (self.CH_IMAGE in c.subs) for c in self.clients)

    def has_status_subscribers(self) -> bool:
        return any((not c.closed) and (self.CH_STATUS in c.subs) for c in self.clients)

    async def broadcast_image(self, jpeg_bytes: bytes, timestamp_ns: int) -> None:
        if not self.has_image_subscribers():
            return
        msg = {
            "timestamp": {
                "sec": timestamp_ns // 1_000_000_000,
                "nsec": timestamp_ns % 1_000_000_000,
            },
            "frame_id": "camera",
            "data": base64.b64encode(jpeg_bytes).decode("ascii"),
            "format": "jpeg",
        }
        body = json.dumps(msg, separators=(",", ":")).encode("utf-8")
        await asyncio.gather(
            *(c.send_channel_data(self.CH_IMAGE, timestamp_ns, body) for c in list(self.clients)),
            return_exceptions=True,
        )

    async def broadcast_status(self, status: dict[str, Any], timestamp_ns: int) -> None:
        if not self.has_status_subscribers():
            return
        body = json.dumps(status, separators=(",", ":")).encode("utf-8")
        await asyncio.gather(
            *(c.send_channel_data(self.CH_STATUS, timestamp_ns, body) for c in list(self.clients)),
            return_exceptions=True,
        )


def compute_image_metrics(img: Image.Image) -> tuple[float, float, bytes]:
    gray = img.convert("L")
    g_bytes = gray.tobytes()
    step = max(1, len(g_bytes) // 12000)
    samples = g_bytes[::step]
    mean_luma = sum(samples) / len(samples)
    std_luma = math.sqrt(sum((x - mean_luma) ** 2 for x in samples) / len(samples))
    thumb = gray.resize((32, 24)).tobytes()
    return mean_luma, std_luma, thumb


async def run_server(args: argparse.Namespace) -> int:
    cfg = load_camera_yaml(args.config)
    exposure_ms = args.exposure_ms if args.exposure_ms is not None else cfg["exposure_ms"]
    gain = args.gain if args.gain is not None else cfg["gain"]
    cam_fps = args.camera_fps if args.camera_fps is not None else cfg["frame_rate"]
    upside_down = cfg["camera_upside_down"] if args.upside_down is None else args.upside_down
    vid_pid = cfg.get("vid_pid", "")

    camera = HikCameraReader(exposure_ms, gain, cam_fps, vid_pid=vid_pid)
    camera.open()
    print(f"[INFO] 相机已打开: {camera.device_label}")
    print(f"[INFO] 参数: exposure={exposure_ms:.2f} ms, gain={gain:.1f}, target_fps={cam_fps:.0f}, upside_down={upside_down}")

    fg = FoxgloveRawCameraServer(args.host, args.port)
    await fg.start()
    print(f"[INFO] Foxglove 纯净相机流已启动: ws://{args.host}:{args.port}")
    print("       推荐面板: Image (/camera/image/compressed) + Raw Messages (/camera/status)")
    print("       图像内容: 100% 原始纯净画面（无任何文字、框线或叠加标注）")

    stop_event = threading.Event()
    loop = asyncio.get_running_loop()

    def _on_sig(*_: Any) -> None:
        stop_event.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, _on_sig)
        except NotImplementedError:
            pass

    # 共享最新帧（采集线程高速采图，异步协程按 foxglove_fps 编码并推送）
    state_lock = threading.Lock()
    latest: dict[str, Any] = {
        "seq": 0,
        "w": 0,
        "h": 0,
        "rgb": None,
        "ts_ns": 0,
        "frames_total": 0,
        "errors_total": 0,
    }

    def grab_worker() -> None:
        while not stop_event.is_set():
            frame = camera.read_rgb(timeout_ms=500)
            if frame is None:
                with state_lock:
                    latest["errors_total"] += 1
                continue
            w, h, rgb = frame
            ts_ns = time.time_ns()
            with state_lock:
                latest["seq"] += 1
                latest["w"] = w
                latest["h"] = h
                latest["rgb"] = rgb
                latest["ts_ns"] = ts_ns
                latest["frames_total"] += 1

    grab_thread = threading.Thread(target=grab_worker, name="hik_grab", daemon=True)
    grab_thread.start()

    t0 = time.monotonic()
    last_log_t = t0
    last_frames = 0
    pub_count = 0
    last_pub_count = 0
    last_seq = 0
    pub_interval = 1.0 / max(1.0, args.foxglove_fps)

    lumas: list[float] = []
    stds: list[float] = []
    thumbs: list[bytes] = []
    jpeg_sizes: list[int] = []
    out_w = out_h = 0
    saved_preview = False

    try:
        while not stop_event.is_set():
            now = time.monotonic()
            if args.duration > 0.0 and (now - t0) >= args.duration:
                break

            with state_lock:
                seq = latest["seq"]
                w = latest["w"]
                h = latest["h"]
                rgb = latest["rgb"]
                ts_ns = latest["ts_ns"]
                frames_total = latest["frames_total"]
                errors_total = latest["errors_total"]

            if rgb is not None and seq != last_seq:
                last_seq = seq
                img = Image.frombytes("RGB", (w, h), rgb)
                if upside_down:
                    rotate_180 = getattr(getattr(Image, "Transpose", Image), "ROTATE_180")
                    img = img.transpose(rotate_180)
                if 0.0 < args.scale < 0.999:
                    bilinear = getattr(getattr(Image, "Resampling", Image), "BILINEAR")
                    img = img.resize((max(1, int(w * args.scale)), max(1, int(h * args.scale))), bilinear)
                out_w, out_h = img.size

                # 编码纯净 JPEG（不做任何文字/图形绘制）
                buf = io.BytesIO()
                img.save(buf, format="JPEG", quality=args.jpeg_quality)
                jpeg_bytes = buf.getvalue()
                jpeg_sizes.append(len(jpeg_bytes))
                pub_count += 1

                if args.save_preview and not saved_preview and pub_count >= 3:
                    p = Path(args.save_preview)
                    p.parent.mkdir(parents=True, exist_ok=True)
                    p.write_bytes(jpeg_bytes)
                    saved_preview = True

                # 采样统计图像健康度
                if len(lumas) < 200 and (pub_count <= 5 or pub_count % 5 == 0):
                    ml, sl, th = compute_image_metrics(img)
                    lumas.append(ml)
                    stds.append(sl)
                    thumbs.append(th)

                dt_log = max(now - last_log_t, 1e-3)
                cap_fps_est = (frames_total - last_frames) / dt_log
                pub_fps_est = (pub_count - last_pub_count) / dt_log

                await fg.broadcast_image(jpeg_bytes, ts_ns)
                await fg.broadcast_status(
                    {
                        "width": out_w,
                        "height": out_h,
                        "capture_fps": round(cap_fps_est, 1),
                        "publish_fps": round(pub_fps_est, 1),
                        "mean_luma": round(lumas[-1], 1) if lumas else 0.0,
                        "std_luma": round(stds[-1], 1) if stds else 0.0,
                        "jpeg_bytes": len(jpeg_bytes),
                        "frames_total": frames_total,
                        "errors_total": errors_total,
                        "exposure_ms": exposure_ms,
                        "gain": gain,
                        "upside_down": upside_down,
                    },
                    ts_ns,
                )

                if (now - last_log_t) >= 1.0:
                    print(
                        f"[LIVE] {out_w}x{out_h} | cap={cap_fps_est:5.1f} FPS | pub={pub_fps_est:4.1f} FPS | "
                        f"luma={lumas[-1] if lumas else 0:5.1f} | std={stds[-1] if stds else 0:4.1f} | "
                        f"clients={len(fg.clients)} | err={errors_total}"
                    )
                    last_log_t = now
                    last_frames = frames_total
                    last_pub_count = pub_count

            await asyncio.sleep(pub_interval)

        # 汇总自检结果
        elapsed = max(time.monotonic() - t0, 1e-3)
        with state_lock:
            frames_total = latest["frames_total"]
            errors_total = latest["errors_total"]
        avg_cap_fps = frames_total / elapsed
        mean_luma = sum(lumas) / len(lumas) if lumas else 0.0
        mean_std = sum(stds) / len(stds) if stds else 0.0
        diffs = [
            sum(abs(a - b) for a, b in zip(thumbs[i - 1], thumbs[i])) / len(thumbs[i])
            for i in range(1, len(thumbs))
        ]
        max_diff = max(diffs) if diffs else 0.0

        checks = [
            ("相机持续出图", frames_total >= 10 and avg_cap_fps >= 10.0,
             f"共采集 {frames_total} 帧 / {elapsed:.2f}s ({avg_cap_fps:.1f} FPS), 超时/错误={errors_total}"),
            ("图像曝光与对比度", bool(lumas) and 3.0 < mean_luma < 252.0 and mean_std > 2.0,
             f"输出 {out_w}x{out_h}, luma={mean_luma:.1f}, std={mean_std:.1f}, JPEG 平均 {sum(jpeg_sizes)/max(1,len(jpeg_sizes))/1024:.1f} KB"),
            ("画面动态性", len(diffs) == 0 or max_diff > 0.1,
             f"帧间差异 mean={sum(diffs)/max(1,len(diffs)):.2f}, max={max_diff:.2f}"),
        ]

        print("\n" + "=" * 72)
        print("纯净相机自检汇总")
        print("=" * 72)
        all_ok = True
        for name, ok, detail in checks:
            all_ok = all_ok and ok
            print(f"  [{'PASS' if ok else 'FAIL'}] {name:12s}: {detail}")
        if saved_preview:
            print(f"  [INFO] 纯净预览图   : {args.save_preview}")
        print("=" * 72)
        return 0 if all_ok else 1

    finally:
        stop_event.set()
        grab_thread.join(timeout=2.0)
        await fg.stop()
        camera.close()


def main() -> int:
    ap = argparse.ArgumentParser(description="纯净相机测试与 Foxglove 可视化推流（图像无任何叠加文字）")
    ap.add_argument("--config", default="configs/calibration.yaml", help="读取相机参数的 YAML 路径")
    ap.add_argument("--host", default="0.0.0.0", help="Foxglove WebSocket 监听地址（默认 0.0.0.0）")
    ap.add_argument("--port", type=int, default=8765, help="Foxglove WebSocket 端口（默认 8765）")
    ap.add_argument("--foxglove-fps", type=float, default=30.0, help="Foxglove 推送帧率（默认 30）")
    ap.add_argument("--scale", type=float, default=0.5, help="推送图像缩放比例（默认 0.5；设 1.0 看全分辨率）")
    ap.add_argument("--jpeg-quality", type=int, default=85, help="JPEG 压缩质量（默认 85）")
    ap.add_argument("--exposure-ms", type=float, default=None, help="覆盖 YAML 中的曝光时间 (ms)")
    ap.add_argument("--gain", type=float, default=None, help="覆盖 YAML 中的增益")
    ap.add_argument("--camera-fps", type=float, default=None, help="覆盖 YAML 中的相机帧率")
    ap.add_argument("--upside-down", type=lambda s: s.lower() in ("true", "1", "yes"), default=None, help="覆盖画面倒置 180°")
    ap.add_argument("--duration", type=float, default=0.0, help="自动测试时长（秒）；0 表示持续运行供 Foxglove 观看")
    ap.add_argument("--save-preview", default="logs/camera_clean_preview.jpg", help="保存一帧纯净预览图路径（空字符串禁用）")
    args = ap.parse_args()
    return asyncio.run(run_server(args))


if __name__ == "__main__":
    sys.exit(main())
