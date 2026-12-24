#!/usr/bin/env python3
"""视觉运行环境、推理延迟飙升与追踪稳定性只读诊断脚本（参考 qingyu/scripts 风格）。

针对以下两类测试干扰进行定位与归因：
  1) VisionLatency 异常飙升（如 12 ms -> 47 ms）的根因拆解：
     - 系统环境：CPU 调频策略（powersave/performance）、当前频率、温度、负载与高占用进程
     - qingyu 日志写盘检测：实时监测 /tmp/dust.log 写入速率（判断是否开启了 1 kHz DBG 写盘）
     - 流水线分阶段拆解：capture / inference / inference_wait / postprocess / delivery / plan
     - 高延迟区间自动聚类（起止时间、持续时长、主瓶颈阶段）
  2) tracker_state 频繁掉出 tracking（temp_lost / lost）与 observation_fire_stale 拦截分析：
     - 统计 tracker_state 分布、temp_lost 占比与 send_fire_block_mask 细分
     - 交叉检验：高延迟段 vs 正常延迟段的 temp_lost 占比，区分“推理卡顿导致超时”还是
       “检测/曝光/ROI/目标丢失导致漏检”

用法：
  ./scripts/vision_env_check.py                          # 检查当前环境 + 分析最新日志
  ./scripts/vision_env_check.py --log logs/gimbal_follow.jsonl
  ./scripts/vision_env_check.py --live 5.0               # 额外实时监测 5 s 环境与日志写入速率
  ./scripts/vision_env_check.py --dry-run
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import re
import statistics
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

TRACKER_STATE_NAMES = {
    0: "lost",
    1: "detecting",
    2: "tracking",
    3: "temp_lost",
}

BLOCK_FLAG_KEYS = [
    ("send_block_observation_fire_stale", "observation_fire_stale"),
    ("send_block_observation_control_stale", "observation_control_stale"),
    ("send_block_feedback_stale", "feedback_stale"),
    ("send_block_plan_expired", "plan_expired"),
    ("send_block_no_observation", "no_observation"),
    ("send_block_no_plan", "no_plan"),
    ("send_block_no_control", "no_control"),
    ("send_block_angle_outside", "angle_outside"),
    ("send_block_planner_no_fire", "planner_no_fire"),
]

INFANTRY_STATE_RE = re.compile(r"\[Tracker\]\s+State:\s+(\w+)\s+->\s+(\w+)")
INFANTRY_VL_RE = re.compile(
    r"\[VisionLatency\]\s+samples:\s+\d+,\s+latest:\s+([0-9.]+)\s+ms,\s+"
    r"p50:\s+([0-9.]+)\s+ms,\s+p95:\s+([0-9.]+)\s+ms"
)


def percentile(sorted_vals: list[float], p: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = (len(sorted_vals) - 1) * p
    lo = int(math.floor(idx))
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = idx - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def read_text(path: str) -> str:
    try:
        return Path(path).read_text(encoding="utf-8", errors="ignore").strip()
    except OSError:
        return ""


def check_system_env(dust_log: str, live_s: float) -> dict:
    governors = sorted({read_text(p) for p in glob.glob("/sys/devices/system/cpu/cpu*/cpufreq/scaling_governor") if read_text(p)})
    freqs_mhz: list[float] = []
    for p in glob.glob("/sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq"):
        txt = read_text(p)
        if txt.isdigit():
            freqs_mhz.append(int(txt) / 1000.0)

    temps_c: list[tuple[str, float]] = []
    for z in sorted(glob.glob("/sys/class/thermal/thermal_zone*")):
        t_raw = read_text(os.path.join(z, "temp"))
        t_type = read_text(os.path.join(z, "type")) or os.path.basename(z)
        if t_raw.lstrip("-").isdigit():
            val = int(t_raw) / 1000.0
            if 0.0 < val < 130.0:
                temps_c.append((t_type, val))

    load1, load5, load15 = os.getloadavg()
    ncpu = os.cpu_count() or 1

    # 检查 top CPU 进程
    top_procs: list[str] = []
    try:
        out = subprocess.check_output(
            ["ps", "-eo", "pid,pcpu,pmem,comm", "--sort=-pcpu"],
            text=True,
            timeout=2.0,
        )
        for line in out.splitlines()[1:9]:
            top_procs.append(line.strip())
    except Exception:
        pass

    # 监测 /tmp/dust.log 写入速率（是否正在 1 kHz 写盘）
    dust_size_0 = os.path.getsize(dust_log) if os.path.exists(dust_log) else -1
    dust_rate_kb_s = 0.0
    if live_s > 0.0 and dust_size_0 >= 0:
        time.sleep(live_s)
        dust_size_1 = os.path.getsize(dust_log) if os.path.exists(dust_log) else dust_size_0
        dust_rate_kb_s = max(0.0, (dust_size_1 - dust_size_0) / 1024.0 / live_s)

    return {
        "governors": governors,
        "freqs_mhz": freqs_mhz,
        "temps_c": temps_c,
        "load": (load1, load5, load15),
        "ncpu": ncpu,
        "top_procs": top_procs,
        "dust_size_mb": dust_size_0 / (1024.0 * 1024.0) if dust_size_0 >= 0 else -1.0,
        "dust_rate_kb_s": dust_rate_kb_s,
    }


def summarize_stage(rows: list[dict], key: str) -> str:
    vals = sorted(float(r[key]) for r in rows if r.get(key) is not None)
    if not vals:
        return "N/A"
    return (
        f"p50={percentile(vals, 0.50):5.2f} | "
        f"p95={percentile(vals, 0.95):5.2f} | "
        f"max={vals[-1]:5.2f} ms"
    )


def analyze_jsonl(log_path: str, latency_thresh_ms: float) -> dict | None:
    p = Path(log_path)
    if not p.exists():
        return None
    rows: list[dict] = []
    with p.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    if not rows:
        return None

    t_vals = [float(r["t"]) for r in rows]
    duration_s = t_vals[-1] - t_vals[0] if len(t_vals) >= 2 else 0.0
    vl_vals = [float(r.get("vision_latency_ms", 0.0)) for r in rows]
    inf_vals = [float(r.get("inference_time_ms", 0.0)) for r in rows]
    wait_vals = [float(r.get("inference_wait_ms", 0.0)) for r in rows]

    high_mask = [v > latency_thresh_ms for v in vl_vals]
    high_rows = [r for r, hi in zip(rows, high_mask) if hi]
    clean_rows = [r for r, hi in zip(rows, high_mask) if not hi]

    # 高延迟连续区间聚类
    episodes: list[tuple[float, float, int, float, float]] = []
    i = 0
    n = len(rows)
    while i < n:
        if not high_mask[i]:
            i += 1
            continue
        j = i
        while j < n and high_mask[j]:
            j += 1
        ep_vl = sorted(vl_vals[i:j])
        ep_inf = sorted(inf_vals[i:j])
        episodes.append(
            (
                t_vals[i],
                t_vals[j - 1],
                j - i,
                percentile(ep_vl, 0.50),
                percentile(ep_inf, 0.50),
            )
        )
        i = j

    ts_counts = Counter(int(r.get("tracker_state", -1)) for r in rows)
    ts_clean = Counter(int(r.get("tracker_state", -1)) for r in clean_rows)
    ts_high = Counter(int(r.get("tracker_state", -1)) for r in high_rows)

    # 统计 tracker_state 跳变次数
    ts_transitions = Counter()
    for k in range(1, len(rows)):
        a = int(rows[k - 1].get("tracker_state", -1))
        b = int(rows[k].get("tracker_state", -1))
        if a != b:
            ts_transitions[(a, b)] += 1

    # 统计 send_block 标志
    block_counts = {
        label: sum(1 for r in rows if r.get(key))
        for key, label in BLOCK_FLAG_KEYS
    }

    # 统计 skipped_busy_frames 增量
    sb_delta = int(rows[-1].get("skipped_busy_frames", 0)) - int(rows[0].get("skipped_busy_frames", 0))
    drop_ov = int(rows[-1].get("dropped_overwritten_frames", 0)) - int(rows[0].get("dropped_overwritten_frames", 0))
    drop_cap = int(rows[-1].get("dropped_result_capacity_frames", 0)) - int(rows[0].get("dropped_result_capacity_frames", 0))
    skip_err = int(rows[-1].get("skipped_error_frames", 0)) - int(rows[0].get("skipped_error_frames", 0))

    # 统计 detection_frame_t 帧间间隔（判断是否存在检测帧断流/掉帧）
    det_ts = [float(r["detection_frame_t"]) for r in rows if r.get("detection_frame_t") is not None]
    uniq_det_ts: list[float] = []
    for dt_v in det_ts:
        if not uniq_det_ts or dt_v != uniq_det_ts[-1]:
            uniq_det_ts.append(dt_v)
    det_dts_ms = sorted(
        (uniq_det_ts[k] - uniq_det_ts[k - 1]) * 1000.0
        for k in range(1, len(uniq_det_ts))
        if uniq_det_ts[k] > uniq_det_ts[k - 1]
    )

    return {
        "n": n,
        "t0": t_vals[0],
        "t1": t_vals[-1],
        "duration_s": duration_s,
        "rows": rows,
        "high_rows": high_rows,
        "clean_rows": clean_rows,
        "episodes": episodes,
        "ts_counts": ts_counts,
        "ts_clean": ts_clean,
        "ts_high": ts_high,
        "ts_transitions": ts_transitions,
        "block_counts": block_counts,
        "sb_delta": sb_delta,
        "drop_ov": drop_ov,
        "drop_cap": drop_cap,
        "skip_err": skip_err,
        "det_dts_ms": det_dts_ms,
        "vl_sorted": sorted(vl_vals),
        "inf_sorted": sorted(inf_vals),
        "wait_sorted": sorted(wait_vals),
    }


def analyze_infantry_log(path: str, tail_bytes: int = 512_000) -> dict | None:
    p = Path(path)
    if not p.exists():
        return None
    with p.open("rb") as f:
        f.seek(0, os.SEEK_END)
        sz = f.tell()
        f.seek(max(0, sz - tail_bytes))
        lines = f.read().decode("utf-8", errors="ignore").splitlines()

    trans = Counter()
    vl_high = 0
    vl_total = 0
    for line in lines:
        m = INFANTRY_STATE_RE.search(line)
        if m:
            trans[(m.group(1), m.group(2))] += 1
        mv = INFANTRY_VL_RE.search(line)
        if mv:
            vl_total += 1
            if float(mv.group(1)) > 20.0:
                vl_high += 1
    return {"trans": trans, "vl_high": vl_high, "vl_total": vl_total}


def main() -> int:
    ap = argparse.ArgumentParser(description="视觉环境干扰、推理延迟飙升与追踪稳定性只读诊断脚本")
    ap.add_argument("--log", default="logs/gimbal_follow.jsonl", help="视觉遥测 JSONL 日志路径")
    ap.add_argument("--infantry-log", default="logs/infantry.log", help="主程序文本日志路径")
    ap.add_argument("--dust-log", default="/tmp/dust.log", help="qingyu 调试日志路径")
    ap.add_argument("--latency-thresh", type=float, default=20.0, help="高延迟判定阈值（ms，默认 20.0）")
    ap.add_argument("--live", type=float, default=1.0, help="实时监测环境与 dust.log 写入速率时长（秒，默认 1.0，0=不等待）")
    ap.add_argument("--dry-run", action="store_true", help="只预览配置，不执行检查")
    args = ap.parse_args()

    if args.dry_run:
        print(
            f"[dry-run] log={args.log}, infantry_log={args.infantry_log}, "
            f"dust_log={args.dust_log}, latency_thresh={args.latency_thresh:.1f}ms, live={args.live:.1f}s"
        )
        return 0

    print("=" * 76)
    print("【1. 系统运行环境与后台干扰检查】")
    env = check_system_env(args.dust_log, args.live)
    govs = ", ".join(env["governors"]) if env["governors"] else "unknown"
    gov_status = "PASS" if env["governors"] == ["performance"] else "WARN"
    print(f"  CPU 调频策略     : [{gov_status}] {govs} (推荐 performance，powersave 极易引发推理降频飙升)")
    if env["freqs_mhz"]:
        sf = sorted(env["freqs_mhz"])
        print(f"  CPU 当前频率     : min={sf[0]:.0f} | p50={percentile(sf, 0.5):.0f} | max={sf[-1]:.0f} MHz ({len(sf)} cores)")
    if env["temps_c"]:
        hot = max(env["temps_c"], key=lambda x: x[1])
        t_status = "PASS" if hot[1] < 80.0 else "WARN"
        print(f"  最高温度传感器   : [{t_status}] {hot[0]} = {hot[1]:.1f} °C")
    l1, l5, l15 = env["load"]
    print(f"  系统平均负载     : {l1:.2f} / {l5:.2f} / {l15:.2f} ({env['ncpu']} 逻辑核)")
    if env["dust_size_mb"] >= 0:
        d_status = "WARN" if env["dust_rate_kb_s"] > 50.0 else "PASS"
        print(
            f"  qingyu dust.log  : [{d_status}] 大小={env['dust_size_mb']:.2f} MB, "
            f"当前写入速率={env['dust_rate_kb_s']:.1f} KB/s"
        )
    else:
        print(f"  qingyu dust.log  : [PASS] 不存在 ({args.dust_log})")
    if env["top_procs"]:
        print("  当前 Top CPU 进程:")
        for p_line in env["top_procs"][:6]:
            print(f"    {p_line}")

    res = analyze_jsonl(args.log, args.latency_thresh)
    if res is None:
        print(f"\n!! 无法读取 {args.log}，跳过日志分析。", file=sys.stderr)
        return 1

    n = res["n"]
    n_hi = len(res["high_rows"])
    n_cl = len(res["clean_rows"])
    hi_pct = n_hi * 100.0 / n
    vl_status = "PASS" if hi_pct < 2.0 and percentile(res["vl_sorted"], 0.95) < args.latency_thresh else "FAIL"

    print("\n" + "=" * 76)
    print(f"【2. VisionLatency 飙升与流水线分阶段拆解】 ({args.log}, {res['duration_s']:.2f} s, {n} 帧)")
    print(f"  总体判定         : [{vl_status}] >{args.latency_thresh:.0f}ms 帧占比 = {hi_pct:.1f}% ({n_hi}/{n})")
    print(f"  vision_latency   : {summarize_stage(res['rows'], 'vision_latency_ms')}")
    print(f"  capture_time     : {summarize_stage(res['rows'], 'capture_time_ms')}")
    print(f"  inference_time   : {summarize_stage(res['rows'], 'inference_time_ms')}")
    print(f"  inference_wait   : {summarize_stage(res['rows'], 'inference_wait_ms')}")
    print(f"  postprocess_time : {summarize_stage(res['rows'], 'postprocess_time_ms')}")
    print(f"  plan_time        : {summarize_stage(res['rows'], 'plan_time_ms')}")
    if res["high_rows"] and res["clean_rows"]:
        print("  正常段 vs 高延迟段对比 (p50):")
        for k, label in [
            ("vision_latency_ms", "vision_latency"),
            ("capture_time_ms", "capture"),
            ("inference_time_ms", "inference"),
            ("inference_wait_ms", "inference_wait"),
            ("postprocess_time_ms", "postprocess"),
            ("plan_time_ms", "plan"),
        ]:
            c_p50 = percentile(sorted(float(r[k]) for r in res["clean_rows"]), 0.50)
            h_p50 = percentile(sorted(float(r[k]) for r in res["high_rows"]), 0.50)
            print(f"    {label:16s}: 正常={c_p50:5.2f} ms -> 高延迟={h_p50:5.2f} ms (Δ={h_p50 - c_p50:+6.2f} ms)")

    if res["episodes"]:
        print(f"  高延迟区间明细 (共 {len(res['episodes'])} 段):")
        for idx, (ts0, ts1, cnt, vl_med, inf_med) in enumerate(res["episodes"][:10], 1):
            print(
                f"    #{idx}: t={ts0:.2f}s ~ {ts1:.2f}s (持续 {ts1 - ts0:.2f}s, {cnt} 帧) | "
                f"vl_med={vl_med:.1f}ms, inf_med={inf_med:.1f}ms"
            )

    print(
        f"  丢帧/跳帧计数    : skipped_busy=+{res['sb_delta']} ({res['sb_delta'] / max(res['duration_s'], 1e-3):.1f} fps), "
        f"overwritten=+{res['drop_ov']}, capacity=+{res['drop_cap']}, error=+{res['skip_err']}"
    )
    if res["det_dts_ms"]:
        dd = res["det_dts_ms"]
        print(
            f"  检测帧刷新间隔   : p50={percentile(dd, 0.50):.1f} ms | p95={percentile(dd, 0.95):.1f} ms | max={dd[-1]:.1f} ms"
        )

    print("\n" + "=" * 76)
    print("【3. Tracker 稳定性与 observation_fire_stale 交叉诊断】")
    ts2_pct = res["ts_counts"].get(2, 0) * 100.0 / n
    ts3_pct = res["ts_counts"].get(3, 0) * 100.0 / n
    ts_status = "PASS" if ts2_pct >= 95.0 else "FAIL"
    print(f"  Tracker 状态判定 : [{ts_status}] tracking(2)={ts2_pct:.1f}% (目标 >=95%), temp_lost(3)={ts3_pct:.1f}%")
    for st_code in sorted(res["ts_counts"]):
        cnt = res["ts_counts"][st_code]
        name = TRACKER_STATE_NAMES.get(st_code, str(st_code))
        print(f"    state={st_code} ({name:9s}): {cnt:4d} ({cnt * 100.0 / n:5.1f}%)")

    if n_cl > 0 and n_hi > 0:
        cl_ts2 = res["ts_clean"].get(2, 0) * 100.0 / n_cl
        hi_ts2 = res["ts_high"].get(2, 0) * 100.0 / n_hi
        print(f"  交叉检验 (tracking 占比) : 正常延迟段={cl_ts2:.1f}% ({n_cl} 帧) vs 高延迟段={hi_ts2:.1f}% ({n_hi} 帧)")

    print("  开火拦截原因统计 (send_block_*):")
    for label, cnt in res["block_counts"].items():
        if cnt > 0:
            print(f"    {label:28s}: {cnt:4d} ({cnt * 100.0 / n:5.1f}%)")

    inf_log = analyze_infantry_log(args.infantry_log)
    if inf_log is not None:
        print(f"\n  [infantry.log 尾部 512 KB 状态跳变统计] (VisionLatency>20ms: {inf_log['vl_high']}/{inf_log['vl_total']}):")
        for (a, b), cnt in inf_log["trans"].most_common(6):
            print(f"    {a:10s} -> {b:10s}: {cnt} 次")

    print("\n" + "=" * 76)
    print("【4. 根因汇总与排查结论】")
    findings: list[str] = []
    if env["governors"] and env["governors"] != ["performance"]:
        findings.append(
            f"[环境] CPU 调频策略为 {govs}（非 performance），易引发 OpenVINO/推理线程突发降频（9ms -> 44ms）；"
            "建议执行: sudo cpupower frequency-set -g performance"
        )
    if env["dust_rate_kb_s"] > 50.0:
        findings.append(
            f"[环境] /tmp/dust.log 正在以 {env['dust_rate_kb_s']:.1f} KB/s 写盘，测试视觉跟随前请先在 qingyu shell 关闭 DBG 日志 (log off)"
        )
    if res["high_rows"] and res["clean_rows"]:
        inf_c = percentile(sorted(float(r["inference_time_ms"]) for r in res["clean_rows"]), 0.50)
        inf_h = percentile(sorted(float(r["inference_time_ms"]) for r in res["high_rows"]), 0.50)
        wait_c = percentile(sorted(float(r["inference_wait_ms"]) for r in res["clean_rows"]), 0.50)
        wait_h = percentile(sorted(float(r["inference_wait_ms"]) for r in res["high_rows"]), 0.50)
        if inf_h - inf_c > 15.0:
            findings.append(
                f"[延迟] 高延迟主瓶颈在推理阶段: inference 从 {inf_c:.1f}ms 飙升至 {inf_h:.1f}ms"
                f"（inference_wait 同步从 {wait_c:.1f}ms -> {wait_h:.1f}ms），与相机采集/MPC无关"
            )
    if res["block_counts"].get("observation_fire_stale", 0) > 0:
        findings.append(
            f"[拦截] observation_fire_stale 拦截了 {res['block_counts']['observation_fire_stale']} 帧 "
            f"({res['block_counts']['observation_fire_stale'] * 100.0 / n:.1f}%)，直接由高推理延迟/检测断帧引起"
        )
    if n_cl > 0 and (res["ts_clean"].get(2, 0) * 100.0 / n_cl) < 85.0:
        findings.append(
            f"[追踪] 即使在正常延迟段（<{args.latency_thresh:.0f}ms），tracking 占比也仅 "
            f"{res['ts_clean'].get(2, 0) * 100.0 / n_cl:.1f}%，说明除推理卡顿外还存在真实漏检/频繁 temp_lost（需排查曝光/动态ROI/检测置信度或灯条遮挡）"
        )
    if not findings:
        print("  [PASS] 未发现明显环境干扰、延迟飙升或追踪掉帧问题。")
    else:
        for idx, msg in enumerate(findings, 1):
            print(f"  {idx}. {msg}")
    print("=" * 76)
    return 0 if (vl_status == "PASS" and ts_status == "PASS") else 2


if __name__ == "__main__":
    raise SystemExit(main())
