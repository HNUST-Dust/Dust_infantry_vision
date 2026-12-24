# Dust Infantry Vision

基于 C++17、OpenCV、OpenVINO（可选 TensorRT 10）和 Eigen 的 RoboMaster 步兵视觉系统，涵盖工业相机取流、有序异步装甲板检测、数字识别、动态 ROI、PnP 空间解算、11 维 EKF 目标跟踪、弹道预测与 TinyMPC 两轴轨迹规划、串口/EtherCAT 共享内存/仿真通信、Foxglove 远程可视化以及相机/手眼标定工具。

更细粒度的 CMake 目标依赖、遥测字段定义、MPC 模式细节与方向容差算法见 [构建与运行架构](docs/architecture.md)。

---

## 系统架构

### 1. 分层与模块依赖

项目按“基础工具 → 硬件/仿真 IO → 自瞄算法 → 运行时编排 → 独立入口”分层组织，CMake 静态库边界清晰，支持按预设裁剪依赖（例如无 SDK / 无 OpenVINO 环境下运行 `tools-tests` 与 `offline-tests`）：

```text
[入口与独立工具]
  src/infantry.cpp           calibration/*            tests/*
         │                        │                      │
         ▼                        │                      │
[运行时编排]                       │                      │
  infantry_runtime                │                      │
  ├─ src/app_config               │                      │
  ├─ src/auto_aim_runtime         │                      │
  ├─ src/diagnostics/telemetry    │                      │
  ├─ src/visualization/runtime_visualizer                │
  ├─ visualization/vision_overlay │                      │
  └─ visualization_foxglove (可选) │                      │
         │                        │                      │
         ├────────────────────────┼──────────────────────┤
         ▼                        ▼                      ▼
[自瞄算法 tasks/auto_aim/]    [硬件/仿真 io/]         [诊断与配置]
  aim_detection (OV/TRT)        camera_io               planner_diagnostics
  ├─ aim_traditional_detector   ├─ hikrobot_camera
  ├─ aim_roi                    └─ mindvision_camera
  aim_tracking                  gimbal_io (serial/ethercat)
  ├─ aim_geometry               dm_imu_io (硬件工具)
  └─ aim_model                  talos_io (可选仿真)
  aim_planner (TinyMPC)         usb_camera (未接入工厂)
         │                        │                      │
         └────────────────────────┴──────────────────────┘
                                  ▼
                   [基础库 tools/ (tools_core + tools)]
          并发队列/有序交付/四元数缓存/EKF/弹道/数学/日志/YAML/CRC
```

### 2. 实时多线程数据流（`infantry`）

`src/auto_aim_runtime.cpp` 负责统一装配与线程调度，主程序运行 5 条核心线程（启用 Foxglove 时额外启动 2 条降级发布线程）：

```text
┌─────────────────────┐
│   capture_thread    │  相机/Talos 取流，同时按图像时间戳通过 Gimbal::orientation_at()
│   (采集与姿态快照)   │  快照云台姿态，结合 Tracker 动态 ROI 提交到 MultiThreadDetector
└──────────┬──────────┘
           │ 有序异步推理（InferRequest 池 + OrderedDelivery 按序号交付）
           ▼
┌─────────────────────┐
│     main thread     │  wait_pop() 消费有序检测结果 -> Solver::set_R_gimbal2world(帧携带姿态)
│ (检测消费/跟踪/显示) │  -> Tracker::track() (11 维 EKF 状态机) -> 写入 target_queue(容量 1)
│                     │  -> RuntimeVisualizer 本地窗口 / Foxglove 叠加图发布
└──────────┬──────────┘
           │ target_queue (容量 1 覆盖快照)
           ▼
┌─────────────────────┐
│   plan_thread       │  500 Hz (2 ms 周期)：读取最新目标 + Gimbal::feedback() 原子反馈
│   (弹道与 TinyMPC)  │  -> Planner::plan_at() (选板、弹道迭代、两轴 TinyMPC、开火判定)
│                     │  -> 写入 plan_queue(容量 1) + PlannerDiagnostics 异步 trace
└──────────┬──────────┘
           │ plan_queue (容量 1 覆盖快照)
           ▼
┌─────────────────────┐
│   send_thread       │  500 Hz (2 ms 周期)：按最新反馈调用 Plan::relative_to() 重算相对角
│   (门控复核与下发)   │  -> 校验计划/反馈/观测超时与开火窗口 -> 下发至 Gimbal（串口/EtherCAT）或 Talos
│                     │  -> 写入 send_queue(容量 1)
└──────────┬──────────┘
           │
           ▼
┌─────────────────────┐
│  telemetry_thread   │  50 Hz (20 ms 周期)：汇总检测耗时、跟踪、规划、发送与云台反馈
│    (遥测与诊断)      │  -> UDP Plotter (127.0.0.1:9870) + 可选 Foxglove (/vision/telemetry)
└─────────────────────┘
```

关键设计约束：

- **姿态随帧传递**：姿态在采集时刻快照并随帧进入异步检测；主循环消费结果及退出排空时**只使用帧内携带的四元数**，禁止重新消费云台队列。`Gimbal::orientation_at(t)` 基于 `QuaternionBuffer` 保留最近 1000 条样本，按主机单调时钟做 slerp 插值（等待与相邻样本间隔上限均为 20 ms）；姿态不可用时跳过该帧并暂停控制。
- **有序异步交付**：`MultiThreadDetector` 为每帧分配自 1 递增的序号，通过 `OrderedDelivery` 按序号交付结果（容量为推理请求池的 2 倍）。请求池满、空帧或推理异常仍交付占位 `Detection`（`inferred == false`），消费方必须检查 `inferred`。
- **绝对目标 + 发送端实时重算**：`Planner` 输出带有效期的绝对目标；`send_thread` 以 500 Hz 结合最新反馈调用 `relative_to()` 重算相对角并复核超时与方向开火窗口，错过周期不补发积压任务。
- **集中启动配置**：`src/app_config.cpp` 一次性解析主 YAML 并把强类型配置交给各模块，缺失必填键或非法值在启动阶段直接报错（退出码 2）。

### 3. 核心组件职责

| 组件 | 路径 | 职责 |
| --- | --- | --- |
| `Detector` / `Classifier` | `tasks/auto_aim/detection/` | 传统灯条提取与装甲板组合（支持局部 ROI 回译全图）；`Classifier` 使用 OpenCV DNN 加载 `assets/tiny_resnet.onnx` 识别数字 |
| `YOLO` / `YOLOV5` / `NetDetector` | `tasks/auto_aim/detection/` | 640×640 左上角贴图预处理、异步推理请求池（OpenVINO，可选 TensorRT 10），可选传统角点细化 |
| `MultiThreadDetector` / `DynamicROI` | `tasks/auto_aim/detection/` | 有序异步推理调度；按 Tracker 预测生成网络 ROI 与灯条 ROI，目标丢失后线性恢复全图 |
| `Solver` | `tasks/auto_aim/geometry/` | 像素 ↔ 相机 ↔ 云台 ↔ 世界坐标变换；PnP 解算（普通装甲俯仰 +15°、前哨站 −15°，yaw 重投影细化）与重投影接口 |
| `Tracker` / `Target` | `tasks/auto_aim/tracking/` | `lost`/`detecting`/`tracking`/`temp_lost`/`switching` 状态机；11 维 EKF 跟踪 2/3/4 板及前哨站，支持图像空间像素观测与 PnP 观测关联 |
| `Planner` / `MpcAxis` | `tasks/auto_aim/planner/` | 装甲板选择（含可选空窗预瞄 `gap_preaim_enabled`）、弹道飞行时间迭代、两轴 TinyMPC（支持 `measured_state` 与 `reference_smoothing` 模式）及对称/方向开火容差判定 |
| `Gimbal` / `FrameParser` | `io/gimbal/`、`io/ethercat/` | 支持串口（44 字节 1 字节对齐上传帧：`SP`、mode、`q[4]`、yaw/pitch 角与角速度、`bullet_speed`、`bullet_count`、`enemy_color`、`crc16`）与 EtherCAT POSIX 共享内存 v3 协议（seqlock 双向槽位、相对增量下发、断流重连），支持 `zxy_neg_y` / `zyx_neg_x` 坐标系，提供原子 `feedback()` 与 `orientation_at()` |
| `Camera` / `Talos` | `io/` | `Camera` 统一封装 HikRobot / MindVision 工业相机取流、`camera_upside_down` 180° 旋转与安全 `stop()`；`Talos` 为可选仿真 IO 后端 |
| `RuntimeVisualizer` / `FoxgloveVision` | `src/visualization/`、`visualization/` | 本地 OpenCV 窗口叠加与可选 Foxglove WebSocket 图像/遥测推送（独立降级发布线程，不阻塞主链路） |
| `PlannerDiagnostics` | `src/planner_diagnostics.cpp` | 周期性状态统计（`[PlannerStatus]`）与可选异步 JSONL trace 落盘，支持离线原样回放、参数扫描与 QP 精度对照 |

### 4. 保留与未接入默认链路的模块

- `tasks/omniperception/`：源码保留，根 `CMakeLists.txt` 未 `add_subdirectory`，不参与构建；`tracker.cpp` 仅引用其纯头文件 `detection.hpp` 中的类型定义。
- `io/usbcamera/`：编译为独立目标 `usb_camera`，但 `io::Camera` 工厂目前只识别 `hikrobot` 和 `mindvision`。
- `YOLO::detect()`：同步便利接口（提交后立即 `wait()`），仅供离线对比和性能测试使用；生产链路统一走 `MultiThreadDetector`。

---

## 项目结构

```text
CMakeLists.txt            顶层构建配置与功能开关
CMakePresets.json         标准构建/测试预设（tools-tests / offline-tests / robot）
docs/
  architecture.md         构建依赖、遥测字段、MPC 模式与方向容差详细说明
src/                      主程序与运行时编排
  infantry.cpp            唯一生产/调试入口（仅接收配置文件路径与 -h）
  app_config.cpp          主 YAML 集中解析与校验
  auto_aim_runtime.cpp    五线程运行编排、门控与优雅退出排空
  planner_diagnostics.cpp 规划统计与异步 JSONL trace 记录
  diagnostics/            遥测快照与 JSON 组装（telemetry）
  visualization/          本地窗口与 Foxglove 分发（runtime_visualizer）
tasks/
  auto_aim/               自瞄核心算法
    model/                装甲板与灯条数据模型（armor）
    detection/            传统检测、数字分类、动态 ROI、NetDetector/YOLOv5、异步调度
    geometry/             PnP 与坐标系解算（solver）
    tracking/             目标状态与跟踪状态机（target、tracker）
    planner/              TinyMPC 轨迹规划、选板、参考生成与开火判定（含内置 tinympc/）
  omniperception/         全向感知模块（保留源码，未接入默认构建）
io/                       硬件与仿真通信抽象
  camera.cpp              工业相机统一接口与工厂（camera_base.hpp）
  hikrobot/               HikRobot MVS 相机驱动
  mindvision/             MindVision 相机驱动
  usbcamera/              USB/V4L2 相机驱动（未接入 io::Camera）
  gimbal/                 云台串口/EtherCAT 收发与帧解析（gimbal、frame_parser）
  ethercat/               EtherCAT POSIX 共享内存 v3 协议与 seqlock 邮箱（合入 gimbal_io）
  dm_imu/                 DM 系列 IMU（BUILD_HARDWARE_TOOLS 时构建）
  talos/                  Talos 模拟器 IPC 后端（ENABLE_SIMULATOR 时构建）
  serial/                 跨平台串口库
tools/                    通用基础库（tools_core + tools）
  concurrency/            线程池、线程安全队列、有序事件交付
  estimation/             EKF、角速度估计、四元数插值缓冲
  math/                   数学与坐标变换、云台坐标系（gimbal_frame）、弹道模型、PID
  diagnostics/            日志、UDP Plotter、录像、延迟统计
  image/                  图像绘制辅助
  protocol/               CRC16 与串口 CRC 调试脚本
  runtime/                退出信号、命令行辅助、YAML 解析封装
calibration/              标定采集（含可选 Foxglove 服务）、内参/手眼标定与视频切分
visualization/            检测叠加绘制与 Foxglove 自瞄推送服务
configs/                  YAML 配置文件（standard3.yaml / heavy_robot.yaml / simulator.yaml / calibration.yaml）
assets/                   模型权重与演示数据
scripts/                  代码格式化（format.sh）与 MPC 精度评估脚本（planner_precision.py）
systemd/                  开机自启服务模板（infantry.service）与相机等待脚本（wait-camera.sh）
tests/                    单元测试、离线回归、性能基准与手动硬件诊断程序
```

---

## 快速开始

所有模型路径和部分配置路径相对仓库根目录解析，**请始终在仓库根目录执行构建与运行命令**。

### 1. 使用 CMake 预设（推荐）

`CMakePresets.json` 定义了三个开箱即用的预设（需要 CMake 3.21+ 和 Ninja）：

| 预设 | 构建目录 | 适用场景与主要依赖 |
| --- | --- | --- |
| `tools-tests` | `build-tools-tests/` | 无 SDK / 无 OpenCV 最小回归（仅需 Eigen 与 Threads），运行 `unit` 标签测试 |
| `offline-tests` | `build-offline-tests/` | 完整无硬件算法回归（需 OpenCV、yaml-cpp、fmt、spdlog、nlohmann-json），运行 `unit` + `offline` 测试 |
| `robot` | `build-ninja/` | 完整实车构建（含 `infantry`、标定工具、手动硬件工具及全部离线回归，需 OpenVINO 与相机 SDK） |

```bash
# 仅跑最轻量的核心单元测试（无需 OpenVINO / 相机 SDK）
cmake --preset tools-tests
cmake --build --preset tools-tests
ctest --preset tools-tests

# 跑完整离线算法回归（含 Planner、ROI、协议、传统检测）
cmake --preset offline-tests
cmake --build --preset offline-tests -j$(nproc)
ctest --preset offline-tests

# 完整实车构建（输出到 build-ninja/）
cmake --preset robot
cmake --build --preset robot -j$(nproc)
ctest --preset robot
```

### 2. 手动 Ninja 构建与 CMake 选项

也可直接用命令行按需组合功能开关：

```bash
cmake -B build-ninja -G Ninja
cmake --build build-ninja --target infantry -j$(nproc)
```

主要 CMake 缓存选项：

| 选项 | 默认值 | 说明 |
| --- | --- | --- |
| `ENABLE_CCACHE` | `ON` | 检测到 `ccache` 时自动启用编译缓存 |
| `ENABLE_WARNINGS` | `OFF` | 开启 `-Wall -Wextra -Wpedantic` |
| `BUILD_APPLICATIONS` | `ON` | 构建 `infantry` 主程序与 `infantry_runtime` |
| `BUILD_CALIBRATION_TOOLS` | `ON` | 构建 `capture`、`calibrate_*`、`split_video` |
| `BUILD_OFFLINE_TESTS` | `${BUILD_APPLICATIONS}` | 构建离线算法回归测试 |
| `BUILD_HARDWARE_TOOLS` | `OFF` | 构建手动硬件诊断程序（`camera_test`、`gimbal_test` 等） |
| `BUILD_PERFORMANCE_TOOLS` | `OFF` | 构建推理基准程序（`openvino_benchmark_test`） |
| `ENABLE_HIKROBOT` | `ON` | 启用 HikRobot MVS 相机驱动 |
| `ENABLE_MINDVISION` | `ON` | 启用 MindVision 相机驱动 |
| `ENABLE_TENSORRT` | `OFF` | 启用 TensorRT 10 后端（需 CUDA 12 与 `TensorRT_ROOT`） |
| `ENABLE_SIMULATOR` | `OFF` | 启用 Talos 仿真 IO 后端（需 Cargo 与 `TALOS_IPC_ROOT`） |
| `TALOS_IPC_ROOT` | `../bevy_robomaster_simulator` | Talos 模拟器仓库根目录（含 `crates/talos-ipc`） |
| `ENABLE_FOXGLOVE_CALIBRATION` | `OFF` | 为 `capture` 启用原生 Foxglove WebSocket 预览与服务 |
| `ENABLE_FOXGLOVE_VISION` | `OFF` | 为 `infantry` 启用原生 Foxglove WebSocket 图像与遥测推送 |
| `HIKROBOT_MVS_ROOT` | `/opt/MVS` | HikRobot MVS SDK 安装根目录 |
| `OpenVINO_DIR` | `/opt/intel/openvino_2024.6.0/runtime/cmake/` | OpenVINO CMake 包目录 |

仿真编译示例（建议独立构建目录）：

```bash
cmake -B build-simulator -G Ninja -DENABLE_SIMULATOR=ON \
  -DTALOS_IPC_ROOT=/path/to/bevy_robomaster_simulator
cmake --build build-simulator --target infantry -j$(nproc)
# 启动 Talos 模拟器后运行
./build-simulator/infantry configs/simulator.yaml
```

> `ENABLE_SIMULATOR=OFF` 时若在 YAML 中配置 `runtime.io_backend: talos`，`infantry` 会在初始化硬件前报错并以退出码 `2` 退出。`runtime.simulate_gimbal` 用于无真机串口的虚拟云台调试，与 Talos 仿真相互独立。

### 3. 无硬件快速验证

```bash
# 运行已注册的离线回归测试
ctest --test-dir build-ninja --output-on-failure

# 验证命令入口
./build-ninja/infantry -h
./build-ninja/auto_aim_test -h

# 使用内置演示视频回放完整自瞄链路（需桌面显示环境，不会操作硬件）
./build-ninja/auto_aim_test configs/standard3.yaml assets/demo/demo
```

`auto_aim_test` 接收**不带扩展名**的输入前缀（读取 `assets/demo/demo.avi` 与 `assets/demo/demo.txt`），可用 `-s` / `-e` 指定起止帧。

### 4. 实机运行

运行前确认：相机型号与 `vid_pid` 与 YAML 一致、OpenVINO 环境已加载；串口机型（如 `configs/standard3.yaml`）需确保 `/dev/gimbal` 存在且当前用户有读写权限，EtherCAT 机型（`configs/heavy_robot.yaml`）见下节。

```bash
source /opt/intel/openvino_2024.6.0/setupvars.sh
./build-ninja/infantry configs/standard3.yaml
```

`infantry` 命令行仅接受配置文件路径与 `-h`/`--help`，所有运行模式开关均在配置文件的 `runtime` 段配置（旧命令行参数如 `--headless`、`--foxglove`、`--simulate-gimbal` 会被拦截并报错退出，返回码 `2`）：

| 键 | 默认值 | 说明 |
| --- | --- | --- |
| `runtime.io_backend` | `hardware` | `hardware`（实机相机/云台）或 `talos`（需 `ENABLE_SIMULATOR=ON`） |
| `runtime.simulate_gimbal` | `false` | 使用虚拟云台姿态与模拟串口输出，不依赖真机云台 |
| `runtime.disable_send` | `false` | 调试开关：保持接收姿态反馈与规划/遥测运行，但不向控制端发送任何控制指令 |
| `runtime.headless` | `false` | 关闭本地 OpenCV 窗口与事件；无桌面/开机自启必须设为 `true` |
| `runtime.verbose_ekf` | `false` | 每帧打印 EKF 11 维状态（高帧率下日志量很大） |
| `runtime.foxglove` | `false` | 启用 Foxglove 图像与遥测推送（需 `ENABLE_FOXGLOVE_VISION=ON`） |
| `runtime.fire_timeout_ms` | `100` | 最后一次真实匹配超时后禁止开火 |
| `runtime.control_timeout_ms` | `200` | 最后一次真实匹配超时后停止控制 |
| `runtime.feedback_timeout_ms` | `100` | 云台反馈超时后停止控制 |
| `runtime.plan_timeout_ms` | `20` | 计划生成超时后停止控制 |
| `runtime.planner_diagnostics.*` | `trace_enabled: false` | 完整规划 JSONL 录制开关、模式（`failures`/`all`）、目录与大小上限 |

### 5. EtherCAT 共享内存联调与运行（`configs/heavy_robot.yaml`）

重型机器人通过 POSIX 共享内存（默认 `/heavy_robot_vision`，由控制端以 `root` 和 `0600` 权限创建）与 EtherCAT 主站通信。

1. **启动 IgH 服务与 EtherCAT 控制端**（需先启动 `ethercat` 服务确保 `/dev/EtherCAT0` 存在）：

```bash
sudo systemctl start ethercat
# 常用启动命令（PDO 周期 600 us）
sudo /home/nuc/igh-ecat/Heavy_Robot/build/heavy_robot -c 600
# 可选：指定周期、绑核、实时优先级与 HTTP 遥测端口（默认 127.0.0.1:8080）
# sudo /home/nuc/igh-ecat/Heavy_Robot/build/heavy_robot -c 1000 -a 2 -p 80 -w 8080
```

2. **离线自检共享内存协议与重连逻辑**（不依赖控制端与真机）：

```bash
./build-ninja/gimbal_ethercat_test configs/heavy_robot.yaml
```

3. **使用 `gimbal_test` 测试实机通信**（需先停止 `infantry.service`，避免两个视觉进程同时写 `/heavy_robot_vision` 命令槽；因共享内存属主为 `root` 且权限 `0600`，需使用 `sudo -E` 启动）：

```bash
# 1. 先停掉正式视觉服务（如果正在运行）
sudo systemctl stop infantry.service

# 2. 仅测通信与 IMU/姿态反馈（默认 control=false，不控云台）
sudo -E ./build-ninja/gimbal_test configs/robot.yaml

# 如需测试下发控制指令（示例：yaw 相对初始角偏移 0.05 rad）
# sudo -E ./build-ninja/gimbal_test configs/robot.yaml -c --yaw_delta=0.05 --pitch_delta=0.0

# 3. 按 Ctrl+C 结束测试后，按需恢复视觉服务
sudo systemctl start infantry.service
```

4. **手动启动视觉主程序**（需先确认已加载 OpenVINO 环境且 `infantry.service` 已停止）：

```bash
sudo -E ./build-ninja/infantry configs/robot.yaml
```

---

## 配置文件与资源

### `configs/standard3.yaml` 与 `configs/heavy_robot.yaml`（实车配置）

部署到新机器人时建议复制修改。两份实车配置共享相同的视觉、跟踪与规划参数结构，主要差异为：`standard3.yaml` 使用 `gimbal_transport: serial`、`gimbal_frame: zxy_neg_y`、`camera_upside_down: false`；`heavy_robot.yaml` 使用 `gimbal_transport: ethercat`、`gimbal_frame: zyx_neg_x`、`camera_upside_down: true`。除标注可选的节点/字段外，绝大多数键为必填（缺失抛出 `Missing YAML key`）：

| 分类 | 关键字段 | 说明 |
| --- | --- | --- |
| 运行模式 | `runtime.*` | IO 后端、虚拟云台、无头模式、Foxglove、四项超时门控与 `planner_diagnostics` |
| 推理后端 | `inference_backend`、`yolov5_model_path`、`classify_model` | 支持 `openvino`（默认，如 `assets/yolov5.xml`）与 `tensorrt`（如本机生成的 `assets/0526.engine`）；`classify_model` 为 `assets/tiny_resnet.onnx` |
| 后端参数 | `device`、`performance_mode`、`infer_request_buffer_num`、`cuda_device`、`yolov5_color_order` | OpenVINO 设备与请求池数量；TensorRT 使用 `cuda_device` 与可选自定义颜色顺序 |
| 检测与 ROI | `enemy_color`、`min_confidence`、`use_traditional`、`dynamic_roi.*`、传统灯条阈值参数 | 运行时优先采用下位机上传的 `enemy_color`（未知时回退 YAML）；`dynamic_roi` 控制放大倍率与丢失恢复时间 |
| 跟踪与关联 | `min_detect_count`、`max_temp_lost_count`、`outpost_max_temp_lost_count`、`armor_association.*` | 状态机阈值；图像空间像素观测与 PnP 观测门限及噪声 |
| 瞄准与开火 | `yaw_offset`、`pitch_offset`、`gap_preaim_enabled`、`comming_angle`、`leaving_angle`、`decision_speed`、`launch_delay_time`、`auto_fire` | 机械补偿、空窗预瞄开关、高低速换板阈值与统一发弹延迟（秒） |
| 射击容差 | `first_tolerance` / `second_tolerance`（及 `*_high_speed`）、`judge_distance`、`fire_directional_tolerance_enabled`、`fire_lag_tolerance_ratio`、`fire_direction_min_yaw_rate` | 按距离与目标转速四档选容差；可选按同板预测 yaw 方向收紧后侧容差（详见 [docs/architecture.md](docs/architecture.md)） |
| TinyMPC | `mpc_mode`、`fire_thresh`、`fire_thresh_high_speed`、`max_yaw_acc`、`max_pitch_acc`、`mpc_cost_yaw` / `mpc_cost_pitch`（或旧格式 `Q_*`/`R_*`） | 支持 `measured_state` 与 `reference_smoothing`；`mpc_cost_<axis>` 使用 `scales`/`weights` 无量纲代价配置 |
| 相机与标定 | `camera_name`、`exposure_ms`、`gain`、`frame_rate`、`vid_pid`、`camera_upside_down`（倒置安装时图像旋转 180°）、`gimbal_frame`（`zxy_neg_y` / `zyx_neg_x`，默认 `zxy_neg_y`）、`camera_matrix`、`distort_coeffs`、`R_gimbal2imubody`、`R_camera2gimbal`、`t_camera2gimbal` | 相机参数、云台坐标系约定、内参与手眼外参（旋转行主序 3×3，平移单位米） |
| 云台通信 | `gimbal_transport`（`serial` / `ethercat`，默认 `serial`）、串口参数（`com_port`、`baudrate`、`skip_gimbal_crc`）、EtherCAT 参数（`ethercat.{shm_name,default_bullet_speed,stale_timeout_ms}`） | 串口设备节点/波特率/可选 CRC 诊断开关（默认 `false`），或共享内存名称、默认弹速与断流重连超时 |
| Foxglove | `foxglove.{host,port,data_port,fps,scale,sched,jpeg_quality}` | 监听地址、单/双端口、帧率上限、缩放、线程降级调度与 JPEG 质量 |

### `configs/simulator.yaml` 与 `configs/calibration.yaml`

- `configs/simulator.yaml`：Talos 模拟器配置（`runtime.io_backend: talos`），包含模拟器虚拟相机内参与 CV → ROS 云台外参。
- `configs/calibration.yaml`：标定与手眼检查配置，除相机/云台通信/内外参外，包含 `gimbal_transport`（当前默认 `ethercat`，串口标定时改为 `serial`）、`gimbal_frame`、`camera_upside_down`、标定板参数（`pattern_cols`、`pattern_rows`、`center_distance_mm`）与 `handeye_test` 世界网格参数（`height`、`grid_num`、`grid_size`、`delay`）。

> 注意：`capture` 预览检测与 `calibrate_*` 程序统一读取 YAML 中的 `pattern_cols` / `pattern_rows`（对称圆点网格，且均需 ≥ 2）。更换标定板规格时同步更新配置文件即可。

### `assets/`

- `assets/yolov5.xml` + `assets/yolov5.bin`：默认 YOLOv5 OpenVINO IR 模型。
- `assets/0526.onnx`：TensorRT 引擎源模型；本地生成的 `assets/*.engine` 已被 Git 忽略，需按目标机器 GPU/CUDA/TensorRT 环境现场转换。
- `assets/tiny_resnet.onnx`：数字分类模型（OpenCV DNN）。
- `assets/demo/demo.avi` + `assets/demo/demo.txt`：内置演示视频与姿态记录（`t w x y z`）。

---

## 测试与调试程序

测试目标集中在 `tests/CMakeLists.txt` 注册，可执行文件统一输出到构建目录根部（如 `build-ninja/`）。多数程序的位置参数有默认值，查看帮助请显式传 `-h`。

### 自动回归（CTest）

| 分类 | 测试名 | 说明 |
| --- | --- | --- |
| `unit` | `gimbal_frame_parser` | 云台串口帧解析与 CRC16 校验 |
| `unit` | `ordered_delivery` | 有序交付的序号、乱序完成、跳帧占位、背压与关闭唤醒 |
| `unit` | `quaternion_buffer` | 姿态缓冲 slerp 插值、淘汰、异常值与退出唤醒 |
| `offline` | `gimbal_protocol` | 云台串口协议收发与颜色/弹速状态解析 |
| `offline` | `gimbal_ethercat` | EtherCAT 共享内存姿态读取、指令下发与超时重连 |
| `offline` | `dynamic_roi` | 网络/灯条 ROI 放大、边界裁剪与丢失恢复 |
| `offline` | `detector_roi` | 局部 ROI 传统检测与全图坐标回译（需 `assets/tiny_resnet.onnx`） |
| `offline` | `planner_reference` | 预测点分段求导与换板/保持点边界 |
| `offline` | `planner_feedback` | Planner 实测反馈初值、跨 ±π、原子快照、ADMM 校验与门控 |
| `offline` | `planner_diagnostics` | Planner 统计汇总与异步 trace 记录 |
| `offline` | `planner_preaim` | 固定窗口空窗预瞄与目标回放 |
| `offline` | `planner_smoothing` | `reference_smoothing` 仅位置模式回归 |
| `offline` | `planner_replay` | trace 原样回放自检（`--self-test`） |
| `offline` | `planner_precision_cli` | `scripts/planner_precision.py` 命令行错误提示与输出目录行为（需 numpy/scipy/osqp，缺失时跳过） |
| `offline` | `mpc_cost` | 无量纲阶段代价换算与求解验证 |
| `offline` | `runtime_data` | `infantry` 启动配置解析、非法值拒绝与遥测格式（`BUILD_APPLICATIONS=ON`） |
| `offline` | `simulator_disabled` | `ENABLE_SIMULATOR=OFF` 时验证 Talos 配置被前置拦截 |
| `offline` | `foxglove_calibration_protocol` / `foxglove_vision_protocol` | 原生 Foxglove 协议回归（开启对应 `ENABLE_FOXGLOVE_*` 时注册） |

### 离线工具与手动硬件诊断

源码位于 `tests/manual/`。

| 程序 | 启用条件 | 用途 | 硬件/显示要求 |
| --- | --- | --- | --- |
| `auto_aim_test` | 默认（含推理与管线） | 演示视频完整自瞄回放 | 无硬件；**需显示** |
| `detector_video_test` | 默认（含推理与管线） | 视频 YOLO / 传统检测对比（`-t` 切传统） | 无硬件；无显示要求 |
| `async_detector_test` | 默认（含推理与管线） | OpenVINO 异步请求池与有序排空检查 | 无硬件；无显示要求 |
| `tensorrt_detector_test` | `ENABLE_TENSORRT=ON` | TensorRT 后端精度与行为验证 | 需 NVIDIA GPU |
| `openvino_benchmark_test` | `BUILD_PERFORMANCE_TOOLS=ON` | 同步/异步 YOLO 吞吐与耗时基准 | 无相机；无显示要求 |
| `camera_test` | `BUILD_HARDWARE_TOOLS=ON` | 相机取流与 FPS 检查（`-d` 显示画面） | 需相机；可选显示 |
| `gimbal_test` | `BUILD_HARDWARE_TOOLS=ON` | 云台通信与遥测检查（串口 `-f` 周期性开火，慎用；EtherCAT 默认只读，`-c` 开启控制输出） | 需云台串口或 EtherCAT 控制端 |
| `gimbal_response_test` | `BUILD_HARDWARE_TOOLS=ON` | 三角波/阶跃/圆周响应测试（不开火） | 需云台串口或 EtherCAT 控制端 |
| `handeye_test` | `BUILD_HARDWARE_TOOLS=ON` | 世界网格重投影检查手眼标定与时间同步（默认 `configs/calibration.yaml`） | 需相机与云台；`-d` 显示 |

### Planner 离线回放与精度评估

开启 `runtime.planner_diagnostics.trace_enabled: true` 采集真实 JSONL trace 后，可离线进行原样复现、参数扫描、空窗 A/B 对比和独立 OSQP 精度对照（Python 精度脚本需要 `numpy`、`scipy`、`osqp>=1.0`）：

```bash
# 原样复现与参数扫描
./build-ninja/planner_replay_test logs/planner_trace/<session>.jsonl --mode=reproduce
./build-ninja/planner_replay_test logs/planner_trace/<session>.jsonl --mode=sweep

# 完整目标参考复现与空窗预瞄逐帧 A/B
./build-ninja/planner_replay_test logs/planner_trace/<session>.jsonl --mode=target-reproduce
./build-ninja/planner_replay_test logs/planner_trace/<session>.jsonl --mode=target-ab > /tmp/preaim-ab.jsonl

# 独立 QP 精度对照（--latest 读取最新 trace，--synthetic 仅验证离线链路）
python3 scripts/planner_precision.py --self-test
python3 scripts/planner_precision.py --latest
```

---

## Foxglove 远程可视化与标定工具

标定与自瞄共用官方 Foxglove C++ SDK 0.27.0（首次启用时通过 `FetchContent` 下载校验；离线环境可传入 `-DFETCHCONTENT_SOURCE_DIR_FOXGLOVE_SDK_DIST=<目录>`）。

### 1. 自瞄实时图像与遥测（`infantry`）

```bash
cmake -B build-ninja -G Ninja -DENABLE_FOXGLOVE_VISION=ON
cmake --build build-ninja --target infantry -j$(nproc)
# 在 configs/standard3.yaml 中设置 runtime.foxglove: true（无桌面同时设 runtime.headless: true）
./build-ninja/infantry configs/standard3.yaml
```

默认监听远端 `127.0.0.1:8766`，通过 SSH 隧道在本地 Foxglove Studio 连接 `ws://127.0.0.1:18766`：

```bash
ssh -N -L 127.0.0.1:18766:127.0.0.1:8766 <robot-host>
```

- `/vision/image/compressed`：检测 ROI、装甲板角点、重投影与瞄准点叠加图。
- `/vision/telemetry`：与 UDP `127.0.0.1:9870` 一致的 JSON 遥测（含检测各阶段耗时、下位机弹速、最终发送门控与方向容差字段，详见 [docs/architecture.md](docs/architecture.md)）。
- `/vision/status`：连接数、编码耗时、丢帧与发布线程调度状态。
- 带宽紧张时可配置 `foxglove.data_port`（如 `8767`）将遥测拆到独立端口，避免图像积压拖慢遥测。
- 内部 `foxglove-image`（`SCHED_IDLE`）与 `foxglove-data`（`nice 19`）发布线程均采用有界丢最旧队列，无订阅且无本地窗口时自动跳过绘制与编码。

调试云台跟随或需要离线定量分析时，由于 Foxglove 实时 WebSocket 连接不支持直接导出 `.mcap`，可在机器人本机（仓库根目录）直接录制与 `/vision/telemetry` 一致的 UDP `127.0.0.1:9870` 50 Hz 完整遥测（按 `Ctrl+C` 结束）：

```bash
python3 -c '
import socket
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("127.0.0.1", 9870))
try:
    with open("logs/gimbal_follow.jsonl", "w") as f:
        while True:
            data, _ = s.recvfrom(65535)
            f.write(data.decode() + "\n")
            f.flush()
except KeyboardInterrupt:
    pass
'
```

### 2. 标定采集与离线标定

采集标定数据（通过 `io::Gimbal` 读取云台姿态，支持串口 `/dev/gimbal` 与 EtherCAT 共享内存——EtherCAT 控制端以 `root` 运行时需加 `sudo -E`；保存原图 `.jpg` + 四元数 `.txt` + 时间戳元数据 `.json`）。`capture` 的 `--headless` 与 `--foxglove` 默认均为 `true`（且 `--headless=true` 要求 `--foxglove=true`）；本地 OpenCV 窗口采集（按 `s` 保存、`q` 退出）需显式关闭两项：

```bash
./build-ninja/capture configs/calibration.yaml --output-folder=assets/img_with_q_synced --headless=false --foxglove=false
```

> `capture` 的所有带值参数及显式布尔覆盖（如 `--headless=false`、`--foxglove=false`）必须使用 `--key=value`（OpenCV `CommandLineParser` 不支持空格分隔）。

远程 Foxglove 标定（默认即 `--headless=true --foxglove=true`，监听 `127.0.0.1:8765`，提供 `/calibration/image/compressed`、`/calibration/status` 以及 `/calibration/save`、`/calibration/quit` 服务）：

```bash
cmake -B build-ninja -G Ninja -DENABLE_FOXGLOVE_CALIBRATION=ON
cmake --build build-ninja --target capture -j$(nproc)
./build-ninja/capture configs/calibration.yaml --output-folder=assets/img_with_q
```

离线批处理标定与录像切分：

```bash
./build-ninja/calibrate_camera configs/calibration.yaml assets/img_with_q_synced
./build-ninja/calibrate_handeye configs/calibration.yaml assets/img_with_q_synced
./build-ninja/calibrate_robotworld_handeye configs/calibration.yaml assets/img_with_q_synced
./build-ninja/split_video records/demo -s 0 -e 100 -p records/out
```

---

## 新电脑环境配置

### 系统依赖（Ubuntu 22.04 x86_64）

```bash
sudo apt-get update
sudo apt-get install -y \
  build-essential cmake ninja-build ccache pkg-config clang-format-14 \
  libopencv-dev libeigen3-dev libfmt-dev libspdlog-dev \
  libyaml-cpp-dev nlohmann-json3-dev libusb-1.0-0-dev \
  libgtk-3-dev ocl-icd-libopencl1
```

### OpenVINO 2024.6.0

默认查找 `/opt/intel/openvino_2024.6.0/runtime/cmake/`（由 `tasks/auto_aim/CMakeLists.txt` 定义，可用 `-DOpenVINO_DIR=...` 覆盖）：

```bash
wget https://storage.openvinotoolkit.org/repositories/openvino/packages/2024.6.0/l_openvino_toolkit_ubuntu22_2024.6.0.17404.4c0f47d2335_x86_64.tgz
sudo mkdir -p /opt/intel
sudo tar -xzf l_openvino_toolkit_ubuntu22_2024.6.0.17404.4c0f47d2335_x86_64.tgz -C /opt/intel
sudo ln -sfn /opt/intel/l_openvino_toolkit_ubuntu22_2024.6.0.17404.4c0f47d2335_x86_64 /opt/intel/openvino_2024.6.0
source /opt/intel/openvino_2024.6.0/setupvars.sh
```

### 相机 SDK 与串口权限

- **HikRobot**：推荐安装完整 MVS SDK 到 `/opt/MVS`（其他路径通过 `-DHIKROBOT_MVS_ROOT=...` 指定）；回退到仓库内置 `libMvCameraControl.so` 仅保证无硬件编译，USB3 Vision 相机可能枚举失败。
- **MindVision**：仓库自带 `io/mindvision/lib/<arch>/libMVSDK.so`；关闭 `ENABLE_HIKROBOT` 时自动链接系统 `libusb-1.0`。
- **云台串口**：为 `/dev/gimbal` 配置 udev 规则并将用户加入 `dialout` 组：

```text
# /etc/udev/rules.d/99-gimbal.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="xxxx", ATTRS{idProduct}=="xxxx", SYMLINK+="gimbal", MODE="0666", GROUP="dialout"
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout $USER
```

### systemd 开机自启（可选）

`systemd/infantry.service` 默认以 `User=root` / `Group=root` 运行并指向 `configs/heavy_robot.yaml`（与 EtherCAT 控制端同用户，可直接读写 `0600` 权限的 `/heavy_robot_vision`），启动前通过 `systemd/wait-camera.sh` 等待相机就绪，并以 `SIGINT` 优雅退出。部署到其他机器或串口机型时需修改 `WorkingDirectory`、`ExecStart`、`ExecStartPre` 中的绝对路径及配置文件路径（串口机型可改为 `configs/standard3.yaml` 并按需改为普通用户运行），并确保配置文件中 `runtime.headless: true`。

安装并启动服务：

```bash
sudo cp /home/nuc/Dust_infantry_vision/systemd/infantry.service /etc/systemd/system/infantry.service
sudo systemctl daemon-reload
sudo systemctl enable --now infantry.service
sudo systemctl restart infantry.service
```

查看运行状态与实时日志：

```bash
systemctl status infantry.service --no-pager
journalctl -u infantry.service -n 50 -f
```

注意事项：
- 模板当前为 `Restart=no` 便于调试；确认稳定后可改为 `Restart=on-failure` 与 `RestartSec=2`。
- `infantry.service` 运行时会独占相机与共享内存命令槽，手动执行 `camera_test`、`gimbal_test` 或 `infantry` 前请先执行 `sudo systemctl stop infantry.service`。
- 服务以 `root` 运行后写入的 `logs/infantry.log` 属主为 `root:root`；若之后以普通用户手动运行遇到日志写权限报错，可执行 `sudo chown -R $USER:$USER logs/` 或改用 `sudo -E` 启动。

---

## 代码格式与开发约定

- **代码格式**：使用 `clang-format-14` 与根目录 `.clang-format`（两空格缩进、100 列宽、类型/函数大括号换行、控制流大括号同行）。提交前执行检查，格式改动与功能改动分开提交：

```bash
./scripts/format.sh --check
./scripts/format.sh --write
```

- **下位机通信协议**：串口 `GimbalToVision` 为 1 字节对齐的 44 字节结构（CRC16 覆盖前 42 字节，偏移 42），详见 `io/gimbal/gimbal.hpp` 与 `io/gimbal/frame_parser.hpp`；EtherCAT 共享内存协议为 layout v3（版本 `0x48520003`，88 字节 `Region` 含双向 seqlock 槽位），详见 `io/ethercat/mailbox_protocol.hpp`。
- **运行时产物**：`build*/`、`install/`、`logs/`、`patterns/`、`records/`、`MvSdkLog/` 均为本地生成目录，不纳入版本管理。
- **测试规范**：自动回归放入 `tests/` 对应功能子目录，命名 `*_test.cpp`，在 `tests/CMakeLists.txt` 中注册并配置 CTest 标签与超时；不注册 CTest 的手动、硬件或需外部模型/媒体数据的程序放入 `tests/manual/`。
- **常见问题**：
  - 找不到 OpenVINO：检查 `/opt/intel/openvino_2024.6.0/runtime/cmake/OpenVINOConfig.cmake` 或传入 `-DOpenVINO_DIR=...`。
  - 沙箱/受限环境 ccache 报错：指定可写缓存目录 `env CCACHE_TEMPDIR=/tmp/ccache-tmp CCACHE_DIR=/tmp/ccache cmake --build ...`。
  - 报 `Missing YAML key` 或模型路径失败：确认在仓库根目录运行并核对 YAML 字段。
  - OpenVINO 报 GPU/OpenCL 错误：将配置中的 `device` 改为 `CPU`。
