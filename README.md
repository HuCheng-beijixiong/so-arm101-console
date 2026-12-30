# so-arm101-console

面向 **SO-ARM101** 六自由度机械臂的跨平台独立桌面控制台，支持自然语言控制、多摄像头实时预览、正/逆运动学求解、眼在手外（Eye-to-Hand）九点标定与点击画面定位移动，同时支持模拟机械臂与真机运行。

---

## 核心特性（当前 `main` 分支）

### 1. 独立桌面软件外壳（PySide6 / Qt WebEngine）
- **原生窗口启动**：运行 `python -m harness.desktop_app` 或 `python -m harness`，直接弹出 `1440×900` 原生桌面窗口，无需 Chrome 或外部浏览器。
- **内置后端生命周期管理**：启动时自动在 `127.0.0.1` 拉起本地后端（默认端口 `8765`，被占用时自动切换空闲端口），等待 `/api/ping` 就绪后加载界面；关窗、`Ctrl+C` 或 `SIGTERM` 时自动停止后端并释放机械臂与摄像头资源。
- **保留浏览器调试模式**：仍可通过 `python -m harness.webui.server` 以浏览器方式进行调试。

### 2. 自然语言控制与安全校验
- 将**中文自然语言指令**、**当前关节角度**及**摄像头画面**发送给大模型（如 DeepSeek），输出结构化 JSON 动作计划。
- 动作计划经 `validator` 进行**关节限幅**与**单步步长**安全检查后，再下发给模拟臂或真机（LeRobot / Feetech 舵机）。
- 支持 `--mock-llm` 无密钥离线调试；API Key 仅通过本地 `.env` 或界面设置保存，不提交至仓库。

### 3. 多摄像头识别与实时视频流
- 自动枚举可用摄像头（自动过滤 Linux `/dev/video*` 元数据节点）。
- 支持在界面中切换内置摄像头与外接 USB 固定相机，并提供 MJPEG 实时预览。

### 4. 正/逆运动学（IK）与直线轨迹规划
相关模块：`harness/kinematics.py`、`harness/urdf_fk.py`

> **设计衔接**：实现“点击画面移动”需要先解决 **目标坐标 → 关节角度（IK）** 的问题，再结合下方的九点标定解决 **像素坐标 → 物理坐标** 的问题，最终串起完整闭环。

- **模型与坐标系**：基于 `harness/robot_model/so101_new_calib.urdf`，基座标系为 `base_link`（`+Z` 向上、`+X` 向前、`+Y` 向左，对外单位 `cm`），末端目标坐标系为 `gripper_frame_link`。
- **双正运动学后端**：Linux / macOS 优先使用 `placo.RobotWrapper`；无 `placo` 的环境（包括 Windows）自动回退到纯 Python + NumPy 实现的 `UrdfFK`。
- **逆运动学求解（IK）**：求解 `shoulder_pan`、`shoulder_lift`、`elbow_flex`、`wrist_flex` 4 个关节（`wrist_roll` 与 `gripper` 保持不变），采用阻尼最小二乘（DLS）、中心差分数值雅可比、主动集软关节限位与零空间最小运动偏置。
- **直线轨迹规划 `plan_line()`**：将笛卡尔直线拆分为微段（默认 `0.25 cm`）逐步跟踪，内置桌面最低高度保护（`Z_MIN_CM = 1.0 cm`）。

### 5. 眼在手外（Eye-to-Hand）九点标定与像素定位移动
相关模块：`harness/hand_eye.py`、`harness/hand_eye_default.json`

在前述 IK 能力之上，通过固定桌面相机进行 9 点标定，求得 3×3 单应性矩阵（Homography），将画面像素坐标 `(u, v)` 映射到桌面物理坐标 `(X, Y)`。

完整闭环链路：

```text
像素 (u, v) ──▶ 单应矩阵 H ──▶ 桌面坐标 (X, Y) ──▶ 逆运动学 (move_to_pixel / move_to_xyz) ──▶ 关节角执行
```

该链路已在真机实测跑通（v1 里程碑分支，实测重投影误差 RMS 约 `9.7 mm`）。

### 6. 跨平台打包与测试
- **Linux 打包**：提供 Ubuntu `.deb` 打包脚本 `packaging/build-deb.sh`。
- **Windows 打包**：提供 PyInstaller 打包配置 `packaging/windows/`。
- **自动化测试**：配置 GitHub Actions 自动化单元测试，共 **75 项单元测试**，覆盖运动学、安全校验、手眼标定映射、桌面窗口生命周期等核心模块。

---

## 快速启动

```bash
# 1. 启动独立桌面控制台（推荐）
python -m harness.desktop_app
# 或
python -m harness

# 2. 无密钥离线调试（模拟大模型响应）
python -m harness.desktop_app --mock-llm

# 3. 浏览器调试模式
python -m harness.webui.server
```

---

## 目录结构（核心模块）

```text
so-arm101-console/
├── harness/
│   ├── desktop_app.py        # PySide6 / Qt WebEngine 原生桌面外壳
│   ├── webui/server.py       # 本地后端服务（浏览器调试模式入口）
│   ├── kinematics.py         # 正/逆运动学（DLS IK）与直线轨迹规划 plan_line()
│   ├── urdf_fk.py            # 纯 Python + NumPy 的 UrdfFK 回退后端
│   ├── hand_eye.py           # 眼在手外九点标定与像素→桌面坐标映射
│   ├── hand_eye_default.json # 默认手眼标定参数
│   └── robot_model/
│       └── so101_new_calib.urdf  # SO-ARM101 机械臂 URDF 模型
└── packaging/
    ├── build-deb.sh          # Ubuntu .deb 打包脚本
    └── windows/              # Windows PyInstaller 打包配置
```

---

## Roadmap（开发中 / 待合并）

- **控制台内置中文九点标定工具**（[PR #5](https://github.com/HuCheng-beijixiong/so-arm101-console/pull/5)，已完成待合并）
  - 无需外部 `calibrate_tool`，直接在软件内完成：拍照、OpenCV `5×7` / `7×5` 圆点板识别与点位微调、机械臂卸力/上力、实时 FK 采集 9 点坐标、求解单应矩阵与异常点高亮、保存热更新及点击画面验证。

---

## 许可证

本项目采用 [MIT License](LICENSE) 开源协议。
