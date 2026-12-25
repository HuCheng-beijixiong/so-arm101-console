# SO-ARM101 Console

SO-ARM101 机械臂的本地桌面控制台。启动后默认进入**模拟机械臂**模式，本地服务只监听 `127.0.0.1:8765`。

用自然语言下指令后，大模型给出动作计划；控制台校验计划，再用正/逆运动学把空间目标换成关节角。画面里的物体可以走九点手眼标定：像素 `(u, v)` 先换成桌面 `(x, y)`，再交给逆运动学。

## 目录

- [安装包](#安装包)
- [从源码运行](#从源码运行)
- [API key 配置](#api-key-配置)
- [摄像头](#摄像头)
- [逆运动学（Inverse Kinematics）](#逆运动学inverse-kinematics)
- [九点标定（手眼标定）](#九点标定手眼标定)
- [真机模式](#真机模式)
- [重新打包](#重新打包)

## 安装包

到本仓库的 [Releases](https://github.com/HuCheng-beijixiong/so-arm101-console/releases/latest) 下载：

- **Ubuntu / Debian（amd64，Python 3.10–3.14，例如 Ubuntu 22.04 / 24.04）**：
  `so-arm101-console_<版本>_amd64.deb`

  ```bash
  sudo apt install ./so-arm101-console_*_amd64.deb
  ```

  然后在应用菜单打开 “SO-ARM101 Console”，或在终端运行 `so-arm101-console`。
  安装时会用本机的 `python3` 在 `/opt/so-arm101-console/venv` 里建运行环境（依赖包已随安装包离线附带）。

- **Windows 10/11（x64）**：`SO-ARM101-Console.exe`，双击运行。首次运行时 SmartScreen 可能提示“未知发布者”，点“仍要运行”。

每个 Release 都附带 `SHA256SUMS.txt`，用来核对下载文件。

## 从源码运行

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python -m harness            # 打开界面
python -m harness --mock-llm # 不调用大模型，用内置假计划试玩
```

离线测试：

```bash
python -m unittest discover -s harness/tests -t . -v
```

## API key 配置

在界面的 “API 设置” 里填写即可（保存到本机，不会上传）。也可以手动复制 `harness/.env.example`：

| 运行方式 | `.env` 路径 |
| --- | --- |
| 源码模式 | `harness/.env` |
| Linux 安装版 | `~/.config/so-arm101-console/.env` |
| Windows 安装版 | `%APPDATA%\SO-ARM101-Console\.env` |

需要填写的键：

- `LLM_API_KEY`：必填
- `LLM_BASE_URL`：默认 `https://api.x.ai/v1`（兼容 OpenAI 风格的 `/chat/completions`）
- `LLM_MODEL`：默认 `grok-4`

**不要提交真实的 `.env`。**

## 摄像头

界面左侧可以开关摄像头，并用下拉框选择设备（会过滤 Linux 上不能出画面的 metadata 节点）。选择会写入 `.env` 的 `CAMERA_DEVICE` / `CAMERA_ENABLED`，重启后仍然有效。也可以手动写：

- Linux：`/dev/video2`、`/dev/v4l/by-id/...` 或数字 `2`
- Windows：数字索引，例如 `0`

## 逆运动学（Inverse Kinematics）

空间动作（`move_ee`、`move_ee_to`、`move_to_xyz`、`move_to_pixel`）由 `harness/kinematics.py` 把夹爪目标位置换成关节角。大模型只描述方向、距离或目标坐标，关节角由控制台计算。

实现代码：

- `harness/kinematics.py`：正运动学封装、阻尼最小二乘逆解、直线路径规划
- `harness/urdf_fk.py`：纯 Python + numpy 的 URDF 正运动学
- URDF：`harness/robot_model/so101_new_calib.urdf`

### 坐标系与求解关节

位置都在 URDF 的 `base_link` 坐标系里：

- `+Z` 沿 `shoulder_pan` 的转轴，竖直向上
- `+X` / `+Y` 在水平面内。代码默认把 `+X` 当作“前”、`+Y` 当作“左”；这套方向约定需要在真机上核对，若不一致，改 `DIRECTION_VECTORS` 即可
- 目标坐标系是夹爪上的 `gripper_frame_link`
- URDF 内部用米，对外统一成**厘米**

六个关节里，逆解只改这四个：

| 关节 | 作用 |
| --- | --- |
| `shoulder_pan` | 底座绕竖直轴旋转 |
| `shoulder_lift` | 大臂俯仰 |
| `elbow_flex` | 肘部弯曲 |
| `wrist_flex` | 腕部俯仰 |

`wrist_roll` 绕前臂轴旋转，对夹爪位置几乎没有贡献；`gripper` 只负责开合（0–100）。求解过程中这两个关节保持当前值。

正运动学 `forward()`：输入关节角（度），输出夹爪在 `base_link` 里的 `(x, y, z)`（厘米）。
逆运动学 `inverse()`：输入当前关节角和目标位置（厘米），输出关节目标角（度）。

### 正运动学后端

同一份 URDF 有两套正运动学实现，逆解始终走本仓库的阻尼最小二乘，只依赖正运动学和数值雅可比：

| 后端 | 何时使用 | 实现 |
| --- | --- | --- |
| `placo.RobotWrapper` | Linux / macOS，且能成功导入 `placo` | 优先使用 |
| `UrdfFK` | Windows，或没有 `placo` 的环境 | 纯 Python + numpy，解析同一份 URDF |

`UrdfFK` 只读取关节的 origin / axis，忽略网格。在 `so101_new_calib.urdf` 上，它与 `placo` 的位置误差小于 0.1 mm（见 `harness/tests/test_fk_parity.py`）。`placo` 未写入 `requirements.txt`，安装包和 Windows `.exe` 默认走 numpy 后端。

静止折叠位附近，夹爪位置对关节的雅可比接近奇异，因此这里使用分段阻尼最小二乘，由 `plan_line()` 沿直线逐步求解。

### 阻尼最小二乘逆解

`_solve_point()` 从当前四关节角出发，迭代求解 `FK(q) = 目标位置`：

1. **数值雅可比**：对每个求解关节做中心差分，步长 `1e-3` 度，得到 3×4 雅可比（厘米/度）。
2. **阻尼最小二乘（DLS）**：用 `Jᵀ (J Jᵀ + λ² I)⁻¹ e` 更新关节，阻尼系数 `λ = 0.2`（厘米量纲）。最多迭代 60 次；每次迭代单关节最多改 3°。
3. **主动集软限位**：若某关节这一步会越出软限位，就把它锁住，只用剩余关节再解。软限位来自校准文件或 `DEFAULT_LIMITS`。若起点已经在限位外，范围会放宽到刚好包含起点，之后只允许保持或往限位内走。
4. **零空间最小运动**：在不影响末端位置的零空间里，以增益 `0.05` 把关节拉回参考姿态（上一段的解），让关节变化尽量小。

终点位置误差上限是 0.3 cm。

### 直线路径 `plan_line()`

`inverse()`、`move_ee`、`move_to_xyz`、`move_to_pixel` 都先调用 `plan_line()`：夹爪从当前位置沿直线走向目标，再把直线拆成笛卡尔小段，每段从上一段的解出发做一次 DLS。

- 默认小段长度 0.25 cm；某一段误差过大，或任一关节变化超过 4°，就把小段对半再试，最短 0.02 cm
- 夹爪高度 `z` 不能低于 `Z_MIN_CM = 1.0` 厘米。路径若继续向下会低于这个高度，规划会在安全高度停下，并说明原因
- 走不完时，`plan_line()` 返回已经走到的最远点和原因（软限位、超出工作空间、接近奇异位形等）

校验通过后，执行器按这些关节路点运动。

### 接到九点标定

九点标定给出像素到桌面的对应关系后，抓取流程是：

```text
摄像头像素 (u, v)
    → 单应矩阵 H
    → 桌面坐标 (X, Y)（厘米）
    → 逆运动学（move_to_pixel / move_to_xyz）
    → 关节角
```

- `move_to_pixel`：用标定把 `(u, v)` 换成 `(x_cm, y_cm)`；未指定高度时保持当前夹爪高度。默认先到目标上方的接近高度（未给 `approach_z_cm` 时取当前高度、目标高度和 8 cm 中的较大值），再竖直下降。
- `move_to_xyz`：已经知道桌面坐标时，直接把 `(x_cm, y_cm, z_cm)` 交给同一套直线逆解。

两条路径最终都调用 `plan_line()`，得到关节路点。

## 九点标定（手眼标定）

固定桌面摄像头完成 9 点标定后，控制台会用单应矩阵把画面像素 `(u, v)` 换成桌面坐标 `(x_cm, y_cm)`。仓库里带了当前机器的默认标定（640×480，RMS 约 9.71 mm），文件是 `harness/hand_eye_default.json`。

加载顺序：

1. 用户配置目录里的 `hand_eye.json`（界面导入后写入）
2. 随仓库附带的 `hand_eye_default.json`

界面左侧可以查看末端 XYZ、粘贴新的 `calibrate_tool` 结果，并测试像素到 XY 的换算。若实时画面分辨率与标定分辨率不同，会先把像素缩放到标定分辨率再乘 `H`。标定单位默认是毫米，运动学使用厘米，因此输出时再除以 10。

对画面里的物体，让大模型输出 `move_to_pixel`（像素 u/v）；已知桌面坐标时用 `move_to_xyz`。换算得到桌面 XY 之后，由上一节的逆运动学求出关节角。原有的 `move_ee` / `move_ee_to` 等动作保持不变。

## 真机模式

默认是模拟机械臂，不会动真机。在界面切换到真机需要二次确认；每个计划仍要再点“执行”才会动。

真机模式需要另外安装 [lerobot](https://github.com/huggingface/lerobot)（未打包进安装包）。串口默认 Linux `/dev/ttyACM0`、Windows `COM3`，可用 `SO_ARM101_PORT` 覆盖。

真机运行时请确认周围无人、无障碍，手放在电源旁。断开真机前，如果手臂离开了起点，控制台会先回到起点再断开（断开会卸力）。

## 重新打包

- `.deb`：`bash packaging/build-deb.sh`（Debian/Ubuntu，需要 `python3-pip`、`dpkg-deb`）
- `.exe`：`pip install pyinstaller pillow && pyinstaller packaging/windows/so-arm101-console.spec`（Windows）
- 推送 `v*` 标签会自动触发 GitHub Actions 构建并发布 Release。
