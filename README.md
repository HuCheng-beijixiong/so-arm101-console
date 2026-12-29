# SO-ARM101 Console

SO-ARM101 机械臂的本地桌面控制台（默认模拟机械臂模式，本地服务 127.0.0.1:8765，只监听本机）。

独立桌面窗口由 **PySide6 / Qt WebEngine** 提供，启动后不依赖 Chrome、Edge 或其它外部浏览器。

## 安装包 / Installers

到本仓库的 [Releases](https://github.com/HuCheng-beijixiong/so-arm101-console/releases/latest) 下载：

- **Ubuntu / Debian (amd64，Python 3.10–3.14，如 Ubuntu 22.04 / 24.04)**：
  `so-arm101-console_<版本>_amd64.deb`
  ```bash
  sudo apt install ./so-arm101-console_*_amd64.deb
  ```
  然后在应用菜单打开 “SO-ARM101 Console”，或在终端运行 `so-arm101-console`。
  安装时会用本机的 python3 在 /opt/so-arm101-console/venv 里建运行环境（依赖包已随安装包离线附带）。
  安装包启动的是原生桌面窗口，不会调用系统浏览器。
- **Windows 10/11 (x64)**：`SO-ARM101-Console.exe`，双击运行（首次运行 SmartScreen 可能提示“未知发布者”，点“仍要运行”）。

每个 Release 都附带 `SHA256SUMS.txt` 用于校验。

## 从源码运行

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python -m harness.desktop_app              # 打开独立桌面窗口（推荐）
python -m harness                          # 同上
python -m harness.desktop_app --mock-llm   # 不调用大模型，用内置假计划试玩
```

`pip install -r requirements.txt` 会安装 `PySide6`（包含 `PySide6-Addons` / `QtWebEngineWidgets`）。

Linux 若窗口无法启动，请确认已安装 Qt / Chromium 常用运行库，例如：

```bash
sudo apt install libxcb-cursor0 libxkbcommon-x11-0 libegl1 libnss3 libxcomposite1 libxdamage1 libxrandr2 libgbm1
```

### 浏览器调试模式（可选）

开发时如果只想看后端、或临时用系统浏览器打开界面：

```bash
python -m harness.webui.server                 # 只启动后端，然后自行打开 http://127.0.0.1:8765
python -m harness.webui.server --mock-llm
```

端口默认 `8765`。可用 `--http-port` 或环境变量 `SOARM_CONSOLE_PORT` 指定；若该端口已被其它程序占用，会自动改用后续空闲端口。

## API key 配置

在界面的 “API 设置” 里填写即可（保存到本机，不会上传）。也可以手动复制 `harness/.env.example`：

- 源码模式：`harness/.env`
- Linux 安装版：`~/.config/so-arm101-console/.env`
- Windows：`%APPDATA%SO-ARM101-Console.env`

**不要提交真实的 .env。**

## 摄像头

界面左侧可以开关摄像头，并用下拉框选择设备（会过滤 Linux 上不能出画面的 metadata 节点）。选择会写入 `.env` 的 `CAMERA_DEVICE` / `CAMERA_ENABLED`，重启后仍然有效。也可以手动写：

- Linux：`/dev/video2`、`/dev/v4l/by-id/...` 或数字 `2`
- Windows：数字索引，例如 `0`

## 九点手眼标定

固定桌面摄像头完成 9 点标定后，控制台会用单应矩阵把画面像素 `(u, v)` 换成桌面坐标 `(x_cm, y_cm)`。仓库里带了当前机器的默认标定（640×480，RMS 约 9.71 mm）。界面左侧可以查看末端 XYZ、粘贴新的 `calibrate_tool` 结果，并测试像素到 XY 的换算。导入后的文件写在配置目录的 `hand_eye.json`。

对画面里的物体，让大模型输出 `move_to_pixel`（像素 u/v）；已知桌面坐标时用 `move_to_xyz`。原有的 `move_ee` / `move_ee_to` 等动作保持不变。

## 真机模式

默认是模拟机械臂，不会动真机。真机模式需要另外安装 [lerobot](https://github.com/huggingface/lerobot)（未打包进安装包），串口默认 Linux `/dev/ttyACM0`、Windows `COM3`，可用 `SO_ARM101_PORT` 覆盖。

## 重新打包

- `.deb`：`bash packaging/build-deb.sh`（Debian/Ubuntu，需要 python3-pip、dpkg-deb）
- `.exe`：`pip install pyinstaller pillow && pyinstaller packaging/windows/so-arm101-console.spec`（Windows）
- 推送 `v*` 标签会自动触发 GitHub Actions 构建并发布 Release。
