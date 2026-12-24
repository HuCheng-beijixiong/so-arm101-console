# SO-ARM101 Console

SO-ARM101 机械臂的本地桌面控制台（默认模拟机械臂模式，本地服务 127.0.0.1:8765，只监听本机）。
Local desktop console for the SO-ARM101 arm. Starts in simulated-arm mode; the UI is served on 127.0.0.1 only.

## 安装包 / Installers

到本仓库的 [Releases](https://github.com/HuCheng-beijixiong/so-arm101-console/releases/latest) 下载：

- **Ubuntu / Debian (amd64，Python 3.10–3.14，如 Ubuntu 22.04 / 24.04)**：
  `so-arm101-console_<版本>_amd64.deb`
  ```bash
  sudo apt install ./so-arm101-console_*_amd64.deb
  ```
  然后在应用菜单打开 “SO-ARM101 Console”，或在终端运行 `so-arm101-console`。
  安装时会用本机的 python3 在 /opt/so-arm101-console/venv 里建运行环境（依赖包已随安装包离线附带）。
- **Windows 10/11 (x64)**：`SO-ARM101-Console.exe`，双击运行（首次运行 SmartScreen 可能提示“未知发布者”，点“仍要运行”）。

每个 Release 都附带 `SHA256SUMS.txt` 用于校验。

## 从源码运行

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python -m harness            # 打开界面
python -m harness --mock-llm # 不调用大模型，用内置假计划试玩
```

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

固定桌面摄像头完成 9 点标定后，控制台会用单应矩阵把画面像素 `(u, v)` 换成桌面坐标 `(x_cm, y_cm)`。仓库里带了当前机器的默认标定（640×480，RMS 约 9.71 mm）。摄像头挪动或换角度后，在界面左侧点 **开始九点标定**，即可在本机重新标定并马上使用，不必再借助外部 `calibrate_tool`。

标定步骤：

1. 打开摄像头，把 5×7（或 7×5，间距约 30 mm）对称圆点阵放在桌面上，点“采集当前画面”，再点“自动识别圆点”。识别失败时可以改列/行，或按 1→9 在图上手动点圆心。
2. 点“释放力矩 / 卸力”，用手把夹爪依次触碰图上 1–9 号点，每到一点就点该行的“采集当前位置”（也可手填 X/Y 毫米）。完成后点“恢复力矩”。
3. 点“计算单应矩阵”，查看 RMS 和逐点误差；偏差大的点会标红，可单独重采。确认后点“保存并立即使用”，结果写入配置目录的 `hand_eye.json` 并热加载。
4. 点击实时画面可预览该像素对应的桌面坐标。若要回到出厂默认标定，点“恢复默认标定”。

仍可粘贴外部 `calibrate_tool` 结果导入。对画面里的物体，让大模型输出 `move_to_pixel`（像素 u/v）；已知桌面坐标时用 `move_to_xyz`。原有的 `move_ee` / `move_ee_to` 等动作保持不变。

## 真机模式

默认是模拟机械臂，不会动真机。真机模式需要另外安装 [lerobot](https://github.com/huggingface/lerobot)（未打包进安装包），串口默认 Linux `/dev/ttyACM0`、Windows `COM3`，可用 `SO_ARM101_PORT` 覆盖。

## 重新打包

- `.deb`：`bash packaging/build-deb.sh`（Debian/Ubuntu，需要 python3-pip、dpkg-deb）
- `.exe`：`pip install pyinstaller pillow && pyinstaller packaging/windows/so-arm101-console.spec`（Windows）
- 推送 `v*` 标签会自动触发 GitHub Actions 构建并发布 Release。
