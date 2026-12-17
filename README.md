# SO-ARM101 Console

SO-ARM101 机械臂的本地桌面控制台（默认模拟机械臂模式，本地服务 127.0.0.1:8765）。

## 安装包 / Installers

- Ubuntu: `so-arm101-console_0.1.0_amd64.deb` → `sudo apt install ./so-arm101-console_0.1.0_amd64.deb`，然后在应用菜单打开 “SO-ARM101 Console”。
- Windows: `SO-ARM101-Console.exe`，双击运行。

安装包可在本仓库的 **Releases** 或 **Actions** 运行结果的 Artifacts 中下载。

## 从源码运行

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python -m harness
```

API key 配置：复制 `harness/.env.example` 为 `harness/.env`（源码模式）或放到
`~/.config/so-arm101-console/.env`（Linux 安装版）/ `%APPDATA%\SO-ARM101-Console\.env`（Windows）。
**不要提交真实的 .env。**

## 重新打包

- `.deb`: `bash packaging/build-deb.sh` (Ubuntu, 需要 python3-venv, rsync, dpkg-deb)
- `.exe`: `pip install pyinstaller && pyinstaller packaging/windows/so-arm101-console.spec` (Windows)
- 或在 GitHub Actions 手动运行 “Build installers”。
