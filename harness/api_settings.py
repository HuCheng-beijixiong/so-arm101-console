"""大模型 API 设置：读取 / 保存 harness/.env 里的 LLM_BASE_URL、LLM_MODEL、LLM_API_KEY，以及“测试连接”。

安全约定：
- API key 永远不返回给前端：只返回“是否已设置”和末尾 4 位。
- 不打印、不写日志。出错信息里如果带了 key，会替换成 ***。
- 保存时只改这三行，.env 里其它行（注释、CAMERA_* 等）原样保留；文件权限保持不变（原来是 600）。
"""
from __future__ import annotations

import json
import os
import re
import stat
import tempfile
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path
from urllib.parse import urlparse

from harness.paths import env_path, ensure_user_dirs

LLM_KEYS = ("LLM_BASE_URL", "LLM_MODEL", "LLM_API_KEY")
DEFAULT_BASE_URL = "https://api.x.ai/v1"
DEFAULT_MODEL = "grok-4"


def _env_path() -> Path:
    return env_path()

PRESETS = [
    {"name": "DeepSeek", "base_url": "https://api.deepseek.com", "model": "deepseek-flash"},
    {"name": "xAI", "base_url": "https://api.x.ai/v1", "model": ""},
]

_file_lock = threading.Lock()
_LINE_RE = re.compile(r"^(\s*(?:export\s+)?)([A-Za-z_][A-Za-z0-9_]*)(\s*=\s*)(.*)$")


class SettingsError(Exception):
    pass


# ------------------------------------------------------------------ .env 读写
def read_env_file(path: Path | None = None) -> dict[str, str]:
    path = path or _env_path()
    out: dict[str, str] = {}
    if not path.exists():
        return out
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        m = _LINE_RE.match(line)
        if not m:
            continue
        v = m.group(4).strip()
        if len(v) >= 2 and v[0] == v[-1] and v[0] in "\"'":
            v = v[1:-1]
        out[m.group(2)] = v
    return out


def update_env_file(updates: dict[str, str], path: Path | None = None):
    """只更新 updates 里的键；其它行原样保留。原子写入，保留原权限。"""
    ensure_user_dirs()
    path = path or _env_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    with _file_lock:
        old_mode = stat.S_IMODE(path.stat().st_mode) if path.exists() else 0o600
        text = path.read_text(encoding="utf-8") if path.exists() else ""
        lines = text.splitlines()
        remaining = dict(updates)
        new_lines = []
        for line in lines:
            m = _LINE_RE.match(line)
            if m and not line.strip().startswith("#") and m.group(2) in remaining:
                k = m.group(2)
                new_lines.append(f"{m.group(1)}{k}={remaining.pop(k)}")
            else:
                new_lines.append(line)
        if remaining:
            if new_lines and new_lines[-1].strip():
                new_lines.append("")
            for k, v in remaining.items():
                new_lines.append(f"{k}={v}")
        data = "\n".join(new_lines) + "\n"
        fd, tmp = tempfile.mkstemp(prefix=".env.tmp.", dir=str(path.parent))
        try:
            os.fchmod(fd, old_mode)
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                f.write(data)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, path)
        except Exception:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise
        os.chmod(path, old_mode)


# ------------------------------------------------------------------ 当前生效配置
def current_config() -> dict[str, str]:
    """当前进程实际会用的配置：环境变量优先（与 load_dotenv 一致），否则 .env，否则默认值。"""
    file_vals = read_env_file()

    def pick(k, default=""):
        v = os.environ.get(k)
        if v:
            return v
        v = file_vals.get(k)
        return v if v else default

    return {
        "base_url": pick("LLM_BASE_URL", DEFAULT_BASE_URL).rstrip("/"),
        "model": pick("LLM_MODEL", DEFAULT_MODEL),
        "api_key": pick("LLM_API_KEY", ""),
    }


def key_hint(key: str) -> str:
    if not key:
        return "未设置"
    if len(key) <= 4:
        return "已设置"
    return f"已设置（末尾 {key[-4:]}）"


def public_config() -> dict:
    """给前端看的配置：不含完整 key。"""
    c = current_config()
    return {
        "base_url": c["base_url"],
        "model": c["model"],
        "api_key_set": bool(c["api_key"]),
        "api_key_hint": key_hint(c["api_key"]),
        "presets": PRESETS,
        "env_file": str(_env_path()),
    }


def _clean(name: str, v) -> str:
    v = "" if v is None else str(v).strip()
    if "\n" in v or "\r" in v:
        raise SettingsError(f"{name} 里不能有换行")
    return v


def normalize_input(body: dict) -> dict[str, str]:
    """整理前端传来的三项。api_key 为空表示“不改”。"""
    base_url = _clean("接口地址", body.get("base_url")).rstrip("/")
    model = _clean("模型名", body.get("model"))
    api_key = _clean("API key", body.get("api_key"))
    if not base_url:
        raise SettingsError("接口地址不能为空")
    u = urlparse(base_url)
    if u.scheme not in ("http", "https") or not u.netloc:
        raise SettingsError("接口地址要以 http:// 或 https:// 开头，例如 https://api.deepseek.com")
    if not model:
        raise SettingsError("模型名不能为空")
    return {"base_url": base_url, "model": model, "api_key": api_key}


def save_config(body: dict) -> dict:
    """写入 .env 并立即让当前进程生效（覆盖已有环境变量）。返回不含 key 的配置。"""
    n = normalize_input(body)
    cur = current_config()
    key = n["api_key"] or cur["api_key"]
    if not key:
        raise SettingsError("还没有 API key，请填写")
    updates = {"LLM_BASE_URL": n["base_url"], "LLM_MODEL": n["model"]}
    if n["api_key"]:
        updates["LLM_API_KEY"] = n["api_key"]
    update_env_file(updates)
    # 让当前进程立刻用新值：load_dotenv 不会覆盖已有环境变量，所以这里直接写 os.environ
    os.environ["LLM_BASE_URL"] = n["base_url"]
    os.environ["LLM_MODEL"] = n["model"]
    os.environ["LLM_API_KEY"] = key
    return public_config()


# ------------------------------------------------------------------ 测试连接
def _scrub(text: str, *secrets: str) -> str:
    for s in secrets:
        if s and len(s) >= 6:
            text = text.replace(s, "***")
    return text


def _request(url: str, key: str, payload: dict | None, timeout: float):
    data = json.dumps(payload).encode() if payload is not None else None
    req = urllib.request.Request(url, data=data, method="POST" if data else "GET", headers={
        "Content-Type": "application/json", "Authorization": f"Bearer {key}"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode() or "{}")


def test_connection(body: dict, timeout: float = 20.0) -> dict:
    """用面板里当前填写的内容测试（不保存）。key 留空就用已保存的 key。"""
    n = normalize_input(body)
    key = n["api_key"] or current_config()["api_key"]
    if not key:
        return {"ok": False, "message": "没有 API key：请填写，或先保存一个 key"}
    base, model = n["base_url"], n["model"]
    t0 = time.time()

    def fail(msg):
        return {"ok": False, "message": _scrub(msg, key), "elapsed_s": round(time.time() - t0, 1)}

    # 1) 先试 GET /models（最省，不消耗 token）
    models = None
    try:
        d = _request(f"{base}/models", key, None, timeout)
        if isinstance(d, dict) and isinstance(d.get("data"), list):
            models = [str(m.get("id")) for m in d["data"] if isinstance(m, dict) and m.get("id")]
    except urllib.error.HTTPError as e:
        if e.code in (401, 403):
            return fail(f"认证失败（HTTP {e.code}）：API key 不对或没有权限")
        # 404/405 等：该接口可能没有 /models，改用对话测试
    except urllib.error.URLError as e:
        return fail(f"连不上接口地址：{e.reason}")
    except (TimeoutError, OSError) as e:
        return fail(f"网络错误：{e}")
    except (ValueError, json.JSONDecodeError):
        pass

    if models is not None:
        in_list = model in models
        msg = "连接成功，key 有效。"
        msg += f"模型列表里有 {model}。" if in_list else \
            f"但模型列表里没有“{model}”，发指令时可能会报模型不存在。"
        return {"ok": True, "message": msg, "method": "models", "returned_model": model if in_list else None,
                "available_models": models[:30], "model_in_list": in_list,
                "elapsed_s": round(time.time() - t0, 1)}

    # 2) 退回：发一句很短的对话
    try:
        d = _request(f"{base}/chat/completions", key, {
            "model": model, "messages": [{"role": "user", "content": "只回复 OK"}],
            "max_tokens": 8, "temperature": 0}, timeout)
    except urllib.error.HTTPError as e:
        body_txt = e.read().decode(errors="replace")[:300]
        if e.code in (401, 403):
            return fail(f"认证失败（HTTP {e.code}）：API key 不对或没有权限")
        return fail(f"请求失败（HTTP {e.code}）：{body_txt}")
    except urllib.error.URLError as e:
        return fail(f"连不上接口地址：{e.reason}")
    except (TimeoutError, OSError) as e:
        return fail(f"网络错误：{e}")
    except (ValueError, json.JSONDecodeError):
        return fail("接口返回的不是 JSON，接口地址可能不对")
    returned = d.get("model") if isinstance(d, dict) else None
    if not isinstance(d, dict) or not d.get("choices"):
        return fail("接口有响应，但格式不是对话接口的格式，接口地址可能不对")
    return {"ok": True, "message": "连接成功，key 有效。", "method": "chat",
            "returned_model": returned, "elapsed_s": round(time.time() - t0, 1)}
