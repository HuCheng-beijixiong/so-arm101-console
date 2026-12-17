"""OpenAI 兼容 /chat/completions 客户端（仅用标准库 urllib，无需新装依赖）。

环境变量：
  LLM_API_KEY   必填（不要写进代码；可放 harness/.env，已 gitignore）
  LLM_BASE_URL  默认 https://api.x.ai/v1 （xAI Grok）；OpenAI 用 https://api.openai.com/v1
  LLM_MODEL     默认 grok-4
"""
from __future__ import annotations

import json
import os
import urllib.error
import urllib.request
from pathlib import Path

DEFAULT_BASE_URL = "https://api.x.ai/v1"
DEFAULT_MODEL = "grok-4"


def load_dotenv(path: Path | None = None):
    """读取 .env（KEY=VALUE），不覆盖已存在的环境变量。

    打包后使用用户配置目录；开发模式使用项目内 harness/.env。
    """
    from harness.paths import ensure_user_dirs, env_path

    ensure_user_dirs()
    path = path or env_path()
    if not path.exists():
        return
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        k, v = line.split("=", 1)
        k, v = k.strip(), v.strip().strip('"').strip("'")
        if k and v and k not in os.environ:
            os.environ[k] = v


class LLMError(Exception):
    pass


class LLMClient:
    def __init__(self, api_key=None, base_url=None, model=None, timeout=60, max_history=3):
        self.api_key = api_key or os.environ.get("LLM_API_KEY")
        self.base_url = (base_url or os.environ.get("LLM_BASE_URL") or DEFAULT_BASE_URL).rstrip("/")
        self.model = model or os.environ.get("LLM_MODEL") or DEFAULT_MODEL
        self.timeout = timeout
        self.max_history = max_history
        self.history: list[tuple[str, str]] = []  # (user_text, assistant_raw)
        self._json_mode = True
        if not self.api_key:
            raise LLMError("缺少 LLM_API_KEY：请设置环境变量或写入 harness/.env（见 .env.example）")

    def _post(self, payload: dict) -> dict:
        req = urllib.request.Request(
            f"{self.base_url}/chat/completions",
            data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json", "Authorization": f"Bearer {self.api_key}"},
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return json.loads(r.read().decode())
        except urllib.error.HTTPError as e:
            body = e.read().decode(errors="replace")[:500]
            raise LLMError(f"HTTP {e.code}: {body}") from e
        except urllib.error.URLError as e:
            raise LLMError(f"网络错误: {e.reason}") from e

    def chat(self, system: str, user_text: str, image_b64: str | None = None) -> str:
        """返回 LLM 原始文本。由 validator.extract_json 做健壮解析。"""
        if image_b64:
            user_content = [
                {"type": "text", "text": user_text},
                {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{image_b64}"}},
            ]
        else:
            user_content = user_text
        messages = [{"role": "system", "content": system}]
        for u, a in self.history[-self.max_history:]:
            messages += [{"role": "user", "content": u}, {"role": "assistant", "content": a}]
        messages.append({"role": "user", "content": user_content})
        payload = {"model": self.model, "messages": messages, "temperature": 0.2}
        if self._json_mode:
            payload["response_format"] = {"type": "json_object"}
        try:
            data = self._post(payload)
        except LLMError as e:
            # 部分模型/网关不支持 response_format：降级重试一次
            if self._json_mode and "HTTP 400" in str(e) and "response_format" in str(e).lower():
                self._json_mode = False
                payload.pop("response_format")
                data = self._post(payload)
            else:
                raise
        try:
            text = data["choices"][0]["message"]["content"]
        except (KeyError, IndexError, TypeError) as e:
            raise LLMError(f"响应格式异常: {str(data)[:300]}") from e
        self.history.append((user_text, text))
        return text
