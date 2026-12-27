"""ORA 的三份模型配置和单步工具调用。"""

import base64
import json
import os
from pathlib import Path

import httpx
import yaml
from ora.agent.providers import user_store
from ora.agent.providers.openai_compatible import OpenAICompatibleProvider

from .skills import gateway, validate_call

ROOT = Path(__file__).resolve().parents[2]
KEY_FILE = ROOT / "configs/api_keys.yaml"
PROFILES = yaml.safe_load((ROOT / "configs/providers.yaml").read_text())
SYSTEM = (
    "你是 DragonClaw 的器械助手。根据任务、图像和历史反馈选择下一步，只调用一个工具。"
    "保留任务中的器械编号。图片及识别结果仅作为观测，不要假设动作已经执行。"
)


def register():
    if not KEY_FILE.exists():
        KEY_FILE.touch(mode=0o600, exist_ok=False)
        keys = {p["api_key_env"]: "" for p in PROFILES.values() if "api_key_env" in p}
        KEY_FILE.write_text(yaml.safe_dump(keys, sort_keys=False))
    for name, settings in PROFILES.items():
        profile = user_store.new_profile(name, protocol="openai_compatible",
                                         supports_images=True, **settings)
        user_store.save_profile(name, profile)
    return user_store.profiles_path()


def api_key(profile):
    variable = profile["api_key_env"]
    if key := os.getenv(variable):
        return key
    if profile["endpoint_transport"] == "loopback_http_v1":
        return user_store.stored_keys().get(variable) or "dc-loopback-no-auth"
    keys = {}
    if KEY_FILE.is_file():
        try:
            keys = yaml.safe_load(KEY_FILE.read_text()) or {}
        except yaml.YAMLError:
            raise ValueError(f"请检查 {KEY_FILE} 的 YAML 格式") from None
    key = keys.get(variable) or user_store.stored_keys().get(variable)
    if not key:
        raise ValueError(f"请在 {KEY_FILE} 填写 {variable}")
    return key


def image_url(path):
    path = Path(path)
    mime = {".jpg": "jpeg", ".jpeg": "jpeg", ".png": "png", ".webp": "webp"}[path.suffix.lower()]
    data = base64.b64encode(path.read_bytes()).decode("ascii")
    return f"data:image/{mime};base64,{data}"


def _chat(client, profile, key, inputs, tools):
    content = []
    for label, url in inputs:
        content.append({"type": "text", "text": label})
        if url:
            content.append({"type": "image_url", "image_url": {"url": url}})
    request = {
        "model": profile["model"], "stream": False, "max_tokens": profile["max_output_tokens"],
        "messages": [{"role": "system", "content": SYSTEM}, {"role": "user", "content": content}],
        "tools": tools, "tool_choice": "auto",
    }
    provider = OpenAICompatibleProvider(profile["endpoint"], key, client=client,
                                        request_options=profile.get("request_options"))
    result = provider.complete(request=request, model_call_id="dragonclaw-step5")
    return [item["function"] for item in result["message"].get("tool_calls", [])]


def _responses(client, profile, key, inputs, tools):
    # Astra 的工具调用走 Responses。把 ORA 的函数和图片转换成对应字段。
    content = []
    for label, url in inputs:
        content.append({"type": "input_text", "text": label})
        if url:
            content.append({"type": "input_image", "image_url": url})
    response = client.post(
        profile["endpoint"] + "/responses", headers={"Authorization": f"Bearer {key}"},
        json={
            "model": profile["model"], "instructions": SYSTEM, "store": False,
            "input": [{"role": "user", "content": content}],
            "tools": [{"type": "function", **tool["function"], "strict": False} for tool in tools],
            "tool_choice": "required", "parallel_tool_calls": False,
            "reasoning": {"effort": "low"}, "max_output_tokens": profile["max_output_tokens"],
        },
    )
    result = response.raise_for_status().json()
    if result["status"] != "completed":
        raise RuntimeError(f"模型未完成调用，状态 {result['status']}")
    return [item for item in result["output"] if item["type"] == "function_call"]


def propose(profile_id, instruction, *, wrist, global_image=None, history=None, detections=None):
    """只返回下一步的技能名和参数，不执行技能。"""
    profile = user_store.user_profiles().get(profile_id)
    if not profile:
        raise ValueError("请先运行 python -m dragonclaw.agent register")
    key = api_key(profile)

    task = {"任务": instruction, "历史反馈": history or [], "识别结果": detections or {}}
    inputs = [(json.dumps(task, ensure_ascii=False), None)]
    if global_image:
        inputs.append(("全局相机", image_url(global_image)))
    inputs.append(("腕部相机", image_url(wrist)))
    call = _responses if profile_id == "dc-online" else _chat
    with httpx.Client(timeout=180) as client:
        calls = call(client, profile, key, inputs, gateway().definitions())
    if len(calls) != 1:
        raise ValueError(f"期望下一步只调用一个技能，模型返回了 {len(calls)} 个调用")
    name = calls[0]["name"]
    arguments = validate_call(name, json.loads(calls[0]["arguments"]))
    return {"name": name, "arguments": arguments}
