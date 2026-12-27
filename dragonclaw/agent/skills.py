"""模块 C 的工具定义、调用参数和执行反馈。模型提议与执行分开。"""

from ora.agent.composition import validate_schema_instance
from ora.agent.session_core.gateway import NativeToolGateway


def _tool(name, description, **properties):
    parameters = {
        "type": "object", "properties": properties, "additionalProperties": False,
        "required": [key for key, spec in properties.items() if "default" not in spec],
    }
    return {"name": name, "description": description, "inputSchema": parameters}


_VIEW = {"type": "string", "enum": ["wrist", "global"], "description": "腕部或全局相机"}
_ID = {"type": "string", "pattern": r"^[\w-]+$", "description": "画面中的器械实例编号，例如 tool2"}
_ZONE = {"type": "string", "pattern": r"^[\w-]+$", "description": "origin 表示原位，或使用已登记区域名，例如 tray"}

TOOLS = [
    _tool("observe", "在原位拍一张新图，读取夹爪状态。", view=_VIEW),
    _tool("locate", "定位指定器械，返回桌面位置、长轴方向和尺寸。", object_id=_ID),
    _tool("grasp", "抓起指定器械，报告夹住、夹空或掉落。", object_id=_ID),
    _tool("inspect", "带器械到检查位，拍照并复核夹持状态和身份。", view={**_VIEW, "default": "wrist"}),
    _tool("place", "把手中的器械放到指定区域并撤回。", zone=_ZONE),
    _tool("handover", "将手中的器械送到交接位，等待接收者确认接稳。"),
]
_PARAMETERS = {t["name"]: t["inputSchema"] for t in TOOLS}


class ModuleC:
    """ORA ToolRuntime。模型只填写技能参数，现场观测和器械尺寸由服务器传入。"""

    allowed_tools = tuple(_PARAMETERS)

    def __init__(self, **context):
        self.context = context

    def definitions(self):
        return TOOLS

    def classify_call_effect(self, name, arguments):
        return "read_only" if name in ("observe", "locate") else "mutation"

    def invoke(self, name, arguments):
        return dispatch(name, arguments, **self.context)


def gateway(**context):
    return NativeToolGateway(ModuleC(**context))


def validate_call(name, arguments):
    """按模型看到的同一份定义校验参数并补齐默认值。"""
    if not isinstance(name, str) or name not in _PARAMETERS:
        raise ValueError(f"未知技能 {name}")
    schema = _PARAMETERS[name]
    validate_schema_instance(arguments, schema, root_path="$input")
    return {k: arguments.get(k, spec.get("default")) for k, spec in schema["properties"].items()}


def observation_feedback(obs):
    return {
        "name": "observe", "status": "observed", "view": obs["view"],
        "host_time_ns": obs["host_time_ns"], "opening_mm": obs["opening_mm"],
        "gripper": {"initialized": obs["gripper_initialized"], "status": obs["gripper_status"],
                    "position": obs["position"]},
    }


def dispatch(name, arguments, *, observation=None, detections=None, table=None, recognizer=None,
             width_mm=None, height_mm=None, class_id=None):
    """显式执行一项真实技能。识别结果、桌面和夹持段实测尺寸由调用方提供。"""
    args = validate_call(name, arguments)
    from .. import skills

    if name == "observe":
        obs = skills.observe(**args)
        return {**observation_feedback(obs), "scene": str(obs["scene"])}
    if name in ("locate", "grasp"):
        args.update(observation=observation, detections=detections, table=table)
    if name == "locate":
        result = {"status": "located", **skills.locate(**args)}
    elif name == "grasp":
        result = skills.grasp(**args, width_mm=width_mm, height_mm=height_mm, class_id=class_id)
    elif name == "inspect":
        result = skills.inspect(**args, expected_class_id=class_id, recognizer=recognizer)
    elif name == "place":
        result = skills.place(**args)
    elif name == "handover":
        result = skills.handover()

    fields = (
        "status", "plan_id", "object_id", "view", "scene", "zone", "gripper", "opening_mm",
        "bbox", "center_xy_mm", "table_z_mm", "yaw_deg", "length_mm", "width_mm", "height_mm",
        "class_id", "class_probs", "expected_class_id", "predicted_class_id", "verification", "receiver_ready",
    )
    return {"name": name, **{key: result[key] for key in fields if key in result}}
