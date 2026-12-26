"""模块 C，供服务器上的任务脚本与 ORA 调用。"""

from .grasp import grasp
from .locate import locate
from .observe import load_observation, observe
from .place import place
from .stations import handover, inspect, teach
from .table import register_table, read_table
from .zones import register_zone

__all__ = ["observe", "locate", "grasp", "inspect", "place", "handover",
           "load_observation", "register_zone", "register_table", "read_table", "teach"]
