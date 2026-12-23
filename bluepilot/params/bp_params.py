"""BluePilot custom parameter management (ported from RAINNY4114/openpilot-bp sp-bp-260825).

Device adaptation:
  - All keys in params.json are compiled into openpilot/common/params_keys.h and
    libparams_c.so (device Params has no runtime register_key()).
  - `_default` companion keys are not supported by the fixed key table; defaults
    live in params_keys.h instead (create_default is accepted but ignored).
"""
import json
from typing import Any

from openpilot.common.params import Params, ParamKeyFlag, ParamKeyType, UnknownKeyName
from openpilot.common.swaglog import cloudlog

PARAMS_JSON_PATH = "/data/openpilot/bluepilot/params/params.json"
SHOW_DEBUG_OUTPUT = False

_params_data = None
_cc_props_cache = {}
_interface_props_cache = {}

flag_mapping = {
  "PERSISTENT": ParamKeyFlag.PERSISTENT,
  "CLEAR_ON_MANAGER_START": ParamKeyFlag.CLEAR_ON_MANAGER_START,
  "CLEAR_ON_ONROAD_TRANSITION": ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION,
  "CLEAR_ON_OFFROAD_TRANSITION": ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION,
  "DEVELOPMENT_ONLY": ParamKeyFlag.DEVELOPMENT_ONLY,
  "CLEAR_ON_IGNITION_ON": ParamKeyFlag.CLEAR_ON_IGNITION_ON,
  "BACKUP": ParamKeyFlag.BACKUP,
  "ALL": ParamKeyFlag.ALL,
}

type_mapping = {
  "string": ParamKeyType.STRING,
  "bool": ParamKeyType.BOOL,
  "int": ParamKeyType.INT,
  "float": ParamKeyType.FLOAT,
  "time": ParamKeyType.TIME,
  "json": ParamKeyType.JSON,
  "bytes": ParamKeyType.BYTES,
}


def log_debug(message: str) -> None:
  if SHOW_DEBUG_OUTPUT:
    print(message)


def load_params_json() -> dict[str, Any]:
  """Get params data from cache or load from file if not yet loaded"""
  global _params_data
  if _params_data is not None:
    return _params_data
  try:
    with open(PARAMS_JSON_PATH) as f:
      _params_data = json.load(f)
      return _params_data
  except FileNotFoundError:
    log_debug(f"Params JSON file not found at {PARAMS_JSON_PATH}")
    return {"params": []}
  except json.JSONDecodeError:
    log_debug(f"Failed to parse JSON from {PARAMS_JSON_PATH}")
    return {"params": []}


def preprocess_params_data() -> None:
  """Preprocess params data for quick lookups by property type"""
  global _cc_props_cache, _interface_props_cache
  _cc_props_cache.clear()
  _interface_props_cache.clear()
  params_json = load_params_json()
  for param in params_json.get("params", []):
    if "ccProp" in param:
      _cc_props_cache[param["ccProp"]] = param
    if "interfaceProp" in param:
      _interface_props_cache[param["interfaceProp"]] = param


def check_param_exists(params: Params, key: str) -> bool:
  try:
    params.check_key(key)
    return True
  except UnknownKeyName:
    return False
  except Exception as e:
    cloudlog.warning(f"bp_params: error checking param {key}: {e}")
    return False


def get_param_value(params: Params, param_name: str, param_type: str, default_value: Any) -> Any:
  try:
    if not check_param_exists(params, param_name):
      return default_value
    if param_type == "bool":
      return params.get_bool(param_name)
    if param_type == "int":
      value = params.get(param_name)
      return default_value if value is None else int(value)
    if param_type == "float":
      value = params.get(param_name)
      return default_value if value is None else float(value)
    value = params.get(param_name)
    return default_value if value is None or value == "" else value
  except Exception as e:
    cloudlog.warning(f"bp_params: error reading {param_name}: {e}")
    return default_value


def initialize_custom_params(params: Params) -> None:
  """Register/default-initialize BluePilot custom params from params.json."""
  load_params_json()
  preprocess_params_data()
  if _params_data is None:
    return

  for param in _params_data.get("params", []):
    name = param["name"]
    param_type = param["type"]
    default_value = param["default"]

    if not check_param_exists(params, name):
      cloudlog.warning(f"bp_params: {name} not registered in params_keys.h, skipping")
      continue

    try:
      current = params.get(name)
    except Exception as e:
      cloudlog.warning(f"bp_params: error reading {name}: {e}")
      current = None

    if current is None or current == "":
      try:
        if param_type == "bool":
          params.put_bool(name, bool(default_value), block=True)
        elif param_type == "int":
          params.put(name, int(default_value), block=True)
        elif param_type == "float":
          params.put(name, float(default_value), block=True)
        else:
          params.put(name, str(default_value), block=True)
      except Exception as e:
        cloudlog.warning(f"bp_params: error setting default for {name}: {e}")


def apply_custom_params(obj: Any, prop_key: str, component_type: str) -> None:
  prop_cache = _cc_props_cache if prop_key == "ccProp" else _interface_props_cache
  params = Params()
  params_applied = 0
  params_changed = 0
  for attr_name, param in prop_cache.items():
    param_name = param["name"]
    param_type = param["type"]
    default_value = param["default"]
    min_value = param.get("min")
    max_value = param.get("max")
    try:
      value = get_param_value(params, param_name, param_type, default_value)
      if param_type == "int" and value is not None:
        value = int(value)
        if min_value is not None and value < min_value:
          value = min_value
        if max_value is not None and value > max_value:
          value = max_value
      elif param_type == "float" and value is not None:
        value = float(value)
        if min_value is not None and value < min_value:
          value = min_value
        if max_value is not None and value > max_value:
          value = max_value
      if hasattr(obj, attr_name) and getattr(obj, attr_name) != value:
        params_changed += 1
      setattr(obj, attr_name, value)
      params_applied += 1
    except Exception as e:
      cloudlog.warning(f"bp_params: error applying {param_name}: {e}")
  if params_changed > 0:
    log_debug(f"bp_params: {params_changed} params changed in {component_type}")
  log_debug(f"bp_params: applied {params_applied} params for {component_type}")


def load_custom_params(obj: Any, component_type: str = "carcontroller") -> None:
  apply_custom_params(obj, "ccProp" if component_type == "carcontroller" else "interfaceProp", component_type)


def update_custom_params(obj: Any, component_type: str = "carcontroller") -> None:
  apply_custom_params(obj, "ccProp" if component_type == "carcontroller" else "interfaceProp", component_type)


def apply_interface_params(ret: Any, component_type: str = "interface") -> None:
  apply_custom_params(ret, "interfaceProp", component_type)
