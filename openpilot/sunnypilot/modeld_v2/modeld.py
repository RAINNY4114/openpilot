#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from collections.abc import Callable
from functools import partial
import gc
import json
import os
import subprocess
import sys
os.environ['GMMU'] = '0'
from tinygrad.device import Device
from tinygrad.engine.jit import TinyJit
from tinygrad.tensor import Tensor
import numpy as np
import threading
import time
from setproctitle import setproctitle

import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.selfdrive.modeld.helpers import chestnut_present, wait_for_chestnut
# ARTIFACT is deliberately not imported: nothing acts on it yet. Quarantining the pkl needs
# the rejected-artifact machinery from egpucp, and a misclassified transient would then cost
# every future ignition -- so the class is only logged for now.
from openpilot.selfdrive.modeld.egpu_failure import RESTART_REQUIRED, TRANSIENT, classify
from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.cereal.services import SERVICE_LIST
from openpilot.cereal.messaging import PubMaster, SubMaster
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient, VisionBuf
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.hardware.usb import (USB3_MIN_SPEED, cable_connected, chestnut_nodes,
                                           chestnut_probe, clear_link_dead, link_dead_marked,
                                           mark_link_dead)
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.obstacle_avoid import ObstacleAvoidPlanner
from openpilot.selfdrive.controls.lib.road_game_enhance import RoadGameEnhance
from openpilot.selfdrive.controls.lib.ao_aa_bridge import AoAaBridge
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, smooth_value
from openpilot.selfdrive.modeld.modeld import ChestnutGpuState
from openpilot.selfdrive.modeld.egpu_telemetry import param_write_direct

from openpilot.sunnypilot.modeld_v2.fill_model_msg import fill_model_msg, fill_pose_msg, PublishState, get_curvature_from_output
from openpilot.sunnypilot.modeld_v2.parse_model_outputs import Parser
from openpilot.sunnypilot.modeld_v2.blendful import Blendful
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants, Plan
from openpilot.sunnypilot.modeld_v2.meta_helper import load_meta_constants
from openpilot.sunnypilot.modeld_v2.camera_offset_helper import CameraOffsetHelper
from openpilot.sunnypilot.modeld_v2.light_frame import get_light_warp_matrix
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.modeld_v2.helpers import load_model
from openpilot.sunnypilot.modeld_v2.frame_fusion import fused_with_warp
from openpilot.sunnypilot.modeld_v2.model_adapters import get_model_adapter
from openpilot.sunnypilot.models.helpers import get_active_bundle
from openpilot.sunnypilot.selfdrive.controls.lib.relc import RoadEdgeLaneChangeController

PROCESS_NAME = "openpilot.selfdrive.modeld.modeld_tinygrad"
# Normal eGPU loads on this device finish in ~6 s (first frame ~7.4 s). A load that has
# not finished after 30 s is already on the -7 path, so stop blocking modelV2 and let the
# small model start; the latch written below still bounds the next ignition to
# _LATCHED_LOAD_TIMEOUT_S (20 s).
BIG_MODEL_TIMEOUT = 30

# [EGPU_ALIGN_20261213] One big model per drive, exactly as upstream sunnypilot sp0920xl does it:
# load it, run it, and if a transfer ever times out, fall back to the small model and stay there.
# A bulk transfer that outlives libusb's 1 s timeout writes its negative code into tinygrad's link
# error word, and every submission after that reads the word back and raises; the only thing that
# clears the word is `_collect_interrupts(reset=True)`, which is a pile of register writes over the
# same dead link. In-drive revival was tried for a week and never once brought the card back
# (0 for 7), while each attempt cost 36-43 s of modelV2 and made selfdrived call modeld lagging.
# The recovery that does work is the start-up one: probe the link, and if it is dead, say so in a
# second instead of wedging in tinygrad for the full BIG_MODEL_TIMEOUT.
EGPU_SLOW_FRAME = 0.25        # s, an inference this slow over USB is the warning before a timeout

# /data/openpilot -- the root of the checkout, so the root helper script can be found from here
_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))


def reset_egpu(device: str = "AMD") -> bool:
  """Reset the card's rings and clear the sticky link error word. True when it came back clean."""
  try:
    from tinygrad.device import Device
    dev = Device[device]
    dev.iface._collect_interrupts(reset=True)
    err = dev.error_state.host.view(fmt='q')[0]
    if err:
      cloudlog.error(f"egpu: link error word still {err} after a reset")
      return False
    return True
  except Exception:
    cloudlog.exception("egpu: link reset failed")
    return False


def usb_reenumerate(timeout: float = 20.0, force: bool = False) -> bool:
  """Ask root to make the host controller re-discover the chestnut, and wait for the answer.

  [EGPU_REENUM_20261211] `reset_egpu` writes PCIe registers *over* the USB link, so it can only work
  while the card is still enumerated.  Once a bulk timeout has dropped it off the bus, every
  register write just waits out its own timeout -- which is exactly what happened on 2026-12-11
  00:57 / 01:02 / 01:04: three resets in a row that could not possibly have succeeded.  Making the
  controller re-enumerate the port is the only move left, and it needs root, so it lives in
  system/egpu_usb_reenum.sh, hard-scoped to the chestnut's own dwc3 (never the modem's).

  This blocking form is for process start-up only, where there is no model loop to stall.  Inside
  the loop use `usb_reenumerate_async` + `poll_usb_reenumerate` instead: the helper needs up to
  `timeout` seconds and modelV2 must keep flowing meanwhile.

  Never raises.  True means the device is back on the bus and its /dev node is readable.
  """
  script = os.path.join(_REPO_ROOT, 'system', 'egpu_usb_reenum.sh')
  if not os.path.exists(script):
    cloudlog.error(f"egpu: re-enumerate helper missing at {script}")
    return False
  cmd = ['sudo', '-n', script, '--timeout', str(int(timeout))]
  if force:
    cmd.append('--force')
  try:
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout + 20.0)
  except Exception:
    cloudlog.exception("egpu: usb re-enumerate could not run")
    return False
  ok = r.returncode == 0
  detail = (r.stdout or '').strip() or (r.stderr or '').strip()
  cloudlog.warning(f"egpu: usb re-enumerate rc={r.returncode} back={ok} {detail[:160]}")
  return ok


# [EGPU_REENUM_ASYNC_20261211] state for the background helper: the model loop polls it once per
# frame instead of blocking on it, so a doomed re-enumeration cannot cost 13 s of modelV2.
_REENUM_PROC = None
_REENUM_DEADLINE = 0.0


def usb_reenumerate_async(timeout: float = 15.0) -> bool:
  """Start the re-enumeration helper in the background.  True means it is running (or was started).

  The helper blocks on the USB stack for up to `timeout` seconds.  Doing that inline in the model
  loop stalls modelV2 for the whole time, which is far worse than the small model it is trying to
  replace.  Poll with `poll_usb_reenumerate()`.
  """
  global _REENUM_PROC, _REENUM_DEADLINE
  if _REENUM_PROC is not None and _REENUM_PROC.poll() is None:
    return True
  script = os.path.join(_REPO_ROOT, 'system', 'egpu_usb_reenum.sh')
  if not os.path.exists(script):
    cloudlog.error(f"egpu: re-enumerate helper missing at {script}")
    return False
  cmd = ['sudo', '-n', script, '--timeout', str(int(timeout)), '--force']
  try:
    _REENUM_PROC = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    _REENUM_DEADLINE = time.monotonic() + timeout + 20.0
  except Exception:
    cloudlog.exception("egpu: usb re-enumerate could not start")
    _REENUM_PROC = None
    return False
  cloudlog.warning(f"egpu: started usb re-enumerate in the background (budget {timeout:.0f}s)")
  return True


def poll_usb_reenumerate():
  """'ok' / 'fail' once the background helper has exited, None while it is still running."""
  global _REENUM_PROC
  if _REENUM_PROC is None:
    return None
  rc = _REENUM_PROC.poll()
  if rc is None:
    if time.monotonic() > _REENUM_DEADLINE:
      # The script has its own deadline; overrunning it means it wedged in the kernel.
      cloudlog.error("egpu: usb re-enumerate overran its budget, killing it")
      try:
        _REENUM_PROC.kill()
      except Exception:
        pass
      _REENUM_PROC = None
      return 'fail'
    return None
  _REENUM_PROC = None
  cloudlog.warning(f"egpu: usb re-enumerate finished rc={rc}")
  return 'ok' if rc == 0 else 'fail'


def _forget_amd_device() -> bool:
  """Drop tinygrad's cached AMD device so the next open binds the current node.

  A failed load leaves the entry behind: tinygrad caches the opened device in `_opened_devices`
  the moment the interface comes up, so a retry after a reset or a re-enumeration would reuse the
  handle that just failed and never reach the card. Closing it also releases the libusb handle,
  which is the only way the next `Device['AMD']` can claim the interface again.
  """
  try:
    dev = Device._opened_devices.pop('AMD', None)
    if dev is not None:
      try:
        dev.finalize()
      except Exception:
        pass
    return True
  except Exception:
    cloudlog.exception("egpu: could not drop the cached AMD device")
    return False


def _egpu_link_state() -> str:
  """What the port says about itself, read from sysfs only -- no USB traffic on a dead link.

  [EGPU_LINKSTAT_20261213] This is the number that separates the two remaining causes of the
  2026-12-13 deaths. `portli`'s low half counts link-level errors (CRC / framing) for the port: if
  it has climbed by the time the card stops answering, the cable or the connector is marginal and
  the fix is hardware. If it is still 0, the link is electrically clean and the bridge simply
  stopped servicing transfers -- a firmware or supply problem, which no amount of retrying fixes.
  Every reading so far (all seven boots in /data/egpu_diag.jsonl) has been 0.
  """
  try:
    from openpilot.common.hardware.usb import chestnut_nodes
    nodes = chestnut_nodes()
  except Exception:
    return 'link state unreadable'
  if not nodes:
    return 'not on the bus'
  n = nodes[0]
  return (f"link {n['speed']}Mbps err={n['linkErrorCount']} lane={n['usb3Lane']} "
          f"bus={n['bus']} dev={n['dev']}")


def log_egpu_death(metrics, frames: int, elapsed: float, err: BaseException | None = None) -> None:
  """The one line that separates a thermal death from a link death: temperature, fan and clocks at
  the moment the card stopped answering. Only reached on the failure path.

  [EGPU_ALIGN_20261213] The numbers come from `ChestnutGpuState`, which upstream already samples
  for the sidebar -- a cached dict, so this costs the dead link nothing. The old private sampler
  polled the SMU every 5 s on its own schedule; that is extra traffic over the same link for data
  the 4 Hz message already carries, and sp0920xl does not have it.
  """
  link = _egpu_link_state()
  if err is not None and _egpu_link_dead(err):
    cloudlog.error(f"egpu: big model died after {frames} frames / {elapsed:.0f} s, "
                   f"{link}, SMU skipped (link dead: {err!r})")
    return
  cloudlog.error(f"egpu: big model died after {frames} frames / {elapsed:.0f} s, "
                 f"{link}, SMU {metrics}")


def _pkl_exists(path):
  return os.path.exists(path)


def _find_driving_pkl(bundle):
  if (override := os.environ.get('COMBINED_MODEL_PKL')) and _pkl_exists(override):
    return override
  if bundle is None or not bundle.models:
    return None
  from openpilot.common.hardware.hw import Paths
  model_root = Paths.model_root()

  pkl_name = bundle.models[0].artifact.fileName
  pkl_path = os.path.join(model_root, pkl_name)
  if _pkl_exists(pkl_path):
    return pkl_path
  return None


def _fallback_model(chestnut: bool):
  """[MODEL_FALLBACK_20261217] Never let an empty/invalid ActiveBundle kill modeld.

  On 2026-12-16 23:46 models_manager reset the qcom ActiveBundle (the selected bundle no
  longer matched the catalog) and left the slot empty.  modeld_tinygrad had just loaded the
  big model, then unconditionally built the standby small model, _find_driving_pkl(None)
  returned None and the AssertionError killed the whole process: no modelV2 for the drive,
  UI showed "Process Not Running modeld_tinygrad".  Same crash on 2026-12-16 12:24.
  Fall back to any cached/local bundle with a real pkl on disk instead of asserting.
  """
  from openpilot.common.hardware.hw import Paths
  try:
    from openpilot.sunnypilot.models.fetcher import get_cached_bundles
    from openpilot.sunnypilot.models.model_name import DEFAULT_BIG_MODEL_REF, DEFAULT_MODEL_REF
    prefer = DEFAULT_BIG_MODEL_REF if chestnut else DEFAULT_MODEL_REF
    sources = ("chestnut",) if chestnut else ("qcom",)
    bundles = []
    params = Params()
    for src in sources:
      try:
        bundles += get_cached_bundles(params, src)
      except Exception:
        pass
    for b in bundles:
      if b.ref == prefer:
        p = _find_driving_pkl(b)
        if p is not None:
          return b, p
    for b in bundles:
      p = _find_driving_pkl(b)
      if p is not None:
        return b, p
  except Exception:
    cloudlog.exception("[MODEL_FALLBACK_20261217] cached catalog lookup failed")
  if not chestnut:
    try:
      model_root = Paths.model_root()
      for name in sorted(os.listdir(model_root)):
        if not name.startswith("driving_") or not name.endswith("_tinygrad.pkl") or "warp" in name:
          continue
        p = os.path.join(model_root, name)
        if _pkl_exists(p):
          return None, p
    except Exception:
      cloudlog.exception("[MODEL_FALLBACK_20261217] model directory scan failed")
  return None, None


# [AO_VOICE_PARAM_20261206] AOVoiceRequest / AOVoiceAck are NOT registered in
# params_keys.h, so the compiled libparams rejects them with UnknownKeyName.
# modeld swallowed that exception, so the AO voice handshake never completed and
# desire_helper's `auto_voice_confirmed` gate stayed False -- the auto overtake
# could never actually fire.  soundd already talks to these two keys through
# direct file I/O for the same reason; modeld now mirrors it exactly.
_AO_PARAM_DIRS = ("/data/ford_params", "/dev/shm/params", "/data/params/d")


def _ao_param_write(key: str, value: str) -> bool:
  wrote = False
  for d in _AO_PARAM_DIRS:
    try:
      with open(os.path.join(d, key), "w") as f:
        f.write(value)
      wrote = True
    except Exception:
      continue
  return wrote


def _ao_param_read(key: str):
  for d in _AO_PARAM_DIRS:
    try:
      with open(os.path.join(d, key)) as f:
        return f.read().strip()
    except Exception:
      continue
  return None


def _ao_param_remove(key: str) -> None:
  for d in _AO_PARAM_DIRS:
    try:
      os.remove(os.path.join(d, key))
    except Exception:
      continue


def _clear_turns(queues: list[Tensor]) -> None:
  for queue in queues:
    queue[..., log.Desire.turnLeft:log.Desire.turnRight + 1].assign(0).realize()


class FrameMeta:
  frame_id: int = 0
  timestamp_sof: int = 0
  timestamp_eof: int = 0

  def __init__(self, vipc=None):
    if vipc is not None:
      self.frame_id, self.timestamp_sof, self.timestamp_eof = vipc.frame_id, vipc.timestamp_sof, vipc.timestamp_eof


class ModelState(ModelStateBase):
  inputs: dict[str, np.ndarray]
  prev_desire: np.ndarray

  def __init__(self, cam_w: int, cam_h: int, chestnut: bool = False):
    ModelStateBase.__init__(self)

    env_pkl = os.environ.get('COMBINED_MODEL_PKL')
    if env_pkl and os.path.exists(env_pkl):
      model_bundle = None
    else:
      model_bundle = get_active_bundle(chestnut=chestnut)
    pkl_path = _find_driving_pkl(model_bundle)
    if pkl_path is None:
      fb_bundle, pkl_path = _fallback_model(chestnut)
      if fb_bundle is not None:
        model_bundle = fb_bundle
      if pkl_path is not None:
        cloudlog.warning(f"[MODEL_FALLBACK_20261217] no usable active bundle for "
                         f"{'chestnut' if chestnut else 'small model'}; falling back to {pkl_path}")
    self.generation = model_bundle.generation if model_bundle is not None else None
    overrides = {override.key: override.value for override in model_bundle.overrides} if model_bundle else {}

    self.LAT_SMOOTH_SECONDS = float(overrides.get('lat', ".0"))
    self.LONG_SMOOTH_SECONDS = float(overrides.get('long', ".0"))
    self.MIN_LAT_CONTROL_SPEED = 0.3
    self.PLANPLUS_CONTROL: float = 1.0
    self.chestnut = chestnut
    self._clear_turns_jit = TinyJit(_clear_turns)

    assert pkl_path is not None, f"No driving pkl found for {'chestnut' if chestnut else 'small model'} — all models must be compiled with compile_modeld.py"
    self._init_combined(pkl_path, cam_w, cam_h, model_bundle)

  def _init_combined(self, pkl_path, cam_w, cam_h, bundle):
    cloudlog.warning(f"loading combined pkl: {pkl_path}")
    jits = load_model(pkl_path, extend=fused_with_warp(cam_w, cam_h, self.chestnut))

    metadata = jits['metadata']
    self.WARP_DEV = metadata.get('warp_dev', 'QCOM') if COMMA_HARDWARE else 'CPU'
    self.DEV = ('AMD' if self.chestnut else 'QCOM') if COMMA_HARDWARE else 'CPU'
    self.QUEUE_DEV = self.DEV
    self.adapter = get_model_adapter(jits, cam_w, cam_h, self.DEV, self.QUEUE_DEV, self.WARP_DEV, self.chestnut)
    self.vision_output_slices = self.adapter.vision_output_slices
    self.policy_output_slices = self.adapter.policy_output_slices
    self._policy_slices_list = self.adapter._policy_slices_list
    self._combined_model_type = self.adapter._combined_model_type
    self._vision_input_names = self.adapter._vision_input_names
    self.numpy_inputs = self.adapter.numpy_inputs
    self._policy_keys = self.adapter._policy_keys
    self._has_on_policy = self.adapter._has_on_policy
    self._desire_key = self.adapter._desire_key
    self._road_key = self.adapter._road_key
    self._wide_key = self.adapter._wide_key
    self.frame_buf_params = self.adapter.frame_buf_params

    is_20hz = bundle.is20hz if bundle else self._combined_model_type in ('split', 'multi_policy')
    if is_20hz:
      from openpilot.sunnypilot.models.split_model_constants import SplitModelConstants
      self.constants = SplitModelConstants()
    else:
      self.constants = ModelConstants()

    self.parser = Parser()
    self.prev_desire = np.zeros(self.constants.DESIRE_LEN, dtype=np.float32)

  def warmup(self) -> None:
    dummy_frames, transforms, dummy_inputs = self.adapter.get_dummy_inputs()
    self.run(dummy_frames, transforms, dummy_inputs)
    if self.chestnut:
      for _ in range(2):  # TinyJit compiles on its first two calls
        self.clear_turn_desire()
    self.adapter.reset_warmup_buffers()
    self.prev_desire[:] = 0

  def clear_turn_desire(self) -> None:
    queues = [queue for name, queue in self.adapter.input_queues.items() if 'desire' in name and queue.shape[-1] == self.constants.DESIRE_LEN]
    if self.chestnut:
      # no host mapping over USB: as_memoryview would return a copy
      self._clear_turns_jit(queues)
      return
    for queue in queues:
      # written through the host mapping: a tensor op here compiles a kernel mid-drive, ~0.5 s on the first turn
      history = np.frombuffer(queue.uop.buffer.as_memoryview(allow_zero_copy=True), dtype=queue.dtype.fmt).reshape(queue.shape)
      history[..., [log.Desire.turnLeft, log.Desire.turnRight]] = 0

  @property
  def mlsim(self) -> bool:
    return bool(self.generation is not None and self.generation >= 11)

  @property
  def vision_input_names(self) -> list[str]:
    return self._vision_input_names

  @property
  def desire_key(self) -> str:
    return self._desire_key

  def run(self, bufs: dict[str, VisionBuf], transforms: dict[str, np.ndarray],
          inputs: dict[str, np.ndarray],
          after_enqueue: Callable[[], None] | None = None) -> dict[str, np.ndarray] | None:
    self.adapter.copy_frames(bufs)

    desire_key = self.desire_key
    inputs[desire_key][0] = 0
    (self.numpy_inputs[desire_key].flat if self.adapter.is_native else self.numpy_inputs[desire_key])[:] = \
      np.where(inputs[desire_key] - self.prev_desire > .99, inputs[desire_key], 0)
    self.prev_desire[:] = inputs[desire_key]

    for key in ('traffic_convention', 'lateral_control_params', 'action_t', 'speed_limit'):
      if key in self.numpy_inputs and key in inputs:
        self.numpy_inputs[key][:] = inputs[key]

    if self.adapter.is_native:
      for i, key in enumerate(self._vision_input_names):
        if key in transforms:
          self.numpy_inputs['tfm'][i] = transforms[key].reshape(3, 3)
      if 'light_tfm' in self.numpy_inputs and 'light' in transforms:
        self.numpy_inputs['light_tfm'][0] = transforms['light'].reshape(3, 3)
    else:
      self.numpy_inputs['tfm'][:, :] = transforms[self._road_key].reshape(3, 3)
      self.numpy_inputs['big_tfm'][:, :] = transforms[self._wide_key].reshape(3, 3)

    raw_outputs = self.adapter.run()
    if self.chestnut and (err := Device[self.DEV].error_state.host.view(fmt='q')[0]):
      raise RuntimeError(f"chestnut failed with {err}")

    if after_enqueue is not None:
      after_enqueue()

    if self._combined_model_type == 'supercombo':
      model_output = raw_outputs.numpy().flatten()
      if self.chestnut and not np.all(np.isfinite(model_output)):
        raise RuntimeError("model output not finite")
      sliced = {k: model_output[np.newaxis, v] for k, v in self.vision_output_slices.items()}
      outputs = self.parser.parse_outputs(sliced)
      if 'prev_feat' in self.numpy_inputs and 'hidden_state' in self.vision_output_slices:
        (self.numpy_inputs['prev_feat'].flat if self.adapter.is_native else self.numpy_inputs['prev_feat'])[:] = \
          model_output[self.vision_output_slices['hidden_state']]
    else:
      vision_output = raw_outputs[0].numpy().flatten()
      vision_sliced = {k: vision_output[np.newaxis, v] for k, v in self.vision_output_slices.items()}
      outputs = self.parser.parse_vision_outputs(vision_sliced)

      if 'prev_feat' in self.numpy_inputs and 'hidden_state' in self.vision_output_slices:
        (self.numpy_inputs['prev_feat'].flat if self.adapter.is_native else self.numpy_inputs['prev_feat'])[:] = \
          vision_output[self.vision_output_slices['hidden_state']]

      for i, policy_slices in enumerate(self._policy_slices_list):
        policy_output = raw_outputs[i + 1].numpy().flatten()
        policy_sliced = {k: policy_output[np.newaxis, v] for k, v in policy_slices.items()}
        parsed = self.parser.parse_policy_outputs(policy_sliced)
        if 'off' in self._policy_keys[i] and self._has_on_policy:
          for key in ('plan', 'planplus', 'action'):
            if any(key in self._policy_slices_list[j] for j, k in enumerate(self._policy_keys) if 'on' in k.lower()):
              parsed.pop(key, None)

        outputs.update(parsed)

      if 'planplus' in outputs and 'plan' in outputs:
        outputs['plan'] = outputs['plan'] + outputs['planplus']

    if 'desired_curvature' in outputs and 'prev_desired_curv' in self.numpy_inputs:
      buf = self.numpy_inputs['prev_desired_curv']
      buf[0, :-1] = buf[0, 1:]
      buf[0, -1, :] = outputs['desired_curvature'][0, :] if not self.mlsim else 0

    return outputs

  def get_action_from_model(self, model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                            lat_action_t: float, long_action_t: float, v_ego: float,
                            blendful: Callable[[float], float] | None = None) -> log.ModelDataV2.Action:
    if 'action' not in model_output:
      plan = model_output['plan'][0]
      desired_accel = get_accel_from_plan(plan[:, Plan.VELOCITY][:, 0], plan[:, Plan.ACCELERATION][:, 0], self.constants.T_IDXS,
                                          action_t=long_action_t)

      curvature_plan = (plan + (self.PLANPLUS_CONTROL - 1.0) * model_output['planplus'][0]
                        if 'planplus' in model_output and self.PLANPLUS_CONTROL != 1.0 else plan)
      desired_curvature = get_curvature_from_output(model_output, curvature_plan, v_ego, lat_action_t, self.mlsim)
    else:
      desired_accel = model_output['action'][0, 1]
      desired_curvature = model_output['action'][0, 0] / (max(2.5, v_ego))**2
    if blendful is not None:
      desired_curvature += blendful(desired_curvature)

    stop = v_ego < 0.3 and desired_accel < 0.1
    desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, self.LONG_SMOOTH_SECONDS)

    if self.generation is not None and self.generation >= 10: # smooth curvature for post FOF models
      if v_ego > self.MIN_LAT_CONTROL_SPEED:
        desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, self.LAT_SMOOTH_SECONDS)
      else:
        desired_curvature = prev_action.desiredCurvature

    return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature), desiredAcceleration=float(desired_accel), shouldStop=bool(stop))


# [EGPU_LOAD_20261210] A failed big-model load used to cost a full onroad cycle, and the cycle
# always landed mid-drive. Two reasons:
#   * the loader thread keeps running after it has already failed -- tinygrad's teardown blocks
#     on the dead link -- so `loader.join(BIG_MODEL_TIMEOUT)` burned the full 60 s and the
#     "cycle onroad to retry" fired about a minute in, right after the driver engaged;
#   * cycling cannot fix a dead USB link. On the 2026-12-09 drive both attempts failed
#     (`AMD failed with -7` = libusb timeout, then `libusb_get_string_descriptor_ascii:
#     Operation timed out`), so the only thing the cycle accomplished was dropping cruise.
# Now: fast-fail the join, retry once IN PROCESS when the error is not a link death, and
# otherwise fall back to the small model for the rest of the drive without ever cycling.
_EGPU_LINK_DEAD = ('libusb', 'no pcie', 'No interface for AMD', 'Operation timed out',
                   'failed with -', 'did not enumerate', 'egpu link dead')
_EGPU_RETRY_GAP_S = 3.0
# [EGPU_RECOVERY_BUDGET_20261218] reset_egpu() is a pile of register reads over the USB link:
# on a dead link it blocks 66-76 s (two or more 30 s libusb bulk timeouts), and even a reset
# that works took 15.9 s on 2026-12-17, before the ~6 s reload. The loader thread must only
# start that recovery while enough of the load budget is left to finish it; otherwise it would
# run long after the main thread had already given up and started the small model -- on
# 2026-12-18 10:16/10:21/10:33/10:38 the -7 landed right at the 20/30 s deadline, the loader
# entered reset_egpu() just before the main thread could set `abandoned`, and the blocking
# reset ran 66-76 s into the drive (frame drops 0.5-0.9%, exec spikes 0.65 s).
_EGPU_RECOVERY_BUDGET_S = 24.0
# [EGPU_EARLY_RECOVER_20261219] After the dock firmware upgrade a sticky -7 lands 8.5 s into
# the load (warmup copyout), while a latched boot is bounded to 20 s and a normal one to 30 s:
# both leave less than reset (~16 s) + reload (~6 s). If the error arrives this early the
# loader extends the shared deadline to fit one recovery instead of falling back just before
# the retry would finish; a late error is still skipped so recovery never runs into the drive.
_EGPU_EARLY_RECOVERY_S = 12.0


def _egpu_link_dead(err: BaseException | None) -> bool:
  if err is None:
    return False
  s = f"{type(err).__name__}: {err}"
  return any(k in s for k in _EGPU_LINK_DEAD)


# [EGPU_LOADRESET_20261210] `AMD failed with -7` is not a dead card. realize() raises it by reading
# the sticky link error word *after* a kernel, so by the time it surfaces the weights are already on
# the card and only the transfer that followed timed out -- a libusb hiccup, not a dead cable.
# Classifying it as a link death threw the whole drive away: on 2026-12-10 09:19 the card stayed
# enumerated (`chestnutPresent` true on every frame) for a 12 minute drive that ran entirely on the
# small model. At load time the car is parked, so the reset -- a pile of register writes over the
# same link -- may block here, and it is the only thing that clears the word. Retry once after it.
_EGPU_STICKY_TIMEOUT = ('failed with -', 'Operation timed out')


def _egpu_sticky_timeout(err: BaseException | None) -> bool:
  if err is None:
    return False
  s = f"{type(err).__name__}: {err}"
  return any(k in s for k in _EGPU_STICKY_TIMEOUT)


def _egpu_diag(event: str, **fields) -> None:
  """Best-effort diagnostic record; never let logging break the model load.

  [EGPU_STDERR_20261214] Also one line on stderr. /data/egpu_diag.jsonl goes through egpu_log
  behind a bare except, and modeld cloudlog does not reach /data/log/swaglog on this fork, so
  on 2026-12-14 a whole failed load left no record anywhere. stderr is the manager pty, which
  tmux and journald both keep.
  """
  try:
    from openpilot.selfdrive.modeld.egpu_log import egpu, usb_snapshot
    egpu(event, usb=usb_snapshot(), **fields)
  except Exception:
    pass
  try:
    line = json.dumps({"event": event, **fields}, default=str, ensure_ascii=True)
    sys.stderr.write("[eGPU] " + line + "\n")
    sys.stderr.flush()
  except Exception:
    pass


# [EGPU_TAXONOMY_20261214] A latched -7 / driver hang is not cleared by anything modeld can do,
# so record it in the marker the startup probe already reads: a dead probe then skips the 12 s
# re-enumerate that cannot fix it. It needs no param key (the key list is compiled into
# params_pyx, so a new name cannot be added without a C++ rebuild).
#
# [EGPU_LATCHED_20261215] The link-dead marker cannot carry the latch on its own: the startup
# probe reads a working USB control transfer as 'alive' and clears it, which is exactly the
# state a latched -7 is in. On 2026-12-15 the -7 also arrived 7-36 s AFTER the 60 s deadline
# (67.5 s and 95.9 s), so the main thread had already given up with err=None and never reached
# the RESTART_REQUIRED branch at all: no marker, and every ignition paid the full 60 s again.
# So the latch gets its own file, written by the thread that actually saw the error, and a
# latched boot bounds the next load instead of letting it run the whole timeout.
_EGPU_LATCHED_FILE = "/data/egpu_latched"
# [EGPU_LATCH_MARGIN_20261216] 15 s left 0.5 s of headroom: on 2026-12-16 10:06 a latched boot
# took 14.5 s to reach load_ok, so a slightly slower healthy load would have been killed by the
# bound and re-latched. 20 s still caps the ignition cost of a dead dock well below the 60 s
# full timeout while giving a real load room to finish.
_LATCHED_LOAD_TIMEOUT_S = 20.0
# [EGPU_STALL_20261218] Failed big models are kept referenced for the rest of the process.
# Releasing one runs AMDAllocator._free -> Device['AMD'].synchronize()/free on a link whose
# error word is already -7; on 2026-12-18 05:53 and 2026-12-16 05:50 the fallback itself then
# blocked modelV2 for ~90 s (22.7 s -> 113.3 s on route 000001de) while the car was moving.
# Keeping the object alive skips that teardown; nothing touches the dead card after fallback
# (chestnut_state.big is cleared, so no SMU reads either).
_DEAD_MODELS: list = []


def _latched_marked() -> bool:
  return os.path.exists(_EGPU_LATCHED_FILE)


def _write_power_cycle_marker(err) -> None:
  try:
    mark_link_dead(f"latched {type(err).__name__}: {err}"[:180])
  except Exception:
    pass
  try:
    with open(_EGPU_LATCHED_FILE, "w", encoding="utf-8") as f:
      f.write(f"{time.time():.0f} {type(err).__name__}: {err}\n")
  except OSError:
    pass


def _clear_power_cycle_marker() -> None:
  try:
    clear_link_dead()
  except Exception:
    pass
  try:
    os.unlink(_EGPU_LATCHED_FILE)
  except OSError:
    pass


def load_big_model(cam_w: int, cam_h: int, timeout: float = BIG_MODEL_TIMEOUT, allow_reenum: bool = True):
  """Load the chestnut model, or return None. Never raises, never requests an onroad cycle."""
  # [EGPU_LATCHED_20261215] A latched -7 costs the whole timeout and then fails anyway, so a
  # boot that starts with the latch marker tries for a bounded time instead of the full 60 s.
  # The try still happens: a power-cycled dock loads in ~6 s and clears the marker.
  if _latched_marked() and timeout > _LATCHED_LOAD_TIMEOUT_S:
    cloudlog.warning(f"egpu: last boot left the GPU latched; bounding this load to "
                     f"{_LATCHED_LOAD_TIMEOUT_S:.0f}s instead of {timeout:.0f}s")
    _egpu_diag("latched_bounded", timeout=_LATCHED_LOAD_TIMEOUT_S)
    timeout = _LATCHED_LOAD_TIMEOUT_S
  slot: dict = {"model": None, "err": None, "done": threading.Event(), "abandoned": threading.Event(),
                "deadline": 0.0}

  def _load(_deadline: float) -> None:
    st = time.monotonic()
    m = None
    try:
      # [EGPU_PROBE_20261213] Descriptors are not liveness. On 2026-12-13 the card stayed
      # enumerated for two drives while every transfer timed out, and the load then sat in
      # tinygrad for the whole BIG_MODEL_TIMEOUT. A probe turns that 60 s into about 1 s, and a
      # marker left by an earlier ignition skips even that -- checked first, so a card already
      # known dead does not even wait out wait_for_chestnut.
      if link_dead_marked():
        raise RuntimeError('egpu link dead: marked dead by an earlier probe')
      wait_for_chestnut()
      if chestnut_probe() == 'dead':
        raise RuntimeError('egpu link dead: control transfer timed out')
      for attempt in range(2):
        # [EGPU_ABANDON_20261218] Once the main thread has timed out it has already started the
        # small model, so a retry/rebuild here would only fight the drive for the dead card.
        if slot["abandoned"].is_set():
          slot["done"].set()
          return
        try:
          m = ModelState(cam_w=cam_w, cam_h=cam_h, chestnut=True)
          m.warmup()
          break
        except BaseException as e:
          m = None
          # Only a sticky timeout is worth a reset: a missing device, a dead link or a bad pkl
          # fails identically the second time and just costs the driver the extra seconds.
          if attempt or not _egpu_sticky_timeout(e):
            raise
          # [EGPU_ABANDON_20261218] reset_egpu() and usb_reenumerate() are ignition-time recovery:
          # they write registers over the link and re-authorise usb3/usb4, and the latter can take
          # ~30 s. On 2026-12-18 the -7 arrived 95.9 s after load start -- 1.5 min into the drive,
          # long after the main loop had fallen back to the small model -- and the abandoned thread
          # ran exactly that recovery anyway: the hub re-authorise knocked the dock off the bus
          # (chestnutPresent true -> false) and modelV2 frame drops jumped to 0.9-2.9% for ~60 s.
          # The main thread already deferred recovery to the next ignition's startup probe; the
          # thread that actually sees the late error must honour the same rule.
          if slot["abandoned"].is_set():
            raise
          # [EGPU_RECOVERY_BUDGET_20261218] The -7 from a stalled warmup lands right at the
          # deadline, so the main thread has not set `abandoned` yet when it arrives. Do not
          # start a reset that cannot finish inside the budget: it would block 66-76 s on the
          # dead link while the car is already driving on the small model.
          now = time.monotonic()
          if slot["deadline"] - now < _EGPU_RECOVERY_BUDGET_S:
            if now - st >= _EGPU_EARLY_RECOVERY_S:
              cloudlog.warning(f"egpu: sticky timeout after {now - st:.1f}s with "
                               f"{slot['deadline'] - now:.1f}s of load budget left; skipping "
                               f"in-process reset/re-enum, recovery left to the next ignition")
              raise
            # [EGPU_EARLY_RECOVER_20261219] An early sticky timeout leaves a healthy, still
            # enumerated card; extend the deadline once so reset + reload can finish.
            new_deadline = now + _EGPU_RECOVERY_BUDGET_S
            if new_deadline > slot["deadline"]:
              cloudlog.warning(f"egpu: sticky timeout after {now - st:.1f}s; extending the load "
                               f"deadline by {new_deadline - slot['deadline']:.1f}s for reset and reload")
              _egpu_diag("load_extend", elapsed=round(now - st, 1),
                         added=round(new_deadline - slot["deadline"], 1))
              slot["deadline"] = new_deadline
          if reset_egpu():
            _egpu_diag("load_reset", err=repr(e), elapsed=round(time.monotonic() - st, 1))
            if slot["abandoned"].is_set():
              raise
            cloudlog.error(f"egpu: sticky link timeout after {time.monotonic() - st:.1f}s "
                           f"({e!r}); reset the card, loading again")
            # [EGPU_FORGET_20261213] The half-built ModelState left `Device['AMD']` in the cache
            # pointing at the handle it just failed on. A second ModelState would reuse that handle
            # and fail before it ever touched the card, so the retry has to start from a clean
            # cache -- this is what carrot-wip's refresh_usbgpu_device_cache() does between attempts.
            _forget_amd_device()
            continue
          # [EGPU_REENUMLOAD_20261212] The register reset goes *over* the USB link, so once a
          # control transfer has timed out the reset cannot work either -- it just waits out its
          # own timeouts. On 2026-12-12 09:5x exactly that happened: the reset failed, the code
          # raised, and the drive ran on the small model with the card still enumerated. Making
          # the controller re-discover the port is the only move that can put it back, and the
          # load only ever happens at ignition with the car parked, so blocking here is safe.
          if slot["abandoned"].is_set():
            raise
          # [EGPU_RECOVERY_BUDGET_20261218] Same rule for the re-enumerate path: the root helper
          # can take 12-28 s and the reload another ~6 s, so it needs the same budget.
          if slot["deadline"] - time.monotonic() < _EGPU_RECOVERY_BUDGET_S:
            raise
          _egpu_diag("load_reenum", err=repr(e), elapsed=round(time.monotonic() - st, 1))
          cloudlog.error(f"egpu: reset failed after {time.monotonic() - st:.1f}s ({e!r}); "
                         f"re-enumerating the port, loading again")
          # --force: a brown-out makes the dock read as "no cable" on extcon, and the helper
          # skips by default when it sees neither a device nor a cable -- which is exactly the
          # state we are trying to recover from here.
          if allow_reenum and not slot["abandoned"].is_set() and usb_reenumerate(timeout=12.0, force=True):
            # the handle died with the old enumeration; a rebuild must not inherit it
            _forget_amd_device()
            continue
          raise
    except BaseException as e:  # ExceptionGroup included; the small model must still start
      slot["err"] = e
      # [EGPU_LATCHED_20261215] The -7 can arrive after the main thread has already timed out,
      # so the load path never saw it. Classify here, in the thread that did, and leave the
      # latch marker for the next ignition.
      try:
        if classify(e) == RESTART_REQUIRED:
          _write_power_cycle_marker(e)
          _egpu_diag("latched", cls=RESTART_REQUIRED, elapsed=round(time.monotonic() - st, 1),
                     err=repr(e))
      except Exception:
        pass
      # Report BEFORE logging: cloudlog's traceback formatting and tinygrad's teardown both
      # touch the dead link and can block for tens of seconds, which is what made the old
      # join() sit out the whole BIG_MODEL_TIMEOUT.
      slot["done"].set()
      if slot["abandoned"].is_set():
        # [EGPU_ABANDON_20261218] The drive is already running on the small model: one line is
        # enough, the traceback formatting/teardown here is what used to stall modeld's loop.
        cloudlog.error(f"egpu: abandoned load failed after {time.monotonic() - st:.1f}s ({e!r}); "
                       f"small model keeps running, recovery left to the next ignition")
      else:
        cloudlog.exception("chestnut load failed")
      return
    slot["model"] = m
    slot["done"].set()

  def _attempt(deadline: float):
    slot["model"], slot["err"] = None, None
    slot["done"].clear()
    slot["abandoned"].clear()
    slot["deadline"] = deadline
    threading.Thread(target=_load, args=(deadline,), daemon=True).start()
    # Return as soon as the loader reports a result. The old code joined for the full timeout,
    # which on a dead link meant waiting out a thread stuck in tinygrad's teardown.
    while not slot["done"].is_set() and time.monotonic() < slot["deadline"]:
      time.sleep(0.05)
    # [EGPU_RECOVERY_BUDGET_20261218] Mark the loader abandoned the moment the deadline expires,
    # before the caller does any logging/diag/marker work: that work was the window in which a
    # late -7 used to see `abandoned` still clear and start reset_egpu().
    if not slot["done"].is_set():
      slot["abandoned"].set()
    return slot["model"], slot["err"], slot["done"].is_set()

  st = time.monotonic()
  _egpu_diag("load_start", timeout=timeout)
  model, err, finished = _attempt(st + timeout)
  # [EGPU_TAXONOMY_20261214] Retry only what a retry can fix. This used to retry everything that
  # was not a marked link death, so a latched -7 spent a second full attempt and then failed the
  # same way (2026-12-14 14:21:36 and 14:27:02). -7 and a driver hang need a new boot; an
  # artifact-side failure must not be retried at all, or a bad file costs every ignition.
  cls = classify(err) if err is not None else None
  # A marker means the card is already known dead, so a retry is guaranteed to fail the same
  # way and only costs the second attempt. The startup probe clears it when the card answers.
  if model is None and cls == TRANSIENT and not link_dead_marked():
    cloudlog.error(f"egpu: big model load failed ({err!r}) after {time.monotonic() - st:.1f}s, "
                   f"transient; retrying once in-process")
    _egpu_diag("load_fail", err=repr(err), cls=cls, elapsed=round(time.monotonic() - st, 1),
               link_dead=False, retry=True)
    time.sleep(_EGPU_RETRY_GAP_S)
    model, err, finished = _attempt(time.monotonic() + timeout)
    cls = classify(err) if err is not None else None
  if model is None:
    dead = _egpu_link_dead(err)
    reason = 'link dead' if dead else ('loader busy' if err is None else 'load failed')
    cloudlog.error(f"egpu: no big model this drive after {time.monotonic() - st:.1f}s "
                   f"({reason}, {cls}): {err!r}; small model takes over, no onroad cycle")
    _egpu_diag("load_fail", err=repr(err), cls=cls, elapsed=round(time.monotonic() - st, 1),
               link_dead=dead, retry=False)
    if cls == RESTART_REQUIRED:
      _write_power_cycle_marker(err)
      cloudlog.error("egpu: latched link timeout -- only a power cycle clears it, "
                     "not another load attempt")
    if err is None and not finished:
      # [EGPU_LATCHED_20261215] The loader thread is still inside tinygrad when the deadline
      # expires; its -7 arrives later and used to be lost if the drive ended first. Record the
      # timeout here, on the main thread, so the next ignition is bounded to _LATCHED_LOAD_TIMEOUT_S
      # (20 s) even if the daemon thread never gets to write its own marker.
      timeout_err = TimeoutError(f"big model load exceeded {timeout:.0f}s deadline")
      _write_power_cycle_marker(timeout_err)
      _egpu_diag("timeout_latched", timeout=timeout, elapsed=round(time.monotonic() - st, 1))
      # [EGPU_ABANDON_20261218] Mark the still-running loader thread abandoned before logging: it
      # must not run reset_egpu()/usb_reenumerate() when its late -7 finally arrives, because by
      # then the car may be moving on the small model (see the note in _load).
      slot["abandoned"].set()
      # Do NOT start a second USB re-enumeration while the loader thread may still own the
      # device: the previous code ran this concurrently with tinygrad's own recovery, which can
      # reset the port under a live transfer. Next ignition's startup probe does the recovery.
      cloudlog.warning("egpu: loader still running after timeout; deferring USB re-enumeration "
                       "to the next startup probe")
    elif err is None and finished:
      # The loader reported no error but returned no model. That is still a failed load; leave
      # a latch and try the normal recovery only after the thread has actually exited.
      _write_power_cycle_marker(RuntimeError("big model loader returned no model"))
      cloudlog.warning("egpu: loader exited without a model; re-enumerating for the next boot")
      usb_reenumerate_async(timeout=10.0)
  else:
    _egpu_diag("load_ok", elapsed=round(time.monotonic() - st, 1))
    _clear_power_cycle_marker()
  return model


def _startup_chestnut_decision(big_pkl) -> bool:
  """Whether to load the big model at this ignition.

  [EGPU_REENUM_20261211] A link that died mid-drive leaves the card off the bus, so the next
  ignition used to fall straight through to the small model without even trying: on 2026-12-11
  the 04:40 drive ran entirely on the small model while the dock was still plugged in.

  [EGPU_PROBE_20261213] ...but a card can also die while staying enumerated. On 2026-12-13 it did
  exactly that for two whole drives (chestnutPresent true on all 58 segments) while every transfer
  timed out; the old gate saw "present", skipped the re-enumerate, and then wedged in tinygrad for
  the full BIG_MODEL_TIMEOUT (60 s) on every ignition before the small model could start. So the
  decision is made on a liveness probe, and a marker left by a dead card makes the repeat cost
  about 1 s rather than a minute.
  """
  if big_pkl is None:
    return False
  probe = chestnut_probe()
  if probe == 'dead' and not link_dead_marked():
    cloudlog.warning("egpu: chestnut is enumerated but does not answer, one re-enumerate before giving up")
    usb_reenumerate(timeout=12.0, force=True)
    probe = chestnut_probe()
  if probe == 'alive':
    clear_link_dead()
    return True
  if probe == 'dead':
    if not link_dead_marked():
      mark_link_dead("startup probe: control transfer timed out")
    cloudlog.error("egpu: link is dead (enumerated, no transfer completes) -- small model from "
                   "the start; unplug the dock to clear it")
    return False
  # 'absent': unplugged, or /dev perms are not set yet. Keep the old descriptor test so an
  # unplugged dock costs nothing and a dock that is merely late still gets its chance.
  # [EGPU_REENUM_ABSENT_20261216] A card that died with a -7 also ends up off the bus: on
  # 2026-12-16 13:32 the dock dropped off after the -7 and never re-enumerated on its own, so
  # every later ignition saw 'absent' and cleared the dead marker without trying anything.
  # A controller rebind (the only stage that drops VBUS) is the one move that can bring such a
  # card back, so try it once with a short budget when the marker says the card died. The
  # marker is cleared either way so a dock that is genuinely unplugged costs this only once;
  # 'alive' falls through to the speed gate below, so a 12 Mbps re-enumeration is still rejected.
  if link_dead_marked() and not chestnut_present():
    cloudlog.warning("egpu: card was marked dead and is off the bus, one forced re-enumerate "
                     "before giving up")
    _egpu_diag("startup_reenum", timeout=10.0)
    usb_reenumerate(timeout=10.0, force=True)
    probe = chestnut_probe()
    if probe == 'dead':
      mark_link_dead("startup probe after re-enumerate: control transfer timed out")
      cloudlog.error("egpu: link is still dead after re-enumerate -- small model from the start")
      return False
    if probe == 'alive':
      cloudlog.warning("egpu: card is back after the startup re-enumerate")
    clear_link_dead()
  # [EGPU_DISCOVERY_20261214] A dock that is plugged in but has not finished SuperSpeed
  # enumeration when modeld starts used to lose the whole drive: the probe answers absent and
  # the decision is final. Wait a short grace and look again. There is no usable "we have seen
  # a dock before" signal to gate on (cable_connected() reads false even with a working dock,
  # and a new param name would need a rebuild), so the grace is unconditional -- 3 s at
  # ignition is cheaper than a drive on the small model.
  if not chestnut_present():
    _t0 = time.monotonic()
    while time.monotonic() - _t0 < 3.0 and not chestnut_present():
      time.sleep(0.1)
    if chestnut_present():
      cloudlog.warning("egpu: chestnut enumerated %.1fs into the discovery grace"
                       % (time.monotonic() - _t0))
  # [EGPU_SLOW_LINK_20261214] A dock can enumerate without ever training a USB3 link: on
  # 2026-12-14 08:06 it came up at 12 Mbps and tinygrad then died with
  # "libusb_set_configuration: Resource busy" on every ignition. The descriptor test alone
  # still answers "present" for such a node, so gate on the trained speed too -- a USB2
  # link cannot carry the weights, and trying costs a full BIG_MODEL_TIMEOUT each time.
  try:
    slow = [n for n in chestnut_nodes() if n["speed"] < USB3_MIN_SPEED]
  except Exception:
    slow = []
  if slow:
    cloudlog.error("egpu: chestnut enumerated at %d Mbps, no usable USB3 link -- small model "
                   "this drive; reseat the dock cable" % slow[0]["speed"])
    return False
  return chestnut_present() or cable_connected()


def main(demo=False):
  cloudlog.warning("modeld init")

  cloudlog.bind(daemon=PROCESS_NAME)
  setproctitle(PROCESS_NAME)

  # [EGPU_PROBE_20261213] Decide on a liveness probe, not on the descriptor cache; see
  # _startup_chestnut_decision() for why.
  big_pkl = _find_driving_pkl(get_active_bundle(chestnut=True))
  CHESTNUT = _startup_chestnut_decision(big_pkl)
  if CHESTNUT:
    from tinygrad.runtime.ops_amd import AMDDevice
    AMDDevice.wait_timeout_ms = 3000

  params = Params()
  params.put_bool("ChestnutLoading", CHESTNUT)
  params.remove("ChestnutActive")

  gc.disable()

  # visionipc clients
  while True:
    available_streams = VisionIpcClient.available_streams("camerad", block=False)
    if available_streams:
      use_extra_client = VisionStreamType.VISION_STREAM_WIDE_ROAD in available_streams and VisionStreamType.VISION_STREAM_NARROW_ROAD in available_streams
      main_wide_camera = VisionStreamType.VISION_STREAM_NARROW_ROAD not in available_streams
      break
    time.sleep(.1)

  vipc_client_main_stream = VisionStreamType.VISION_STREAM_WIDE_ROAD if main_wide_camera else VisionStreamType.VISION_STREAM_NARROW_ROAD
  vipc_client_main = VisionIpcClient("camerad", vipc_client_main_stream, True)
  vipc_client_extra = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, False)
  cloudlog.warning(f"vision stream set up, main_wide_camera: {main_wide_camera}, use_extra_client: {use_extra_client}")

  while not vipc_client_main.connect(False):
    time.sleep(0.1)
  while use_extra_client and not vipc_client_extra.connect(False):
    time.sleep(0.1)

  cam_w, cam_h = vipc_client_main.width, vipc_client_main.height
  assert cam_w is not None and cam_h is not None
  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({cam_w} x {cam_h})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  cloudlog.warning("loading model")
  st = time.monotonic()

  model = None
  if CHESTNUT:
    model = load_big_model(cam_w, cam_h)
    # [EGPU_ACTIVE_PROOF_20261214] ChestnutActive used to be written here, the moment the
    # weights were in memory, which made "loaded" and "working" the same claim: on 2026-12-14
    # the badge was green while chestnutGpuState carried nothing but zeros. The drive now
    # stays "loading" until a frame has actually been published (see the
    # chestnut_startup_pending block below), and a load that returns nothing is reported as
    # not active straight away.
    if model is None:
      params.put_bool("ChestnutActive", False)

  small_model = None
  if model is None or CHESTNUT:
    try:
      small_model = ModelState(cam_w=cam_w, cam_h=cam_h, chestnut=False)
    except Exception:
      cloudlog.exception("[MODEL_FALLBACK_20261217] standby small model failed to load")
      if model is None:
        raise
  if model is None:
    model = small_model

  # [EGPU_STANDBY_WARM_20261213] Warm the small model while the big one is known good, so the
  # fallback path never pays first-use work. Constructing a ModelState only builds the graph: the
  # first run still allocates its queues and JITs its kernels, and on 2026-12-13 that landed on the
  # fallback itself -- modelV2 stopped for 10.5 s right when the big model died, which selfdrived
  # reads as modeld lagging and uses as a reason not to engage. Doing it here costs a second at
  # start-up and moves it off the worst possible moment.
  if small_model is not None and model.chestnut:
    _warm_st = time.monotonic()
    try:
      small_model.warmup()
      cloudlog.warning(f"standby small model warmed in {time.monotonic() - _warm_st:.1f}s")
    except Exception:
      cloudlog.exception("standby warmup failed; the first fallback frame will be slow")

  # [EGPU_LOADING_FLAG_20261213] `ChestnutLoading` is what the UI turns into the spinner, and it
  # used to be cleared the moment the weights were in memory. But the first eGPU run still has
  # queues and kernels to initialise, and modelV2 does not exist until it finishes, so the screen
  # said "ready" while the car was still waiting for its first model frame -- and a driver who
  # engaged in that window got dropped. Hold the flag until a frame has actually been published.
  chestnut_startup_pending = CHESTNUT and model.chestnut
  if not chestnut_startup_pending:
    params.put_bool("ChestnutLoading", False)
  assert model is not None
  cloudlog.warning(f"models loaded in {time.monotonic() - st:.1f}s, modeld starting")

  config_realtime_process(7, 54)

  # messaging
  pub_socks = ["modelV2", "drivingModelData", "cameraOdometry", "modelDataV2SP"] + (["chestnutGpuState"] if CHESTNUT else [])
  pm = PubMaster(pub_socks)
  sm = SubMaster(["deviceState", "carState", "narrowRoadCameraState", "extrinsicsCalibration", "driverMonitoringState",
                  "carControl", "controlsState", "lateralDelay"])

  publish_state = PublishState()
  chestnut_state = ChestnutGpuState(pm, model.chestnut) if CHESTNUT else None

  # [EGPU_ALIGN_20261213] No private SMU sampler any more: `chestnut_state` already publishes the
  # same numbers at 4 Hz, and every extra SMU round trip is one more transfer that can time out on
  # a link that has shown it does that after a few minutes of sustained load.
  big_frames = 0
  big_start = time.monotonic()
  slow_frames = 0
  slow_log_at = 0.0
  # last (power, temp) mirrored into dp_egpu_power / dp_egpu_temp, so the sidebar's line keeps
  # working without a second reader on the link
  egpu_param_last: tuple[int, int] | None = None
  # setup filter to track dropped frames
  frame_dropped_filter = FirstOrderFilter(0., 10., 1. / model.constants.MODEL_FREQ)
  frame_id = 0
  last_vipc_frame_id = 0
  run_count = 0

  model_transform_main = np.zeros((3, 3), dtype=np.float32)
  model_transform_extra = np.zeros((3, 3), dtype=np.float32)
  model_transform_light = np.zeros((3, 3), dtype=np.float32)
  live_calib_seen = False
  buf_main, buf_extra = None, None
  meta_main = FrameMeta()
  meta_extra = FrameMeta()
  camera_offset_helper = CameraOffsetHelper()


  if demo:
    CP = get_demo_car_params()
  else:
    CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("modeld got CarParams: %s", CP.brand)

  # TODO Move smooth seconds to action function
  long_delay = CP.longitudinalActuatorDelay + model.LONG_SMOOTH_SECONDS
  prev_action = log.ModelDataV2.Action()

  DH = DesireHelper()
  desire_frames = [q.shape[0] for m in (model, small_model) if m is not None for name, q in m.adapter.input_queues.items() if 'desire' in name]
  if desire_frames:
    DH.turn_repulse = min(desire_frames) - 2
  meta_constants = load_meta_constants()
  RELC = RoadEdgeLaneChangeController()
  AOA = AoAaBridge()
  # [OA_WIRING_20261214] Restored verbatim from 4f6f56a9b: 4403d0b5b rewrote this file and
  # dropped these two lines, which left obstacle_avoid.py and road_game_enhance.py with no
  # caller at all (the UI toggle wrote a param nothing read). Both helpers are fail-safe --
  # they return None when disabled -- and OA stays inert while ObstacleAvoidActive=0.
  OA = ObstacleAvoidPlanner()
  RGE = RoadGameEnhance()
  # [AO_SOURCE_20261204_STAGE] AO-only direction published to soundd, plus voice handshake state.
  # No ack -> the manoeuvre is never confirmed.
  # [AO_VOICE_PARAM_20261206] drop anything left over from the previous run so a
  # stale request/ack can never confirm a manoeuvre after a restart.
  _ao_param_remove("AOVoiceRequest")
  _ao_param_remove("AOVoiceAck")
  _ao_voice_last_dir = 0
  _ao_voice_req_t = 0.0
  _ao_voice_confirmed = True
  _ao_voice_check_n = 0
  blendful = Blendful()
  blendful_enabled = False
  turn_clear_pending = False
  turn_clear_due = False

  while True:
    # Keep receiving frames until we are at least 1 frame ahead of previous extra frame
    while meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
      buf_main = vipc_client_main.recv()
      meta_main = FrameMeta(vipc_client_main)
      if buf_main is None:
        break

    if buf_main is None:
      cloudlog.debug("vipc_client_main no frame")
      continue

    if use_extra_client:
      # Keep receiving extra frames until frame id matches main camera
      while True:
        buf_extra = vipc_client_extra.recv()
        meta_extra = FrameMeta(vipc_client_extra)
        if buf_extra is None or meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
          break

      if buf_extra is None:
        cloudlog.debug("vipc_client_extra no frame")
        continue

      if abs(meta_main.timestamp_sof - meta_extra.timestamp_sof) > 10000000:
        cloudlog.error(f"frames out of sync! main: {meta_main.frame_id} ({meta_main.timestamp_sof / 1e9:.5f}),\
                       extra: {meta_extra.frame_id} ({meta_extra.timestamp_sof / 1e9:.5f})")

    else:
      # Use single camera
      buf_extra = buf_main
      meta_extra = meta_main

    sm.update(0)
    desire = DH.desire
    is_rhd = sm["driverMonitoringState"].isRHD
    frame_id = sm["narrowRoadCameraState"].frameId
    v_ego = max(sm["carState"].vEgo, 0.)
    if sm.frame % 60 == 0:
      model.lat_delay = get_lat_delay(params, sm["lateralDelay"].lateralDelay)
      model.PLANPLUS_CONTROL = params.get("PlanplusControl", return_default=True)
      camera_offset_helper.load_offset(params)
      blendful_enabled = params.get_bool("Blendful")
    lat_delay = model.lat_delay + model.LAT_SMOOTH_SECONDS
    if sm.updated["extrinsicsCalibration"] and sm.seen['narrowRoadCameraState'] and sm.seen['deviceState']:
      device_from_calib_euler = np.array(sm["extrinsicsCalibration"].rpyCalib, dtype=np.float32)
      dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['narrowRoadCameraState'].sensor))]
      main_intrinsics = dc.wide_road.intrinsics if main_wide_camera else dc.narrow_road.intrinsics
      model_transform_main = get_warp_matrix(device_from_calib_euler, main_intrinsics, False).astype(np.float32)
      model_transform_extra = get_warp_matrix(device_from_calib_euler, dc.wide_road.intrinsics, True).astype(np.float32)
      model_transform_main, model_transform_extra = camera_offset_helper.update(model_transform_main, model_transform_extra, sm, main_wide_camera)
      model_transform_light = get_light_warp_matrix(device_from_calib_euler, main_intrinsics)
      live_calib_seen = True

    traffic_convention = np.zeros(2)
    traffic_convention[int(is_rhd)] = 1

    vec_desire = np.zeros(model.constants.DESIRE_LEN, dtype=np.float32)
    if desire >= 0 and desire < model.constants.DESIRE_LEN:
      vec_desire[desire] = 1

    # tracked dropped frames
    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)
    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))
    if run_count < 10: # let frame drops warm up
      frame_dropped_filter.x = 0.
      frames_dropped = 0.
    run_count = run_count + 1

    frame_drop_ratio = frames_dropped / (1 + frames_dropped)

    bufs = {name: buf_extra if 'big' in name else buf_main for name in model.vision_input_names}
    transforms = {name: model_transform_extra if 'big' in name else model_transform_main for name in model.vision_input_names}
    transforms['light'] = model_transform_light

    frame_delay = DT_MDL # compensate for time passed since the frame was captured: current_time - timestamp_eof is 50ms on average
    action_delay = DT_MDL / 2 # middle of the interval between model output (current state) and next frame (expected state)
    lat_action_t = lat_delay + frame_delay + action_delay
    long_action_t = long_delay + frame_delay + action_delay

    inputs:dict[str, np.ndarray] = {
      model.desire_key: vec_desire,
      'traffic_convention': traffic_convention,
    }

    if 'lateral_control_params' in model.numpy_inputs:
      inputs['lateral_control_params'] = np.array([v_ego, lat_delay], dtype=np.float32)

    if 'action_t' in model.numpy_inputs:
      inputs['action_t'] = np.array([lat_action_t, long_action_t], dtype=np.float32)

    if 'speed_limit' in model.numpy_inputs:
      inputs['speed_limit'] = np.zeros(1, dtype=np.float32)

    mt1 = time.perf_counter()
    try:
      if turn_clear_due:
        turn_clear_due = False
        # small model first: it takes over if the chestnut clear raises
        for turn_model in filter(None, (small_model, model)):
          turn_model.clear_turn_desire()
      send_chestnut = (chestnut_state is not None and
                       run_count % round(model.constants.MODEL_FREQ / SERVICE_LIST['chestnutGpuState'].frequency) == 0)
      model_output = model.run(bufs, transforms, inputs, chestnut_state.send if send_chestnut else None)
    except Exception as e:
      if not model.chestnut:
        raise
      cloudlog.exception("big model failed, fall back to small")
      log_egpu_death(chestnut_state.metrics if chestnut_state is not None else None,
                     big_frames, time.monotonic() - big_start, e)
      # [EGPU_TAXONOMY_20261214] Name the failure class, and leave a marker when the only
      # cure is a power cycle so the next boot stops guessing.
      _fail_cls = classify(e)
      _egpu_diag("runtime_fail", cls=_fail_cls, frames=big_frames,
                 elapsed=round(time.monotonic() - big_start, 1), err=repr(e))
      if _fail_cls == RESTART_REQUIRED:
        _write_power_cycle_marker(e)
      params.put_bool("ChestnutActive", False)
      assert small_model is not None
      _dead_kept = time.monotonic()
      _DEAD_MODELS.append(model)
      model = small_model
      cloudlog.warning(f"egpu: small model took over in {time.monotonic() - _dead_kept:.2f}s "
                       f"(failed big model retained, {len(_DEAD_MODELS)} retained)")
      if chestnut_state is not None:
        chestnut_state.big = False
      run_count = 0
      model_output = None
      if chestnut_startup_pending:
        # never leave the spinner up on a drive that is already on the small model
        chestnut_startup_pending = False
        params.put_bool("ChestnutLoading", False)
    mt2 = time.perf_counter()
    model_execution_time = mt2 - mt1

    # [EGPU_RECOVER_20261208] A stall that ends inside the transfer timeout never raises, so it is
    # invisible in the logs; counting it is what turns "it died after eight minutes" into a curve.
    if model.chestnut:
      big_frames += 1
      if model_execution_time > EGPU_SLOW_FRAME:
        slow_frames += 1
        if mt2 - slow_log_at > 5.0:
          slow_log_at = mt2
          cloudlog.warning(f"egpu: slow inference {model_execution_time * 1000:.0f} ms "
                           f"(frame {big_frames}, {slow_frames} slow so far)")
      # [EGPU_ALIGN_20261213] Mirror the numbers ChestnutGpuState just read into the two files the
      # sidebar reads. It refreshes its own metrics once every 100 sends (~25 s), so this writes at
      # most that often and only when a rounded value moved: no USB traffic, no flash churn.
      _m = chestnut_state.metrics if chestnut_state is not None else None
      if _m:
        try:
          _val = (int(round(_m['powerDrawW'])), int(round(_m['tempC'])))
          if _val != egpu_param_last:
            egpu_param_last = _val
            param_write_direct("dp_egpu_power", _val[0])
            param_write_direct("dp_egpu_temp", _val[1])
        except (KeyError, TypeError, ValueError):
          pass
    if model_output is not None:
      modelv2_send = messaging.new_message('modelV2')
      drivingdata_send = messaging.new_message('drivingModelData')
      posenet_send = messaging.new_message('cameraOdometry')
      mdv2sp_send = messaging.new_message('modelDataV2SP')

      if not sm['carControl'].latActive:
        prev_action.desiredCurvature = sm['controlsState'].curvature
      blendful_active = desire == log.Desire.none and DH.lane_change_state == log.LaneChangeState.off
      # [OA_WIRING_20261214] Restored from 4f6f56a9b. OA shifts the plan laterally around a
      # detected obstacle; RGE does the cpv9-inspired road-scenario offsets. Both are opt-in
      # and swallow their own exceptions so a bad frame can never take modeld down.
      try:
        _oa_off = OA.update(sm, model_output['plan'][0], model.constants.T_IDXS, v_ego, sm['carControl'].latActive)
        if _oa_off is not None:
          _pl = model_output['plan']
          _pl[0, :, 1] += _oa_off.astype(_pl.dtype)
          _pp = model_output.get('planplus')
          if _pp is not None and _pp.shape[1] == _oa_off.shape[0]:
            _pp[0, :, 1] += _oa_off.astype(_pp.dtype)
      except Exception:
        cloudlog.exception('obstacle_avoid wiring failed')
      # --- road_game_enhance (cpv9-inspired, opt-in, fail-safe) ---
      _rge_off = None
      _rge_cap = None
      try:
        _rge_off, _rge_cap = RGE.update(sm, model.constants.T_IDXS, v_ego, sm['carControl'].latActive)
        if _rge_off is not None:
          _pl = model_output['plan']
          _pl[0, :, 1] += _rge_off.astype(_pl.dtype)
          _pp = model_output.get('planplus')
          if _pp is not None and _pp.shape[1] == _rge_off.shape[0]:
            _pp[0, :, 1] += _rge_off.astype(_pp.dtype)
      except Exception:
        cloudlog.exception('road_game_enhance wiring failed')
      action = model.get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego,
                                           partial(blendful.update, model_output, v_ego, blendful_active, enabled=blendful_enabled))
      if _rge_cap is not None:
        try:
          if action.desiredAcceleration > _rge_cap:
            action.desiredAcceleration = float(_rge_cap)
        except Exception:
          pass
      prev_action = action
      fill_model_msg(drivingdata_send, modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, live_calib_seen, meta_constants)
      modelv2_send.modelV2.big = model.chestnut

      desire_state = modelv2_send.modelV2.meta.desireState
      l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_state[log.Desire.laneChangeRight]
      lane_change_prob = l_lane_change_prob + r_lane_change_prob
      left_edge, right_edge = RELC.update_and_fill(modelv2_send.modelV2, mdv2sp_send.modelDataV2SP, v_ego)
      _ao_aa = AOA.update(sm=sm, dh=DH, v_ego=v_ego, modelv2=modelv2_send.modelV2,
                          lat_active=sm['carControl'].latActive,
                          left_edge=left_edge, right_edge=right_edge, is_rhd=is_rhd)
      # [AO_SOURCE_20261204_STAGE] Publish AO-only direction for soundd on change; poll playback ack at ~20 Hz.
      try:
        _ao_voice_dir = int(_ao_aa.ao_direction)
        if _ao_voice_dir != _ao_voice_last_dir:
          _ao_voice_last_dir = _ao_voice_dir
          _ao_voice_check_n = 0
          _ao_voice_confirmed = (_ao_voice_dir == 0)
          if _ao_voice_dir in (int(log.LaneChangeDirection.left), int(log.LaneChangeDirection.right)):
            _ao_voice_req_t = time.monotonic()
            _ao_param_write("AOVoiceRequest", f"{_ao_voice_dir},{_ao_voice_req_t:.3f}")
          else:
            _ao_param_remove("AOVoiceRequest")
        elif _ao_voice_dir != 0 and not _ao_voice_confirmed:
          _ao_voice_check_n += 1
          if (_ao_voice_check_n % 5) == 0:
            try:
              _ack = _ao_param_read("AOVoiceAck")
              if _ack is not None and abs(float(_ack) - _ao_voice_req_t) < 0.002:
                _ao_voice_confirmed = True
            except (TypeError, ValueError):
              pass
      except Exception:
        pass
      turn_active = DH.turn_frames > 0
      try:
        DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob, left_edge, right_edge,
                  auto_lane_change_direction=_ao_aa.direction,
                  auto_confirm_delay_sec=_ao_aa.confirm_delay_sec,
                  auto_voice_confirmed=_ao_voice_confirmed)
      except Exception:
        cloudlog.exception('auto lane change injection failed')
        DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob, left_edge, right_edge)
      # a re-pulse sent late in a turn outlives it and reads as another turn coming: drop it once the model has finished the turn
      turn_clear_pending = (turn_clear_pending or turn_active) and DH.turn_frames == 0
      if turn_clear_pending and desire_state[log.Desire.turnLeft] + desire_state[log.Desire.turnRight] < 0.1:
        turn_clear_pending = False
        turn_clear_due = True
      modelv2_send.modelV2.meta.laneChangeState = DH.lane_change_state
      modelv2_send.modelV2.meta.laneChangeDirection = DH.lane_change_direction
      mdv2sp_send.valid = modelv2_send.valid
      mdv2sp_send.modelDataV2SP.laneTurnDirection = DH.lane_turn_direction
      mdv2sp_send.modelDataV2SP.blendfulCurvature = blendful.curvature
      mdv2sp_send.modelDataV2SP.blendfulTrust = float(blendful.trust)
      mdv2sp_send.modelDataV2SP.modelCurvature = float(blendful.model_curvature)
      mdv2sp_send.modelDataV2SP.blendfulGoingAround = bool(blendful.going_around)
      mdv2sp_send.modelDataV2SP.blendfulLeftProb = blendful.l_prob
      mdv2sp_send.modelDataV2SP.blendfulRightProb = blendful.r_prob
      mdv2sp_send.modelDataV2SP.blendfulLaneWidth = float(blendful.lane_width.x)
      drivingdata_send.drivingModelData.meta.laneChangeState = DH.lane_change_state
      drivingdata_send.drivingModelData.meta.laneChangeDirection = DH.lane_change_direction

      fill_pose_msg(posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, meta_main.timestamp_eof, live_calib_seen)
      pm.send('modelV2', modelv2_send)
      pm.send('drivingModelData', drivingdata_send)
      pm.send('cameraOdometry', posenet_send)
      pm.send('modelDataV2SP', mdv2sp_send)
      if chestnut_startup_pending:
        # [EGPU_LOADING_FLAG_20261213] first frame is out: the card is actually producing, so the
        # spinner can go away and a driver may engage on it
        chestnut_startup_pending = False
        # [EGPU_ACTIVE_PROOF_20261214] A published frame is the only evidence that the big
        # model works; nothing before this point may call it active.
        # [FORD_BIGMODEL_READY_20261217] Active is written BEFORE Loading is cleared, so
        # selfdrived can never see the loading edge while ChestnutActive is still unset (it
        # only raises bigModelReady when ChestnutActive is True).
        params.put_bool("ChestnutActive", True)
        params.put_bool("ChestnutLoading", False)
        cloudlog.warning(f"egpu: first big-model frame published after {time.monotonic() - st:.1f}s")
        _egpu_diag("first_frame", elapsed=round(time.monotonic() - st, 1))
    last_vipc_frame_id = meta_main.frame_id

if __name__ == "__main__":
  try:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo', action='store_true', help='A boolean for demo mode.')
    args = parser.parse_args()
    main(demo=args.demo)
  except KeyboardInterrupt:
    cloudlog.warning(f"child {PROCESS_NAME} got SIGINT")
  except Exception:
    cloudlog.exception("modeld exception")
    raise
