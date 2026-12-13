#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from collections.abc import Callable
from functools import partial
import gc
import os
import subprocess
os.environ['GMMU'] = '0'
from tinygrad.device import Device
import numpy as np
import threading
import time
from setproctitle import setproctitle

import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.selfdrive.modeld.helpers import chestnut_present, wait_for_chestnut
from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.cereal.services import SERVICE_LIST
from openpilot.cereal.messaging import PubMaster, SubMaster
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient, VisionBuf
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.hardware.usb import cable_connected
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.ao_aa_bridge import AoAaBridge
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, smooth_value
from openpilot.selfdrive.modeld.modeld import ChestnutGpuState
from openpilot.selfdrive.modeld.egpu_telemetry import Sampler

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
BIG_MODEL_TIMEOUT = 60

# [EGPU_RECOVER_20261208] A bulk transfer that outlives libusb's 1 s timeout writes its negative
# code into tinygrad's link error word, and every submission after that reads the word back and
# raises: one hiccup used to cost the whole drive, because the only thing that clears the word is
# `_collect_interrupts(reset=True)` (MEC + SDMA re-init, error word cleared, usb_reset) and that
# only runs off the signal-wait timeout path, which a bulk timeout never takes. The reset is a pile
# of register writes over the same link, so it is NOT attempted in the failure path: the small model
# takes over at once, and the card is revived later, at a standstill, where a slow register write
# cannot touch the driving loop.
EGPU_RESETS_PER_DRIVE = 3
EGPU_HARD_FAIL_ATTEMPTS = 1   # [EGPU_ONESHOT_20261213] a dead link never came back in-drive: 0 for 7
EGPU_RETRY_GAP = 120.0        # seconds between revival attempts, so a hard failure cannot loop
EGPU_STANDSTILL_V = 0.1       # m/s, a revival is only started with the car stopped
EGPU_REENUM_TIMEOUT = 15.0    # s, budget handed to the root helper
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
  """Drop tinygrad's cached AMD device so the next open binds the freshly enumerated node.

  After a re-enumeration the old libusb handle points at a device node that no longer exists and
  every transfer on it fails forever; the Device cache is what keeps handing that handle out, so
  the entry has to go before the big model can be rebuilt.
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


class _EgpuRecovery:
  """Bring the chestnut back without ever blocking the model loop.

  [EGPU_BG_20261213] reset -> re-enumerate -> rebuild, all on a worker thread.  `busy` / `done` /
  `result` are the only things the 20 Hz loop ever touches, so a revival that takes a minute costs
  the drive nothing but the small model it was already running on.
  """

  def __init__(self, cam_w: int, cam_h: int, timeout: float = EGPU_REENUM_TIMEOUT):
    self.cam_w = cam_w
    self.cam_h = cam_h
    self.timeout = timeout
    self.thread: threading.Thread | None = None
    self.done = False
    self.result = ''          # 'reset' / 'reenum' / 'fail'
    self.model = None
    self.link_dead = False    # a failure no further attempt this drive can fix
    self.stage = 'idle'

  @property
  def busy(self) -> bool:
    return self.thread is not None and self.thread.is_alive()

  def start(self) -> None:
    self.thread = threading.Thread(target=self._run, daemon=True, name='egpu-recovery')
    self.thread.start()

  def _run(self) -> None:
    st = time.monotonic()
    try:
      # Never run two re-enumeration helpers at once: the start-up path may have left one behind.
      if _REENUM_PROC is not None and _REENUM_PROC.poll() is None:
        for _ in range(int(self.timeout * 4)):
          if poll_usb_reenumerate() is not None:
            break
          time.sleep(0.25)

      self.stage = 'reset'
      if reset_egpu():
        self.result = 'reset'
        cloudlog.warning(f"egpu: register reset took {time.monotonic() - st:.1f}s, card is back")
        return
      cloudlog.warning(f"egpu: register reset failed after {time.monotonic() - st:.1f}s, re-enumerating")

      self.stage = 'reenum'
      if not usb_reenumerate(timeout=self.timeout, force=True):
        self.result = 'fail'
        self.link_dead = True
        return

      self.stage = 'rebuild'
      # The card is back on the bus but every handle from the old enumeration is dead, so the model
      # has to be rebuilt rather than reused.  No second re-enumerate from inside the load: this
      # thread just did one.
      _forget_amd_device()
      m = load_big_model(self.cam_w, self.cam_h, allow_reenum=False)
      if m is not None and m.chestnut:
        self.model = m
        self.result = 'reenum'
        cloudlog.warning(f"egpu: big model rebuilt in {time.monotonic() - st:.1f}s")
      else:
        self.result = 'fail'
        self.link_dead = True
    except BaseException:
      cloudlog.exception("egpu: recovery worker failed")
      self.result = 'fail'
      self.link_dead = True
    finally:
      self.stage = 'done'
      self.done = True


def log_egpu_death(sampler, frames: int, elapsed: float, err: BaseException | None = None) -> None:
  """The one line that separates a thermal death from a link death: temperature, fan and clocks at
  the moment the card stopped answering. Only reached on the failure path.

  [EGPU_NOSMU_20261213] Reading the metrics table is an SMU round trip over the very link that just
  died, so on a link death it waits out its own timeouts -- 11.7 s of modelV2 on 2026-12-13, right
  before the small model's first frame.  When the error already says the link is gone the numbers
  cannot be fetched anyway, so say that and move on.
  """
  if err is not None and _egpu_link_dead(err):
    cloudlog.error(f"egpu: big model died after {frames} frames / {elapsed:.0f} s, "
                   f"SMU skipped (link dead: {err!r})")
    return
  detail = None
  if sampler is not None:
    try:
      detail = sampler.detail()
    except Exception:
      detail = None
  cloudlog.error(f"egpu: big model died after {frames} frames / {elapsed:.0f} s, SMU {detail}")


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
    self.generation = model_bundle.generation if model_bundle is not None else None
    overrides = {override.key: override.value for override in model_bundle.overrides} if model_bundle else {}

    self.LAT_SMOOTH_SECONDS = float(overrides.get('lat', ".0"))
    self.LONG_SMOOTH_SECONDS = float(overrides.get('long', ".0"))
    self.MIN_LAT_CONTROL_SPEED = 0.3
    self.PLANPLUS_CONTROL: float = 1.0
    self.chestnut = chestnut

    pkl_path = _find_driving_pkl(model_bundle)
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
    self.adapter.reset_warmup_buffers()
    self.prev_desire[:] = 0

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
                   'failed with -', 'did not enumerate')
_EGPU_RETRY_GAP_S = 3.0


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
  """Best-effort diagnostic record; never let logging break the model load."""
  try:
    from openpilot.selfdrive.modeld.egpu_log import egpu, usb_snapshot
    egpu(event, usb=usb_snapshot(), **fields)
  except Exception:
    pass


def load_big_model(cam_w: int, cam_h: int, timeout: float = BIG_MODEL_TIMEOUT, allow_reenum: bool = True):
  """Load the chestnut model, or return None. Never raises, never requests an onroad cycle."""
  slot: dict = {"model": None, "err": None, "done": threading.Event()}

  def _load() -> None:
    st = time.monotonic()
    m = None
    try:
      wait_for_chestnut()
      for attempt in range(2):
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
          if reset_egpu():
            _egpu_diag("load_reset", err=repr(e), elapsed=round(time.monotonic() - st, 1))
            cloudlog.error(f"egpu: sticky link timeout after {time.monotonic() - st:.1f}s "
                           f"({e!r}); reset the card, loading again")
            continue
          # [EGPU_REENUMLOAD_20261212] The register reset goes *over* the USB link, so once a
          # control transfer has timed out the reset cannot work either -- it just waits out its
          # own timeouts. On 2026-12-12 09:5x exactly that happened: the reset failed, the code
          # raised, and the drive ran on the small model with the card still enumerated. Making
          # the controller re-discover the port is the only move that can put it back, and the
          # load only ever happens at ignition with the car parked, so blocking here is safe.
          _egpu_diag("load_reenum", err=repr(e), elapsed=round(time.monotonic() - st, 1))
          cloudlog.error(f"egpu: reset failed after {time.monotonic() - st:.1f}s ({e!r}); "
                         f"re-enumerating the port, loading again")
          # --force: a brown-out makes the dock read as "no cable" on extcon, and the helper
          # skips by default when it sees neither a device nor a cable -- which is exactly the
          # state we are trying to recover from here.
          if allow_reenum and usb_reenumerate(timeout=12.0, force=True):
            continue
          raise
    except BaseException as e:  # ExceptionGroup included; the small model must still start
      slot["err"] = e
      # Report BEFORE logging: cloudlog's traceback formatting and tinygrad's teardown both
      # touch the dead link and can block for tens of seconds, which is what made the old
      # join() sit out the whole BIG_MODEL_TIMEOUT.
      slot["done"].set()
      cloudlog.exception("chestnut load failed")
      return
    slot["model"] = m
    slot["done"].set()

  def _attempt(deadline: float):
    slot["model"], slot["err"] = None, None
    slot["done"].clear()
    threading.Thread(target=_load, daemon=True).start()
    # Return as soon as the loader reports a result. The old code joined for the full timeout,
    # which on a dead link meant waiting out a thread stuck in tinygrad's teardown.
    while not slot["done"].is_set() and time.monotonic() < deadline:
      time.sleep(0.05)
    return slot["model"], slot["err"]

  st = time.monotonic()
  _egpu_diag("load_start", timeout=timeout)
  model, err = _attempt(st + timeout)
  if model is None and err is not None and not _egpu_link_dead(err):
    # A crank can brown the dock out without killing the link, and that one is worth retrying.
    cloudlog.error(f"egpu: big model load failed ({err!r}) after {time.monotonic() - st:.1f}s, "
                   f"retrying once in-process")
    _egpu_diag("load_fail", err=repr(err), elapsed=round(time.monotonic() - st, 1),
               link_dead=False, retry=True)
    time.sleep(_EGPU_RETRY_GAP_S)
    model, err = _attempt(time.monotonic() + timeout)
  if model is None:
    dead = _egpu_link_dead(err)
    reason = 'link dead' if dead else ('loader busy' if err is None else 'load failed')
    cloudlog.error(f"egpu: no big model this drive after {time.monotonic() - st:.1f}s "
                   f"({reason}): {err!r}; small model takes over, no onroad cycle")
    _egpu_diag("load_fail", err=repr(err), elapsed=round(time.monotonic() - st, 1),
               link_dead=dead, retry=False)
    if err is None:
      # [EGPU_REENUMLOAD_20261212] The loader never reported back, so tinygrad is wedged on the
      # link and this drive is lost either way. Kick off a re-enumeration in the background so the
      # card is back on the bus for the next ignition instead of staying dark until the dock is
      # physically unplugged. Async: modelV2 has to start now.
      cloudlog.warning("egpu: loader wedged, re-enumerating in the background for the next boot")
      usb_reenumerate_async(timeout=10.0)
  else:
    _egpu_diag("load_ok", elapsed=round(time.monotonic() - st, 1))
  return model


def main(demo=False):
  cloudlog.warning("modeld init")

  cloudlog.bind(daemon=PROCESS_NAME)
  setproctitle(PROCESS_NAME)

  # [EGPU_REENUM_20261211] A link that died mid-drive leaves the card off the bus, so the next
  # ignition used to fall straight through to the small model without even trying: on 2026-12-11
  # the 04:40 drive ran entirely on the small model while the dock was still plugged in.  When a
  # big model is configured and the cable is detected but the device is not enumerated, make one
  # re-enumeration attempt before deciding.  `cable_connected()` gates it so an unplugged dock
  # costs nothing -- with no CC termination there is no device to find and the helper would only
  # burn its timeout.
  big_pkl = _find_driving_pkl(get_active_bundle(chestnut=True))
  if big_pkl is not None and cable_connected() and not chestnut_present():
    cloudlog.warning("egpu: cable present but chestnut is not on the bus, trying one re-enumerate")
    usb_reenumerate(timeout=12.0)
  CHESTNUT = big_pkl is not None and (chestnut_present() or cable_connected())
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
    params.put_bool("ChestnutActive", model is not None)

  small_model = ModelState(cam_w=cam_w, cam_h=cam_h, chestnut=False) if model is None or CHESTNUT else None
  if model is None:
    model = small_model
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

  # [EGPU_TELEMETRY_20261208] Only the process that owns the USB GPU can read the SMU metrics table,
  # so the sidebar's power/temperature line is fed from here instead of from the UI.
  egpu_sampler = Sampler("AMD") if (CHESTNUT and model.chestnut) else None

  # [EGPU_RECOVER_20261208] the big model kept around after a fallback so it can be switched back to
  big_model = model if model.chestnut else None
  big_frames = 0
  big_start = time.monotonic()
  egpu_resets_left = EGPU_RESETS_PER_DRIVE
  big_retry_pending = False
  big_retry_at = 0.0
  # [EGPU_BG_20261213] the revival in flight, if any. While it runs it owns the AMD device.
  recovery: _EgpuRecovery | None = None
  slow_frames = 0
  slow_log_at = 0.0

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

    # [EGPU_BG_20261213] The whole revival -- register reset, re-enumeration, rebuild -- runs on a
    # worker thread now.  Every step is a pile of transfers over the link that just died, so each one
    # waits out its own timeout: 39-43 s for the reset and 36 s for the rebuild.  Run inline (which
    # is what this block used to do, "at a standstill") that is a modelV2 outage, and selfdrived
    # reads a modelV2 outage as modeld lagging: on 2026-12-13 three doomed attempts cost ~3 min in
    # which the car would not engage.  Off the loop the small model keeps publishing and the swap
    # happens between two frames.
    recovered = None
    how = ''
    if recovery is not None and not recovery.busy:
      how = recovery.result
      if how == 'reset':
        recovered = big_model
      elif how == 'reenum':
        recovered = recovery.model
      if recovered is None:
        if recovery.link_dead:
          # [EGPU_ONESHOT_20261213] A link that is already gone never came back in-drive (0 for 7),
          # and every attempt costs a standstill. One try, then let the drive go.
          egpu_resets_left = 0
        big_retry_at = time.monotonic() + EGPU_RETRY_GAP
        big_retry_pending = egpu_resets_left > 0
      recovery = None
    if recovery is None and big_retry_pending and v_ego < EGPU_STANDSTILL_V and time.monotonic() >= big_retry_at:
      big_retry_pending = False
      egpu_resets_left -= 1
      recovery = _EgpuRecovery(cam_w, cam_h, timeout=EGPU_REENUM_TIMEOUT)
      recovery.start()
      cloudlog.warning(f"egpu: revival started in the background ({egpu_resets_left} resets left)")

    if recovered is not None:
      model = recovered
      big_model = recovered
      big_frames = 0
      big_start = time.monotonic()
      run_count = 0
      if chestnut_state is not None:
        chestnut_state.big = True
      if how == 'reenum':
        egpu_sampler = Sampler("AMD")   # the old handle died with the old enumeration
      params.put_bool("ChestnutActive", True)
      cloudlog.warning(f"egpu: big model is back after {how} ({egpu_resets_left} resets left)")

    mt1 = time.perf_counter()
    try:
      send_chestnut = (chestnut_state is not None and
                       run_count % round(model.constants.MODEL_FREQ / SERVICE_LIST['chestnutGpuState'].frequency) == 0)
      model_output = model.run(bufs, transforms, inputs, chestnut_state.send if send_chestnut else None)
    except Exception as e:
      if not model.chestnut:
        raise
      cloudlog.exception("big model failed, fall back to small")
      log_egpu_death(egpu_sampler, big_frames, time.monotonic() - big_start, e)
      params.put_bool("ChestnutActive", False)
      assert small_model is not None
      model = small_model
      if chestnut_state is not None:
        chestnut_state.big = False
      run_count = 0
      model_output = None
      # [EGPU_ONESHOT_20261213] A sticky link timeout is not something a reset can fix -- the reset
      # is itself a pile of register writes over that link.  Keep one attempt per drive for it and
      # leave the full budget for a soft failure, which a brown-out or a crank can actually cause.
      if _egpu_sticky_timeout(e):
        egpu_resets_left = min(egpu_resets_left, EGPU_HARD_FAIL_ATTEMPTS)
      big_retry_at = time.monotonic() + EGPU_RETRY_GAP
      big_retry_pending = egpu_resets_left > 0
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

    # [EGPU_TELEMETRY_20261208] Sampled on this thread, right after the run returned: a second
    # thread poking the SMU would race tinygrad's own USB transfers. Self rate-limited to 5 s.
    # [EGPU_BG_20261213] And never while the recovery worker owns the device.
    if egpu_sampler is not None and model.chestnut and recovery is None:
      try:
        egpu_sampler.sample()
      except Exception:
        cloudlog.exception("egpu telemetry failed, disabling for this drive")
        egpu_sampler = None

    if model_output is not None:
      modelv2_send = messaging.new_message('modelV2')
      drivingdata_send = messaging.new_message('drivingModelData')
      posenet_send = messaging.new_message('cameraOdometry')
      mdv2sp_send = messaging.new_message('modelDataV2SP')

      if not sm['carControl'].latActive:
        prev_action.desiredCurvature = sm['controlsState'].curvature
      blendful_active = desire == log.Desire.none and DH.lane_change_state == log.LaneChangeState.off
      action = model.get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego,
                                           partial(blendful.update, model_output, v_ego, blendful_active, enabled=blendful_enabled))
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
      try:
        DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob, left_edge, right_edge,
                  auto_lane_change_direction=_ao_aa.direction,
                  auto_confirm_delay_sec=_ao_aa.confirm_delay_sec,
                  auto_voice_confirmed=_ao_voice_confirmed)
      except Exception:
        cloudlog.exception('auto lane change injection failed')
        DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob, left_edge, right_edge)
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
