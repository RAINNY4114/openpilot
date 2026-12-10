import sys
import time
from pathlib import Path

from openpilot.common.hardware import AGNOS
from openpilot.common.hardware.usb import CHESTNUT_USB_PRODUCT, USB_DEVICES_PATH, is_chestnut_usb_id

MODELS_DIR = Path(__file__).resolve().parent / 'models'


def modeld_pkl_path(chestnut: bool):
  prefix = 'big_' if chestnut else ''
  return MODELS_DIR / f'{prefix}driving_tinygrad.pkl'

def load_oob(path, chestnut=False):
  from tinygrad import Context
  device = 'USB+AMD:LLVM' if chestnut else 'QCOM' if AGNOS else 'METAL' if sys.platform == 'darwin' else 'CPU:LLVM'
  with Context(DEV=device):
    from tinygrad_repo.examples.openpilot.helpers import load_pickle
    return load_pickle(path, out_of_band=True)

def chestnut_present() -> bool:
  for d in USB_DEVICES_PATH.glob("*"):
    try:
      usb_id = (int((d / "idVendor").read_text(), 16), int((d / "idProduct").read_text(), 16))
      product = (d / "product").read_text().strip()
      if is_chestnut_usb_id(*usb_id) and product == CHESTNUT_USB_PRODUCT:
        return True
    except Exception:
      pass
  return False

def wait_for_chestnut(timeout: float = 10.) -> None:
  # the cable is detected before chestnut enumerates
  st = time.monotonic()
  while not chestnut_present():
    if time.monotonic() - st > timeout:
      raise TimeoutError("chestnut did not enumerate")
    time.sleep(0.1)

def _is_real_pkl(path: Path) -> bool:
  """A real artifact, not a git LFS pointer: those are ~130 bytes of text and would blow up in
  pickle.load with a very confusing error. stat() also covers is_file() and a file that vanishes."""
  try:
    return path.stat().st_size > 1024
  except OSError:
    return False

# modeld_v2 loads the big model from its own warp bundle, stock modeld from MODELS_DIR. A setup
# counts as compiled when EITHER slot holds a real file. This tree keeps the stock big pkls as
# LFS pointers (the partial clone has no git-lfs), so testing only MODELS_DIR reported UNCOMPILED
# forever -- and ui_state's state machine returns UNCOMPILED before it ever looks at
# ChestnutLoading/ChestnutActive, so a working chestnut could never show LOADING / FAILED / ACTIVE.
_V2_MODELS_DIR = MODELS_DIR.parents[2] / 'sunnypilot' / 'modeld_v2' / 'models'
_BIG_WARPS = ('1344x760', '1928x1208')

def chestnut_compiled() -> bool:
  if _is_real_pkl(modeld_pkl_path(chestnut=True)) and all(
      _is_real_pkl(MODELS_DIR / f'big_driving_warp_{size}_tinygrad.pkl') for size in _BIG_WARPS):
    return True
  return all(_is_real_pkl(_V2_MODELS_DIR / f'big_driving_warp_{size}_tinygrad.pkl') for size in _BIG_WARPS)
