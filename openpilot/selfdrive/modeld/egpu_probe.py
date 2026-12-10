#!/usr/bin/env python3
"""Read an eGPU's temperature and power straight from the card's SMU metrics table.

Standalone probe: no dragonpilot/egpu stack, no manager, no modeld. It opens the USB eGPU the same
way tinygrad's USBIface does, waits for the PCIe link to reach L0, then asks the SMU for its metrics
table - the same two values the onroad badge shows as "31W 42°C".

Run it with the card plugged in:

    cd /data/openpilot && sudo PYTHONPATH=/data/openpilot/tinygrad_repo:/data/openpilot \
      /usr/local/venv/bin/python openpilot/selfdrive/modeld/egpu_probe.py

    --loop N      keep sampling N times (default 1), PERIOD seconds apart
    --period S    seconds between samples (default 5)
    --detail      dump the whole table: fan rpm/pwm, clocks, hotspot/mem/vr temps, board power
    --json        one JSON object per sample, for logging
    --power-limit W  SMU power cap tinygrad applies on open (default 100; the card is 150 W class)

Exit codes: 0 read something, 2 no dock on USB, 3 PCIe never reached L0, 4 device opened but the
SMU layout is not the known one, 5 open failed.

Note: opening the device resets it (mode1 reset) and takes tens of seconds while tinygrad loads PSP
and SMU firmware. Nothing else may hold the GPU while this runs - stop modeld first.
"""
import argparse
import json
import os
import sys
import time

# Must be set before tinygrad is imported: keep the default-device scan off the USB AMD GPU.
os.environ.setdefault("DEV", "QCOM")

USB_IDS = ((0xADD1, 0x0001), (0x3801, 0x0001), (0xADD1, 0x0002))
USB_DEVICES_PATH = "/sys/bus/usb/devices"

LTSSM_L0 = 0x78
LTSSM_ADDR = 0xB450
USBDEVFS_CONTROL = 0xC0185500


def _usb_devices():
  """(sysfs_dir, vid, pid, speed_mbps, node) for every eGPU dock on the bus"""
  import pathlib
  out = []
  try:
    dirs = list(pathlib.Path(USB_DEVICES_PATH).glob("*"))
  except OSError:
    return out
  for d in dirs:
    try:
      vid = int((d / "idVendor").read_text(), 16)
      pid = int((d / "idProduct").read_text(), 16)
    except (OSError, ValueError):
      continue
    if (vid, pid) not in USB_IDS:
      continue
    try:
      speed = float((d / "speed").read_text())
    except (OSError, ValueError):
      speed = None
    try:
      node = f"/dev/bus/usb/{int((d / 'busnum').read_text()):03d}/{int((d / 'devnum').read_text()):03d}"
    except (OSError, ValueError):
      node = None
    out.append((d, vid, pid, speed, node))
  return out


def pcie_ltssm(node: str, power_on: bool = True):
  """The LTSSM state byte (0x78 = L0, usable), or None when the dock cannot be asked"""
  import ctypes
  import fcntl

  class _Ctrl(ctypes.Structure):
    _fields_ = [("request_type", ctypes.c_uint8), ("request", ctypes.c_uint8),
                ("value", ctypes.c_uint16), ("index", ctypes.c_uint16),
                ("length", ctypes.c_uint16), ("timeout", ctypes.c_uint32),
                ("data", ctypes.c_void_p)]

  try:
    fd = os.open(node, os.O_RDWR)
  except OSError:
    return None
  try:
    if power_on:
      fcntl.ioctl(fd, USBDEVFS_CONTROL, _Ctrl(0x40, 0xF3, 1, 0, 0, 2000, None))
    buf = (ctypes.c_ubyte * 1)()
    fcntl.ioctl(fd, USBDEVFS_CONTROL, _Ctrl(0xC0, 0xE4, LTSSM_ADDR, 0, 1, 1000, ctypes.cast(buf, ctypes.c_void_p)))
    return int(buf[0])
  except OSError:
    return None
  finally:
    os.close(fd)


def wait_pcie_link(node: str, timeout: float):
  """(up, last LTSSM). Up only when L0 is actually read - a None read means still training."""
  deadline = time.monotonic() + timeout
  state = None
  while True:
    state = pcie_ltssm(node)
    if state == LTSSM_L0:
      return True, state
    if time.monotonic() >= deadline:
      return False, state
    time.sleep(1.0)


def open_device(device: str):
  """tinygrad device, and its AMD implementation object"""
  from tinygrad.device import Device
  dev = Device[device]
  return dev, dev.iface.dev_impl


def main() -> int:
  ap = argparse.ArgumentParser()
  ap.add_argument("--loop", type=int, default=1)
  ap.add_argument("--period", type=float, default=5.0)
  ap.add_argument("--detail", action="store_true")
  ap.add_argument("--json", action="store_true")
  ap.add_argument("--device", default="AMD")
  ap.add_argument("--power-limit", type=int, default=100)
  ap.add_argument("--pcie-wait", type=float, default=15.0)
  args = ap.parse_args()

  os.environ.setdefault("AM_POWER_LIMIT", str(args.power_limit))

  docks = _usb_devices()
  if not docks:
    print("未发现 eGPU 坞站。需要 USB ID 为 ADD1:0001 / 3801:0001 / ADD1:0002 的 ASM2464 坞站；")
    print("ASM2464 出厂 ROM 固件（174C:2464 / 174C:2463）能看到但打不开，要先刷固件。")
    return 2

  d, vid, pid, speed, node = docks[0]
  if not args.json:
    print(f"坞站: {vid:04X}:{pid:04X}  speed={speed} Mbps  node={node}")

  if node is None or not os.access(node, os.R_OK | os.W_OK):
    print(f"无权访问 {node}，用 sudo 运行")
    return 3

  up, state = wait_pcie_link(node, args.pcie_wait)
  if not args.json:
    print(f"PCIe LTSSM: {'L0' if up else f'未到 L0 (0x{state:02X})' if state is not None else '读不到'}")
  if not up:
    print("PCIe 链路未建立：坞站供电不足 / 12V 未上 / 卡没插好")
    return 3

  if not args.json:
    print("打开设备（tinygrad 要加载 PSP/SMU 固件，可能要几十秒）…", flush=True)
  t0 = time.monotonic()
  try:
    dev, adev = open_device(args.device)
  except Exception as e:
    print(f"打开 {args.device} 失败: {type(e).__name__}: {e}")
    return 5
  if not args.json:
    print(f"设备已打开，用时 {time.monotonic() - t0:.1f}s")

  smu = getattr(adev, "smu", None)
  smu_mod = getattr(smu, "smu_mod", None)
  modname = getattr(smu_mod, "__name__", "?").rsplit(".", 1)[-1]
  if not args.json:
    print(f"SMU 模块: {modname}")
  if not (modname == "smu_14_0_2" and hasattr(smu_mod, "SmuMetricsExternal_t")):
    print(f"SMU 布局未知（{modname}）：这个固件版本没有已知的 metrics 表布局，温度功率读不了")
    return 4

  sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
  sys.path.insert(0, "/data/openpilot")
  from egpu_telemetry import TABLE_SMU_METRICS, TEMPERATURE_EDGE, read, read_detail

  for i in range(max(1, args.loop)):
    if i:
      time.sleep(args.period)
    try:
      if args.detail:
        info = read_detail(adev)
        if info is None:
          print("表读回来越界，跳过")
          continue
        if args.json:
          print(json.dumps(info))
        else:
          print(f"  边缘 {info['edge']}°C  热点 {info['hot']}°C  显存 {info['mem']}°C  VR {info['vr']}°C")
          print(f"  插槽 {info['sock_w']}W  整板 {info['brd_w']}W  风扇 {info['fan_rpm']}rpm / pwm {info['fan_pwm']}")
          print(f"  核心 {info['gfx_clk']}MHz  显存 {info['mem_clk']}MHz  占用 {info['gfx_busy']}%")
      else:
        reading = read(adev)
        if reading is None:
          print("表读回来越界（table id 或 SMU 版本不对），跳过")
          continue
        temp, power = reading
        if args.json:
          print(json.dumps({"temp_c": round(temp), "power_w": round(power), "ts": round(time.time(), 3)}))
        else:
          print(f"  {round(power)}W {round(temp)}°C   (table {TABLE_SMU_METRICS}, edge idx {TEMPERATURE_EDGE})")
    except Exception as e:
      print(f"读取失败: {type(e).__name__}: {e}")
      return 5

  return 0


if __name__ == "__main__":
  sys.exit(main())
