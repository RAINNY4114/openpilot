#!/usr/bin/env python3
"""Record amapNavi blind-spot bits to CSV.

loggerd cannot log amapNavi because cereal/services.h was generated before the
topic was added, so this recorder subscribes to the live msgq instead.

Bit layout (see openpilot/carrot/amap_navi.py):
  leftBlind  = bit3 left_lane | bit2 left_blind | bit1 lidar_car_lblind | bit0 lidar_lblind
  rightBlind = bit3 right_lane | bit2 right_blind | bit1 lidar_car_rblind | bit0 lidar_rblind

bit0 is the left/right lidar detection flag. If it never goes to 1 during a
drive, the lidars are not feeding amap_navi.

Output: /data/media/0/amap_navi_blind.csv (rotates to .1 at 2 MB)
Writes at most 1 Hz, but immediately on any bit change. Only writes while the
car has moved recently, so a parked device does not fill the disk.
"""

import os
import sys
import time

sys.path.insert(0, "/data/openpilot")

# [PRIVDROP] This script is started by a root systemd unit. msgq segment files are
# created by whoever opens them first, so as root it would create
# /dev/shm/msgq_carState owned by root:root -- and the UI (running as `comma`)
# then fails with "Messaging failure with carState: Permission denied" at import,
# crash-looping and leaving the device stuck on the comma boot logo.
# Drop to `comma` before touching any msgq endpoint.
if os.geteuid() == 0:
    try:
        os.setgroups([])
        os.setgid(1000)
        os.setuid(1000)
    except Exception:
        pass
import openpilot.cereal.messaging as messaging

OUT = "/data/media/0/amap_navi_blind.csv"
MAX_BYTES = 2 * 1024 * 1024
MIN_INTERVAL = 1.0
MOVE_WINDOW = 300.0
MOVE_VEGO = 0.5
FORCE = os.environ.get("AMAP_REC_FORCE") == "1"

HEADER = (
  "t_wall,t_mono,v_ego,left_blind,right_blind,"
  "L_lidar,L_lidar_car,L_car,L_lane,"
  "R_lidar,R_lidar_car,R_car,R_lane,nav_valid\n"
)

_fh = None


def close_fh():
  global _fh
  if _fh is not None:
    try:
      _fh.close()
    except Exception:
      pass
    _fh = None


def maybe_rotate():
  if not os.path.exists(OUT):
    return
  try:
    if os.path.getsize(OUT) > MAX_BYTES:
      close_fh()
      os.replace(OUT, OUT + ".1")
  except Exception:
    pass


def get_fh():
  global _fh
  if _fh is not None:
    return _fh
  is_new = not os.path.exists(OUT) or os.path.getsize(OUT) == 0
  _fh = open(OUT, "a", buffering=1)
  if is_new:
    _fh.write(HEADER)
  return _fh


def main():
  sm = messaging.SubMaster(["amapNavi", "carState"])
  last_write = 0.0
  last_bits = None
  last_moving = 0.0

  while True:
    sm.update(200)

    if not sm.updated["amapNavi"]:
      continue

    n = sm["amapNavi"]
    lb = int(n.leftBlind)
    rb = int(n.rightBlind)
    bits = (lb, rb)
    now = time.time()

    try:
      mono = int(sm.logMonoTime["amapNavi"])
    except Exception:
      mono = 0

    v_ego = 0.0
    if sm.seen["carState"]:
      try:
        v_ego = float(sm["carState"].vEgo)
      except Exception:
        v_ego = 0.0
    if abs(v_ego) > MOVE_VEGO:
      last_moving = now

    if not FORCE and now - last_moving > MOVE_WINDOW:
      continue

    changed = bits != last_bits
    if not changed and (now - last_write) < MIN_INTERVAL:
      continue

    try:
      maybe_rotate()
      fh = get_fh()
      fh.write(
        "%.3f,%d,%.2f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n" % (
          now, mono, v_ego, lb, rb,
          lb & 1, (lb >> 1) & 1, (lb >> 2) & 1, (lb >> 3) & 1,
          rb & 1, (rb >> 1) & 1, (rb >> 2) & 1, (rb >> 3) & 1,
          1 if n.navValid else 0,
        )
      )
      last_write = now
      last_bits = bits
    except Exception:
      close_fh()


if __name__ == "__main__":
  try:
    main()
  except KeyboardInterrupt:
    close_fh()
