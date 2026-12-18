#!/bin/bash
set -u

SELF="$(readlink -f "$0")"
PIDFILE=/data/egpu_usb_perm.pid
LOG=/data/egpu_usb_perm.log

if [ "$(id -u)" -ne 0 ]; then
  exec sudo -n "$SELF" "$@"
fi

if [ -f "$PIDFILE" ]; then
  OLD=$(cat "$PIDFILE" 2>/dev/null || echo 0)
  # [EGPU_PERM_PIDFIX_20261216] kill -0 alone treats a reused PID as a live
  # daemon: after the 06:00 UTC restart pid 969 belonged to an unrelated
  # process, so every launch_env start exited "already running" and nothing
  # restored mode=host.  Require the PID to actually be this script.
  if [ -n "$OLD" ] && [ "$OLD" != "$$" ] && [ -r "/proc/$OLD/cmdline" ] &&      tr '\0' ' ' < "/proc/$OLD/cmdline" 2>/dev/null | grep -q 'egpu_usb_perm'; then
    echo "$(date -u +%FT%TZ) already running pid=$OLD, exit" >>"$LOG"
    exit 0
  fi
fi
echo $$ >"$PIDFILE"
trap 'rm -f "$PIDFILE"' EXIT INT TERM

echo "$(date -u +%FT%TZ) egpu_usb_perm start pid=$$" >>"$LOG"

# FORD_CLOCK_RESTORE_20261204: rootfs is read-only and there is no battery-backed RTC, so a cold boot
# starts before system_time_valid()'s min_date and token generation fails.
# Restore the last known wall time (monotonic guard: only move forward, < 30 days).
TIME_FILE=/data/last_known_time
if [ -f "$TIME_FILE" ]; then
  saved=$(cat "$TIME_FILE" 2>/dev/null || echo "")
  now=$(date +%s)
  case "$saved" in
    ''|*[!0-9]*) ;;
    *)
      if [ "$saved" -gt "$now" ] && [ $((saved - now)) -lt 31536000 ]; then
        if date -s "@$saved" >/dev/null 2>&1; then
          echo "$(date -u +%FT%TZ) restored clock from $saved ($((saved - now))s ahead)" >>"$LOG"
        fi
      fi
      ;;
  esac
fi

tick=0
while true; do
  # FORD_CHESTNUT_USB_MODE_20261204: AGNOS 20.6 leaves the second dwc3 in mode=none, so bus 3/4
  # never register and the chestnut never enumerates (UI stuck on eGPU).
  MODE_NODE=/sys/bus/platform/devices/a600000.ssusb/mode
  if [ -w "$MODE_NODE" ]; then
    m=$(cat "$MODE_NODE" 2>/dev/null)
    if [ "$m" != "host" ]; then
      echo host >"$MODE_NODE" 2>/dev/null && \
        echo "$(date -u +%FT%TZ) set a600000.ssusb mode=$m -> host" >>"$LOG"
    fi
  fi
  for d in /sys/bus/usb/devices/*; do
    [ -r "$d/idVendor" ] || continue
    v=$(cat "$d/idVendor" 2>/dev/null)
    [ "$v" = "3801" ] || [ "$v" = "add1" ] || continue
    b=$(cat "$d/busnum" 2>/dev/null)
    n=$(cat "$d/devnum" 2>/dev/null)
    [ -n "$b" ] && [ -n "$n" ] || continue
    node=$(printf "/dev/bus/usb/%03d/%03d" "$b" "$n")
    if [ -e "$node" ]; then
      cur=$(stat -c '%a' "$node" 2>/dev/null)
      if [ "$cur" != "666" ]; then
        chmod 666 "$node" 2>/dev/null && \
          echo "$(date -u +%FT%TZ) chmod 666 $node (was $cur) speed=$(cat "$d/speed" 2>/dev/null)" >>"$LOG"
      fi
    fi
  done
  tick=$((tick + 1))
  if [ $((tick % 40)) -eq 0 ]; then
    date +%s > "$TIME_FILE" 2>/dev/null || true
  fi
  sleep 0.5
done
