#!/bin/bash
# [EGPU_REENUM_20261211] Re-enumerate the chestnut's USB port.
#
# `reset_egpu()` in modeld writes PCIe registers *over* the USB link, so it can only work while the
# card is still enumerated.  After a bulk timeout the card frequently drops off the bus entirely and
# every register write then waits out its own timeout -- that is why all three revival attempts on
# 2026-12-11 00:57/01:02/01:04 failed.  The only move left at that point is to make the host
# controller re-discover the device, which needs root.
#
# [EGPU_PROBE_20261213] A node in sysfs is not proof of a working card.  On 2026-12-13 the chestnut
# stayed enumerated for two whole drives (chestnutPresent true on all 58 segments) while every
# control and bulk transfer timed out.  The old success test -- "is there a node with the chestnut
# vendor id" -- was already true before recovery started, so all seven calls that day reported
# "back after device re-authorise" after stage 1 and never escalated; the hub bounce and the
# controller rebind (the only step that drops VBUS) never ran, and the card stayed dead until the
# dock was physically unplugged.  Success is now a control read that actually returns a byte.
#
# Scope is hard-limited to the second dwc3 (a600000.ssusb -> xhci-hcd.1.auto -> usb3/usb4).  The
# first one (a800000) carries the LTE modem; touching it would kill the uplink.
#
# Exit codes: 0 = chestnut answers a control transfer, 1 = still dead, 2 = skipped (nothing to do).
set -u

SELF="$(readlink -f "$0")"
LOG=/data/egpu_usb_reenum.log
TIMEOUT=20
FORCE=0

while [ $# -gt 0 ]; do
  case "$1" in
    --timeout) TIMEOUT="${2:-20}"; shift 2 ;;
    --force)   FORCE=1; shift ;;
    *) shift ;;
  esac
done

if [ "$(id -u)" -ne 0 ]; then
  if [ "$FORCE" = 1 ]; then
    exec sudo -n "$SELF" --timeout "$TIMEOUT" --force
  else
    exec sudo -n "$SELF" --timeout "$TIMEOUT"
  fi
fi

log() { echo "$(date -u +%FT%TZ) $*" >>"$LOG"; }

CTRL=xhci-hcd.1.auto
MODE=/sys/bus/platform/devices/a600000.ssusb/mode
HUBS="/sys/bus/usb/devices/usb4 /sys/bus/usb/devices/usb3"
PROBE_PY=/usr/local/venv/bin/python3

DEADLINE=$(( $(date +%s) + TIMEOUT ))
remain() {
  local r=$(( DEADLINE - $(date +%s) ))
  [ "$r" -lt 1 ] && r=1
  echo "$r"
}

find_node() {
  local d v
  for d in /sys/bus/usb/devices/*; do
    [ -r "$d/idVendor" ] || continue
    v=$(cat "$d/idVendor" 2>/dev/null)
    case "$v" in
      3801|add1) echo "$d"; return 0 ;;
    esac
  done
  return 1
}

cable_present() {
  local s
  for s in /sys/class/extcon/*/state; do
    [ -r "$s" ] || continue
    grep -q '^USB=1' "$s" 2>/dev/null && return 0
  done
  return 1
}

wait_for_node() {
  local budget=$1 end
  end=$(( $(date +%s) + budget ))
  while [ "$(date +%s)" -lt "$end" ]; do
    find_node >/dev/null && return 0
    sleep 0.5
  done
  return 1
}

# --- liveness probe: 0 = answers, 1 = enumerated but dead, 2 = cannot probe ---------------
# A 1 s control read of the LTSSM register.  `chestnut_present()` and find_node() only prove the
# kernel kept the descriptors; this proves the link can carry traffic.
probe_alive() {
  [ -x "$PROBE_PY" ] || return 2
  "$PROBE_PY" - <<'PY' >/dev/null 2>&1
import sys
sys.path.insert(0, "/data/openpilot")
try:
    from openpilot.common.hardware.usb import chestnut_probe
except Exception:
    sys.exit(2)
sys.exit(0 if chestnut_probe() == 'alive' else 1)
PY
}

wait_alive() {
  local budget=$1 end rc=1
  end=$(( $(date +%s) + budget ))
  while :; do
    probe_alive; rc=$?
    [ "$rc" -eq 0 ] && return 0
    if [ "$rc" -eq 2 ]; then
      # Probe unavailable (no venv, import broken): fall back to the descriptor test so a broken
      # helper can never make recovery impossible -- but say so, because that test is exactly the
      # one that lied on 2026-12-13.
      log "probe unavailable, falling back to node presence"
      wait_for_node "$budget" && return 0
      return 1
    fi
    [ "$(date +%s)" -ge "$end" ] && return 1
    sleep 0.5
  done
}

fix_perms() {
  local d b n
  d=$(find_node) || return 0
  b=$(cat "$d/busnum" 2>/dev/null)
  n=$(cat "$d/devnum" 2>/dev/null)
  [ -n "$b" ] && [ -n "$n" ] || return 0
  chmod 666 "$(printf '/dev/bus/usb/%03d/%03d' "$b" "$n")" 2>/dev/null
}

# --- 0. host mode: with mode=none bus 3/4 never register and nothing can enumerate
if [ -w "$MODE" ] && [ "$(cat "$MODE" 2>/dev/null)" != host ]; then
  echo host >"$MODE" 2>/dev/null && log "mode -> host"
fi

# Already answering: nothing to do, and bouncing a working card would only add risk.
if probe_alive; then
  log "skip: link already answers a control transfer"
  exit 0
fi

have_node=0
find_node >/dev/null && have_node=1
have_cable=0
cable_present && have_cable=1

# Nothing is plugged in: re-enumerating a port with no device on it is pure delay.  --force exists
# because a powered-down dock also reads as "no cable", and that is exactly the case we may want to
# poke at.
if [ "$have_node" = 0 ] && [ "$FORCE" != 1 ] && [ "$have_cable" = 0 ]; then
  log "skip: no chestnut node and no cable (extcon USB=0); use --force to override"
  exit 2
fi

log "start (node=$have_node cable=$have_cable force=$FORCE timeout=$TIMEOUT)"

# --- 1. soft: de-authorise / re-authorise the device itself -----------------
# Only meaningful when a device is actually enumerated; there is nothing to toggle otherwise.
if [ "$have_node" = 1 ]; then
  d=$(find_node)
  if [ -w "$d/authorized" ]; then
    echo 0 >"$d/authorized" 2>/dev/null && sleep 0.3 && echo 1 >"$d/authorized" 2>/dev/null \
      && log "authorized 0->1 on $d"
  fi
  if wait_alive 5; then fix_perms; log "alive after device re-authorise"; exit 0; fi
  log "still dead after device re-authorise"
fi

# --- 2. medium: bounce the root hubs of the chestnut controller -------------
# Bouncing a root hub drops everything below it; on usb3/usb4 that is the chestnut only.  With no
# device and no cable there is nothing below the hub to drop, so this stage would just burn its
# wait budget -- skip straight to the controller rebind, which is the only move that can bring a
# dead port back.
if [ "$have_node" = 1 ] || [ "$have_cable" = 1 ]; then
  for hub in $HUBS; do
    [ -w "$hub/authorized" ] || continue
    echo 0 >"$hub/authorized" 2>/dev/null
    sleep 0.3
    echo 1 >"$hub/authorized" 2>/dev/null
    log "authorized 0->1 on $hub"
    sleep 0.7
    if wait_alive 4; then fix_perms; log "alive after hub re-authorise ($hub)"; exit 0; fi
    log "still dead after hub re-authorise ($hub)"
  done
fi

# --- 3. hard: rebind the controller (chestnut controller only) --------------
# This is the only stage that takes the port's VBUS down, which is what a hung card needs: on
# 2026-12-13 the device survived a full reboot still enumerated and still unresponsive, so a
# descriptor-level poke could never have fixed it.
if [ -w /sys/bus/platform/drivers/xhci-hcd/unbind ]; then
  if echo "$CTRL" >/sys/bus/platform/drivers/xhci-hcd/unbind 2>/dev/null; then
    log "unbound $CTRL"
    # [EGPU_REBIND_20261216] On 2026-12-15 every controller rebind failed because the
    # script tried to bind before restoring mode=host and threw away the kernel error.
    # Put the controller back in host mode first, then retry the bind and keep the error
    # in the log so a failed recovery is diagnosable without a serial console.
    [ -w "$MODE" ] && echo host >"$MODE" 2>/dev/null && log "mode -> host before rebind"
    sleep 1.5
    bound=0
    for attempt in 1 2 3; do
      bind_err=$(echo "$CTRL" >/sys/bus/platform/drivers/xhci-hcd/bind 2>&1)
      bind_rc=$?
      if [ "$bind_rc" -eq 0 ]; then
        bound=1
        log "bound $CTRL (attempt $attempt)"
        break
      fi
      log "rebind attempt $attempt failed rc=$bind_rc: ${bind_err:-no output}"
      [ -w "$MODE" ] && echo host >"$MODE" 2>/dev/null
      sleep 1
    done
    if [ "$bound" != 1 ]; then
      log "rebind of $CTRL failed after 3 attempts"
    fi
    # With nothing attached the odds of a rebind conjuring the device are low, so cap the wait:
    # the caller is the model loop and every second spent here is a second of no modelV2.
    budget=$(remain)
    if [ "$have_node" = 0 ] && [ "$have_cable" = 0 ] && [ "$budget" -gt 6 ]; then
      budget=6
    fi
    if wait_alive "$budget"; then fix_perms; log "alive after controller rebind"; exit 0; fi
    log "still dead after controller rebind"
  else
    log "unbind of $CTRL failed"
  fi
fi

log "failed: chestnut did not answer within ${TIMEOUT}s"
exit 1
