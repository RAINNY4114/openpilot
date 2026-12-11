#!/bin/bash
# [EGPU_REENUM_20261211] Re-enumerate the chestnut's USB port.
#
# `reset_egpu()` in modeld writes PCIe registers *over* the USB link, so it can only work while the
# card is still enumerated.  After a bulk timeout the card frequently drops off the bus entirely and
# every register write then waits out its own timeout -- that is why all three revival attempts on
# 2026-12-11 00:57/01:02/01:04 failed.  The only move left at that point is to make the host
# controller re-discover the device, which needs root.
#
# Scope is hard-limited to the second dwc3 (a600000.ssusb -> xhci-hcd.1.auto -> usb3/usb4).  The
# first one (a800000) carries the LTE modem; touching it would kill the uplink.
#
# Exit codes: 0 = chestnut back on the bus, 1 = still gone, 2 = skipped (nothing to do).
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
  if wait_for_node 3; then fix_perms; log "back after device re-authorise"; exit 0; fi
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
    if wait_for_node 3; then fix_perms; log "back after hub re-authorise"; exit 0; fi
  done
fi

# --- 3. hard: rebind the controller (chestnut controller only) --------------
if [ -w /sys/bus/platform/drivers/xhci-hcd/unbind ]; then
  if echo "$CTRL" >/sys/bus/platform/drivers/xhci-hcd/unbind 2>/dev/null; then
    log "unbound $CTRL"
    sleep 1.5
    if echo "$CTRL" >/sys/bus/platform/drivers/xhci-hcd/bind 2>/dev/null; then
      log "bound $CTRL"
    else
      log "rebind of $CTRL failed"
    fi
    [ -w "$MODE" ] && echo host >"$MODE" 2>/dev/null
    # With nothing attached the odds of a rebind conjuring the device are low, so cap the wait:
    # the caller is the model loop and every second spent here is a second of no modelV2.
    budget=$(remain)
    if [ "$have_node" = 0 ] && [ "$have_cable" = 0 ] && [ "$budget" -gt 6 ]; then
      budget=6
    fi
    if wait_for_node "$budget"; then fix_perms; log "back after controller rebind"; exit 0; fi
  fi
fi

log "failed: chestnut did not come back within ${TIMEOUT}s"
exit 1
