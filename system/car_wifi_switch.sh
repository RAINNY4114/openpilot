#!/bin/bash
# car_wifi_switch.sh - keep the comma device on the vehicle hotspot while driving.
#
# The vehicle WiFi (CAR-zhuory) only broadcasts while the car is powered, and it is
# the network the left/right lidars use to reach amap_navi on UDP 4211. NetworkManager
# never leaves a healthy connection on its own, so the device would otherwise stay on
# the shop AP forever and never see the lidars.
#
# Behaviour:
#   * CAR-zhuory visible with decent signal AND onroad -> switch to it, remembering the
#     WiFi we were actually on
#   * CAR-zhuory gone, or the car went offroad        -> restore THAT remembered WiFi
#     (nothing is hardcoded; if it is unavailable, let NetworkManager autoconnect)
#   * any switch failure                              -> restore the remembered WiFi
#
# Install: /data/openpilot/system/car_wifi_switch.sh (chmod +x)
# Service: car-wifi-switch.service

CAR_SSID="CAR-zhuory"
CAR="sunnypilot connection $CAR_SSID"
LOG=/data/media/0/car_wifi.log
MAXLOG=2097152
MIN_SIGNAL=40
COOLDOWN=30
INTERVAL=5

# [DYNAMIC_FALLBACK] The WiFi we were on before switching to the car hotspot. Never a
# hardcoded SSID: whatever the device was actually connected to is what we go back to.
PREV=""

log() {
  echo "$(date -u +%Y-%m-%dT%H:%M:%SZ) $*" >> "$LOG"
  if [ -f "$LOG" ] && [ "$(stat -c %s "$LOG" 2>/dev/null || echo 0)" -gt "$MAXLOG" ]; then
    mv -f "$LOG" "$LOG.1" 2>/dev/null
  fi
}

current_wifi() {
  nmcli -t -f NAME,TYPE connection show --active 2>/dev/null \
    | grep ':802-11-wireless$' | head -1 | cut -d: -f1
}

car_signal() {
  nmcli -t -f SSID,SIGNAL dev wifi list 2>/dev/null \
    | awk -F: -v s="$CAR_SSID" '$1==s {print $2; exit}'
}

# [ONROAD_ONLY] CAR-zhuory is only used while driving.  IsOffroad is maintained by
# the manager: "1" = parked/offroad, "0" = onroad.  A missing or unreadable value is
# treated as offroad, so the device can never end up parked on the car hotspot with
# no internet.
onroad() {
  local v
  v=$(cat /data/params/d/IsOffroad 2>/dev/null)
  [ "$v" = "0" ]
}

# Go back to the WiFi we came from.  Falls through to NetworkManager's own choice if
# the remembered connection is gone (renamed, out of range, no longer saved).
restore_prev() {
  local target="$PREV"
  if [ -n "$target" ] && [ "$target" != "$CAR" ]; then
    if nmcli connection up "$target" >/dev/null 2>&1; then
      log "restored '$target'"
      PREV=""
      return 0
    fi
    log "could not restore '$target' -> letting NetworkManager autoconnect"
  else
    log "no remembered wifi -> letting NetworkManager autoconnect"
  fi
  nmcli device connect wlan0 >/dev/null 2>&1
  PREV=""
}

log "car_wifi_switch started (car='$CAR', fallback=dynamic)"
last_switch=0

while true; do
  now=$(date +%s)
  sig=$(car_signal)
  cur=$(current_wifi)

  if onroad && [ -n "$sig" ] && [ "$sig" -ge "$MIN_SIGNAL" ] 2>/dev/null; then
    if [ "$cur" != "$CAR" ] && [ $((now - last_switch)) -ge $COOLDOWN ]; then
      # remember the connection we are actually on, so we can return to it later
      if [ -n "$cur" ] && [ "$cur" != "$CAR" ]; then
        PREV="$cur"
      fi
      log "car hotspot visible (signal=$sig), current='$cur' -> switching"
      if nmcli connection up "$CAR" >/dev/null 2>&1; then
        sleep 3
        newip=$(ip -4 -o addr show wlan0 2>/dev/null | awk '{print $4}')
        if [ -n "$newip" ]; then
          log "switch ok, on car hotspot ip=$newip (will return to '$PREV')"
        else
          log "switched but got no IP, restoring"
          restore_prev
        fi
      else
        log "switch FAILED, restoring"
        restore_prev
      fi
      last_switch=$now
    fi
  else
    if [ "$cur" = "$CAR" ] && [ $((now - last_switch)) -ge $COOLDOWN ]; then
      log "car hotspot gone or offroad, restoring previous wifi"
      restore_prev
      last_switch=$now
    fi
  fi

  sleep $INTERVAL
done
