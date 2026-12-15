#!/bin/bash
# lidar_status.sh - one-shot check of the left/right lidar link.
# Run it while the car is powered (vehicle WiFi CAR-zhuory must be broadcasting).

PY=/usr/local/venv/bin/python3
D=/data/openpilot/system

echo "=== 1. current wifi ==="
nmcli -t -f NAME,TYPE connection show --active 2>/dev/null | grep ':802-11-wireless$'
echo "ssid: $(iwgetid -r 2>/dev/null)"
echo "ip  : $(ip -4 -o addr show wlan0 2>/dev/null | awk '{print $4}')"

echo
echo "=== 2. vehicle hotspot visible? ==="
if nmcli -t -f SSID,SIGNAL dev wifi list 2>/dev/null | grep -i 'CAR-zhuory'; then
  echo "(visible)"
else
  echo "NOT visible - car is off, or out of range"
fi

echo
echo "=== 3. amapNavi blind bits (3 s) ==="
$PY $D/lidar_live.py 2>&1 | tail -8

echo
echo "=== 4. UDP 4211 traffic (15 s) ==="
sudo -n $PY $D/lidar_sniff.py 15 2>&1 | tail -12

echo
echo "=== 5. switch daemon log ==="
tail -6 /data/media/0/car_wifi.log 2>/dev/null || echo "(no log yet)"
