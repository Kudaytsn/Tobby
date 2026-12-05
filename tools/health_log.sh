#!/usr/bin/env bash
# Logs the Pi's health every 2 s to ~/health.log so we can see WHY the hotspot drops.
# Started automatically (in the background) by ros.sh setup / dog. By hand:
#     nohup bash ~/doggy_ws/tools/health_log.sh >/dev/null 2>&1 &
# After a drop, reconnect and run:
#     tail -15 ~/health.log; uptime
#
# Columns: time | uptime s | 5V input (Pi 5 PMIC) | throttled flags | temp | load | wlan0 state
#   throttled: 0x0 = fine. Bit 0x1 / 0x10000 = under-voltage now / since boot,
#              0x4 / 0x40000 = throttled. Uptime going back to small = it rebooted.

LOG=~/health.log
exec 9>/tmp/health_log.lock                       # only one copy at a time
flock -n 9 || { echo "health_log already running"; exit 0; }
echo "=== start $(date '+%F %T') (boot $(uptime -s)) ===" >> "$LOG"
while true; do
  [ "$(stat -c %s "$LOG" 2>/dev/null || echo 0)" -gt 2000000 ] && mv "$LOG" "$LOG.old"
  up=$(cut -d' ' -f1 /proc/uptime)
  v5=$(vcgencmd pmic_read_adc EXT5V_V 2>/dev/null | grep -o '[0-9.]*V' | head -1)
  thr=$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)
  temp=$(vcgencmd measure_temp 2>/dev/null | cut -d= -f2)
  load=$(cut -d' ' -f1-3 /proc/loadavg)
  wifi=$(cat /sys/class/net/wlan0/operstate 2>/dev/null)
  echo "$(date '+%T') up=${up%.*}s 5V=${v5:-?} thr=${thr:-?} temp=${temp:-?} load=$load wlan0=$wifi" >> "$LOG"
  sync -f "$LOG" 2>/dev/null
  sleep 2
done
