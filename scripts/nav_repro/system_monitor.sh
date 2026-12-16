#!/usr/bin/env bash
# Append CPU / memory / IO / temperature samples while the car is running.
# Native deployment means the nav stack competes with everything else on the
# industrial PC; a CPU stall can delay NDT and look like a localization jump.
#
# Usage: system_monitor.sh <output.log> [interval_seconds]
set -u

OUT=${1:-"$HOME/nav_repro/system.log"}
INTERVAL=${2:-2}
LOG_INTERVAL=${LOG_INTERVAL:-30}
count=0

# Prefer the interface that reaches the 3D lidar; fall back to all interfaces.
LIDAR_IP=${LIDAR_IP:-192.168.100.201}
NET_IF=$(ip route get "$LIDAR_IP" 2>/dev/null | sed -n 's/.* dev \([^ ]*\).*/\1/p' | head -1)
[ -z "$NET_IF" ] && NET_IF=enp1s0

: > "$OUT"
while true; do
    timestamp=$(date '+%F %T')
    load=$(cut -d' ' -f1-3 /proc/loadavg)
    mem=$(free -m | awk '/^Mem:/{printf "%s/%sMB", $3, $2}')
    swap=$(free -m | awk '/^Swap:/{printf "%s/%sMB", $3, $2}')
    cpu_io=$(vmstat 1 2 | tail -1 | awk '{printf "r=%s b=%s si=%s so=%s us=%s sy=%s id=%s wa=%s", $1, $2, $7, $8, $13, $14, $15, $16}')
    temps=$(for f in /sys/class/thermal/thermal_zone*/temp; do
        [ -r "$f" ] && printf '%s ' "$(cat "$f")"
    done)
    top=$(ps -eo pcpu,pmem,comm,args --sort=-pcpu 2>/dev/null | awk 'NR>1 && NR<=9 {printf "%s:%s%% ", $3, $1}')

    {
        printf '%s | load=%s | mem=%s swap=%s | %s | temp=%s | top=%s\n' \
            "$timestamp" "$load" "$mem" "$swap" "$cpu_io" "$temps" "$top"
    } >> "$OUT"

    count=$((count + 1))
    if [ $((count % LOG_INTERVAL)) -eq 0 ]; then
        {
            printf '\n--- %s interface counters (%s) ---\n' "$timestamp" "$NET_IF"
            ip -s link show "$NET_IF" 2>/dev/null
            printf '\n'
        } >> "$OUT"
    fi

    sleep "$INTERVAL"
done
