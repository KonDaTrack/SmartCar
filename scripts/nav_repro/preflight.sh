#!/usr/bin/env bash
# Snapshot the native ROS 1 navigation stack before reproducing the stop.
#
# Usage: preflight.sh [output_dir]
#   EXTRA_SETUP=/path/to/workspace/devel/setup.bash  (if the stack is not on
#   the default ROS_PACKAGE_PATH)
#
# Collects: node/topic/type lists, key topic rates, node parameters,
# launch/config files, predefined path files, TF tree, process CPU and host
# health. Run this while the nav UI is up and the scene/map is loaded.
set -u

OUT=${1:-"$HOME/nav_repro/preflight_$(date +%Y%m%d_%H%M%S)"}
mkdir -p "$OUT/hz"

# ---- environment ---------------------------------------------------------
if ! command -v rostopic >/dev/null 2>&1; then
    for setup in /opt/ros/melodic/setup.bash /opt/ros/noetic/setup.bash; do
        if [ -f "$setup" ]; then
            # shellcheck disable=SC1090
            . "$setup"
            break
        fi
    done
fi
if [ -n "${EXTRA_SETUP:-}" ] && [ -f "$EXTRA_SETUP" ]; then
    # shellcheck disable=SC1090
    . "$EXTRA_SETUP"
fi

if ! command -v rostopic >/dev/null 2>&1; then
    echo "ERROR: rostopic not found. Source the ROS 1 environment first." >&2
    exit 1
fi
if ! timeout 5 rostopic list >/dev/null 2>&1; then
    echo "ERROR: cannot reach the ROS master. Is the nav system running?" >&2
    exit 1
fi

# ---- host ----------------------------------------------------------------
{
    date
    hostname
    uname -a
    lsb_release -a 2>/dev/null
    echo "ROS_DISTRO=${ROS_DISTRO:-unknown}"
    echo "ROS_MASTER_URI=${ROS_MASTER_URI:-}"
    echo "ROS_PACKAGE_PATH=${ROS_PACKAGE_PATH:-}"
    echo "EXTRA_SETUP=${EXTRA_SETUP:-}"
    uptime
} > "$OUT/host.txt" 2>&1

lscpu > "$OUT/lscpu.txt" 2>&1
free -m > "$OUT/mem.txt" 2>&1
df -h > "$OUT/disk.txt" 2>&1
ip addr > "$OUT/ip_addr.txt" 2>&1
ip route > "$OUT/ip_route.txt" 2>&1
cat /proc/loadavg > "$OUT/loadavg.txt" 2>&1
for f in /sys/class/thermal/thermal_zone*/temp; do
    [ -r "$f" ] && printf '%s %s\n' "$f" "$(cat "$f")"
done > "$OUT/thermal.txt" 2>&1
ps -eo pid,pcpu,pmem,etime,args --sort=-pcpu 2>/dev/null | head -40 > "$OUT/processes.txt"
command -v sensors >/dev/null 2>&1 && sensors > "$OUT/sensors.txt" 2>&1
command -v cpufreq-info >/dev/null 2>&1 && cpufreq-info > "$OUT/cpufreq.txt" 2>&1

# ---- ROS graph -----------------------------------------------------------
rosnode list > "$OUT/rosnodes.txt" 2>&1
rostopic list > "$OUT/topics.txt" 2>&1
: > "$OUT/topic_types.txt"
while IFS= read -r topic; do
    [ -z "$topic" ] && continue
    printf '%s %s\n' "$topic" "$(rostopic type "$topic" 2>/dev/null)" \
        >> "$OUT/topic_types.txt"
done < "$OUT/topics.txt"

rosparam dump "$OUT/rosparam.yaml" / >/dev/null 2>&1 || true

# Node-specific parameters and pub/sub wiring.
: > "$OUT/nodes_info.txt"
for node in /current_pose_monitor /ndt_localization /pcd_map_manager \
            /global_planning /waypoint_follower /state_machine /can_adapter \
            /ray_ground_filter /euclidean_cluster /ndt_mapping; do
    if grep -qx -- "$node" "$OUT/rosnodes.txt"; then
        {
            printf '\n===== %s =====\n' "$node"
            rosnode info "$node" 2>&1
            printf '\n--- private params ---\n'
            rosparam list 2>/dev/null | grep -E "^${node}/" | while IFS= read -r param; do
                printf '%s: %s\n' "$param" "$(rosparam get "$param" 2>/dev/null)"
            done
        } >> "$OUT/nodes_info.txt"
    fi
done

# Key topic rates, collected in parallel (8 s each).
ALL=$(cat "$OUT/topics.txt" 2>/dev/null)
for topic in /rslidar_points /lslidar_point_cloud /ndt/current_pose \
             /UserCmd /imu /sensor_imu /ultrasonic_detection \
             /pure_pursuit/ecu /vehicle_status; do
    printf '%s\n' "$ALL" | grep -qx -- "$topic" || continue
    safe=$(printf '%s' "$topic" | tr '/ ' '__')
    (
        timeout 8 rostopic hz "$topic" > "$OUT/hz/${safe}.txt" 2>&1
    ) &
done
wait

# One-shot samples help if the topic stops publishing during the run.
for topic in /ndt/current_pose /UserCmd /pure_pursuit/ecu /vehicle_status; do
    printf '%s\n' "$ALL" | grep -qx -- "$topic" || continue
    safe=$(printf '%s' "$topic" | tr '/ ' '__')
    timeout 4 rostopic echo -n 1 "$topic" > "$OUT/sample${safe}.txt" 2>&1
done

# TF tree (best effort).
if timeout 20 rosrun tf view_frames >/dev/null 2>&1; then
    [ -f frames.pdf ] && mv frames.pdf "$OUT/tf_frames.pdf"
fi

# ---- source/config files -------------------------------------------------
: > "$OUT/configs.txt"
for pkg in automotive pcd_map_manager ndt_localization global_planning \
           waypoint_follower state_machine can_adapter ray_ground_filter \
           euclidean_cluster current_pose_monitor ndt_mapping pose_recorder; do
    pkg_path=$(rospack find "$pkg" 2>/dev/null) || continue
    {
        printf '\n===== %s at %s =====\n' "$pkg" "$pkg_path"
        find "$pkg_path" -maxdepth 3 -type f \
            \( -name '*.launch' -o -name '*.yaml' -o -name '*.yml' \
               -o -name '*.rviz' -o -name '*.txt' \) -size -200k | sort |
        while IFS= read -r file; do
            printf '\n--- %s ---\n' "$file"
            cat "$file"
        done
    } >> "$OUT/configs.txt" 2>&1
done

# ---- map / path data -----------------------------------------------------
{
    echo "== /home/data/lidar_mode/pathes"
    ls -lR /home/data/lidar_mode/pathes 2>&1
    echo
    echo "== /home/data/lidar_mode (top level)"
    find /home/data/lidar_mode -maxdepth 2 -type f 2>/dev/null | head -200
} > "$OUT/paths.txt" 2>&1

# ---- summary -------------------------------------------------------------
{
    echo "current_pose_monitor running: $(grep -qx /current_pose_monitor "$OUT/rosnodes.txt" && echo yes || echo NO)"
    printf 'dist_threshold: '
    rosparam get /current_pose_monitor/dist_threshold 2>/dev/null || echo "(not set / node off)"
    printf 'ndt/current_pose type: '
    grep -E '^/ndt/current_pose ' "$OUT/topic_types.txt" | awk '{print $2}'
    printf 'key topic rates (from hz logs):\n'
    for file in "$OUT"/hz/*.txt; do
        [ -f "$file" ] || continue
        printf '  %-32s %s\n' "$(basename "$file" .txt)" "$(tail -1 "$file" 2>/dev/null)"
    done
    printf 'predefined path dir: '
    [ -d /home/data/lidar_mode/pathes ] && echo present || echo MISSING
} > "$OUT/summary.txt" 2>&1

echo "Preflight written to: $OUT"
cat "$OUT/summary.txt"
