#!/usr/bin/env bash
# Print the ROS 1 topics that record_nav.sh should record, one per line.
#
#   LIGHT=1  only pose / UserCmd / state / tf / rosout (low overhead)
#   FULL=1   also record point-cloud obstacle/ground-filter outputs
#
# The vehicle nav stack is ROS 1 (Melodic). Topic names are discovered at run
# time so the list works with either the vendor stack or a re-deployed stack.
set -u

ALL=$(rostopic list 2>/dev/null) || exit 0

has() {
    printf '%s\n' "$ALL" | grep -qx -- "$1"
}

emit() {
    printf '%s\n' "$1"
}

LIGHT=${LIGHT:-0}
FULL=${FULL:-0}

# Always record: control/state, localization, logs, TF.
for topic in \
    /rosout /rosout_agg \
    /tf /tf_static \
    /ndt/current_pose /UserCmd /TriggerMonitor \
    /pure_pursuit/ecu /vehicle_status /battery \
    /odom /wheel_odom /diagnostics \
    /ultrasonic_detection \
    /imu /sensor_imu /imu/data \
    /fix /fused_fix
do
    has "$topic" && emit "$topic"
done

if [ "$LIGHT" != "1" ]; then
    # Raw lidar / 2D lidar.
    for topic in \
        /rslidar_points /lslidar_point_cloud /velodyne_points /lidar_points \
        /scan /scan_lidar /richbeam_lidar/scan_front1 /scan_left /scan_right
    do
        has "$topic" && emit "$topic"
    done

    # Local map, perception, planning and state-machine topics. Point clouds
    # are skipped unless they look like a map (or FULL=1), to save disk/CPU.
    printf '%s\n' "$ALL" | grep -Ei \
        'pcd_map|dynamic_map|map_manager|obstacle|cluster|ground_filter|euclidean|detection|state_machine|waypoint|global_plan' |
    while IFS= read -r topic; do
        [ -z "$topic" ] && continue
        case "$topic" in
            *image*|*camera*|*compressed*) continue ;;
        esac
        msg_type=$(rostopic type "$topic" 2>/dev/null)
        case "$msg_type" in
            *PointCloud2*|*PointCloud*|*OccupancyGrid*)
                case "$topic" in
                    *map*|*Map*) emit "$topic" ;;
                    *) [ "$FULL" = "1" ] && emit "$topic" ;;
                esac
                ;;
            *)
                emit "$topic"
                ;;
        esac
    done
fi

exit 0
