#!/usr/bin/env bash
set -u

sensor_topic="${1:-/front_lidar/imu}"  # any sensor topic the robot publishes

# Harmonic may retain native sensor publishers after a dynamically spawned
# model is removed. Reject the respawn instead of duplicating localization data.
topic_info="$(gz topic -i -t "${sensor_topic}" 2>/dev/null || true)"
publisher_count="$(
    printf '%s\n' "${topic_info}" |
        awk '
            /^Publishers/ { in_publishers = 1; next }
            /^Subscribers/ { in_publishers = 0 }
            in_publishers && /tcp:\/\// { count += 1 }
            END { print count + 0 }
        '
)"

if [[ "${publisher_count}" -gt 0 ]]; then
    echo "[gz_sensor_topic_guard] ERROR: ${publisher_count} stale publisher(s)" \
         "remain on ${sensor_topic} after model removal." >&2
    echo "[gz_sensor_topic_guard] Restart Gazebo before relaunching robot_sim." >&2
    exit 1
fi

echo "[gz_sensor_topic_guard] No stale native sensor publishers detected."
