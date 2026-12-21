#!/usr/bin/env bash
set -u

world_name="${1:?world name is required}"
entity_name="${2:?entity name is required}"
cleaned_up=0

cleanup()
{
    if [[ "${cleaned_up}" -eq 1 ]]; then
        return
    fi
    cleaned_up=1

    echo "[gz_entity_cleanup_guard] Removing model ${entity_name} from ${world_name}"
    gz service \
        -s "/world/${world_name}/remove/blocking" \
        --reqtype gz.msgs.Entity \
        --reptype gz.msgs.Boolean \
        --timeout 5000 \
        --req "name: \"${entity_name}\" type: MODEL" || true
}

on_signal()
{
    cleanup
    exit 0
}

trap on_signal INT TERM HUP
trap cleanup EXIT

while true; do
    sleep 1 &
    wait "$!" || true
done
