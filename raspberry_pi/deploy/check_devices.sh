#!/usr/bin/env bash
# Check both USB cameras concurrently without assigning physical left/right.
set -eu
shopt -s nullglob
cameras=(/dev/v4l/by-path/*-usb-0:*-video-index0)
if (( ${#cameras[@]} != 2 )); then
    echo "Expected two USB capture nodes, found ${#cameras[@]}" >&2
    exit 1
fi

pids=()
for camera in "${cameras[@]}"; do
    timeout 20 gst-launch-1.0 -q v4l2src device="$camera" num-buffers=150 \
        ! image/jpeg,width=1280,height=720,framerate=30/1 ! jpegdec ! fakesink &
    pids+=("$!")
done

status=0
for index in "${!pids[@]}"; do
    if wait "${pids[index]}"; then
        echo "PASS  ${cameras[index]}"
    else
        echo "FAIL  ${cameras[index]}" >&2
        status=1
    fi
done
exit "$status"
