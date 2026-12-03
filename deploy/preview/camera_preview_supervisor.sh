#!/bin/bash
# Keep the PiPER camera preview running across camera/relay mode switches.
#
# The Orbbec SDK holds a UVC handle for the life of the process, so the servo
# producer (live_fused_target.py) can only open the camera while this service
# is not holding it. camera_preview.py runs in camera mode when
# <relay dir>/perception-owner is absent and in relay-only mode when it is
# present; each mode exits when the other becomes required, and this loop
# starts the right one.
set -u
while true; do
  /home/ckw/venvs/orbbec/bin/python \
    /home/ckw/Projects/piper-collection/bin/camera_preview.py "$@"
  sleep 1
done
