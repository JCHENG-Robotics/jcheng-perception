#!/usr/bin/env bash
# Orin top-camera depth target publisher: domain 42, read-only, no motion.
#
# The node owns the Gemini 335L. Do not run this while another process owns
# the camera (scripts/depth_capture.py or a second node). The run fails closed
# if the SDK cannot open the device.
set -euo pipefail
ROOT="${JCHENG_PERCEPTION_ROOT:-$HOME/jcheng-perception}"
PYTHON="${JCHENG_ORBBEC_PYTHON:-$HOME/venvs/orbbec/bin/python}"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

export ROS_DOMAIN_ID=42
exec "${PYTHON}" "${ROOT}/scripts/depth_target_node.py" \
  --cell "${ROOT}/config/cell_piper_x.yaml" \
  --depth-config "${ROOT}/config/cell_piper_x_depth.yaml" \
  "$@"
