#!/usr/bin/env bash
# Copyright (c) 2026 Alberto J. Tudela Roldán
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
# SPDX-License-Identifier: Apache-2.0
#
# Once: micro-ROS, patched for the S31, in this project. It is micronav's
# microros/esp32s31/setup_microros.sh (MICRONAV_DIR, or ../../micronav).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
micronav="${MICRONAV_DIR:-${here}/../../micronav}"
[ -x "${micronav}/microros/esp32s31/setup_microros.sh" ] || {
  echo "setup_microros: micronav is not in ${micronav}: clone it there or set MICRONAV_DIR" >&2
  exit 1
}
exec "${micronav}/microros/esp32s31/setup_microros.sh" "${here}"
