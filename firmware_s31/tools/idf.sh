#!/usr/bin/env bash
# Copyright (c) 2026 Alberto J. Tudela Roldán
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
# SPDX-License-Identifier: Apache-2.0
#
# idf.py for this firmware, from anywhere: tools/idf.sh build, tools/idf.sh -p /dev/ttyACM0 flash
# monitor. It is micronav's microros/esp32s31/idf.sh run in this folder (MICRONAV_DIR, or
# ../../micronav).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
micronav="${MICRONAV_DIR:-${here}/../../micronav}"
[ -x "${micronav}/microros/esp32s31/idf.sh" ] || {
  echo "idf: micronav is not in ${micronav}: clone it there or set MICRONAV_DIR" >&2
  exit 1
}
cd "${here}"
exec "${micronav}/microros/esp32s31/idf.sh" "$@"
