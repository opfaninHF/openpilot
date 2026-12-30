#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

# C3XL panel runs at ~31.6Hz; target 30 FPS for smooth UI without false drop warnings.
export FPS=30

# C3XL has no usable cabin camera. Probing camera 2 floods kernel CAM-HFI/CAM-SYNC errors.
export DISABLE_DRIVER=1

# Lock AGNOS version to C3XL's custom 20.6.3 so official AGNOS 20.8 is NEVER flashed.
export AGNOS_VERSION="20.6.3"

export STAGING_ROOT="/data/safe_staging"

# C3XL has no battery-backed RTC: seed a recent date on cold boot so TLS works immediately before NTP/GPS sync.
if [ "$(date +%Y%m%d)" -lt 20261229 ]; then
  sudo date -s "2026-12-29 12:00:00" >/dev/null 2>&1 || true
fi
