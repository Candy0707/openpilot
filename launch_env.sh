#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

if [ -z "$AGNOS_VERSION" ]; then
  if [ -f /TICI ] && grep -qi "comma tici" /sys/firmware/devicetree/base/model 2>/dev/null; then
    export AGNOS_VERSION="20.8"
  else
    export AGNOS_VERSION="20.8-sunnypilot.1"
  fi
fi

export STAGING_ROOT="/data/safe_staging"
