#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

if [ -z "$AGNOS_VERSION" ]; then
  export AGNOS_VERSION="20.8-sunnypilot.1"
fi

export STAGING_ROOT="/data/safe_staging"


if [ "$(cat /data/params/d/HardwareSerial 2>/dev/null)" = "ba1038ca" ]; then
  echo "序號相符，開機直接進入 OnRoad 模式"
  export STARTED=1
fi

