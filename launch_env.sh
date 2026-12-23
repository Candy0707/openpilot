#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

if [ -z "$AGNOS_VERSION" ]; then
  if [ -f /TICI ]; then
    export AGNOS_VERSION="10.1"
  else
    export AGNOS_VERSION="20.8-sunnypilot.1"
  fi
fi

export STAGING_ROOT="/data/safe_staging"

# [測試]開機直接進入 OnRoad 模式
export STARTED=1
