#!/usr/bin/env bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

source "$DIR/launch_env.sh"

function agnos_init {
  # TODO: move this to agnos
  sudo rm -f /data/etc/NetworkManager/system-connections/*.nmmeta
  rm -f /data/scons_cache/config.lock

  # set success flag for current boot slot
  sudo abctl --set_success

  # C3XL 等客製系統可放 /data/no_agnos 跳過官方 AGNOS 更新
  if [ -f /data/no_agnos ]; then
    echo "Skipping AGNOS update (/data/no_agnos found)"
    return
  fi

  # Check if AGNOS update is required
  if [ -f /VERSION ] && [ "$(< /VERSION)" != "$AGNOS_VERSION" ]; then
    if [ -f /TICI ]; then
      HW_DIR="$DIR/openpilot/common/hardware/tici"
    else
      HW_DIR="$DIR/openpilot/common/hardware/comma"
    fi

    AGNOS_PY="$HW_DIR/agnos.py"
    MANIFEST="$HW_DIR/agnos.json"
    UPDATER="$HW_DIR/updater"

    if [ ! -f "$AGNOS_PY" ] || [ ! -f "$MANIFEST" ]; then
      echo "Missing AGNOS files in $HW_DIR, skipping update"
      return
    fi

    if "$AGNOS_PY" --verify "$MANIFEST"; then
      sudo reboot
    fi
    while true; do
      "$UPDATER" "$AGNOS_PY" "$MANIFEST"
    done
  fi
}

function tici_venv_init {
  local VENV_DIR="/data/venv"
  local UV_BIN_DIR="/data/uv/bin"
  local PYPROJECT="$DIR/pyproject.toml"
  local STAMP_FILE="$VENV_DIR/.pyproject.sha256"

  export UV_CACHE_DIR="/data/uv_cache"
  mkdir -p "$UV_CACHE_DIR" "$UV_BIN_DIR"
  export PATH="$UV_BIN_DIR:$HOME/.local/bin:$PATH"

  # 1. 若沒有 uv，安裝到 /data/uv/bin
  if ! command -v uv >/dev/null 2>&1; then
    echo "uv not found, installing to $UV_BIN_DIR..."
    if ! curl -LsSf https://astral.sh/uv/install.sh | env UV_UNMANAGED_INSTALL="$UV_BIN_DIR" sh; then
      echo "Failed to install uv (offline?), skipping dependency sync"
      return
    fi
  fi

  # 2. 建立保留系統套件的 venv
  if [ ! -x "$VENV_DIR/bin/python3" ]; then
    echo "Creating venv at $VENV_DIR..."
    uv venv --system-site-packages "$VENV_DIR" || {
      echo "Failed to create venv"
      return
    }
  fi

  # 3. 啟用 venv（讓 #!/usr/bin/env python3 的 build.py / manager.py 使用）
  export VIRTUAL_ENV="$VENV_DIR"
  export PATH="$VENV_DIR/bin:$PATH"

  # 4. 依 uv.lock 雜湊決定是否安裝 dependencies
  local LOCKFILE="$DIR/uv.lock"
  if [ -f "$LOCKFILE" ]; then
    local CUR_HASH
    CUR_HASH="$(sha256sum "$LOCKFILE" | awk '{print $1}')"
    if [ ! -f "$STAMP_FILE" ] || [ "$(< "$STAMP_FILE")" != "$CUR_HASH" ]; then
      echo "Installing locked dependencies from $LOCKFILE with uv..."
      if uv export --frozen --all-extras --no-emit-project --project "$DIR" -o /data/uv_requirements.txt \
        && uv pip install --python "$VENV_DIR/bin/python3" -r /data/uv_requirements.txt; then
        echo "$CUR_HASH" > "$STAMP_FILE"
      else
        echo "uv install failed (check network or native libs), continuing boot..."
      fi
    fi
  fi
}

function launch {
  # Remove orphaned git lock if it exists on boot
  [ -f "$DIR/.git/index.lock" ] && rm -f "$DIR/.git/index.lock"

  # Check to see if there's a valid overlay-based update available. Conditions
  # are as follows:
  #
  # 1. The DIR init file has to exist, with a newer modtime than anything in
  #    the DIR Git repo. This checks for local development work or the user
  #    switching branches/forks, which should not be overwritten.
  # 2. The FINALIZED consistent file has to exist, indicating there's an update
  #    that completed successfully and synced to disk.

  if [ -f "${DIR}/.overlay_init" ]; then
    find "${DIR}/.git" -newer "${DIR}/.overlay_init" | grep -q '.' 2> /dev/null
    if [ $? -eq 0 ]; then
      echo "${DIR} has been modified, skipping overlay update installation"
    else
      if [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
        if [ ! -d /data/safe_staging/old_openpilot ]; then
          echo "Valid overlay update found, installing"
          LAUNCHER_LOCATION="${BASH_SOURCE[0]}"

          mv "$DIR" /data/safe_staging/old_openpilot
          mv "${STAGING_ROOT}/finalized" "$DIR"
          cd "$DIR"
          # releases before the openpilot/ move can't swap AGNOS on newer AGNOS, use ours
          [ ! -L system/hardware/tici/agnos.json ] && /data/safe_staging/old_openpilot/openpilot/common/hardware/comma/agnos.py --verify system/hardware/tici/agnos.json && sudo reboot

          echo "Restarting launch script ${LAUNCHER_LOCATION}"
          unset AGNOS_VERSION
          exec "${LAUNCHER_LOCATION}"
        else
          echo "openpilot backup found, not updating"
          # TODO: restore backup? This means the updater didn't start after swapping
        fi
      fi
    fi
  fi

  # handle pythonpath
  ln -sfn "$(pwd)" /data/pythonpath
  export PYTHONPATH="$PWD"

  # submodule package symlinks for PYTHONPATH imports on device.
  # on PC these come from editable installs via pyproject.toml / uv.
  ln -sfn msgq_repo/msgq msgq
  ln -sfn opendbc_repo/opendbc opendbc
  ln -sfn rednose_repo/rednose rednose
  ln -sfn teleoprtc_repo/teleoprtc teleoprtc
  ln -sfn tinygrad_repo/tinygrad tinygrad

  # hardware specific init
  if [ -f /AGNOS ]; then
    agnos_init
  fi

  # 僅在 tici 裝置上啟用 /data/venv 並以 uv 補齊 pyproject.toml 依賴
  if [ -f /TICI ]; then
    tici_venv_init
  fi

  # write tmux scrollback to a file
  tmux capture-pane -pq -S-1000 > /tmp/launch_log

  # start manager
  cd openpilot/system/manager
  if [ ! -f "$DIR/prebuilt" ]; then
    ./build.py
  fi
  ./manager.py

  # if broken, keep on screen error
  while true; do sleep 1; done
}

launch
