"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from __future__ import annotations

import json
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.common.swaglog import cloudlog

# Default route storage directory on comma devices (C3X / C4)
DEFAULT_DATA_DIR = "/data/media/0/realdata"
def _find_replay_binary() -> str:
  # On C3X/C4, BASEDIR is /data/openpilot and SCons outputs to openpilot/tools/replay/replay
  candidates = (
    os.path.join(BASEDIR, "openpilot", "tools", "replay", "replay"),
    os.path.join(BASEDIR, "tools", "replay", "replay"),
  )
  for path in candidates:
    if os.path.isfile(path):
      return path
  return candidates[0]



# Single-threaded bootstrapper run in the child process after posix_spawn (avoids unsafe
# preexec_fn/dlopen inside multithreaded UI), sets Linux PR_SET_PDEATHSIG(SIGTERM),
# and execv()s tools/replay in place with the same PID.
_PDEATHSIG_EXEC_WRAPPER = (
  "import ctypes, os, signal, sys; "
  "ctypes.CDLL('libc.so.6').prctl(1, signal.SIGTERM, 0, 0, 0); "
  "os.getppid() != int(sys.argv[1]) and os.kill(os.getpid(), signal.SIGTERM); "
  "os.execv(sys.argv[2], sys.argv[2:])"
)


REPLAY_BINARY = _find_replay_binary()
DEMO_ROUTE = "5beb9b58bd12b691/0000010a--a51155e496"

# Shared-memory (tmpfs) files exchanged directly with tools/replay --headless
# Avoids UnknownKeyName when custom keys are not registered in common/params_keys.h
REPLAY_CMD_PATH = "/dev/shm/op_replay_cmd"
REPLAY_CMD_TMP_PATH = "/dev/shm/op_replay_cmd.tmp"
REPLAY_STATUS_PATH = "/dev/shm/op_replay_status"
REPLAY_STATUS_TMP_PATH = "/dev/shm/op_replay_status.tmp"
REPLAY_LOG_PATH = "/dev/shm/op_replay.log"
REPLAY_CACHE_DIR = "/data/tmp/replay_cache"

# Services owned by live offroad processes (manager, hardwared, pandad, timed, etc.).
# Blocking these in tools/replay prevents MultiplePublishersError from killing them!
BLOCKED_OFFROAD_SERVICES = (
  "managerState",
  "deviceState",
  "pandaStates",
  "peripheralState",
  "can",
  "sendcan",
  "clocks",
  "logMessage",
  "errorLogMessage",
  "liveMapDataSP",
  "modelManagerSP",
  "backupManagerSP",
  "uiDebug",
  "touch",
  "bookmarkButton",
  "userBookmark",
)

# Segment folder name pattern: e.g. 2026-12-20--10-20-30--0 or 0000010a--a51155e496--0
_SEG_DIR_RE = re.compile(r"^(.+)--(\d+)$")

SPEED_OPTIONS = (0.2, 0.5, 1.0, 2.0, 4.0)


@dataclass
class ReplayRouteInfo:
  """Metadata for a single local route discovered under realdata."""
  route_name: str
  data_dir: str
  segments: list[int] = field(default_factory=list)
  has_rlog: bool = False
  has_qlog: bool = False
  has_fcam: bool = False
  has_ecam: bool = False
  has_dcam: bool = False
  has_qcam: bool = False
  latest_mtime: float = 0.0
  is_demo: bool = False

  @property
  def segment_count(self) -> int:
    return len(self.segments)

  @property
  def duration_approx_sec(self) -> int:
    return self.segment_count * 60

  @property
  def camera_badges(self) -> str:
    badges = []
    if self.has_fcam:
      badges.append("F")
    if self.has_ecam:
      badges.append("E")
    if self.has_dcam:
      badges.append("D")
    if self.has_qcam:
      badges.append("Q")
    return "/".join(badges) if badges else "NO VID"


@dataclass
class ReplayOptions:
  """Launch flags selected from the Raylib UI.

  Multi-camera streams are enabled by default so the UI can switch
  between Road / Wide / Cabin streams instantaneously via VisionIpc
  without restarting tools/replay.
  """
  load_wide_road: bool = True
  load_cabin: bool = False
  use_qcam: bool = False
  no_hw_decoder: bool = False
  loop: bool = False
  cache_segments: int = 1


@dataclass
class ReplayStatus:
  """Latest state snapshot read from Params('ReplayStatus')."""
  running: bool = False
  connected: bool = False
  route: str = ""
  current_sec: float = 0.0
  min_sec: float = 0.0
  max_sec: float = 0.0
  paused: bool = False
  speed: float = 1.0
  loop: bool = False
  error: str = ""

  @property
  def duration_sec(self) -> float:
    return max(0.0, self.max_sec - self.min_sec)

  @property
  def progress(self) -> float:
    dur = self.duration_sec
    if dur <= 0.0:
      return 0.0
    return max(0.0, min(1.0, (self.current_sec - self.min_sec) / dur))


def scan_local_routes(data_dir: str = DEFAULT_DATA_DIR) -> list[ReplayRouteInfo]:
  """Scan realdata directory and group segment folders into route entries."""
  routes: dict[str, ReplayRouteInfo] = {}
  root = Path(data_dir)
  if not root.exists() or not root.is_dir():
    return []

  try:
    entries = list(root.iterdir())
  except OSError as e:
    cloudlog.warning(f"Failed to list route directory {data_dir}: {e}")
    return []

  for entry in entries:
    if not entry.is_dir():
      continue
    match = _SEG_DIR_RE.match(entry.name)
    if not match:
      continue

    route_name = match.group(1)
    seg_num = int(match.group(2))
    info = routes.get(route_name)
    if info is None:
      info = ReplayRouteInfo(route_name=route_name, data_dir=data_dir)
      routes[route_name] = info

    info.segments.append(seg_num)
    try:
      mtime = entry.stat().st_mtime
      if mtime > info.latest_mtime:
        info.latest_mtime = mtime
    except OSError:
      pass

    # Inspect files inside segment folder to display accurate camera/log availability
    try:
      for f in entry.iterdir():
        if not f.is_file():
          continue
        fname = f.name
        if fname in ("rlog", "rlog.bz2", "rlog.zst"):
          info.has_rlog = True
        elif fname in ("qlog", "qlog.bz2", "qlog.zst"):
          info.has_qlog = True
        elif fname == "fcamera.hevc":
          info.has_fcam = True
        elif fname == "ecamera.hevc":
          info.has_ecam = True
        elif fname == "dcamera.hevc":
          info.has_dcam = True
        elif fname == "qcamera.ts":
          info.has_qcam = True
    except OSError:
      pass

  # Keep only routes that have at least one log file
  valid_routes = [r for r in routes.values() if r.has_rlog or r.has_qlog]
  for r in valid_routes:
    r.segments.sort()
  valid_routes.sort(key=lambda r: r.latest_mtime, reverse=True)
  return valid_routes




def delete_local_route(route: ReplayRouteInfo) -> tuple[bool, str]:
  """Safely delete all segment directories belonging to a local route."""
  if route.is_demo or not route.data_dir:
    return False, "Cannot delete demo route"

  root = Path(route.data_dir).resolve()
  if not root.exists() or not root.is_dir():
    return False, f"Directory not found: {root}"

  prefix = f"{route.route_name}--"
  deleted = 0
  errors: list[str] = []

  try:
    entries = list(root.iterdir())
  except OSError as e:
    return False, f"Failed to scan {root}: {e}"

  for entry in entries:
    if not entry.is_dir():
      continue
    name = entry.name
    if not name.startswith(prefix):
      continue
    suffix = name[len(prefix):]
    if not suffix.isdigit():
      continue
    try:
      # Ensure target is strictly inside data_dir before removing
      resolved = entry.resolve()
      if resolved.parent != root:
        continue
      shutil.rmtree(resolved)
      deleted += 1
    except OSError as e:
      errors.append(f"{name}: {e}")

  if errors:
    return False, f"Deleted {deleted}, errors: {'; '.join(errors)[:120]}"
  if deleted == 0:
    return False, f"No segment folders found for {route.route_name}"
  cloudlog.info(f"Deleted local route {route.route_name} ({deleted} segments)")
  return True, f"Deleted {route.route_name} ({deleted} seg)"


class ReplayController:
  """Manages tools/replay subprocess lifecycle and Params-based IPC control."""

  def __init__(self, binary_path: str = REPLAY_BINARY):
    self._binary_path = binary_path
    self._proc: subprocess.Popen[bytes] | None = None
    self._log_file = None
    self._last_status_raw = ""
    self._last_poll_t: float = 0.0
    self.status = ReplayStatus()
    self.active_options = ReplayOptions()
    self.active_route: ReplayRouteInfo | None = None

  @property
  def is_running(self) -> bool:
    return self._proc is not None and self._proc.poll() is None

  def start(self, route: ReplayRouteInfo, options: ReplayOptions, start_sec: int = 0) -> bool:
    """Launch tools/replay in headless mode using native Params for control/status."""
    self.stop(wait=True)
    self.status = ReplayStatus(route=route.route_name, loop=options.loop)
    self.active_options = options
    self.active_route = route
    self._last_status_raw = ""

    if not os.path.isfile(self._binary_path):
      self._binary_path = _find_replay_binary()
    if not os.path.isfile(self._binary_path):
      msg = f"replay binary not found: {self._binary_path}"
      cloudlog.error(msg)
      self.status.error = msg
      return False

    # Clear stale Params entries before launching
    self._clear_params()

    cmd = [
      self._binary_path,
      "--headless",
      "-b", ",".join(BLOCKED_OFFROAD_SERVICES),
      "-c", str(max(1, options.cache_segments)),
    ]

    if route.is_demo:
      cmd.append("--demo")
    else:
      cmd.extend(["-d", route.data_dir, route.route_name])

    # Load all available cameras upfront so UI can switch VisionStreamType instantaneously
    if options.load_wide_road and (route.has_ecam or route.is_demo):
      cmd.append("--wide-road")
    if options.load_cabin and (route.has_dcam or route.is_demo):
      cmd.append("--cabin")
    if options.use_qcam or (not route.has_fcam and route.has_qcam and not route.is_demo):
      cmd.append("--qcam")
    if options.no_hw_decoder:
      cmd.append("--no-hw-decoder")
    if start_sec > 0:
      cmd.extend(["-s", str(int(start_sec))])
    if not options.loop:
      cmd.append("--no-loop")

    cloudlog.info(f"Starting replay: {' '.join(cmd)}")
    try:
      # Start in its own session so we can cleanly terminate the process group
      self._log_file = open(REPLAY_LOG_PATH, "w", encoding="utf-8")
      # Clean old replay cache and point COMMA_CACHE to /data/tmp/replay_cache (avoids 150MB /tmp ENOSPC)
      self._clear_cache()
      os.makedirs(REPLAY_CACHE_DIR, exist_ok=True)
      child_env = os.environ.copy()
      child_env["COMMA_CACHE"] = REPLAY_CACHE_DIR

      # Launch via thread-safe posix_spawn (no preexec_fn) + execv wrapper so PR_SET_PDEATHSIG
      # is set safely in the single-threaded child and survives execv into tools/replay.
      parent_pid = os.getpid()
      launch_cmd = [sys.executable, "-c", _PDEATHSIG_EXEC_WRAPPER, str(parent_pid), *cmd]
      self._proc = subprocess.Popen(
        launch_cmd,
        stdout=subprocess.DEVNULL,
        stderr=self._log_file,
        env=child_env,
        start_new_session=True,
      )
      # Clear any inherited single-core affinity from UI so the Linux scheduler can place
      # tools/replay on idle cores automatically (works across C3X, C4, and PC).
      try:
        total_cpus = os.cpu_count()
        all_cores = set(range(total_cpus))
        if all_cores:
          os.sched_setaffinity(self._proc.pid, all_cores)
      except OSError as e:
        cloudlog.warning(f"Failed to reset replay CPU affinity: {e}")
      self.status.running = True
      return True
    except OSError as e:
      msg = f"Failed to start replay: {e}"
      cloudlog.error(msg)
      self.status.error = msg
      self._proc = None
      return False

  def stop(self, wait: bool = False) -> None:
    """Stop tools/replay without blocking the UI thread (unless wait=True)."""
    proc = self._proc
    log_file = self._log_file
    self._proc = None
    self._log_file = None

    if proc is not None:
      self._send_cmd({"cmd": "quit"})
      if proc.poll() is None:
        try:
          os.killpg(proc.pid, signal.SIGTERM)
        except OSError:
          pass

      def _reap(p: subprocess.Popen, lf) -> None:
        try:
          if p.poll() is None:
            try:
              p.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
              cloudlog.warning("replay did not exit on SIGTERM; sending SIGKILL")
              try:
                os.killpg(p.pid, signal.SIGKILL)
              except OSError:
                pass
              try:
                p.wait(timeout=0.5)
              except subprocess.TimeoutExpired:
                pass
        finally:
          if lf is not None:
            try:
              lf.close()
            except OSError:
              pass
          # Only remove shared /dev/shm & cache files if no newer replay was started
          if self._proc is None:
            self._clear_params()
            self._clear_cache()

      if wait:
        _reap(proc, log_file)
      else:
        threading.Thread(target=_reap, args=(proc, log_file), daemon=True).start()
    elif log_file is not None:
      try:
        log_file.close()
      except OSError:
        pass

    self._clear_params()
    self._last_status_raw = ""
    self.status.running = False
    self.status.connected = False

  def poll(self) -> None:
    """Non-blocking poll called once per UI render frame."""
    if self._proc is None:
      return

    rc = self._proc.poll()
    if rc is not None:
      err_text = ""
      if self._log_file is not None:
        try:
          self._log_file.close()
        except OSError:
          pass
        self._log_file = None
      if rc != 0 and os.path.isfile(REPLAY_LOG_PATH):
        try:
          with open(REPLAY_LOG_PATH, "r", encoding="utf-8", errors="replace") as lf:
            err_text = lf.read().strip()[-240:]
        except OSError:
          pass
      self.status.running = False
      self.status.connected = False
      if rc != 0 and not self.status.error:
        self.status.error = err_text or f"replay exited with code {rc}"
      self._proc = None
      return

    # Read latest JSON status snapshot written by tools/replay to /dev/shm (throttled to 10 Hz)
    now = time.monotonic()
    if now - self._last_poll_t < 0.1:
      return
    self._last_poll_t = now
    try:
      if os.path.isfile(REPLAY_STATUS_PATH):
        with open(REPLAY_STATUS_PATH, "r", encoding="utf-8") as f:
          raw = f.read()
        if raw and raw != self._last_status_raw:
          self._last_status_raw = raw
          self._handle_status_json(raw)
    except OSError:
      pass

  def pause(self, paused: bool) -> None:
    self._send_cmd({"cmd": "pause" if paused else "resume"})

  def toggle_pause(self) -> None:
    self._send_cmd({"cmd": "toggle_pause"})

  def seek(self, seconds: float) -> None:
    self._send_cmd({"cmd": "seek", "sec": float(seconds)})

  def seek_relative(self, delta_seconds: float) -> None:
    self._send_cmd({"cmd": "seek_rel", "sec": float(delta_seconds)})

  def set_speed(self, speed: float) -> None:
    self._send_cmd({"cmd": "speed", "value": float(speed)})

  def cycle_speed(self) -> None:
    cur = self.status.speed
    next_speed = SPEED_OPTIONS[0]
    for s in SPEED_OPTIONS:
      if s > cur + 0.05:
        next_speed = s
        break
    self.set_speed(next_speed)

  @staticmethod
  def _clear_cache() -> None:
    for cache_dir in (REPLAY_CACHE_DIR, "/tmp/comma_download_cache"):
      try:
        if os.path.isdir(cache_dir):
          shutil.rmtree(cache_dir, ignore_errors=True)
      except OSError:
        pass

  def _clear_params(self) -> None:
    for path in (
      REPLAY_CMD_PATH,
      REPLAY_CMD_TMP_PATH,
      REPLAY_STATUS_PATH,
      REPLAY_STATUS_TMP_PATH,
      REPLAY_LOG_PATH,
    ):
      try:
        if os.path.exists(path):
          os.unlink(path)
      except OSError:
        pass

  def _send_cmd(self, payload: dict) -> bool:
    try:
      with open(REPLAY_CMD_TMP_PATH, "w", encoding="utf-8") as f:
        f.write(json.dumps(payload))
      os.replace(REPLAY_CMD_TMP_PATH, REPLAY_CMD_PATH)
      return True
    except OSError as e:
      cloudlog.warning(f"Failed to send replay command: {e}")
      return False

  def _handle_status_json(self, raw: str) -> None:
    try:
      msg = json.loads(raw)
    except json.JSONDecodeError:
      return
    if msg.get("type") != "status":
      return
    self.status.connected = True
    self.status.route = str(msg.get("route", self.status.route))
    self.status.current_sec = float(msg.get("current_sec", self.status.current_sec))
    self.status.min_sec = float(msg.get("min_sec", self.status.min_sec))
    self.status.max_sec = float(msg.get("max_sec", self.status.max_sec))
    self.status.paused = bool(msg.get("paused", self.status.paused))
    self.status.speed = float(msg.get("speed", self.status.speed))
    self.status.loop = bool(msg.get("loop", self.status.loop))
