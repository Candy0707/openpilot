#include <getopt.h>
#include <unistd.h>

#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "json11/json11.hpp"
#include "common/prefix.h"
#include "common/timing.h"
#include "tools/replay/consoleui.h"
#include "tools/replay/replay.h"
#include "tools/replay/util.h"

namespace {

// Shared-memory (tmpfs) control/status files under /dev/shm.
// Avoids modifying common/params_keys.h or triggering UnknownKeyName.
constexpr const char *REPLAY_CMD_PATH = "/dev/shm/op_replay_cmd";
constexpr const char *REPLAY_STATUS_PATH = "/dev/shm/op_replay_status";
constexpr const char *REPLAY_STATUS_TMP_PATH = "/dev/shm/op_replay_status.tmp";

// Global shutdown flag set by SIGINT / SIGTERM in headless mode
std::atomic<bool> g_headless_exit{false};

void headlessSignalHandler(int /*sig*/) {
  g_headless_exit = true;
}

void writeStatusAtomic(const std::string &json_str) {
  std::ofstream ofs(REPLAY_STATUS_TMP_PATH, std::ios::out | std::ios::trunc);
  if (!ofs) return;
  ofs << json_str;
  ofs.close();
  std::rename(REPLAY_STATUS_TMP_PATH, REPLAY_STATUS_PATH);
}

std::string consumeCmdFile() {
  std::ifstream ifs(REPLAY_CMD_PATH);
  if (!ifs) return "";
  std::ostringstream oss;
  oss << ifs.rdbuf();
  ifs.close();
  ::unlink(REPLAY_CMD_PATH);
  return oss.str();
}

// Serialize current Replay state as a JSON string.
std::string formatStatusJson(const Replay &replay, const std::string &route_name) {
  json11::Json status = json11::Json::object{
      {"type", "status"},
      {"route", route_name},
      {"current_sec", replay.currentSeconds()},
      {"min_sec", replay.minSeconds()},
      {"max_sec", replay.maxSeconds()},
      {"paused", replay.isPaused()},
      {"speed", replay.getSpeed()},
      {"loop", replay.loop()},
  };
  return status.dump();
}

// Execute a single JSON command read from /dev/shm/op_replay_cmd.
// Returns false if the process should terminate (e.g., {"cmd": "quit"}).
bool handleControlCommand(const std::string &raw, Replay &replay) {
  std::string err;
  auto json = json11::Json::parse(raw, err);
  if (!err.empty() || !json.is_object()) {
    return true;
  }

  const std::string cmd = json["cmd"].string_value();
  if (cmd == "pause") {
    replay.pause(true);
  } else if (cmd == "resume") {
    replay.pause(false);
  } else if (cmd == "toggle_pause") {
    replay.pause(!replay.isPaused());
  } else if (cmd == "seek" && json["sec"].is_number()) {
    replay.seekTo(json["sec"].number_value(), false);
  } else if (cmd == "seek_rel" && json["sec"].is_number()) {
    replay.seekTo(json["sec"].number_value(), true);
  } else if (cmd == "speed" && json["value"].is_number()) {
    float clamped = std::clamp(static_cast<float>(json["value"].number_value()),
                               ConsoleUI::speed_array.front(),
                               ConsoleUI::speed_array.back());
    replay.setSpeed(clamped);
  } else if (cmd == "loop" && json["enabled"].is_bool()) {
    replay.setLoop(json["enabled"].bool_value());
  } else if (cmd == "quit") {
    return false;
  }
  return true;
}

// Run replay without ncurses ConsoleUI, communicating with Raylib UI via /dev/shm files.
int runHeadlessLoop(Replay &replay, const std::string &route_name) {
  std::signal(SIGINT, headlessSignalHandler);
  std::signal(SIGTERM, headlessSignalHandler);

  ::unlink(REPLAY_CMD_PATH);
  writeStatusAtomic(formatStatusJson(replay, route_name));

  uint64_t last_status_ns = 0;
  constexpr uint64_t STATUS_INTERVAL_NS = 100'000'000ULL;  // 10 Hz status updates

  while (!g_headless_exit.load()) {
    std::string cmd_raw = consumeCmdFile();
    if (!cmd_raw.empty()) {
      if (!handleControlCommand(cmd_raw, replay)) {
        break;
      }
      writeStatusAtomic(formatStatusJson(replay, route_name));
      last_status_ns = nanos_since_boot();
    }

    uint64_t now_ns = nanos_since_boot();
    if ((now_ns - last_status_ns) >= STATUS_INTERVAL_NS) {
      last_status_ns = now_ns;
      writeStatusAtomic(formatStatusJson(replay, route_name));
    }

    ::usleep(20'000);  // 20 ms poll interval
  }

  replay.stop();
  ::unlink(REPLAY_CMD_PATH);
  ::unlink(REPLAY_STATUS_PATH);
  ::unlink(REPLAY_STATUS_TMP_PATH);
  return 0;
}

}  // namespace

const std::string helpText =
R"(Usage: replay [options] [route]
Options:
  -a, --allow        Whitelist of services to send (comma-separated)
  -b, --block        Blacklist of services to send (comma-separated)
  -c, --cache        Cache <n> segments in memory. Default is 5
  -s, --start        Start from <seconds>
  -x, --playback     Playback <speed>
      --demo         Use a demo route instead of providing your own
      --auto         Auto load the route from the best available source (no video):
                     internal, openpilotci, comma_api, car_segments, testing_closet
  -d, --data_dir     Local directory with routes
  -p, --prefix       Set OPENPILOT_PREFIX
      --cabin        Load cabin camera (alias: --dcam)
      --wide-road    Load wide road camera (alias: --ecam)
      --no-loop      Stop at the end of the route
      --no-cache     Turn off local cache
      --qcam         Load qcamera
      --no-hw-decoder Disable HW video decoding
      --no-vipc      Do not output video
      --all          Output all messages including bookmarkButton, uiDebug, userBookmark
      --benchmark    Run in benchmark mode (process all events then exit with stats)
      --headless     Run without ncurses ConsoleUI; exchange control/status via /dev/shm
  -h, --help         Show this help message
)";

struct ReplayConfig {
  std::string route;
  std::vector<std::string> allow;
  std::vector<std::string> block;
  std::string data_dir;
  std::string prefix;
  uint32_t flags = REPLAY_FLAG_NONE;
  bool auto_source = false;
  bool headless = false;
  int start_seconds = 0;
  int cache_segments = -1;
  float playback_speed = -1;
};

bool parseArgs(int argc, char *argv[], ReplayConfig &config) {
  const struct option cli_options[] = {
      {"allow", required_argument, nullptr, 'a'},
      {"block", required_argument, nullptr, 'b'},
      {"cache", required_argument, nullptr, 'c'},
      {"start", required_argument, nullptr, 's'},
      {"playback", required_argument, nullptr, 'x'},
      {"demo", no_argument, nullptr, 0},
      {"auto", no_argument, nullptr, 0},
      {"data_dir", required_argument, nullptr, 'd'},
      {"prefix", required_argument, nullptr, 'p'},
      {"cabin", no_argument, nullptr, 0},
      {"dcam", no_argument, nullptr, 0},  // deprecated alias
      {"wide-road", no_argument, nullptr, 0},
      {"ecam", no_argument, nullptr, 0},  // deprecated alias
      {"no-loop", no_argument, nullptr, 0},
      {"no-cache", no_argument, nullptr, 0},
      {"qcam", no_argument, nullptr, 0},
      {"no-hw-decoder", no_argument, nullptr, 0},
      {"no-vipc", no_argument, nullptr, 0},
      {"all", no_argument, nullptr, 0},
      {"benchmark", no_argument, nullptr, 0},
      {"headless", no_argument, nullptr, 0},
      {"help", no_argument, nullptr, 'h'},
      {nullptr, 0, nullptr, 0},  // Terminating entry
  };

  const std::map<std::string, REPLAY_FLAGS> flag_map = {
      {"cabin", REPLAY_FLAG_CABIN_CAMERA},
      {"dcam", REPLAY_FLAG_CABIN_CAMERA},  // deprecated alias
      {"wide-road", REPLAY_FLAG_WIDE_ROAD},
      {"ecam", REPLAY_FLAG_WIDE_ROAD},  // deprecated alias
      {"no-loop", REPLAY_FLAG_NO_LOOP},
      {"no-cache", REPLAY_FLAG_NO_FILE_CACHE},
      {"qcam", REPLAY_FLAG_QCAMERA},
      {"no-hw-decoder", REPLAY_FLAG_NO_HW_DECODER},
      {"no-vipc", REPLAY_FLAG_NO_VIPC},
      {"all", REPLAY_FLAG_ALL_SERVICES},
      {"benchmark", REPLAY_FLAG_BENCHMARK},
  };

  if (argc == 1) {
    std::cout << helpText;
    return false;
  }

  int opt, option_index = 0;
  while ((opt = getopt_long(argc, argv, "a:b:c:s:x:d:p:h", cli_options, &option_index)) != -1) {
    switch (opt) {
      case 'a': config.allow = split(optarg, ','); break;
      case 'b': config.block = split(optarg, ','); break;
      case 'c': config.cache_segments = std::atoi(optarg); break;
      case 's': config.start_seconds = std::atoi(optarg); break;
      case 'x': config.playback_speed = std::atof(optarg); break;
      case 'd': config.data_dir = optarg; break;
      case 'p': config.prefix = optarg; break;
      case 0: {
        std::string name = cli_options[option_index].name;
        if (name == "demo") config.route = DEMO_ROUTE;
        else if (name == "auto") config.auto_source = true;
        else if (name == "headless") config.headless = true;
        else config.flags |= flag_map.at(name);
        break;
      }
      case 'h': std::cout << helpText; return false;
      default: return false;
    }
  }

  // Check for a route name (first positional argument)
  if (config.route.empty() && optind < argc) {
    config.route = argv[optind];
  }

  if (config.route.empty()) {
    std::cerr << "No route provided. Use --help for usage information.\n";
    return false;
  }

  return true;
}

int main(int argc, char *argv[]) {
#ifdef __APPLE__
  // With all sockets opened, we might hit the default limit of 256 on macOS
  util::set_file_descriptor_limit(1024);
#endif

  // The vendored ncurses static library has a wrong compiled-in terminfo path.
  // Point it at the system terminfo database if not already set.
  setenv("TERMINFO_DIRS", "/usr/share/terminfo:/lib/terminfo:/usr/lib/terminfo", 0);

  ReplayConfig config;

  if (!parseArgs(argc, argv, config)) {
    return 1;
  }

  std::unique_ptr<OpenpilotPrefix> op_prefix;
  if (!config.prefix.empty()) {
    op_prefix = std::make_unique<OpenpilotPrefix>(config.prefix);
  }

  Replay replay(config.route, config.allow, config.block, nullptr, config.flags, config.data_dir, config.auto_source);
  if (config.cache_segments > 0) {
    replay.setSegmentCacheLimit(config.cache_segments);
  }
  if (config.playback_speed > 0) {
    replay.setSpeed(std::clamp(config.playback_speed, ConsoleUI::speed_array.front(), ConsoleUI::speed_array.back()));
  }
  if (!replay.load()) {
    return 1;
  }

  if (config.flags & REPLAY_FLAG_BENCHMARK) {
    replay.start(config.start_seconds);
    replay.waitForFinished();

    const auto &stats = replay.getBenchmarkStats();
    uint64_t process_start = stats.process_start_ts;

    std::cout << "\n===== REPLAY BENCHMARK RESULTS =====\n";
    std::cout << "Route: " << replay.route().name() << "\n\n";

    std::cout << "TIMELINE:\n";
    std::cout << "  t=0 ms        process start\n";
    for (const auto &[ts, event] : stats.timeline) {
      double ms = (ts - process_start) / 1e6;
      std::cout << "  t=" << std::fixed << std::setprecision(0) << ms << " ms"
                << std::string(std::max(1, 8 - static_cast<int>(std::to_string(static_cast<int>(ms)).length())), ' ')
                << event << "\n";
    }

    return 0;
  }

  if (config.headless) {
    replay.start(config.start_seconds);
    return runHeadlessLoop(replay, replay.route().name());
  }

  ConsoleUI console_ui(&replay);
  replay.start(config.start_seconds);
  return console_ui.exec();
}
