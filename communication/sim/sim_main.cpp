// kuka_sim_robot - pretends to be the KRC so the GUI / ROS node can be
// developed without a robot.
//
//   kuka_sim_robot [--bind 127.0.0.1] [--state-port 54600] [--cmd-port 54601]
//                  [--period-ms 20]
//
// Point robot_ip in config/kuka_bridge.yaml to the bind address.
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include "robot_simulator.hpp"

namespace {
volatile std::sig_atomic_t g_stop = 0;
void onSignal(int) { g_stop = 1; }

void usage() {
  std::cout << "usage: kuka_sim_robot [--bind ADDR] [--state-port N] [--cmd-port N] [--period-ms N]\n";
}
}  // namespace

int main(int argc, char** argv) {
  kuka_bridge::sim::RobotSimulator::Options opts;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto value = [&]() -> const char* {
      if (i + 1 >= argc) {
        usage();
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--bind") opts.bind_address = value();
    else if (arg == "--state-port") opts.state_port = static_cast<std::uint16_t>(std::atoi(value()));
    else if (arg == "--cmd-port") opts.command_port = static_cast<std::uint16_t>(std::atoi(value()));
    else if (arg == "--period-ms") opts.state_period_ms = std::max(1, std::atoi(value()));
    else if (arg == "-h" || arg == "--help") {
      usage();
      return 0;
    } else {
      std::cerr << "unknown argument: " << arg << "\n";
      usage();
      return 2;
    }
  }

  std::mutex out_mutex;
  kuka_bridge::sim::RobotSimulator sim(opts, [&](const std::string& msg) {
    std::lock_guard<std::mutex> lock(out_mutex);
    const std::time_t t = std::time(nullptr);
    char ts[16];
    std::strftime(ts, sizeof(ts), "%H:%M:%S", std::localtime(&t));
    std::cout << "[" << ts << "] " << msg << std::endl;
  });

  std::string error;
  if (!sim.start(&error)) {
    std::cerr << "failed to start simulator: " << error << "\n";
    return 1;
  }
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  while (g_stop == 0) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  sim.stop();
  return 0;
}
