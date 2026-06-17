#include "kcan_sdk.h"

#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <csignal>
#include <string>
#include <vector>
#include <atomic>
#include <cstdlib>

using namespace kcan_sdk;

static std::atomic<bool> g_stop{false};
static void on_sigint(int) { g_stop.store(true); }

static void usage(const char* prog) {
  std::cerr
    << "Usage:\n"
    << "  " << prog << " <robot_ip> <remote_port> <local_port>\n"
    << "\n"
    << "Example:\n"
    << "  " << prog << " 169.254.200.10 21000 21001\n"
    << "  " << prog << " 169.254.200.11 22000 22001\n";
}

static void print_states(const std::vector<JointState>& st) {
  std::cout << "\033[H";
  for (const auto& js : st) {
    std::cout << std::fixed << std::setprecision(3)
              << "  " << std::setw(10) << js.name
              << " | pos=" << std::setw(8) << js.position
              << "  vel=" << std::setw(8) << js.velocity
              << "  tor=" << std::setw(8) << js.torque
              << "\n";
  }
  std::cout << "--------------------------------------------------\n";
  std::cout.flush();
}

int main(int argc, char** argv) {
  std::signal(SIGINT, on_sigint);

  if (argc < 4) { usage(argv[0]); return 1; }

  const std::string ip = argv[1];
  const int remote_port = std::atoi(argv[2]);
  const int local_port  = std::atoi(argv[3]);

  // ============================
  // 0) 사용자 설정
  // ============================
  std::vector<float> targets = {1.0f, 1.0f, 0, 0, 0, 0, 0};
  std::vector<uint8_t> modes = {1, 3, 1, 1, 1, 1, 1}; // 1=torque,2=vel,3=pos

  const int timeout_ms = 300;
  const float hz = 20.0f;
  const int period_ms = (int)(1000.0f / hz);
  const float sync_sec = 1.0f / hz;
  const int mon_ms = 100;
  // ============================

  if (targets.empty() || targets.size() > 16) {
    std::cerr << "❌ targets must be 1..16 floats\n";
    return 1;
  }
  if (modes.size() != targets.size()) {
    std::cerr << "❌ modes.size() must match targets.size()\n";
    return 1;
  }

  KcanSDK sdk(7);

  if (!sdk.connect(ip, remote_port, local_port)) {
    std::cerr << "❌ connect failed: " << ip << " " << remote_port << " " << local_port << "\n";
    return 1;
  }

  sdk.send_preoperational(0x00);

  std::cerr << "[SET] control_mode per joint\n";
  for (size_t i = 0; i < modes.size(); ++i) {
    const uint8_t nid = (uint8_t)(i + 1);
    if (!sdk.set_control_mode(nid, modes[i], timeout_ms)) {
      std::cerr << "  ❌ node " << (int)nid << " set_control_mode failed, abort=0x"
                << std::hex << sdk.last_sdo_abort_code() << std::dec << "\n";
    } else {
      std::cerr << "  node " << (int)nid << " mode=" << (int)modes[i] << "\n";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }

  std::cerr << "[NMT] Operational (broadcast)\n";
  sdk.send_operational(0x00);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  std::cerr << "[SET] run=1 per joint\n";
  for (size_t i = 0; i < targets.size(); ++i) {
    const uint8_t nid = (uint8_t)(i + 1);
    if (!sdk.set_run(nid, true, timeout_ms)) {
      std::cerr << "  ❌ node " << (int)nid << " set_run(true) failed, abort=0x"
                << std::hex << sdk.last_sdo_abort_code() << std::dec << "\n";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }

  sdk.start_sync(sync_sec);

  std::cout << "\033[2J\033[H";
  std::atomic<bool> mon_running{true};
  std::thread mon_th([&]() {
    while (!g_stop.load() && mon_running.load()) {
      print_states(sdk.get_joint_states());
      std::this_thread::sleep_for(std::chrono::milliseconds(mon_ms));
    }
  });

  std::cerr << "[TX] send_joint_command @ " << hz << " Hz (Ctrl+C to stop)\n";
  while (!g_stop.load()) {
    if (!sdk.send_joint_command(targets)) {
      std::cerr << "[TX] send_joint_command FAIL\n";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
  }

  std::cerr << "\n[STOP] run=0, NMT stop, sync off...\n";
  for (size_t i = 0; i < targets.size(); ++i) {
    const uint8_t nid = (uint8_t)(i + 1);
    sdk.set_run(nid, false, timeout_ms);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }

  sdk.send_stop(0x00);
  sdk.stop_sync();

  mon_running.store(false);
  if (mon_th.joinable()) mon_th.join();

  sdk.disconnect();
  return 0;
}