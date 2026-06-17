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

static void on_sigint(int) {
  g_stop.store(true);
}

static void usage(const char* prog) {
  std::cerr <<
    "Usage:\n"
    "  " << prog << " <robot_ip> <remote_port> <local_port> <j1> <j2> ... <jN>\n"
    "\n"
    "Default behavior (no flags needed):\n"
    "  - init ON   : NMT operational(broadcast) + set mode=3 + run=1\n"
    "  - sync ON   : send SYNC @ 20 Hz\n"
    "  - send ON   : RPDO1 broadcast (0x200, 64B) every cycle\n"
    "  - monitor ON: print joint states every 100 ms\n"
    "\n"
    "Example:\n"
    "  " << prog << " 169.254.200.10 21000 21001 0 0 0 0 0 0\n"
    "  " << prog << " 169.254.200.11 22000 22001 0 0 0 0 0 0\n";
}

static void print_states(const std::vector<JointState>& st) {
  std::cout << "\033[H"; // cursor home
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

  if (argc < 5) {
    usage(argv[0]);
    return 1;
  }

  const std::string ip = argv[1];
  const int remote_port = std::atoi(argv[2]);
  const int local_port  = std::atoi(argv[3]);

  // 목표값 파싱: argv[4..]가 joint targets
  std::vector<float> targets;
  for (int i = 4; i < argc; ++i) {
    targets.push_back(std::stof(argv[i]));
  }

  if (targets.empty()) {
    usage(argv[0]);
    return 1;
  }
  if ((int)targets.size() > 16) {
    std::cerr << "❌ too many targets: " << targets.size()
              << " (RPDO1 broadcast-slot supports up to 16)\n";
    return 1;
  }

  // ---- defaults ----
  const int joint_count = 7;      // 모니터용 joint_count (너 시스템에 맞게 조정 가능)
  const int mode = 3;             // position mode
  const float hz = 20.0f;         // send rate
  const int period_ms = (int)(1000.0f / hz);
  const int mon_ms = 100;         // monitor period
  const float sync_sec = 1.0f / hz;

  std::cerr << "[ARGS] ip=" << ip
            << " remote=" << remote_port
            << " local=" << local_port
            << " targets=" << targets.size()
            << " (node 1.." << targets.size() << ")\n";
  std::cerr << "[DEFAULT] init=ON mode=3 run=1 sync=ON@20Hz monitor=ON\n";

  KcanSDK sdk(joint_count);

  if (!sdk.connect(ip, remote_port, local_port)) {
    std::cerr << "❌ connect failed: " << ip << " " << remote_port << " " << local_port << "\n";
    usage(argv[0]);
    return 1;
  }

  // ---- INIT (기본으로 항상 수행) ----
  // 1) NMT operational broadcast (전체)
  std::cerr << "[INIT] NMT Operational (broadcast)\n";
  (void)sdk.send_operational(0x00);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  // 2) 각 node에 대해 Control Mode 설정
  for (int i = 0; i < (int)targets.size(); ++i) {
    const uint8_t nid = (uint8_t)(i + 1);
    std::cerr << "[INIT] node " << (int)nid << " set mode=" << mode << "\n";
    (void)sdk.set_control_mode(nid, (uint8_t)mode);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  // 3) 각 node에 대해 Run ON
  for (int i = 0; i < (int)targets.size(); ++i) {
    const uint8_t nid = (uint8_t)(i + 1);
    std::cerr << "[INIT] node " << (int)nid << " run=1\n";
    (void)sdk.set_run(nid, true);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }

  // ---- SYNC start ----
  sdk.start_sync(sync_sec);

  // ---- monitor thread ----
  std::cout << "\033[2J\033[H"; // clear + home
  std::atomic<bool> mon_running{true};
  std::thread mon_th([&]() {
    while (!g_stop.load() && mon_running.load()) {
      print_states(sdk.get_joint_states());
      std::this_thread::sleep_for(std::chrono::milliseconds(mon_ms));
    }
  });

  // ---- TX loop ----
  std::cerr << "[TX] streaming... Ctrl+C to stop\n";
  while (!g_stop.load()) {
    if (!sdk.send_joint_command(targets)) {
      std::cerr << "[TX] send_joint_command FAIL\n";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
  }

  std::cerr << "\n[STOP] stopping...\n";

  // run off
  for (int i = 0; i < (int)targets.size(); ++i) {
    const uint8_t nid = (uint8_t)(i + 1);
    (void)sdk.set_run(nid, false);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  (void)sdk.send_stop(0);

  sdk.stop_sync();

  mon_running.store(false);
  if (mon_th.joinable()) mon_th.join();

  sdk.disconnect();
  return 0;
}