#include "kcan_sdk.h"
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <csignal>
#include <cstdlib>

using namespace kcan_sdk;

static KcanSDK* g_sdk = nullptr;

static void on_sigint(int) {
  std::cerr << "\n[signal] Ctrl+C -> stop\n";
  if (g_sdk) {
    g_sdk->stop_sync();
    g_sdk->disconnect();
  }
  std::_Exit(0);
}

static void print_states(const std::vector<JointState>& st) {
  std::cout << "\033[H";
  for (const auto& js : st) {
    std::cout << std::fixed << std::setprecision(3)
              << "  " << js.name
              << ": pos=" << std::setw(7) << js.position
              << ", vel=" << std::setw(7) << js.velocity
              << ", tor=" << std::setw(7) << js.torque
              << "\n";
  }
  std::cout << "------------------------------------\n";
  std::cout.flush();
}

static void usage(const char* prog) {
  std::cerr <<
    "Usage:\n"
    "  " << prog << " <robot_ip> <remote_port> <local_port> [joint_count] [sync_ms]\n"
    "\n"
    "Example:\n"
    "  " << prog << " 169.254.200.10 21000 21001 6 2\n"
    "  " << prog << " 169.254.200.11 22000 22001 6 2\n";
}

int main(int argc, char** argv) {
  std::signal(SIGINT, on_sigint);
  std::cout << "\033[2J\033[H";

  // defaults
  std::string ip = "169.254.200.10";
  int remote_port = 21000;
  int local_port  = 21001;
  int joint_count = 6;
  float sync_sec  = 0.002f; // 2ms

  if (argc < 4) {
    usage(argv[0]);
    return 1;
  }

  ip = argv[1];
  remote_port = std::atoi(argv[2]);
  local_port  = std::atoi(argv[3]);
  if (argc >= 5) joint_count = std::stoi(argv[4]);
  if (argc >= 6) sync_sec = std::stof(argv[5]) / 1000.0f; // ms 입력

  KcanSDK sdk(joint_count);
  g_sdk = &sdk;

  if (!sdk.connect(ip, remote_port, local_port)) {
    std::cerr << "❌ connect failed: " << ip << " " << remote_port << " " << local_port << "\n";
    usage(argv[0]);
    return 1;
  }

  // 모니터는 보통 전체 operational broadcast로 충분
  sdk.send_operational(0x00);
  sdk.start_sync(sync_sec);

  while (true) {
    print_states(sdk.get_joint_states());
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}