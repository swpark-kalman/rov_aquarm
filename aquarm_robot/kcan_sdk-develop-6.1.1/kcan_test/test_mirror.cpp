#include "kcan_sdk.h"

#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <string>

using namespace kcan_sdk;

static KcanSDK* g_sdk = nullptr;

static void on_sigint(int) {
  std::cerr << "\n[signal] Ctrl+C -> stop\n";
  if (g_sdk) {
    g_sdk->stop_sync();
    g_sdk->disconnect();
    g_sdk->disable_can_mirror();
  }
  std::_Exit(0);
}

static void print_states(const std::vector<JointState>& st,
                         const std::string& mirror_ifname,
                         bool mirror_enabled) {
  std::cout << "\033[H";
  std::cout << "[mirror] "
            << (mirror_enabled ? "enabled" : "disabled");
  if (mirror_enabled) {
    std::cout << " -> " << mirror_ifname;
  }
  std::cout << "\n\n";

  for (const auto& js : st) {
    std::cout << std::fixed << std::setprecision(3)
              << "  " << js.name
              << ": pos=" << std::setw(8) << js.position
              << ", vel=" << std::setw(8) << js.velocity
              << ", tor=" << std::setw(8) << js.torque
              << "\n";
  }
  std::cout << "------------------------------------\n";
  std::cout.flush();
}

static void usage(const char* prog) {
  std::cerr
    << "Usage:\n"
    << "  " << prog << " <robot_ip> <remote_port> <local_port> [joint_count] [sync_ms] [--mirror <ifname>] [--no-mirror]\n"
    << "\n"
    << "Default mirror mapping:\n"
    << "  169.254.200.10 21000 21001 -> vcan1\n"
    << "  169.254.200.11 22000 22001 -> vcan2\n"
    << "\n"
    << "Examples:\n"
    << "  " << prog << " 169.254.200.10 21000 21001 6 \n"
    << "  " << prog << " 169.254.200.11 22000 22001 6 \n"
    << "  " << prog << " 169.254.200.10 21000 21001 6 --mirror vcan4\n"
    << "  " << prog << " 169.254.200.11 22000 22001 6 -no-mirror\n";
}

static std::string default_mirror_ifname(const std::string& ip,
                                         int remote_port,
                                         int local_port) {
  if (ip == "169.254.200.10" && remote_port == 21000 && local_port == 21001) {
    return "vcan1";
  }
  if (ip == "169.254.200.11" && remote_port == 22000 && local_port == 22001) {
    return "vcan2";
  }
  return "";
}

int main(int argc, char** argv) {
  std::signal(SIGINT, on_sigint);
  std::cout << "\033[2J\033[H";

  if (argc < 4) {
    usage(argv[0]);
    return 1;
  }

  // positional defaults
  std::string ip = argv[1];
  int remote_port = std::atoi(argv[2]);
  int local_port  = std::atoi(argv[3]);
  int joint_count = 6;
  float sync_sec  = 0.002f;  // 2 ms

  // optional positional
  int next_arg = 4;
  if (argc > next_arg && std::string(argv[next_arg]).rfind("--", 0) != 0) {
    joint_count = std::stoi(argv[next_arg]);
    ++next_arg;
  }
  if (argc > next_arg && std::string(argv[next_arg]).rfind("--", 0) != 0) {
    sync_sec = std::stof(argv[next_arg]) / 1000.0f;  // ms -> sec
    ++next_arg;
  }

  // mirror option
  bool mirror_enabled = false;
  std::string mirror_ifname = default_mirror_ifname(ip, remote_port, local_port);

  for (int i = next_arg; i < argc; ++i) {
    const std::string arg = argv[i];

    if (arg == "--no-mirror") {
      mirror_enabled = false;
      mirror_ifname.clear();
    } else if (arg == "--mirror") {
      if (i + 1 >= argc) {
        std::cerr << "❌ --mirror requires interface name\n";
        usage(argv[0]);
        return 1;
      }
      mirror_enabled = true;
      mirror_ifname = argv[++i];
    } else {
      std::cerr << "❌ unknown option: " << arg << "\n";
      usage(argv[0]);
      return 1;
    }
  }

  KcanSDK sdk(joint_count);
  g_sdk = &sdk;

  if (mirror_enabled) {
    if (mirror_ifname.empty()) {
      std::cerr << "❌ no default mirror mapping for "
                << ip << " " << remote_port << " " << local_port << "\n";
      std::cerr << "   use --mirror <ifname> explicitly, e.g. --mirror vcan4\n";
      return 1;
    }

    if (!sdk.enable_can_mirror(mirror_ifname)) {
      std::cerr << "❌ enable_can_mirror failed: " << mirror_ifname << "\n";
      std::cerr << "   check that interface exists and is UP.\n";
      std::cerr << "   example:\n";
      std::cerr << "     sudo modprobe vcan\n";
      std::cerr << "     sudo ip link add dev " << mirror_ifname << " type vcan\n";
      std::cerr << "     sudo ip link set up " << mirror_ifname << "\n";
      return 1;
    }

    std::cout << "[mirror] enabled on " << mirror_ifname << "\n";
  } else {
    std::cout << "[mirror] disabled\n";
  }

  if (!sdk.connect(ip, remote_port, local_port)) {
    std::cerr << "❌ connect failed: "
              << ip << " " << remote_port << " " << local_port << "\n";
    usage(argv[0]);
    return 1;
  }

  std::cout << "[udp] connected to " << ip
            << ":" << remote_port
            << " (local " << local_port << ")\n";

  sdk.send_operational(0x00);
  sdk.start_sync(sync_sec);

  while (true) {
    print_states(sdk.get_joint_states(),
                 mirror_ifname,
                 sdk.is_can_mirror_enabled());
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  return 0;
}