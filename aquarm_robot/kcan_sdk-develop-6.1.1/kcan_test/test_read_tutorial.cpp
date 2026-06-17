#include "kcan_sdk.h"
#include <iostream>
#include <iomanip>
#include <vector>
#include <string>
#include <cstdlib>

using namespace kcan_sdk;

// 실행:
//  ./test_read_tutorial <robot_ip> <remote_port> <local_port>
// 예:
//  ./test_read_tutorial 169.254.200.10 21000 21001
//  ./test_read_tutorial 169.254.200.11 22000 22001

static void usage(const char* prog) {
  std::cerr <<
    "Usage:\n"
    "  " << prog << " <robot_ip> <remote_port> <local_port>\n"
    "\n"
    "Examples:\n"
    "  " << prog << " 169.254.200.10 21000 21001\n"
    "  " << prog << " 169.254.200.11 22000 22001\n";
}

static void print_item(const KcanSDK::OdEntry* e, double v) {
  std::cout << "  " << std::setw(24) << e->key << " = " << std::fixed << std::setprecision(6) << v
            << "    (" << (e->label ? e->label : "")
            << ", 0x" << std::hex << std::setw(4) << std::setfill('0') << e->index
            << ":" << std::setw(2) << (int)e->sub
            << std::dec << std::setfill(' ') << ")\n";
}

int main(int argc, char** argv) {
  if (argc < 4) { usage(argv[0]); return 1; }

  const std::string ip = argv[1];
  const int remote_port = std::atoi(argv[2]);
  const int local_port  = std::atoi(argv[3]);

  if (ip.empty() || remote_port <= 0 || local_port <= 0) {
    std::cerr << "❌ invalid args: ip/ports\n";
    usage(argv[0]);
    return 1;
  }

  const uint8_t node_id = 2;
  const int timeout_ms = 300;

  KcanSDK sdk(7);

  if (!sdk.connect(ip, remote_port, local_port)) {
    std::cerr << "❌ connect failed: " << ip << " " << remote_port << " " << local_port << "\n";
    return 1;
  }

  sdk.send_preoperational(node_id);

  const std::vector<std::string> keys = {
    "control_mode",
    "position_kp",
    "position_ki",
    "torque_limit_max",
  };

  std::cout << "[READ-KEYS] node " << (int)node_id << "\n";
  for (const auto& key : keys) {
    const auto* e = KcanSDK::find_od(key);
    if (!e) {
      std::cout << "  " << std::setw(24) << key << " = (unknown key)\n";
      continue;
    }

    double v = 0.0;
    if (sdk.read_od_value(node_id, *e, v, timeout_ms)) {
      print_item(e, v);
    } else {
      std::cout << "  " << std::setw(24) << key << " = FAIL (abort=0x"
                << std::hex << sdk.last_sdo_abort_code() << std::dec << ")\n";
    }
  }

  sdk.disconnect();
  return 0;
}