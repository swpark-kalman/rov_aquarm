#include "kcan_sdk.h"
#include <iostream>
#include <vector>
#include <string>
#include <cstdlib>

using namespace kcan_sdk;

// 실행:
//  ./test_write_tutorial <robot_ip> <remote_port> <local_port>
// 예:
//  ./test_write_tutorial 169.254.200.10 21000 21001
//  ./test_write_tutorial 169.254.200.11 22000 22001

static void usage(const char* prog) {
  std::cerr <<
    "Usage:\n"
    "  " << prog << " <robot_ip> <remote_port> <local_port>\n"
    "\n"
    "Examples:\n"
    "  " << prog << " 169.254.200.10 21000 21001\n"
    "  " << prog << " 169.254.200.11 22000 22001\n";
}

static bool writable_key_or_die(const std::string& key) {
  const auto* e = KcanSDK::find_od(key);
  if (!e) {
    std::cerr << "❌ unknown OD key: " << key << "\n";
    return false;
  }
  if (!e->access || std::string(e->access).find('w') == std::string::npos) {
    std::cerr << "❌ not writable key: " << key
              << " (access=" << (e->access ? e->access : "?") << ")\n";
    return false;
  }
  return true;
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

  const std::vector<std::pair<std::string, double>> kvs = {
    {"control_mode", 1},
    {"position_kp", 3.0},
  };

  const int timeout_ms      = 300;
  const bool do_save        = false;
  const int save_timeout_ms = 800;

  for (const auto& kv : kvs) {
    if (!writable_key_or_die(kv.first)) return 2;
  }

  KcanSDK sdk(7);
  if (!sdk.connect(ip, remote_port, local_port)) {
    std::cerr << "❌ connect failed: " << ip << " " << remote_port << " " << local_port << "\n";
    return 1;
  }

  sdk.send_preoperational(node_id);

  if (!sdk.write_od_values_by_key(node_id, kvs, do_save, timeout_ms, save_timeout_ms)) {
    const uint32_t abort = sdk.last_sdo_abort_code();
    std::cerr << "❌ write failed, last SDO abort=0x" << std::hex << abort << std::dec << "\n";
    sdk.disconnect();
    return 3;
  }

  std::cout << "write ok. read-back:\n";
  for (const auto& kv : kvs) {
    double out = 0.0;
    if (sdk.read_od_value_by_key(node_id, kv.first, out, timeout_ms)) {
      std::cout << "  " << kv.first << " = " << out << "\n";
    } else {
      std::cout << "  " << kv.first << " = (read failed, abort=0x"
                << std::hex << sdk.last_sdo_abort_code() << std::dec << ")\n";
    }
  }

  sdk.disconnect();
  return 0;
}