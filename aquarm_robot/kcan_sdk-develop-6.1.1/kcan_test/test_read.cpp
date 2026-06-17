#include "kcan_sdk.h"

#include <iostream>
#include <iomanip>
#include <string>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <utility>

using namespace kcan_sdk;

static void usage(const char* prog) {
  std::cerr
    << "Usage:\n"
    << "  " << prog << " <robot_ip> <remote_port> <local_port> <node_id> [--all] [keys...] [--timeout_ms=300]\n"
    << "\n"
    << "Examples:\n"
    << "  " << prog << " 169.254.200.10 21000 21001 2 --all\n"
    << "  " << prog << " 169.254.200.11 22000 22001 2 position_kp\n";
}

static int parse_timeout(int argc, char** argv, int def_ms) {
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    const std::string p = "--timeout_ms=";
    if (a.rfind(p, 0) == 0) return std::stoi(a.substr(p.size()));
  }
  return def_ms;
}

static bool has_flag(int argc, char** argv, const std::string& flag) {
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == flag) return true;
  }
  return false;
}

static std::vector<std::string> collect_keys(int argc, char** argv, int start_i) {
  std::vector<std::string> keys;
  for (int i = start_i; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--all") continue;
    if (a.rfind("--timeout_ms=", 0) == 0) continue;
    if (!a.empty() && a[0] == '-') continue;
    keys.push_back(a);
  }
  return keys;
}

static void print_od_line(const KcanSDK::OdEntry* e, double v) {
  std::cout << "  " << std::setw(24) << e->key << " = ";
  if (e->type == KcanSDK::OdType::U8) std::cout << (int)std::lround(v);
  else std::cout << v;

  std::cout << "    (" << (e->label ? e->label : "") << ", 0x"
            << std::hex << std::setw(4) << std::setfill('0') << e->index
            << ":" << std::setw(2) << (int)e->sub
            << std::dec << std::setfill(' ') << ")\n";
}

int main(int argc, char** argv) {
  if (argc < 5) { usage(argv[0]); return 1; }

  const std::string ip = argv[1];
  const int remote_port = std::atoi(argv[2]);
  const int local_port  = std::atoi(argv[3]);

  const int nid_i = std::atoi(argv[4]);
  if (nid_i <= 0 || nid_i > 127) {
    std::cerr << "invalid node_id\n";
    return 1;
  }
  const uint8_t nid = (uint8_t)nid_i;

  const int timeout_ms = parse_timeout(argc, argv, 300);
  const bool read_all = has_flag(argc, argv, "--all");
  const auto keys = collect_keys(argc, argv, 5);

  if (!read_all && keys.empty()) {
    std::cerr << "No keys given. Use --all or provide one or more keys.\n\n";
    usage(argv[0]);
    return 1;
  }

  KcanSDK sdk(7);
  if (!sdk.connect(ip, remote_port, local_port)) {
    std::cerr << "❌ connect failed: " << ip << " " << remote_port << " " << local_port << "\n";
    return 1;
  }

  (void)sdk.send_preoperational(nid);
  std::cout << std::fixed << std::setprecision(6);

  bool ok_all = true;

  if (read_all) {
    std::vector<std::pair<const KcanSDK::OdEntry*, double>> items;
    const bool ok = sdk.read_all_od(nid, items, timeout_ms);

    std::cout << "[READ-ALL] node " << (int)nid
              << " (timeout_ms=" << timeout_ms << ")\n";

    for (const auto& it : items) print_od_line(it.first, it.second);
    ok_all &= ok;

  } else {
    std::cout << "[READ-KEYS] node " << (int)nid
              << " (timeout_ms=" << timeout_ms << ")\n";

    for (const auto& key : keys) {
      double v = 0.0;
      const bool ok = sdk.read_od_value_by_key(nid, key, v, timeout_ms);

      if (ok) {
        std::cout << "  " << std::setw(24) << key << " = " << v << "\n";
      } else {
        ok_all = false;
        std::cout << "  " << std::setw(24) << key << " = FAIL\n";
      }
    }
  }

  std::cout << "\nResult: " << (ok_all ? "OK" : "PARTIAL FAIL") << "\n";
  sdk.disconnect();
  return ok_all ? 0 : 2;
}