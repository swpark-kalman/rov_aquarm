#include "kcan_sdk.h"

#include <iostream>
#include <string>
#include <cstdlib>
#include <unordered_map>
#include <vector>
#include <algorithm>
#include <sstream>

using namespace kcan_sdk;

static void usage(const char* prog) {
  std::cerr
    << "Usage:\n"
    << "  " << prog << " <robot_ip> <remote_port> <local_port> <node_id|node_list|range|all>\n"
    << "           [--timeout_ms=300] [--save] [--save_timeout_ms=500] --<key>=<value> [--<key>=<value> ...]\n"
    << "\n"
    << "Node selector:\n"
    << "  - single: 2\n"
    << "  - list  : 1,2,3,4,5,6\n"
    << "  - range : 1-6\n"
    << "  - all   : all   (=> 1..6)\n"
    << "\n"
    << "Examples:\n"
    << "  " << prog << " 169.254.200.10 21000 21001 2 --control_mode=1\n"
    << "  " << prog << " 169.254.200.11 22000 22001 1-6 --position_kp=30 --position_ki=0.5 --save\n";
}

static int parse_int_opt(int argc, char** argv, const std::string& prefix, int def_val) {
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a.rfind(prefix, 0) == 0) return std::stoi(a.substr(prefix.size()));
  }
  return def_val;
}

static bool has_flag(int argc, char** argv, const std::string& f) {
  for (int i = 1; i < argc; ++i) if (std::string(argv[i]) == f) return true;
  return false;
}

static int first_option_index(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) if (std::string(argv[i]).rfind("--", 0) == 0) return i;
  return argc;
}

static std::unordered_map<std::string, std::string> parse_kv_from(int argc, char** argv, int start_i) {
  std::unordered_map<std::string, std::string> m;
  for (int i = start_i; i < argc; ++i) {
    std::string a = argv[i];
    if (a.rfind("--", 0) != 0) continue;

    if (a == "--save") continue;
    if (a.rfind("--timeout_ms=", 0) == 0) continue;
    if (a.rfind("--save_timeout_ms=", 0) == 0) continue;

    const size_t eq = a.find('=');
    if (eq == std::string::npos) continue;

    std::string key = a.substr(2, eq - 2);
    std::string val = a.substr(eq + 1);
    if (!key.empty() && !val.empty()) m[key] = val;
  }
  return m;
}

static bool access_has_w(const char* acc) {
  if (!acc) return false;
  for (const char* p = acc; *p; ++p) if (*p == 'w') return true;
  return false;
}

static bool parse_node_selector(const std::string& s, std::vector<uint8_t>& out_nodes) {
  out_nodes.clear();
  auto push_nid = [&](int n) { if (n >= 1 && n <= 127) out_nodes.push_back((uint8_t)n); };

  if (s == "all" || s == "ALL") {
    for (int n = 1; n <= 6; ++n) push_nid(n);
  } else if (s.find(',') != std::string::npos) {
    std::stringstream ss(s);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
      if (tok.empty()) continue;
      try { push_nid(std::stoi(tok)); } catch (...) { return false; }
    }
  } else if (s.find('-') != std::string::npos) {
    const size_t dash = s.find('-');
    if (dash == 0 || dash + 1 >= s.size()) return false;
    int a = 0, b = 0;
    try { a = std::stoi(s.substr(0, dash)); b = std::stoi(s.substr(dash + 1)); }
    catch (...) { return false; }
    if (a > b) std::swap(a, b);
    for (int n = a; n <= b; ++n) push_nid(n);
  } else {
    try { push_nid(std::stoi(s)); } catch (...) { return false; }
  }

  std::sort(out_nodes.begin(), out_nodes.end());
  out_nodes.erase(std::unique(out_nodes.begin(), out_nodes.end()), out_nodes.end());
  return !out_nodes.empty();
}

int main(int argc, char** argv) {
  if (argc < 5) { usage(argv[0]); return 1; }

  const std::string ip = argv[1];
  const int remote_port = std::atoi(argv[2]);
  const int local_port  = std::atoi(argv[3]);
  const std::string node_sel = argv[4];

  std::vector<uint8_t> nodes;
  if (!parse_node_selector(node_sel, nodes)) {
    std::cerr << "invalid node selector: " << node_sel << "\n";
    usage(argv[0]);
    return 1;
  }

  const int timeout_ms = parse_int_opt(argc, argv, "--timeout_ms=", 300);
  const int save_timeout_ms = parse_int_opt(argc, argv, "--save_timeout_ms=", 500);
  const bool do_save = has_flag(argc, argv, "--save");

  const int kv_start = first_option_index(argc, argv);
  auto kv_map = parse_kv_from(argc, argv, kv_start);

  if (kv_map.empty()) {
    std::cerr << "No --key=value provided.\n\n";
    usage(argv[0]);
    return 1;
  }

  std::vector<std::pair<std::string, double>> kvs;
  kvs.reserve(kv_map.size());

  bool keys_ok = true;
  for (const auto& it : kv_map) {
    const std::string& key  = it.first;
    const std::string& sval = it.second;

    const auto* e = KcanSDK::find_od(key);
    if (!e) {
      std::cerr << "[WARN] unknown key: " << key << "\n";
      keys_ok = false;
      continue;
    }
    if (!access_has_w(e->access)) {
      std::cerr << "[WARN] key is not writable: " << key
                << " (access=" << (e->access ? e->access : "?") << ")\n";
      keys_ok = false;
      continue;
    }

    double v = 0.0;
    try { v = std::stod(sval); }
    catch (...) {
      std::cerr << "[WARN] bad value for " << key << ": " << sval << "\n";
      keys_ok = false;
      continue;
    }

    kvs.push_back({key, v});
  }

  if (kvs.empty()) {
    std::cerr << "No valid writable keys to write.\n";
    return 2;
  }

  KcanSDK sdk(7);
  if (!sdk.connect(ip, remote_port, local_port)) {
    std::cerr << "❌ connect failed: " << ip << " " << remote_port << " " << local_port << "\n";
    return 1;
  }

  bool overall_ok = true;

  for (uint8_t nid : nodes) {
    std::cout << "\n========== NODE " << int(nid) << " ==========\n";
    (void)sdk.send_preoperational(nid);

    bool ok = sdk.write_od_values_by_key(nid, kvs, do_save, timeout_ms, save_timeout_ms);

    if (!ok) {
      overall_ok = false;
      const uint32_t abort = sdk.last_sdo_abort_code();
      std::cerr << "❌ node " << int(nid) << " write failed\n";
      if (abort != 0) std::cerr << "[SDO] last abort code: 0x" << std::hex << abort << std::dec << "\n";
    } else {
      std::cout << "✅ node " << int(nid) << " write ok\n";
    }

    for (const auto& kv : kvs) std::cout << "[REQ] " << kv.first << "=" << kv.second << "\n";
    std::cout << (do_save
      ? "[INFO] --save given: attempted persist (only if any saveable key touched)\n"
      : "[INFO] --save not given: RAM-only change (not persisted)\n");
  }

  sdk.disconnect();
  return (keys_ok && overall_ok) ? 0 : 2;
}