#include "kcan_sdk.h"
#include <cstring>

namespace kcan_sdk {

// builtin_od.inc 는 반드시 "OdEntry initializer 목록"만 포함해야 함.
// 예)
// {"control_mode", 0x2100, 0x00, KcanSDK::OdType::U8, "Control Mode", true, "rw"},
static const KcanSDK::OdEntry g_od[] = {
#include "builtin_od.inc"
};

const KcanSDK::OdEntry* KcanSDK::od_table(size_t& out_n) {
  out_n = sizeof(g_od) / sizeof(g_od[0]);
  return g_od;
}

const KcanSDK::OdEntry* KcanSDK::find_od(const std::string& key) {
  size_t n = 0;
  const OdEntry* t = od_table(n);
  for (size_t i = 0; i < n; ++i) {
    if (t[i].key && key == t[i].key) return &t[i];
  }
  return nullptr;
}

} // namespace kcan_sdk