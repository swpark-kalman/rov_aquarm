#include "kcan_sdk.h"

#include <cstring>
#include <unistd.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <cerrno>
#include <ctime>
#include <cmath>
#include <cstdio>

#include <net/if.h>
#include <sys/ioctl.h>
#include <linux/can.h>
#include <linux/can/raw.h>

namespace kcan_sdk {

std::string get_version() { return KCAN_SDK_VERSION; }

static bool init_udp_socket_simple_(int& sock, int local_port) {
  sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (sock < 0) return false;

  // 100ms recv timeout
  struct timeval tv{0, 100000};
  (void)setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = INADDR_ANY;
  addr.sin_port = htons((uint16_t)local_port);

  if (bind(sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
    close(sock);
    sock = -1;
    return false;
  }
  return true;
}

static bool init_can_mirror_socket_(int& sock, const std::string& ifname) {
  sock = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (sock < 0) return false;

  const int enable_canfd = 1;
  if (setsockopt(sock, SOL_CAN_RAW, CAN_RAW_FD_FRAMES,
                 &enable_canfd, sizeof(enable_canfd)) < 0) {
    close(sock);
    sock = -1;
    return false;
  }

  struct ifreq ifr{};
  std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", ifname.c_str());
  if (ioctl(sock, SIOCGIFINDEX, &ifr) < 0) {
    close(sock);
    sock = -1;
    return false;
  }

  struct sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
    close(sock);
    sock = -1;
    return false;
  }

  return true;
}

// endian helpers
void KcanSDK::put_f32_le_(uint8_t* p, float v) {
  uint32_t u = 0;
  std::memcpy(&u, &v, 4);
  p[0] = (uint8_t)(u & 0xFF);
  p[1] = (uint8_t)((u >> 8) & 0xFF);
  p[2] = (uint8_t)((u >> 16) & 0xFF);
  p[3] = (uint8_t)((u >> 24) & 0xFF);
}

void KcanSDK::put_u16_le_(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((v >> 8) & 0xFF);
}

void KcanSDK::put_u32_le_(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((v >> 8) & 0xFF);
  p[2] = (uint8_t)((v >> 16) & 0xFF);
  p[3] = (uint8_t)((v >> 24) & 0xFF);
}

uint16_t KcanSDK::get_u16_le_(const uint8_t* p) {
  return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

uint32_t KcanSDK::get_u32_le_(const uint8_t* p) {
  return (uint32_t)p[0]
       | ((uint32_t)p[1] << 8)
       | ((uint32_t)p[2] << 16)
       | ((uint32_t)p[3] << 24);
}

float KcanSDK::get_f32_le_(const uint8_t* p) {
  uint32_t u = get_u32_le_(p);
  float v = 0.0f;
  std::memcpy(&v, &u, 4);
  return v;
}

// ctor / dtor
KcanSDK::KcanSDK(int joint_count)
: joint_count_(joint_count),
  tpdo_last_(128),
  joint_states_(joint_count),
  nmt_states_(joint_count),
  joint_update_(joint_count)
{
  pthread_mutex_init(&sdo_mtx_, nullptr);
  pthread_cond_init(&sdo_cv_, nullptr);

  for (int i = 0; i < 128; ++i) {
    tpdo_last_[i].name = "node" + std::to_string(i);
  }
  for (int i = 0; i < joint_count_; ++i) {
    joint_states_[i].name = "joint" + std::to_string(i + 1);
    nmt_states_[i] = 0x00;
    joint_update_[i].store(false);  // atomic 초기화
  }
}

KcanSDK::~KcanSDK() {
  stop_sync();
  disconnect();
  disable_can_mirror();

  pthread_mutex_destroy(&sdo_mtx_);
  pthread_cond_destroy(&sdo_cv_);
}

// optional CAN mirror
bool KcanSDK::enable_can_mirror(const std::string& ifname) {
  disable_can_mirror();

  int s = -1;
  if (!init_can_mirror_socket_(s, ifname)) {
    return false;
  }

  mirror_can_sock_ = s;
  mirror_ifname_ = ifname;
  mirror_enabled_ = true;
  return true;
}

void KcanSDK::disable_can_mirror() {
  mirror_enabled_ = false;
  mirror_ifname_.clear();

  if (mirror_can_sock_ >= 0) {
    close(mirror_can_sock_);
    mirror_can_sock_ = -1;
  }
}

bool KcanSDK::is_can_mirror_enabled() const {
  return mirror_enabled_.load();
}

std::string KcanSDK::can_mirror_ifname() const {
  return mirror_ifname_;
}

bool KcanSDK::mirror_frame_to_can_(const canfd_frame_t& f) {
  if (!mirror_enabled_ || mirror_can_sock_ < 0) return false;

  struct canfd_frame cf{};
  cf.can_id = f.can_id;
  cf.len = f.len;
  cf.flags = f.flags;
  std::memcpy(cf.data, f.data, sizeof(cf.data));

  const ssize_t n = write(mirror_can_sock_, &cf, sizeof(cf));
  return n == (ssize_t)sizeof(cf);
}

// connect / disconnect (UDP-only)
bool KcanSDK::connect(const std::string& robot_ip, int remote_port, int local_port) {
  if (running_) return true;

  if (!init_udp_socket_simple_(sock_udp_, local_port)) return false;

  std::memset(&remote_addr_, 0, sizeof(remote_addr_));
  remote_addr_.sin_family = AF_INET;
  remote_addr_.sin_port = htons((uint16_t)remote_port);
  if (inet_pton(AF_INET, robot_ip.c_str(), &remote_addr_.sin_addr) != 1) {
    close(sock_udp_);
    sock_udp_ = -1;
    return false;
  }

  // SDO 상태 초기화
  pthread_mutex_lock(&sdo_mtx_);
  sdo_waiting_ = false;
  sdo_has_resp_ = false;
  last_sdo_abort_ = 0;
  std::memset(sdo_resp_, 0, sizeof(sdo_resp_));
  pthread_mutex_unlock(&sdo_mtx_);

  running_ = true;

  if (pthread_create(&rx_thread_, nullptr, rx_thread_fn, this) != 0) {
    running_ = false;
    close(sock_udp_);
    sock_udp_ = -1;
    return false;
  }
  rx_thread_started_ = true;
  return true;
}

void KcanSDK::disconnect() {
  running_ = false;

  if (rx_thread_started_) {
    pthread_join(rx_thread_, nullptr);
    rx_thread_started_ = false;
  }

  if (sock_udp_ >= 0) {
    close(sock_udp_);
    sock_udp_ = -1;
  }
}

// send_canfd
bool KcanSDK::send_canfd_(uint32_t can_id, const uint8_t* data, uint8_t len) {
  if (sock_udp_ < 0) return false;

  canfd_frame_t f{};
  f.can_id = (can_id & 0x7FFu);
  f.len = len;
  f.flags = 1;

  if (len > 0 && data) {
    std::memcpy(f.data, data, len);
  }

  if (mirror_enabled_) {
    (void)mirror_frame_to_can_(f);
  }

  const ssize_t n = sendto(sock_udp_, &f, sizeof(f), 0,
                           (struct sockaddr*)&remote_addr_, sizeof(remote_addr_));
  return n == (ssize_t)sizeof(f);
}

// SDO (expedited) timed wait
static bool timedwait_ms_(pthread_cond_t* cv, pthread_mutex_t* mtx, int timeout_ms) {
  if (timeout_ms <= 0) timeout_ms = 1;
  struct timespec ts{};
  clock_gettime(CLOCK_REALTIME, &ts);
  ts.tv_sec += timeout_ms / 1000;
  ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
  if (ts.tv_nsec >= 1000000000L) {
    ts.tv_sec += 1;
    ts.tv_nsec -= 1000000000L;
  }
  int rc = pthread_cond_timedwait(cv, mtx, &ts);
  return rc == 0;
}

// SDO expedited write/read (blocking)
bool KcanSDK::sdo_write_expedited_(uint8_t node_id, uint16_t index, uint8_t sub,
                                  const uint8_t* payload, uint8_t nbytes,
                                  int timeout_ms) {
  if (node_id == 0 || node_id > 127) return false;
  if (!(nbytes == 1 || nbytes == 2 || nbytes == 4)) return false;

  uint8_t cs = (nbytes == 1) ? 0x2F : (nbytes == 2) ? 0x2B : 0x23;
  uint8_t req[8]{};
  req[0] = cs;
  put_u16_le_(&req[1], index);
  req[3] = sub;
  if (payload && nbytes > 0) std::memcpy(&req[4], payload, nbytes);

  pthread_mutex_lock(&sdo_mtx_);
  if (sdo_waiting_) { pthread_mutex_unlock(&sdo_mtx_); return false; }
  last_sdo_abort_ = 0;
  sdo_waiting_ = true;
  sdo_wait_node_ = node_id;
  sdo_wait_index_ = index;
  sdo_wait_sub_ = sub;
  sdo_has_resp_ = false;
  std::memset(sdo_resp_, 0, sizeof(sdo_resp_));
  pthread_mutex_unlock(&sdo_mtx_);

  if (!send_canfd_(0x600u + node_id, req, 8)) {
    pthread_mutex_lock(&sdo_mtx_);
    sdo_waiting_ = false;
    pthread_mutex_unlock(&sdo_mtx_);
    return false;
  }

  pthread_mutex_lock(&sdo_mtx_);
  bool ok = false;
  while (!sdo_has_resp_) {
    if (!timedwait_ms_(&sdo_cv_, &sdo_mtx_, timeout_ms)) break;
  }
  if (sdo_has_resp_) {
    if (sdo_resp_[0] == 0x80) {
      last_sdo_abort_ = get_u32_le_(&sdo_resp_[4]);
      ok = false;
    } else {
      ok = (sdo_resp_[0] == 0x60);
    }
  }
  sdo_waiting_ = false;
  pthread_mutex_unlock(&sdo_mtx_);
  return ok;
}

bool KcanSDK::sdo_read_expedited_(uint8_t node_id, uint16_t index, uint8_t sub,
                                 uint8_t* out_payload, uint8_t& out_nbytes,
                                 int timeout_ms) {
  if (node_id == 0 || node_id > 127) return false;

  uint8_t req[8]{};
  req[0] = 0x40;
  put_u16_le_(&req[1], index);
  req[3] = sub;

  pthread_mutex_lock(&sdo_mtx_);
  if (sdo_waiting_) { pthread_mutex_unlock(&sdo_mtx_); return false; }
  last_sdo_abort_ = 0;
  sdo_waiting_ = true;
  sdo_wait_node_ = node_id;
  sdo_wait_index_ = index;
  sdo_wait_sub_ = sub;
  sdo_has_resp_ = false;
  std::memset(sdo_resp_, 0, sizeof(sdo_resp_));
  pthread_mutex_unlock(&sdo_mtx_);

  if (!send_canfd_(0x600u + node_id, req, 8)) {
    pthread_mutex_lock(&sdo_mtx_);
    sdo_waiting_ = false;
    pthread_mutex_unlock(&sdo_mtx_);
    return false;
  }

  pthread_mutex_lock(&sdo_mtx_);
  bool ok = false;
  while (!sdo_has_resp_) {
    if (!timedwait_ms_(&sdo_cv_, &sdo_mtx_, timeout_ms)) break;
  }
  if (sdo_has_resp_) {
    if (sdo_resp_[0] == 0x80) {
      last_sdo_abort_ = get_u32_le_(&sdo_resp_[4]);
      ok = false;
    } else {
      const uint8_t cs = sdo_resp_[0];
      if (cs == 0x4F) { out_nbytes = 1; ok = true; }
      else if (cs == 0x4B) { out_nbytes = 2; ok = true; }
      else if (cs == 0x43) { out_nbytes = 4; ok = true; }
      else if ((cs & 0xE0) == 0x40) {
        uint8_t n = (cs >> 2) & 0x03;
        out_nbytes = (uint8_t)(4 - n);
        ok = (out_nbytes == 1 || out_nbytes == 2 || out_nbytes == 4);
      } else {
        ok = false;
      }

      if (ok && out_payload) {
        std::memcpy(out_payload, &sdo_resp_[4], out_nbytes);
      }
    }
  }
  sdo_waiting_ = false;
  pthread_mutex_unlock(&sdo_mtx_);
  return ok;
}

uint32_t KcanSDK::last_sdo_abort_code() const {
  pthread_mutex_lock(&sdo_mtx_);
  uint32_t v = last_sdo_abort_;
  pthread_mutex_unlock(&sdo_mtx_);
  return v;
}

// public SDO wrappers
bool KcanSDK::sdo_write_u8(uint8_t node_id, uint16_t index, uint8_t sub, uint8_t val, int timeout_ms) {
  return sdo_write_expedited_(node_id, index, sub, &val, 1, timeout_ms);
}
bool KcanSDK::sdo_write_u16(uint8_t node_id, uint16_t index, uint8_t sub, uint16_t val, int timeout_ms) {
  uint8_t p[2]{}; put_u16_le_(p, val);
  return sdo_write_expedited_(node_id, index, sub, p, 2, timeout_ms);
}
bool KcanSDK::sdo_write_u32(uint8_t node_id, uint16_t index, uint8_t sub, uint32_t val, int timeout_ms) {
  uint8_t p[4]{}; put_u32_le_(p, val);
  return sdo_write_expedited_(node_id, index, sub, p, 4, timeout_ms);
}
bool KcanSDK::sdo_write_f32(uint8_t node_id, uint16_t index, uint8_t sub, float val, int timeout_ms) {
  uint8_t p[4]{}; put_f32_le_(p, val);
  return sdo_write_expedited_(node_id, index, sub, p, 4, timeout_ms);
}

bool KcanSDK::sdo_read_u8(uint8_t node_id, uint16_t index, uint8_t sub, uint8_t& out, int timeout_ms) {
  uint8_t p[4]{}; uint8_t n = 0;
  if (!sdo_read_expedited_(node_id, index, sub, p, n, timeout_ms)) return false;
  if (n != 1) return false;
  out = p[0];
  return true;
}
bool KcanSDK::sdo_read_u16(uint8_t node_id, uint16_t index, uint8_t sub, uint16_t& out, int timeout_ms) {
  uint8_t p[4]{}; uint8_t n = 0;
  if (!sdo_read_expedited_(node_id, index, sub, p, n, timeout_ms)) return false;
  if (n != 2) return false;
  out = get_u16_le_(p);
  return true;
}
bool KcanSDK::sdo_read_u32(uint8_t node_id, uint16_t index, uint8_t sub, uint32_t& out, int timeout_ms) {
  uint8_t p[4]{}; uint8_t n = 0;
  if (!sdo_read_expedited_(node_id, index, sub, p, n, timeout_ms)) return false;
  if (n != 4) return false;
  out = get_u32_le_(p);
  return true;
}
bool KcanSDK::sdo_read_f32(uint8_t node_id, uint16_t index, uint8_t sub, float& out, int timeout_ms) {
  uint8_t p[4]{}; uint8_t n = 0;
  if (!sdo_read_expedited_(node_id, index, sub, p, n, timeout_ms)) return false;
  if (n != 4) return false;
  out = get_f32_le_(p);
  return true;
}

// convenience
bool KcanSDK::set_control_mode(uint8_t node_id, uint8_t mode, int timeout_ms) {
  return sdo_write_u8(node_id, 0x2100, 0x00, mode, timeout_ms);
}
bool KcanSDK::set_run(uint8_t node_id, bool on, int timeout_ms) {
  return sdo_write_u8(node_id, 0x2100, 0x01, on ? 1 : 0, timeout_ms);
}
bool KcanSDK::get_enc_out_mech_angle(uint8_t node_id, float& rad, int timeout_ms) {
  return sdo_read_f32(node_id, 0x2510, 0x03, rad, timeout_ms);
}
bool KcanSDK::get_enc_out_velocity(uint8_t node_id, float& rad_s, int timeout_ms) {
  return sdo_read_f32(node_id, 0x2510, 0x04, rad_s, timeout_ms);
}

// save
bool KcanSDK::save_all_params(uint8_t node_id, int timeout_ms) {
  constexpr uint16_t IDX = 0x1010;
  constexpr uint8_t  SUB = 0x00;
  constexpr uint32_t SAVE_MAGIC = 0x73617665; // 'save'
  return sdo_write_u32(node_id, IDX, SUB, SAVE_MAGIC, timeout_ms);
}

// OD read/write (builtin_od.inc 기반)
static inline bool has_r_(const char* acc) { return acc && (std::strchr(acc, 'r') != nullptr); }
static inline bool has_w_(const char* acc) { return acc && (std::strchr(acc, 'w') != nullptr); }

bool KcanSDK::read_od_value(uint8_t node_id, const OdEntry& e, double& out, int timeout_ms) {
  if (!has_r_(e.access)) return false;

  switch (e.type) {
    case OdType::U8: {
      uint8_t v = 0;
      if (!sdo_read_u8(node_id, e.index, e.sub, v, timeout_ms)) return false;
      out = (double)v;
      return true;
    }
    case OdType::I8: {
      uint8_t v = 0;
      if (!sdo_read_u8(node_id, e.index, e.sub, v, timeout_ms)) return false;
      out = (double)(int8_t)v;
      return true;
    }
    case OdType::U16: {
      uint16_t v = 0;
      if (!sdo_read_u16(node_id, e.index, e.sub, v, timeout_ms)) return false;
      out = (double)v;
      return true;
    }
    case OdType::U32: {
      uint32_t v = 0;
      if (!sdo_read_u32(node_id, e.index, e.sub, v, timeout_ms)) return false;
      out = (double)v;
      return true;
    }
    case OdType::F32: {
      float v = 0.0f;
      if (!sdo_read_f32(node_id, e.index, e.sub, v, timeout_ms)) return false;
      out = (double)v;
      return true;
    }
    default:
      return false;
  }
}

bool KcanSDK::write_od_value(uint8_t node_id, const OdEntry& e, double value, int timeout_ms) {
  if (!has_w_(e.access)) return false;

  switch (e.type) {
    case OdType::U8: {
      long iv = std::lround(value);
      if (iv < 0) iv = 0;
      if (iv > 255) iv = 255;
      return sdo_write_u8(node_id, e.index, e.sub, (uint8_t)iv, timeout_ms);
    }
    case OdType::I8: {
      long iv = std::lround(value);
      if (iv < -128) iv = -128;
      if (iv > 127) iv = 127;
      return sdo_write_u8(node_id, e.index, e.sub, (uint8_t)(int8_t)iv, timeout_ms);
    }
    case OdType::U16: {
      long iv = std::lround(value);
      if (iv < 0) iv = 0;
      if (iv > 65535) iv = 65535;
      return sdo_write_u16(node_id, e.index, e.sub, (uint16_t)iv, timeout_ms);
    }
    case OdType::U32: {
      double dv = value;
      if (dv < 0.0) dv = 0.0;
      if (dv > 4294967295.0) dv = 4294967295.0;
      return sdo_write_u32(node_id, e.index, e.sub, (uint32_t)std::llround(dv), timeout_ms);
    }
    case OdType::F32: {
      return sdo_write_f32(node_id, e.index, e.sub, (float)value, timeout_ms);
    }
    default:
      return false;
  }
}

bool KcanSDK::read_od_value_by_key(uint8_t node_id, const std::string& key, double& out, int timeout_ms) {
  const OdEntry* e = find_od(key);
  if (!e) return false;
  return read_od_value(node_id, *e, out, timeout_ms);
}

bool KcanSDK::write_od_value_by_key(uint8_t node_id, const std::string& key, double value, int timeout_ms) {
  const OdEntry* e = find_od(key);
  if (!e) return false;
  return write_od_value(node_id, *e, value, timeout_ms);
}

bool KcanSDK::write_od_values_by_key(uint8_t node_id,
                                    const std::vector<std::pair<std::string, double>>& kvs,
                                    bool do_save,
                                    int timeout_ms,
                                    int save_timeout_ms) {
  bool all_ok = true;
  bool touched_saveable = false;

  for (const auto& kv : kvs) {
    const auto& key = kv.first;
    const double val = kv.second;
    const OdEntry* e = find_od(key);
    if (!e) { all_ok = false; continue; }
    if (!write_od_value(node_id, *e, val, timeout_ms)) { all_ok = false; }
    if (e->saveable) touched_saveable = true;
  }

  if (do_save && touched_saveable) {
    if (!save_all_params(node_id, save_timeout_ms)) {
      all_ok = false;
    }
  }
  return all_ok;
}

bool KcanSDK::read_all_od(uint8_t node_id,
                          std::vector<std::pair<const OdEntry*, double>>& out,
                          int timeout_ms) {
  out.clear();
  size_t n = 0;
  const OdEntry* t = od_table(n);

  bool all_ok = true;
  out.reserve(n);

  for (size_t i = 0; i < n; ++i) {
    double v = 0.0;
    bool ok = read_od_value(node_id, t[i], v, timeout_ms);
    out.push_back({&t[i], v});
    all_ok &= ok;
  }
  return all_ok;
}

// NMT
bool KcanSDK::send_nmt_(uint8_t cmd, uint8_t node_id) {
  uint8_t d[2]{cmd, node_id};
  return send_canfd_(0x000, d, 2);
}

bool KcanSDK::send_operational(uint8_t node_id)    { return send_nmt_(0x01, node_id); }
bool KcanSDK::send_preoperational(uint8_t node_id) { return send_nmt_(0x80, node_id); }
bool KcanSDK::send_stop(uint8_t node_id)           { return send_nmt_(0x02, node_id); }
bool KcanSDK::reset_node(uint8_t node_id)          { return send_nmt_(0x81, node_id); }

// SYNC
void KcanSDK::send_sync_internal_() {
  for(int i = 0; i < joint_count_; ++i) {
    joint_update_[i].store(false);    
  } 
  (void)send_canfd_(KCAN_SYNC_ID, nullptr, 0);    
}

bool KcanSDK::send_sync() {
  send_sync_internal_();
  return true;
}

void* KcanSDK::sync_thread_fn(void* arg) {
  auto* self = static_cast<KcanSDK*>(arg);
  while (self->sync_running_) {
    self->send_sync_internal_();
    usleep(self->sync_period_ms_ * 1000);
  }
  return nullptr;
}

void KcanSDK::start_sync(float period_sec) {
  if (sync_running_) return;

  sync_period_ms_ = (int)(period_sec * 1000.0f);
  if (sync_period_ms_ <= 0) sync_period_ms_ = 2;

  sync_running_ = true;
  if (pthread_create(&sync_thread_, nullptr, sync_thread_fn, this) == 0) {
    sync_thread_started_ = true;
  } else {
    sync_running_ = false;
    sync_thread_started_ = false;
  }
}

void KcanSDK::stop_sync() {
  if (!sync_running_) return;

  sync_running_ = false;
  if (sync_thread_started_) {
    pthread_join(sync_thread_, nullptr);
    sync_thread_started_ = false;
  }
}

// TPDO read
bool KcanSDK::get_tpdo_state(uint8_t node_id, JointState& out) const {
  if (node_id >= tpdo_last_.size()) return false;
  out = tpdo_last_[node_id];
  return true;
}

std::vector<JointState> KcanSDK::get_joint_states() const {
  return joint_states_;
}

std::vector<uint8_t> KcanSDK::get_nmt_states() const {
  return nmt_states_;
}

bool KcanSDK::is_joint_updated(int idx) const {
    if (idx < 0 || idx >= joint_count_) return false;
    return joint_update_[idx].load();
}

bool KcanSDK::is_all_joints_updated() const {
    for (int i = 0; i < joint_count_; ++i) {
        if (!joint_update_[i].load()) return false;
    }
    return true;
}

// RPDO1 broadcast-slot
bool KcanSDK::rpdo1_broadcast_slot_f32(uint8_t node_id, float value) {
  if (node_id == 0 || node_id > 127) return false;

  int slot = (int)node_id - 1;
  if (slot < 0 || slot >= 16) return false;

  uint8_t payload[64];
  std::memset(payload, 0, sizeof(payload));
  put_f32_le_(&payload[slot * 4], value);

  return send_canfd_(KCAN_RPDO1_BROADCAST_ID, payload, 64);
}

// vector-based joint command
bool KcanSDK::send_joint_command(const std::vector<float>& commands) {
  return send_joint_command(commands, 1);
}

bool KcanSDK::send_joint_command(const std::vector<float>& commands, uint8_t start_node) {
  if (commands.empty()) return false;
  if (start_node == 0 || start_node > 127) return false;

  const int n = (int)commands.size();
  if (n > 16) return false;

  const int first_slot = (int)start_node - 1;
  const int last_slot  = first_slot + n - 1;
  if (first_slot < 0 || last_slot >= 16) return false;

  uint8_t payload[64];
  std::memset(payload, 0, sizeof(payload));
  for (int i = 0; i < n; ++i) {
    put_f32_le_(&payload[(first_slot + i) * 4], commands[i]);
  }
  return send_canfd_(KCAN_RPDO1_BROADCAST_ID, payload, 64);

  // if (commands.empty()) return false;
  // const int n = (unsigned int)commands.size();
  
  // uint8_t payload[64];
  // std::memset(payload, 0, sizeof(payload));
  // for (int i = 0; i < n; ++i) {
  //   put_f32_le_(&payload[i * 4], commands[i]);
  // }
  // return send_canfd_(KCAN_RPDO1_BROADCAST_ID, payload, 64);

}

bool KcanSDK::send_joint_command_sparse(const std::vector<std::pair<uint8_t, float>>& targets) {
  if (targets.empty()) return false;

  uint8_t payload[64];
  std::memset(payload, 0, sizeof(payload));

  for (const auto& kv : targets) {
    const uint8_t node_id = kv.first;
    const float value = kv.second;

    if (node_id == 0 || node_id > 16) return false;

    const int slot = (int)node_id - 1;
    put_f32_le_(&payload[slot * 4], value);
  }
  return send_canfd_(KCAN_RPDO1_BROADCAST_ID, payload, 64);
}

// RX thread (UDP)
void* KcanSDK::rx_thread_fn(void* arg) {
  auto* self = static_cast<KcanSDK*>(arg);

  canfd_frame_t frame{};
  sockaddr_in src{};
  socklen_t slen = sizeof(src);

  while (self->running_) {
    const int n = (int)recvfrom(self->sock_udp_, &frame, sizeof(frame), 0,
                                (struct sockaddr*)&src, &slen);
    if (n <= 0) { usleep(200); continue; }
    if (n != (int)sizeof(frame)) continue;

    if (self->mirror_enabled_) {
      (void)self->mirror_frame_to_can_(frame);
    }

    const uint16_t cob = (uint16_t)(frame.can_id & 0x7FFu);

    // SDO response
    if (cob >= 0x581 && cob <= 0x5FF && frame.len >= 8) {
      const uint8_t node_id = (uint8_t)(cob - 0x580);
      pthread_mutex_lock(&self->sdo_mtx_);
      if (self->sdo_waiting_ && node_id == self->sdo_wait_node_) {
        const uint16_t idx = get_u16_le_(&frame.data[1]);
        const uint8_t sub = frame.data[3];
        if (idx == self->sdo_wait_index_ && sub == self->sdo_wait_sub_) {
          std::memcpy(self->sdo_resp_, frame.data, 8);
          self->sdo_has_resp_ = true;
          pthread_cond_broadcast(&self->sdo_cv_);
        }
      }
      pthread_mutex_unlock(&self->sdo_mtx_);
      continue;
    }

    // NMT response
    if (cob >= (KCAN_NMT_STATE_BASE + 1) && cob <= 0x7FF && frame.len == 1) {
      const uint8_t node_id = (uint8_t)(cob - KCAN_NMT_STATE_BASE);
      const int idx = (int)node_id - 1;
      if (idx >= 0 && idx <  self->joint_count_) {
        self->nmt_states_[idx] = frame.data[0];
      }
      continue;
    }

    // TPDO1
    if (cob >= (KCAN_TPDO1_BASE + 1) && cob <= 0x1FF && frame.len == 12) {
      const uint8_t node_id = (uint8_t)(cob - KCAN_TPDO1_BASE);

      float p=0.f, v=0.f, t=0.f;
      std::memcpy(&p, &frame.data[0], 4);
      std::memcpy(&v, &frame.data[4], 4);
      std::memcpy(&t, &frame.data[8], 4);

      if (node_id < self->tpdo_last_.size()) {
        self->tpdo_last_[node_id].name = "node" + std::to_string((int)node_id);
        self->tpdo_last_[node_id].position = p;
        self->tpdo_last_[node_id].velocity = v;
        self->tpdo_last_[node_id].torque   = t;
      }

      const int idx = (int)node_id - 1;
      if (idx >= 0 && idx < self->joint_count_) {
        self->joint_states_[idx].position = p;
        self->joint_states_[idx].velocity = v;
        self->joint_states_[idx].torque   = t;
        self->joint_update_[idx].store(true);        
      }
      continue;
    }
  }

  return nullptr;
}

} // namespace kcan_sdk