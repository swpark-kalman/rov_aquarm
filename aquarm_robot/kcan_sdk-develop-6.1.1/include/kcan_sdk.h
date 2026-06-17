#pragma once
#ifndef KCAN_SDK_H_
#define KCAN_SDK_H_

#include <cstdint>
#include <string>
#include <vector>
#include <utility>
#include <atomic>
#include <pthread.h>
#include <netinet/in.h>

namespace kcan_sdk {

#ifndef KCAN_SDK_VERSION
#define KCAN_SDK_VERSION "6.1.1"
#endif

#ifndef KCAN_NMT_STATE_BASE
#define KCAN_NMT_STATE_BASE 0x700
#endif

#ifndef KCAN_TPDO1_BASE
#define KCAN_TPDO1_BASE 0x180
#endif

#ifndef KCAN_RPDO1_BROADCAST_ID
#define KCAN_RPDO1_BROADCAST_ID 0x200
#endif

#ifndef KCAN_SYNC_ID
#define KCAN_SYNC_ID 0x080
#endif

#pragma pack(push, 1)
typedef struct {
  uint32_t can_id;     // 4 bytes
  uint8_t  len;        // 1 byte
  uint8_t  flags;      // 1 byte
  uint8_t  reserved0;  // 1 byte
  uint8_t  reserved1;  // 1 byte
  uint8_t  data[64];   // 64 bytes
} canfd_frame_t;
#pragma pack(pop)

struct JointState {
  std::string name;
  float position{0.0f};
  float velocity{0.0f};
  float torque{0.0f};
};

class KcanSDK {
public:
  explicit KcanSDK(int joint_count = 7);
  ~KcanSDK();
  bool connect(const std::string& robot_ip, int remote_port, int local_port);
  void disconnect();
  bool connect(const std::string&) = delete;

  // optional CAN mirror (UDP <-> vcanX)
  bool enable_can_mirror(const std::string& ifname);
  void disable_can_mirror();
  bool is_can_mirror_enabled() const;
  std::string can_mirror_ifname() const;

  // NMT
  bool send_operational(uint8_t node_id = 0x00);      // cmd=0x01
  bool send_preoperational(uint8_t node_id = 0x00);   // cmd=0x80
  bool send_stop(uint8_t node_id = 0x00);             // cmd=0x02
  bool reset_node(uint8_t node_id);                   // cmd=0x81

  // NMT feedback

  // SYNC periodic
  void start_sync(float period_sec);
  void stop_sync();
  bool send_sync();

  // monitor helper
  std::vector<JointState> get_joint_states() const;
  std::vector<uint8_t> get_nmt_states() const;
  bool is_joint_updated(int idx) const;
  bool is_all_joints_updated() const;

  // TPDO feedback
  bool get_tpdo_state(uint8_t node_id, JointState& out) const;

  // RPDO1 broadcast-slot (float32)
  bool rpdo1_broadcast_slot_f32(uint8_t node_id, float value);

  // vector-based joint command
  bool send_joint_command(const std::vector<float>& commands);                      // node 1..N
  bool send_joint_command(const std::vector<float>& commands, uint8_t start_node);  // start_node..start_node+N-1
  bool send_joint_command_sparse(const std::vector<std::pair<uint8_t, float>>& targets); // (node_id, value)

  // SDO expedited read / write
  bool sdo_write_u8 (uint8_t node_id, uint16_t index, uint8_t sub, uint8_t  val, int timeout_ms = 200);
  bool sdo_write_u16(uint8_t node_id, uint16_t index, uint8_t sub, uint16_t val, int timeout_ms = 200);
  bool sdo_write_u32(uint8_t node_id, uint16_t index, uint8_t sub, uint32_t val, int timeout_ms = 200);
  bool sdo_write_f32(uint8_t node_id, uint16_t index, uint8_t sub, float    val, int timeout_ms = 200);

  bool sdo_read_u8 (uint8_t node_id, uint16_t index, uint8_t sub, uint8_t&  out, int timeout_ms = 200);
  bool sdo_read_u16(uint8_t node_id, uint16_t index, uint8_t sub, uint16_t& out, int timeout_ms = 200);
  bool sdo_read_u32(uint8_t node_id, uint16_t index, uint8_t sub, uint32_t& out, int timeout_ms = 200);
  bool sdo_read_f32(uint8_t node_id, uint16_t index, uint8_t sub, float&    out, int timeout_ms = 200);

  // convenience
  bool set_control_mode(uint8_t node_id, uint8_t mode, int timeout_ms = 200);     // 0x2100:00
  bool set_run(uint8_t node_id, bool on, int timeout_ms = 200);                   // 0x2100:01
  bool get_enc_out_mech_angle(uint8_t node_id, float& rad, int timeout_ms = 200); // 0x2510:03
  bool get_enc_out_velocity(uint8_t node_id, float& rad_s, int timeout_ms = 200); // 0x2510:04

  bool save_all_params(uint8_t node_id, int timeout_ms = 200);
  uint32_t last_sdo_abort_code() const;

  enum class OdType : uint8_t {
    U8,
    I8,
    U16,
    U32,
    F32,
  };

  struct OdEntry {
    const char* key;       // e.g., "control_mode"
    uint16_t index;        // e.g., 0x2100
    uint8_t  sub;          // e.g., 0x00
    OdType   type;         // U8/U16/U32/I8/F32
    const char* label;     // pretty label
    bool saveable;         // true -> "--save"
    const char* access;    // "r", "w", "rw"
  };

  static const OdEntry* od_table(size_t& out_n);
  static const OdEntry* find_od(const std::string& key);

  bool read_od_value(uint8_t node_id, const OdEntry& e, double& out, int timeout_ms = 200);
  bool write_od_value(uint8_t node_id, const OdEntry& e, double value, int timeout_ms = 200);

  bool read_od_value_by_key(uint8_t node_id, const std::string& key, double& out, int timeout_ms = 200);
  bool write_od_value_by_key(uint8_t node_id, const std::string& key, double value, int timeout_ms = 200);

  bool write_od_values_by_key(uint8_t node_id,
                              const std::vector<std::pair<std::string, double>>& kvs,
                              bool do_save,
                              int timeout_ms = 200,
                              int save_timeout_ms = 500);

  bool read_all_od(uint8_t node_id,
                   std::vector<std::pair<const OdEntry*, double>>& out,
                   int timeout_ms = 200);

private:
  static void* rx_thread_fn(void* arg);
  static void* sync_thread_fn(void* arg);

  bool send_canfd_(uint32_t can_id, const uint8_t* data, uint8_t len);
  bool send_nmt_(uint8_t cmd, uint8_t node_id);
  void send_sync_internal_();

  bool mirror_frame_to_can_(const canfd_frame_t& f);

  static void put_f32_le_(uint8_t* p, float v);
  static void put_u16_le_(uint8_t* p, uint16_t v);
  static void put_u32_le_(uint8_t* p, uint32_t v);
  static uint16_t get_u16_le_(const uint8_t* p);
  static uint32_t get_u32_le_(const uint8_t* p);
  static float get_f32_le_(const uint8_t* p);

  bool sdo_write_expedited_(uint8_t node_id, uint16_t index, uint8_t sub,
                           const uint8_t* payload, uint8_t nbytes,
                           int timeout_ms);
  bool sdo_read_expedited_(uint8_t node_id, uint16_t index, uint8_t sub,
                          uint8_t* out_payload, uint8_t& out_nbytes,
                          int timeout_ms);

private:
  int joint_count_{0};
  int sock_udp_{-1};
  sockaddr_in remote_addr_{};

  // optional CAN mirror
  int mirror_can_sock_{-1};
  std::string mirror_ifname_{};
  std::atomic<bool> mirror_enabled_{false};

  std::atomic<bool> running_{false};
  pthread_t rx_thread_{};
  bool rx_thread_started_{false};

  std::atomic<bool> sync_running_{false};
  pthread_t sync_thread_{};
  bool sync_thread_started_{false};
  int sync_period_ms_{20};

  std::vector<JointState> tpdo_last_;    // size 128
  std::vector<JointState> joint_states_; // size joint_count_
  std::vector<uint8_t> nmt_states_;      // size joint_count_
  std::vector<std::atomic<bool>> joint_update_;   // size joint_count_

  mutable pthread_mutex_t sdo_mtx_;
  pthread_cond_t sdo_cv_;

  bool sdo_waiting_{false};
  uint8_t sdo_wait_node_{0};
  uint16_t sdo_wait_index_{0};
  uint8_t sdo_wait_sub_{0};
  uint8_t sdo_resp_[8]{};
  bool sdo_has_resp_{false};

  uint32_t last_sdo_abort_{0};
};

std::string get_version();

} // namespace kcan_sdk
#endif