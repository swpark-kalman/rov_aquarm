// kcan_sdk_pybind.cpp
#include "kcan_sdk.h"
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace kcan_sdk;

static py::tuple get_joint_arrays_py(const KcanSDK &self) {
  const auto js = self.get_joint_states();

  std::vector<float> pos;
  pos.reserve(js.size());
  std::vector<float> vel;
  vel.reserve(js.size());
  std::vector<float> tor;
  tor.reserve(js.size());

  for (const auto &s : js) {
    pos.push_back(static_cast<float>(s.position));
    vel.push_back(static_cast<float>(s.velocity));
    tor.push_back(static_cast<float>(s.torque));
  }
  return py::make_tuple(pos, vel, tor);
}

PYBIND11_MODULE(kcan_sdk_py, m) {
  m.doc() = "pybind11 wrapper for Kalman KCAN SDK";

  py::class_<JointState>(m, "JointState")
      .def(py::init<>())
      .def_readwrite("name", &JointState::name)
      .def_readwrite("position", &JointState::position)
      .def_readwrite("velocity", &JointState::velocity)
      .def_readwrite("torque", &JointState::torque);

  auto connect_fn =
      static_cast<bool (KcanSDK::*)(const std::string &, int, int)>(
          &KcanSDK::connect);

  auto send_joint_command_vec_fn =
      static_cast<bool (KcanSDK::*)(const std::vector<float> &)>(
          &KcanSDK::send_joint_command);

  auto send_joint_command_vec_start_fn =
      static_cast<bool (KcanSDK::*)(const std::vector<float> &, uint8_t)>(
          &KcanSDK::send_joint_command);

  py::class_<KcanSDK>(m, "KcanSDK")
      .def(py::init<int>(), py::arg("joint_count") = 7)

      // connection
      .def("connect", connect_fn, py::arg("robot_ip"), py::arg("remote_port"),
           py::arg("local_port"))
      .def("disconnect", &KcanSDK::disconnect)

      // optional CAN mirror
      .def("enable_can_mirror", &KcanSDK::enable_can_mirror, py::arg("ifname"))
      .def("disable_can_mirror", &KcanSDK::disable_can_mirror)
      .def("is_can_mirror_enabled", &KcanSDK::is_can_mirror_enabled)
      .def("can_mirror_ifname", &KcanSDK::can_mirror_ifname)

      // sync
      .def("start_sync", &KcanSDK::start_sync, py::arg("period_sec"))
      .def("stop_sync", &KcanSDK::stop_sync)
      .def("send_sync", &KcanSDK::send_sync)

      // NMT
      .def("send_operational", &KcanSDK::send_operational,
           py::arg("node_id") = 0x00)
      .def("send_preoperational", &KcanSDK::send_preoperational,
           py::arg("node_id") = 0x00)
      .def("send_stop", &KcanSDK::send_stop, py::arg("node_id") = 0x00)
      .def("reset_node", &KcanSDK::reset_node, py::arg("node_id"))

      // control helpers
      .def("set_control_mode", &KcanSDK::set_control_mode, py::arg("node_id"),
           py::arg("mode"), py::arg("timeout_ms") = 200)
      .def("set_run", &KcanSDK::set_run, py::arg("node_id"), py::arg("on"),
           py::arg("timeout_ms") = 200)

      // out-param 함수는 lambda로 감싸기
      .def(
          "get_enc_out_mech_angle",
          [](KcanSDK &self, uint8_t node_id, int timeout_ms) {
            float rad = 0.0f;
            bool ok = self.get_enc_out_mech_angle(node_id, rad, timeout_ms);
            return py::make_tuple(ok, rad);
          },
          py::arg("node_id"), py::arg("timeout_ms") = 200)

      .def(
          "get_enc_out_velocity",
          [](KcanSDK &self, uint8_t node_id, int timeout_ms) {
            float rad_s = 0.0f;
            bool ok = self.get_enc_out_velocity(node_id, rad_s, timeout_ms);
            return py::make_tuple(ok, rad_s);
          },
          py::arg("node_id"), py::arg("timeout_ms") = 200)

      // joint command
      .def("send_joint_command", send_joint_command_vec_fn, py::arg("commands"))
      .def("send_joint_command_with_start_node",
           send_joint_command_vec_start_fn, py::arg("commands"),
           py::arg("start_node"))
      .def("send_joint_command_sparse", &KcanSDK::send_joint_command_sparse,
           py::arg("targets"))
      .def("rpdo1_broadcast_slot_f32", &KcanSDK::rpdo1_broadcast_slot_f32,
           py::arg("node_id"), py::arg("value"))

      // feedback
      .def("get_joint_states", &KcanSDK::get_joint_states)
      .def("get_nmt_states", &KcanSDK::get_nmt_states)
      .def("is_joint_updated", &KcanSDK::is_joint_updated, py::arg("idx"))
      .def("is_all_joints_updated", &KcanSDK::is_all_joints_updated)
      .def("get_joint_arrays", &get_joint_arrays_py)
      .def(
          "get_tpdo_state",
          [](const KcanSDK &self, uint8_t node_id) {
            JointState out;
            bool ok = self.get_tpdo_state(node_id, out);
            return py::make_tuple(ok, out);
          },
          py::arg("node_id"))

		// SDO write
		.def("sdo_write_u8", &KcanSDK::sdo_write_u8, py::arg("node_id"),
			py::arg("index"), py::arg("sub"), py::arg("val"),
			py::arg("timeout_ms") = 200)
		.def("sdo_write_u16", &KcanSDK::sdo_write_u16, py::arg("node_id"),
			py::arg("index"), py::arg("sub"), py::arg("val"),
			py::arg("timeout_ms") = 200)
		.def("sdo_write_u32", &KcanSDK::sdo_write_u32, py::arg("node_id"),
			py::arg("index"), py::arg("sub"), py::arg("val"),
			py::arg("timeout_ms") = 200)
		.def("sdo_write_f32", &KcanSDK::sdo_write_f32, py::arg("node_id"),
			py::arg("index"), py::arg("sub"), py::arg("val"),
			py::arg("timeout_ms") = 200)

      // SDO read
      .def(
          "sdo_read_u8",
          [](KcanSDK &self, uint8_t node_id, uint16_t index, uint8_t sub,
             int timeout_ms) {
            uint8_t out = 0;
            bool ok = self.sdo_read_u8(node_id, index, sub, out, timeout_ms);
            return py::make_tuple(ok, out);
          },
          py::arg("node_id"), py::arg("index"), py::arg("sub"),
          py::arg("timeout_ms") = 200)

      .def(
          "sdo_read_u16",
          [](KcanSDK &self, uint8_t node_id, uint16_t index, uint8_t sub,
             int timeout_ms) {
            uint16_t out = 0;
            bool ok = self.sdo_read_u16(node_id, index, sub, out, timeout_ms);
            return py::make_tuple(ok, out);
          },
          py::arg("node_id"), py::arg("index"), py::arg("sub"),
          py::arg("timeout_ms") = 200)

      .def(
          "sdo_read_u32",
          [](KcanSDK &self, uint8_t node_id, uint16_t index, uint8_t sub,
             int timeout_ms) {
            uint32_t out = 0;
            bool ok = self.sdo_read_u32(node_id, index, sub, out, timeout_ms);
            return py::make_tuple(ok, out);
          },
          py::arg("node_id"), py::arg("index"), py::arg("sub"),
          py::arg("timeout_ms") = 200)

      .def(
          "sdo_read_f32",
          [](KcanSDK &self, uint8_t node_id, uint16_t index, uint8_t sub,
             int timeout_ms) {
            float out = 0.0f;
            bool ok = self.sdo_read_f32(node_id, index, sub, out, timeout_ms);
            return py::make_tuple(ok, out);
          },
          py::arg("node_id"), py::arg("index"), py::arg("sub"),
          py::arg("timeout_ms") = 200)

      .def("save_all_params", &KcanSDK::save_all_params, py::arg("node_id"),
           py::arg("timeout_ms") = 200)
      .def("last_sdo_abort_code", &KcanSDK::last_sdo_abort_code)

      .def(
          "read_od_value_by_key",
          [](KcanSDK &self, uint8_t node_id, const std::string &key,
             int timeout_ms) {
            double out = 0.0;
            bool ok = self.read_od_value_by_key(node_id, key, out, timeout_ms);
            return py::make_tuple(ok, out);
          },
          py::arg("node_id"), py::arg("key"), py::arg("timeout_ms") = 200)

      .def("write_od_value_by_key", &KcanSDK::write_od_value_by_key,
           py::arg("node_id"), py::arg("key"), py::arg("value"),
           py::arg("timeout_ms") = 200)

      .def("write_od_values_by_key", &KcanSDK::write_od_values_by_key,
           py::arg("node_id"), py::arg("kvs"), py::arg("do_save"),
           py::arg("timeout_ms") = 200, py::arg("save_timeout_ms") = 500)

      ;
}