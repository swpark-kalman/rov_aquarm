#!/usr/bin/env python3
import argparse
import html
import os
import signal
import subprocess
import threading
import tkinter as tk
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from sensor_msgs.msg import JointState

URDF = Path(__file__).resolve().parents[1] / 'bluerov_rviz' / 'aquarm_origin_local.urdf'
COMMAND_JOINT_COUNT = 7
VIS_JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
SLIDER_JOINT_NAMES = [f'joint{i}' for i in range(1, COMMAND_JOINT_COUNT + 1)]
LEFT_COMMAND_NAMES = [f'left_joint{i}' for i in range(1, COMMAND_JOINT_COUNT + 1)]
RIGHT_COMMAND_NAMES = [f'right_joint{i}' for i in range(1, COMMAND_JOINT_COUNT + 1)]
DRIVE_MODE_RIGHT = [4.71, -1.57, -3.14, 0.0, 3.14, 0.0, 0.0]
DRIVE_MODE_LEFT = [-4.71, 1.57, 3.14, 0.0, -3.14, 0.0, 0.0]
ACTION_MODE_RIGHT = [0.0, -1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
ACTION_MODE_LEFT = [0.0, 1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
DRIVE_SWITCH_INDEX = 17
ACTION_SWITCH_INDEX = 16


def spawn(cmd):
    return subprocess.Popen(cmd, preexec_fn=os.setsid)


def parse_args():
    parser = argparse.ArgumentParser(
        description='B-PC dual-arm GUI publisher. Publishes ROS2 /joint_states; robot-PC sub_master_2.py receives it as DDS rt/joint_states when using CycloneDDS.'
    )
    parser.add_argument('--domain-id', type=int, default=0)
    parser.add_argument('--interface', type=str, default=None)
    parser.add_argument(
        '--peer',
        action='append',
        default=[],
        help='peer IP for CycloneDDS discovery; can be used multiple times',
    )
    parser.add_argument('--publish-hz', type=float, default=50.0, help='publish rate to /joint_states')
    parser.add_argument(
        '--local-vis',
        action='store_true',
        help='also publish local /aquarm joint_states without waiting for robot-PC feedback',
    )
    return parser.parse_args()


def apply_ros_dds_options(domain_id, interface, peers):
    os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    if domain_id is not None:
        os.environ['ROS_DOMAIN_ID'] = str(domain_id)

    if not interface and not peers:
        return

    interface_xml = ''
    if interface:
        safe_interface = html.escape(interface, quote=True)
        interface_xml = (
            '<Interfaces>'
            f'<NetworkInterface address="{safe_interface}" priority="default" multicast="true" />'
            '</Interfaces>'
            '<AllowMulticast>true</AllowMulticast>'
        )

    peers_xml = ''
    if peers:
        peer_items = ''.join(
            f'<Peer Address="{html.escape(peer, quote=True)}" />' for peer in peers
        )
        peers_xml = f'<Discovery><Peers>{peer_items}</Peers></Discovery>'

    os.environ['CYCLONEDDS_URI'] = (
        '<CycloneDDS>'
        '<Domain>'
        '<General>'
        f'{interface_xml}'
        '</General>'
        f'{peers_xml}'
        '</Domain>'
        '</CycloneDDS>'
    )


class DualArmPublisher(Node):
    def __init__(self, publish_hz=50.0, publish_local_vis=False):
        super().__init__('dual_arm_angle_publisher')
        self.pub_command = self.create_publisher(JointState, '/joint_states', 10)
        self.sub_init = self.create_subscription(JointState, '/joint_states', self._on_init_joint_states, 10)
        self.sub_joy = self.create_subscription(Joy, '/joy', self._on_joy, 10)
        self.publish_local_vis = bool(publish_local_vis)
        self.pub_r_vis = None
        self.pub_l_vis = None
        if self.publish_local_vis:
            self.pub_r_vis = self.create_publisher(JointState, '/aquarm/joint_states', 10)
            self.pub_l_vis = self.create_publisher(JointState, '/aquarm2/joint_states', 10)
        self.r_pos = [0.0] * COMMAND_JOINT_COUNT
        self.l_pos = [0.0] * COMMAND_JOINT_COUNT
        self.is_initialized = False
        self.requested_mode = None
        self.current_mode = None
        self._drive_prev_on = False
        self._action_prev_on = False
        self.timer = self.create_timer(1.0 / float(publish_hz), self.publish_joint_states)

    def _on_joy(self, msg: Joy):
        buttons = msg.buttons if msg.buttons else []
        drive_on = DRIVE_SWITCH_INDEX < len(buttons) and buttons[DRIVE_SWITCH_INDEX] == 1
        action_on = ACTION_SWITCH_INDEX < len(buttons) and buttons[ACTION_SWITCH_INDEX] == 1

        # 17번 스위치: ON 될 때만 Drive mode 요청, OFF에서는 아무 동작 없음
        if drive_on and not self._drive_prev_on:
            self.requested_mode = 'drive'

        # 16번 스위치: ON 될 때 Action mode 요청
        if action_on and not self._action_prev_on:
            self.requested_mode = 'action'

        self._drive_prev_on = drive_on
        self._action_prev_on = action_on

    def _on_init_joint_states(self, msg: JointState):
        if self.is_initialized:
            return

        if not msg.name or not msg.position:
            return

        name_to_pos = {
            n: msg.position[i]
            for i, n in enumerate(msg.name)
            if i < len(msg.position)
        }

        if all(name in name_to_pos for name in LEFT_COMMAND_NAMES + RIGHT_COMMAND_NAMES):
            self.l_pos = [float(name_to_pos[name]) for name in LEFT_COMMAND_NAMES]
            self.r_pos = [float(name_to_pos[name]) for name in RIGHT_COMMAND_NAMES]
            self.is_initialized = True
            self.get_logger().info('Initialized GUI from current /joint_states (left_joint*/right_joint*)')
            return

        if all(name in name_to_pos for name in SLIDER_JOINT_NAMES):
            values = [float(name_to_pos[name]) for name in SLIDER_JOINT_NAMES]
            self.r_pos = list(values)
            self.l_pos = list(values)
            self.is_initialized = True
            self.get_logger().info('Initialized GUI from current /joint_states (joint1~joint7)')
            return

    def publish_joint_states(self):
        if not self.is_initialized:
            return

        now = self.get_clock().now().to_msg()

        msg_command = JointState()
        msg_command.header.stamp = now
        msg_command.name = LEFT_COMMAND_NAMES + RIGHT_COMMAND_NAMES
        msg_command.position = self.l_pos + self.r_pos
        self.pub_command.publish(msg_command)

        if not self.publish_local_vis:
            return

        msg_r_vis = JointState()
        msg_r_vis.header.stamp = now
        msg_r_vis.name = VIS_JOINT_NAMES
        msg_r_vis.position = self.r_pos[:len(VIS_JOINT_NAMES)]
        self.pub_r_vis.publish(msg_r_vis)

        msg_l_vis = JointState()
        msg_l_vis.header.stamp = now
        msg_l_vis.name = VIS_JOINT_NAMES
        msg_l_vis.position = self.l_pos[:len(VIS_JOINT_NAMES)]
        self.pub_l_vis.publish(msg_l_vis)


def build_gui(node: DualArmPublisher):
    root = tk.Tk()
    root.title('B PC Dual Arm Angle Control -> Robot PC sub_master_2')
    root.geometry('740x520')

    header = tk.Label(root, text='B PC GUI controls both arms by publishing ROS2 /joint_states', font=('Arial', 12, 'bold'))
    header.pack(pady=8)

    container = tk.Frame(root)
    container.pack(fill='both', expand=True, padx=10, pady=10)

    frame_r = tk.LabelFrame(container, text='Right Arm (/aquarm)', padx=8, pady=8)
    frame_r.pack(side='left', fill='both', expand=True, padx=8)

    frame_l = tk.LabelFrame(container, text='Left Arm (/aquarm2)', padx=8, pady=8)
    frame_l.pack(side='left', fill='both', expand=True, padx=8)

    r_scales = []
    l_scales = []

    def make_slider(parent, label, idx, target):
        row = tk.Frame(parent)
        row.pack(fill='x', pady=4)
        tk.Label(row, text=label, width=8, anchor='w').pack(side='left')

        val_label = tk.Label(row, text=f'{target[idx]:.2f}', width=8)
        val_label.pack(side='right')

        def on_change(v):
            f = float(v)
            target[idx] = f
            val_label.config(text=f'{f:.2f}')

        s = tk.Scale(
            row,
            from_=-3.14,
            to=3.14,
            resolution=0.01,
            orient='horizontal',
            length=220,
            command=on_change,
        )
        s.set(target[idx])
        s.pack(side='left', fill='x', expand=True)
        return s

    for i, name in enumerate(SLIDER_JOINT_NAMES):
        r_scales.append(make_slider(frame_r, name, i, node.r_pos))

    for i, name in enumerate(SLIDER_JOINT_NAMES):
        l_scales.append(make_slider(frame_l, name, i, node.l_pos))

    init_applied_to_gui = {'done': node.is_initialized}
    motion_state = {'busy': False}

    mode_duration_sec = 4.0
    mode_dt_sec = 0.04

    def go_drive_mode_smooth():
        if motion_state['busy']:
            return

        motion_state['busy'] = True
        r_start = list(node.r_pos)
        l_start = list(node.l_pos)
        r_target = list(DRIVE_MODE_RIGHT)
        l_target = list(DRIVE_MODE_LEFT)

        duration_sec = mode_duration_sec
        dt_sec = mode_dt_sec
        steps = max(1, int(duration_sec / dt_sec))
        status_label.config(text='Moving to drive mode (smooth)...')

        def step_fn(k=0):
            t = k / steps
            # smoothstep: 3t^2 - 2t^3
            a = 3.0 * t * t - 2.0 * t * t * t
            for i in range(COMMAND_JOINT_COUNT):
                rv = r_start[i] + (r_target[i] - r_start[i]) * a
                lv = l_start[i] + (l_target[i] - l_start[i]) * a
                node.r_pos[i] = rv
                node.l_pos[i] = lv
                r_scales[i].set(rv)
                l_scales[i].set(lv)

            if k < steps:
                root.after(int(dt_sec * 1000), lambda: step_fn(k + 1))
            else:
                status_label.config(text='Drive mode reached (fixed preset)')
                node.current_mode = 'drive'
                motion_state['busy'] = False

        step_fn(0)

    def go_action_mode_smooth():
        if motion_state['busy']:
            return

        motion_state['busy'] = True
        r_start = list(node.r_pos)
        l_start = list(node.l_pos)
        r_target = list(ACTION_MODE_RIGHT)
        l_target = list(ACTION_MODE_LEFT)

        duration_sec = mode_duration_sec
        dt_sec = mode_dt_sec
        steps = max(1, int(duration_sec / dt_sec))
        status_label.config(text='Moving to action mode (smooth)...')

        def step_fn(k=0):
            t = k / steps
            a = 3.0 * t * t - 2.0 * t * t * t
            for i in range(COMMAND_JOINT_COUNT):
                rv = r_start[i] + (r_target[i] - r_start[i]) * a
                lv = l_start[i] + (l_target[i] - l_start[i]) * a
                node.r_pos[i] = rv
                node.l_pos[i] = lv
                r_scales[i].set(rv)
                l_scales[i].set(lv)

            if k < steps:
                root.after(int(dt_sec * 1000), lambda: step_fn(k + 1))
            else:
                status_label.config(text='Action mode reached (fixed preset)')
                node.current_mode = 'action'
                motion_state['busy'] = False

        step_fn(0)

    button_row = tk.Frame(root)
    button_row.pack(pady=4)
    go_btn = tk.Button(button_row, text='Go Drive Mode', command=go_drive_mode_smooth, width=18)
    go_btn.pack(side='left', padx=6)
    go_action_btn = tk.Button(button_row, text='Go Action Mode', command=go_action_mode_smooth, width=18)
    go_action_btn.pack(side='left', padx=6)

    if node.is_initialized:
        initial_status = 'Initialized from current /joint_states, publishing commands'
    else:
        initial_status = 'Waiting initial /joint_states... (no command is published yet)'
    status_label = tk.Label(root, text=initial_status)
    status_label.pack(pady=2)

    def sync_initial_values():
        if node.is_initialized and not init_applied_to_gui['done']:
            for i in range(COMMAND_JOINT_COUNT):
                r_scales[i].set(node.r_pos[i])
                l_scales[i].set(node.l_pos[i])
            status_label.config(text='Initialized from current /joint_states, publishing commands')
            init_applied_to_gui['done'] = True

        if not motion_state['busy'] and node.requested_mode is not None and node.requested_mode != node.current_mode:
            if node.requested_mode == 'drive':
                go_drive_mode_smooth()
            elif node.requested_mode == 'action':
                go_action_mode_smooth()

        root.after(100, sync_initial_values)

    root.after(100, sync_initial_values)

    tip = tk.Label(root, text='Range: -3.14 ~ 3.14 rad / left_joint1~7 + right_joint1~7')
    tip.pack(pady=6)

    return root


def main():
    args = parse_args()
    if args.publish_hz <= 0:
        raise ValueError('--publish-hz must be positive')

    apply_ros_dds_options(args.domain_id, args.interface, args.peer)

    if not URDF.exists():
        raise FileNotFoundError(f'URDF not found: {URDF}')
    robot_description = URDF.read_text()

    # Clean stale arm angle nodes from previous runs.
    subprocess.run("pkill -f '/aquarm/robot_state_publisher' 2>/dev/null || true", shell=True)
    subprocess.run("pkill -f '/aquarm2/robot_state_publisher' 2>/dev/null || true", shell=True)
    subprocess.run("pkill -f joint_state_publisher_gui 2>/dev/null || true", shell=True)

    procs = []
    procs.append(spawn([
        'ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
        '--ros-args', '-r', '__ns:=/aquarm',
        '-p', f'robot_description:={robot_description}',
        '-p', 'frame_prefix:=aquarm/'
    ]))
    procs.append(spawn([
        'ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
        '--ros-args', '-r', '__ns:=/aquarm2',
        '-p', f'robot_description:={robot_description}',
        '-p', 'frame_prefix:=aquarm2/'
    ]))

    rclpy.init()
    node = DualArmPublisher(publish_hz=args.publish_hz, publish_local_vis=args.local_vis)

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    root = build_gui(node)

    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for p in procs:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGTERM)
            except Exception:
                pass


if __name__ == '__main__':
    main()
