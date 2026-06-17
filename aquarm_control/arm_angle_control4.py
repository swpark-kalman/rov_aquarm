#!/usr/bin/env python3
import argparse
import html
import math
import os
import signal
import subprocess
import threading
import tkinter as tk
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

URDF = Path(__file__).resolve().parents[1] / 'bluerov_rviz' / 'aquarm_origin_local.urdf'
COMMAND_JOINT_COUNT = 7
VIS_JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
SLIDER_JOINT_NAMES = [f'joint{i}' for i in range(1, COMMAND_JOINT_COUNT + 1)]
LEFT_COMMAND_NAMES = [f'left_joint{i}' for i in range(1, COMMAND_JOINT_COUNT + 1)]
RIGHT_COMMAND_NAMES = [f'right_joint{i}' for i in range(1, COMMAND_JOINT_COUNT + 1)]
DRIVE_MODE_RIGHT = [3.14, -1.57, -3.14, 0.0, 3.14, 0.0, 0.0]
DRIVE_MODE_LEFT = [-3.14, 1.57, 3.14, 0.0, -3.14, 0.0, 0.0]
ACTION_MODE_RIGHT = [0.0, -1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
ACTION_MODE_LEFT = [0.0, 1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
HEART_MODE_RIGHT = [3.04, -1.00, 0.27, 0.07, 0.20, 1.27, 0.0]
HEART_MODE_LEFT = [-3.14, 1.08, -1.35, -0.05, -1.19, 0.0, 0.0]
HEART_WAVE_JOINT2_RANGE = (-1.00, -1.50)
HEART_WAVE_JOINT5_RANGE = (-0.30, 0.30)
HEART_WAVE_CYCLES = 4
MAX_JOINT_SPEED_RAD_S = 1.0
CONTROL_DT_SEC = 0.02
HEART_HOLD_MS = 1000
RVIZ_OFFSET_RIGHT = [0, 0.0, 0.0, 0.0, 0.0, 0.0]
RVIZ_OFFSET_LEFT = [0, 0.0, 0.0, 0.0, 0.0, 0.0]


def spawn(cmd):
    return subprocess.Popen(cmd, preexec_fn=os.setsid)


def parse_args():
    parser = argparse.ArgumentParser(
        description='Dual-arm GUI publisher compatible with haejun/sub_master.py.'
    )
    parser.add_argument('--domain-id', type=int, default=None)
    parser.add_argument('--interface', type=str, default=None)
    parser.add_argument(
        '--peer',
        action='append',
        default=[],
        help='peer IP for CycloneDDS discovery; can be used multiple times',
    )
    parser.add_argument(
        '--local-vis',
        action='store_true',
        help='also publish local /aquarm joint_states without waiting for sub_master.py',
    )
    parser.add_argument(
        '--no-rsp',
        action='store_true',
        help='do not start or clean robot_state_publisher processes',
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


def apply_rviz_offset(values, offsets):
    return [value + offset for value, offset in zip(values, offsets)]


def rviz_pose_to_command_pose(values, offsets):
    command_values = list(values)
    for i, offset in enumerate(offsets):
        command_values[i] -= offset
    return command_values


def smoothstep(t):
    return t * t * (3.0 - 2.0 * t)


def speed_limited_duration(start_values, target_values, minimum_sec=0.0):
    max_delta = max(
        abs(target - start)
        for start, target in zip(start_values, target_values)
    )
    return max(minimum_sec, 1.5 * max_delta / MAX_JOINT_SPEED_RAD_S)


def speed_limited_wave_duration(*ranges):
    max_span = max(abs(high - low) for low, high in ranges)
    single_cycle_sec = math.pi * max_span / MAX_JOINT_SPEED_RAD_S
    return single_cycle_sec * HEART_WAVE_CYCLES


def steps_for_duration(duration_sec):
    return max(1, math.ceil(duration_sec / CONTROL_DT_SEC))


class DualArmPublisher(Node):
    def __init__(self, publish_local_vis=False):
        super().__init__('dual_arm_angle_publisher')
        self.pub_command = self.create_publisher(JointState, '/joint_states', 10)
        self.publish_local_vis = bool(publish_local_vis)
        self.pub_r_vis = None
        self.pub_l_vis = None
        if self.publish_local_vis:
            self.pub_r_vis = self.create_publisher(JointState, '/aquarm/joint_states', 10)
            self.pub_l_vis = self.create_publisher(JointState, '/aquarm2/joint_states', 10)
        self.r_pos = [0.0] * COMMAND_JOINT_COUNT
        self.l_pos = [0.0] * COMMAND_JOINT_COUNT
        self.timer = self.create_timer(0.05, self.publish_joint_states)  # 20 Hz

    def publish_joint_states(self):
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
        msg_r_vis.position = apply_rviz_offset(
            self.r_pos[:len(VIS_JOINT_NAMES)],
            RVIZ_OFFSET_RIGHT,
        )
        self.pub_r_vis.publish(msg_r_vis)

        msg_l_vis = JointState()
        msg_l_vis.header.stamp = now
        msg_l_vis.name = VIS_JOINT_NAMES
        msg_l_vis.position = apply_rviz_offset(
            self.l_pos[:len(VIS_JOINT_NAMES)],
            RVIZ_OFFSET_LEFT,
        )
        self.pub_l_vis.publish(msg_l_vis)


def build_gui(node: DualArmPublisher):
    root = tk.Tk()
    root.title('Dual Arm Angle Control (sub_master / aquarm / aquarm2)')
    root.geometry('740x520')

    header = tk.Label(root, text='Single window controlling both arms', font=('Arial', 12, 'bold'))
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

        val_label = tk.Label(row, text='0.00', width=8)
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
        s.set(0.0)
        s.pack(side='left', fill='x', expand=True)
        return s

    for i, name in enumerate(SLIDER_JOINT_NAMES):
        r_scales.append(make_slider(frame_r, name, i, node.r_pos))

    for i, name in enumerate(SLIDER_JOINT_NAMES):
        l_scales.append(make_slider(frame_l, name, i, node.l_pos))

    def go_drive_mode_smooth():
        r_start = list(node.r_pos)
        l_start = list(node.l_pos)
        r_target = rviz_pose_to_command_pose(DRIVE_MODE_RIGHT, RVIZ_OFFSET_RIGHT)
        l_target = rviz_pose_to_command_pose(DRIVE_MODE_LEFT, RVIZ_OFFSET_LEFT)

        duration_sec = speed_limited_duration(
            r_start + l_start,
            r_target + l_target,
            minimum_sec=2.0,
        )
        steps = steps_for_duration(duration_sec)
        status_label.config(text='Moving to drive mode (smooth)...')

        def step_fn(k=0):
            t = k / steps
            # smoothstep: 3t^2 - 2t^3
            a = smoothstep(t)
            for i in range(COMMAND_JOINT_COUNT):
                rv = r_start[i] + (r_target[i] - r_start[i]) * a
                lv = l_start[i] + (l_target[i] - l_start[i]) * a
                node.r_pos[i] = rv
                node.l_pos[i] = lv
                r_scales[i].set(rv)
                l_scales[i].set(lv)

            if k < steps:
                root.after(int(CONTROL_DT_SEC * 1000), lambda: step_fn(k + 1))
            else:
                status_label.config(text='Drive mode reached (fixed preset)')

        step_fn(0)

    def go_action_mode_smooth():
        r_start = list(node.r_pos)
        l_start = list(node.l_pos)
        r_target = rviz_pose_to_command_pose(ACTION_MODE_RIGHT, RVIZ_OFFSET_RIGHT)
        l_target = rviz_pose_to_command_pose(ACTION_MODE_LEFT, RVIZ_OFFSET_LEFT)

        duration_sec = speed_limited_duration(
            r_start + l_start,
            r_target + l_target,
            minimum_sec=2.0,
        )
        steps = steps_for_duration(duration_sec)
        status_label.config(text='Moving to action mode (smooth)...')

        def step_fn(k=0):
            t = k / steps
            a = smoothstep(t)
            for i in range(COMMAND_JOINT_COUNT):
                rv = r_start[i] + (r_target[i] - r_start[i]) * a
                lv = l_start[i] + (l_target[i] - l_start[i]) * a
                node.r_pos[i] = rv
                node.l_pos[i] = lv
                r_scales[i].set(rv)
                l_scales[i].set(lv)

            if k < steps:
                root.after(int(CONTROL_DT_SEC * 1000), lambda: step_fn(k + 1))
            else:
                status_label.config(text='Action mode reached (fixed preset)')

        step_fn(0)

    def go_heart_mode_smooth():
        r_start = list(node.r_pos)
        l_start = list(node.l_pos)
        r_heart = list(HEART_MODE_RIGHT)
        l_heart = list(HEART_MODE_LEFT)

        duration_sec = speed_limited_duration(
            r_start + l_start,
            r_heart + l_heart,
            minimum_sec=2.0,
        )
        steps = steps_for_duration(duration_sec)
        status_label.config(text='Moving to heart mode (smooth)...')

        def set_pose(r_values, l_values):
            for i in range(COMMAND_JOINT_COUNT):
                node.r_pos[i] = r_values[i]
                node.l_pos[i] = l_values[i]
                r_scales[i].set(r_values[i])
                l_scales[i].set(l_values[i])

        def move_to_wave_start():
            wave_start_right = list(HEART_MODE_RIGHT)
            wave_start_right[1] = HEART_WAVE_JOINT2_RANGE[0]
            wave_start_right[4] = HEART_WAVE_JOINT5_RANGE[0]
            wave_start_left = list(HEART_MODE_LEFT)
            prep_start_right = list(node.r_pos)
            prep_start_left = list(node.l_pos)
            prep_duration_sec = speed_limited_duration(
                prep_start_right + prep_start_left,
                wave_start_right + wave_start_left,
                minimum_sec=0.8,
            )
            prep_steps = steps_for_duration(prep_duration_sec)
            status_label.config(text='Preparing heart wave...')

            def prep_step(k=0):
                t = k / prep_steps
                a = smoothstep(t)
                r_values = [
                    s + (e - s) * a for s, e in zip(prep_start_right, wave_start_right)
                ]
                l_values = [
                    s + (e - s) * a for s, e in zip(prep_start_left, wave_start_left)
                ]
                set_pose(r_values, l_values)
                if k < prep_steps:
                    root.after(int(CONTROL_DT_SEC * 1000), lambda: prep_step(k + 1))
                else:
                    run_heart_wave()

            prep_step(0)

        def run_heart_wave():
            wave_duration_sec = speed_limited_wave_duration(
                HEART_WAVE_JOINT2_RANGE,
                HEART_WAVE_JOINT5_RANGE,
            )
            wave_steps = steps_for_duration(wave_duration_sec)
            base_right = list(HEART_MODE_RIGHT)
            base_left = list(HEART_MODE_LEFT)
            status_label.config(text='Heart wave...')

            def wave_step(k=0):
                phase = (k / wave_steps) * HEART_WAVE_CYCLES
                a = 0.5 - 0.5 * math.cos(2.0 * math.pi * phase)
                r_values = list(base_right)
                r_values[1] = (
                    HEART_WAVE_JOINT2_RANGE[0]
                    + (HEART_WAVE_JOINT2_RANGE[1] - HEART_WAVE_JOINT2_RANGE[0]) * a
                )
                r_values[4] = (
                    HEART_WAVE_JOINT5_RANGE[0]
                    + (HEART_WAVE_JOINT5_RANGE[1] - HEART_WAVE_JOINT5_RANGE[0]) * a
                )
                set_pose(r_values, base_left)
                if k < wave_steps:
                    root.after(int(CONTROL_DT_SEC * 1000), lambda: wave_step(k + 1))
                else:
                    status_label.config(text='Heart wave complete')

            wave_step(0)

        def step_fn(k=0):
            t = k / steps
            a = smoothstep(t)
            r_values = [s + (e - s) * a for s, e in zip(r_start, r_heart)]
            l_values = [s + (e - s) * a for s, e in zip(l_start, l_heart)]
            set_pose(r_values, l_values)

            if k < steps:
                root.after(int(CONTROL_DT_SEC * 1000), lambda: step_fn(k + 1))
            else:
                status_label.config(text='Heart mode reached (saved preset)')
                root.after(HEART_HOLD_MS, move_to_wave_start)

        step_fn(0)

    button_row = tk.Frame(root)
    button_row.pack(pady=4)
    go_btn = tk.Button(button_row, text='Go Drive Mode', command=go_drive_mode_smooth, width=18)
    go_btn.pack(side='left', padx=6)
    go_action_btn = tk.Button(button_row, text='Go Action Mode', command=go_action_mode_smooth, width=18)
    go_action_btn.pack(side='left', padx=6)
    go_heart_btn = tk.Button(button_row, text='Go Heart Mode', command=go_heart_mode_smooth, width=18)
    go_heart_btn.pack(side='left', padx=6)

    status_label = tk.Label(root, text='Drive mode not saved yet')
    status_label.pack(pady=2)

    tip = tk.Label(root, text='Range: -3.14 ~ 3.14 rad, publishing commands to /joint_states')
    tip.pack(pady=6)

    return root


def main():
    args = parse_args()
    apply_ros_dds_options(args.domain_id, args.interface, args.peer)

    robot_description = ''
    if not args.no_rsp:
        if not URDF.exists():
            raise FileNotFoundError(f'URDF not found: {URDF}')
        robot_description = URDF.read_text()

        # Clean stale arm angle nodes from previous runs.
        subprocess.run("pkill -f '/aquarm/robot_state_publisher' 2>/dev/null || true", shell=True)
        subprocess.run("pkill -f '/aquarm2/robot_state_publisher' 2>/dev/null || true", shell=True)
    subprocess.run("pkill -f dual_arm_angle_publisher 2>/dev/null || true", shell=True)
    subprocess.run("pkill -f joint_state_publisher_gui 2>/dev/null || true", shell=True)

    procs = []
    if not args.no_rsp:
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
    node = DualArmPublisher(publish_local_vis=args.local_vis)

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
