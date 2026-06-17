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
        msg_r_vis.position = self.r_pos[:len(VIS_JOINT_NAMES)]
        self.pub_r_vis.publish(msg_r_vis)

        msg_l_vis = JointState()
        msg_l_vis.header.stamp = now
        msg_l_vis.name = VIS_JOINT_NAMES
        msg_l_vis.position = self.l_pos[:len(VIS_JOINT_NAMES)]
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
        r_target = list(DRIVE_MODE_RIGHT)
        l_target = list(DRIVE_MODE_LEFT)

        duration_sec = 2.0
        dt_sec = 0.02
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

        step_fn(0)

    def go_action_mode_smooth():
        r_start = list(node.r_pos)
        l_start = list(node.l_pos)
        r_target = list(ACTION_MODE_RIGHT)
        l_target = list(ACTION_MODE_LEFT)

        duration_sec = 2.0
        dt_sec = 0.02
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

        step_fn(0)

    button_row = tk.Frame(root)
    button_row.pack(pady=4)
    go_btn = tk.Button(button_row, text='Go Drive Mode', command=go_drive_mode_smooth, width=18)
    go_btn.pack(side='left', padx=6)
    go_action_btn = tk.Button(button_row, text='Go Action Mode', command=go_action_mode_smooth, width=18)
    go_action_btn.pack(side='left', padx=6)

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
        robot_description = robot_description.replace(
            'file://../aquarm/',
            f'file://{URDF.resolve().parents[1] / "aquarm"}/',
        )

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
