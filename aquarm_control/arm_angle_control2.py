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

RVIZ_JOINT1_OFFSET_RIGHT = -1.57
RVIZ_JOINT1_OFFSET_LEFT = 1.57

ENCODER_MISSING_RIGHT = [0.0, -1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
ENCODER_MISSING_LEFT = [0.0, 1.57, 0.0, 0.0, 0.0, 0.0, 0.0]

CUSTOM_MODE_RIGHT = [0.0, 0.0, -3.14, 0.0, 3.14, 0.0, 0.0]
CUSTOM_MODE_LEFT = [0.0, 0.0, 3.14, 0.0, -3.14, 0.0, 0.0]
CUSTOM2_MODE_RIGHT = [2.10, 0.0, -3.14, 0.0, 3.14, 0.0, 0.0]
CUSTOM2_MODE_LEFT = [-2.10, 0.0, 3.14, 0.0, -3.14, 0.0, 0.0]

DRIVE_MODE_RIGHT = [4.71, -1.57, -3.14, 0.0, 3.14, 0.0, 0.0] #수정 완료(실제 로봇 값)
DRIVE_MODE_LEFT  = [-4.71, 1.57, 3.14, 0.0, -3.14, 0.0, 0.0] #수정 완료(실제 로봇 값)

ACTION_MODE_RIGHT = [2.10, -1.57, 0.0, 0.0, 0.0, 0.0, 0.0] #수정 완료(실제 로봇 값)
ACTION_MODE_LEFT  = [-2.10, 1.57, 0.0, 0.0, 0.0, 0.0, 0.0] #수정 완료(실제 로봇 값)
HEART_MODE_RIGHT = [3.14, -1.00, 1.10, 0.0, 1.30, 0.0, 0.0]
HEART_MODE_LEFT = [-3.14, 1.00, -1.10, 0.0, -1.30, 0.0, 0.0]
RIGHT_HEART_WAVE_READY = [3.14, -1.00, 0.0, 0.0, 0.0, 0.0, 0.0]
LEFT_HEART_WAVE_READY = [-3.14, 1.00, 0.0, 0.0, 0.0, 0.0, 0.0]

HEART_HOLD_MS = 5000

HEART_SHAKE_A_RIGHT = [3.14, -0.70, 1.50, 0.0, 1.30, 0.0, 0.0]
HEART_SHAKE_A_LEFT = [-3.14, 1.30, -1.10, 0.0, -1.30, 0.0, 0.0]
HEART_SHAKE_B_RIGHT = [3.14, -1.30, 1.10, 0.0, 1.30, 0.0, 0.0]
HEART_SHAKE_B_LEFT = [-3.14, 0.70, -1.50, 0.0, -1.30, 0.0, 0.0]
HEART_SHAKE_CYCLES = 3

RIGHT_HEART_WAVE_READY = [3.14, -1.00, 0.0, 0.0, 0.0, 0.0, 0.0]
LEFT_HEART_WAVE_READY = [-3.14, 1.00, 0.0, 0.0, 0.0, 0.0, 0.0]

RIGHT_HEART_WAVE_A_JOINT2 = -0.60
RIGHT_HEART_WAVE_A_JOINT5 = -0.30

RIGHT_HEART_WAVE_B_JOINT2 = -1.30
RIGHT_HEART_WAVE_B_JOINT5 = 0.30

LEFT_HEART_WAVE_A_JOINT2 = 0.60
LEFT_HEART_WAVE_A_JOINT5 = 0.30

LEFT_HEART_WAVE_B_JOINT2 = 1.30
LEFT_HEART_WAVE_B_JOINT5 = -0.30

HEART_WAVE_CYCLES = 4
RIGHT_HEART_WAVE_CYCLES = HEART_WAVE_CYCLES
LEFT_HEART_WAVE_CYCLES = HEART_WAVE_CYCLES


MAX_JOINT_SPEED_RAD_S = 1.0
CONTROL_DT_SEC = 0.02


def robot_pose_to_rviz_pose(values, joint1_offset):
    rviz_values = list(values)
    if rviz_values:
        rviz_values[0] += joint1_offset
    return rviz_values


def make_right_wave_a_pose():
    pose = list(RIGHT_HEART_WAVE_READY)
    pose[1] = RIGHT_HEART_WAVE_A_JOINT2  # joint2 = -0.60
    pose[4] = RIGHT_HEART_WAVE_A_JOINT5  # joint5 = -0.30
    return pose


def make_left_wave_a_pose():
    pose = list(LEFT_HEART_WAVE_READY)
    pose[1] = LEFT_HEART_WAVE_A_JOINT2
    pose[4] = LEFT_HEART_WAVE_A_JOINT5
    return pose


def get_wave_ready_pose(arm_name):
    if arm_name == 'right':
        return list(RIGHT_HEART_WAVE_READY)
    if arm_name == 'left':
        return list(LEFT_HEART_WAVE_READY)
    raise ValueError(f'unknown arm: {arm_name}')


def get_wave_a_pose(arm_name):
    if arm_name == 'right':
        return make_right_wave_a_pose()
    if arm_name == 'left':
        return make_left_wave_a_pose()
    raise ValueError(f'unknown arm: {arm_name}')


def get_wave_params(arm_name):
    if arm_name == 'right':
        return (
            RIGHT_HEART_WAVE_A_JOINT2,
            RIGHT_HEART_WAVE_B_JOINT2,
            RIGHT_HEART_WAVE_A_JOINT5,
            RIGHT_HEART_WAVE_B_JOINT5,
            RIGHT_HEART_WAVE_CYCLES,
        )
    if arm_name == 'left':
        return (
            LEFT_HEART_WAVE_A_JOINT2,
            LEFT_HEART_WAVE_B_JOINT2,
            LEFT_HEART_WAVE_A_JOINT5,
            LEFT_HEART_WAVE_B_JOINT5,
            LEFT_HEART_WAVE_CYCLES,
        )
    raise ValueError(f'unknown arm: {arm_name}')


def wave_targets_for_arm(arm_name, arm_pose):
    if arm_name == 'right':
        return list(arm_pose), list(HEART_MODE_LEFT)
    if arm_name == 'left':
        return list(HEART_MODE_RIGHT), list(arm_pose)
    raise ValueError(f'unknown arm: {arm_name}')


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


def smoothstep(t):
    return 10.0*t**3 - 15.0*t**4 + 6.0*t**5


def speed_limited_duration(start_values, target_values, minimum_sec=0.0):
    max_delta = max(
        abs(target - start)
        for start, target in zip(start_values, target_values)
    )
    return max(minimum_sec, 1.5 * max_delta / MAX_JOINT_SPEED_RAD_S)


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
        msg_r_vis.position = robot_pose_to_rviz_pose(
            self.r_pos[:len(VIS_JOINT_NAMES)],
            RVIZ_JOINT1_OFFSET_RIGHT,
        )
        self.pub_r_vis.publish(msg_r_vis)

        msg_l_vis = JointState()
        msg_l_vis.header.stamp = now
        msg_l_vis.name = VIS_JOINT_NAMES
        msg_l_vis.position = robot_pose_to_rviz_pose(
            self.l_pos[:len(VIS_JOINT_NAMES)],
            RVIZ_JOINT1_OFFSET_LEFT,
        )
        self.pub_l_vis.publish(msg_l_vis)


def build_gui(node: DualArmPublisher):
    root = tk.Tk()
    root.title('Dual Arm Angle Control (sub_master / aquarm / aquarm2)')
    root.geometry('1040x520')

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
    scheduled_after_ids = []

    def schedule_after(delay_ms, callback):
        after_id = None

        def wrapped_callback():
            if after_id in scheduled_after_ids:
                scheduled_after_ids.remove(after_id)
            callback()

        after_id = root.after(delay_ms, wrapped_callback)
        scheduled_after_ids.append(after_id)
        return after_id

    def cancel_motion(status_text='Stopped at current pose'):
        for after_id in list(scheduled_after_ids):
            try:
                root.after_cancel(after_id)
            except tk.TclError:
                pass
        scheduled_after_ids.clear()
        if status_text:
            status_label.config(text=status_text)

    def make_slider(parent, label, idx, target):
        row = tk.Frame(parent)
        row.pack(fill='x', pady=4)
        tk.Label(row, text=label, width=8, anchor='w').pack(side='left')

        val_label = tk.Label(row, text='0.00 rad / 0.0°', width=18, anchor='e')
        val_label.pack(side='right')

        def on_change(v):
            f = float(v)
            target[idx] = f
            val_label.config(text=f'{f:.2f} rad / {math.degrees(f):.1f}°')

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

    def go_pose_smooth(label, r_target, l_target, minimum_sec=2.0):
        cancel_motion(None)
        r_start = list(node.r_pos)
        l_start = list(node.l_pos)
        r_target = list(r_target)
        l_target = list(l_target)

        duration_sec = speed_limited_duration(
            r_start + l_start,
            r_target + l_target,
            minimum_sec=minimum_sec,
        )
        steps = steps_for_duration(duration_sec)
        status_label.config(text=f'Moving to {label} (smooth)...')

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
                schedule_after(int(CONTROL_DT_SEC * 1000), lambda: step_fn(k + 1))
            else:
                status_label.config(text=f'{label.title()} reached (fixed preset)')

        step_fn(0)

    def go_encoder_missing_smooth():
        go_pose_smooth('encoder missing pose', ENCODER_MISSING_RIGHT, ENCODER_MISSING_LEFT)

    def go_custom_mode_smooth():
        go_pose_smooth('custom mode', CUSTOM_MODE_RIGHT, CUSTOM_MODE_LEFT)

    def go_custom2_mode_smooth():
        go_pose_smooth('custom2 mode', CUSTOM2_MODE_RIGHT, CUSTOM2_MODE_LEFT)

    def go_drive_mode_smooth():
        go_pose_smooth('drive mode', DRIVE_MODE_RIGHT, DRIVE_MODE_LEFT)

    def go_action_mode_smooth():
        go_pose_smooth('action mode', ACTION_MODE_RIGHT, ACTION_MODE_LEFT)

    def go_heart_mode_smooth():
        cancel_motion(None)
        r_start = list(node.r_pos)
        l_start = list(node.l_pos)
        r_heart = list(HEART_MODE_RIGHT)
        l_heart = list(HEART_MODE_LEFT)

        def set_pose(r_values, l_values):
            for i in range(COMMAND_JOINT_COUNT):
                node.r_pos[i] = r_values[i]
                node.l_pos[i] = l_values[i]
                r_scales[i].set(r_values[i])
                l_scales[i].set(l_values[i])

        def move_to_pose(target_right, target_left, minimum_sec, status_text, on_done):
            start_right = list(node.r_pos)
            start_left = list(node.l_pos)
            duration_sec = speed_limited_duration(
                start_right + start_left,
                target_right + target_left,
                minimum_sec=minimum_sec,
            )
            steps = steps_for_duration(duration_sec)
            status_label.config(text=status_text)

            def step(k=0):
                t = k / steps
                a = smoothstep(t)
                r_values = [
                    s + (e - s) * a for s, e in zip(start_right, target_right)
                ]
                l_values = [
                    s + (e - s) * a for s, e in zip(start_left, target_left)
                ]
                set_pose(r_values, l_values)
                if k < steps:
                    schedule_after(int(CONTROL_DT_SEC * 1000), lambda: step(k + 1))
                else:
                    on_done()

            step(0)

        def return_to_heart_after_wave(arm_name, on_done):
            move_to_pose(
                list(HEART_MODE_RIGHT),
                list(HEART_MODE_LEFT),
                1.5,
                f'Returning from {arm_name} wave to heart pose...',
                on_done,
            )

        def prepare_wave_ready(arm_name, on_done):
            target_right, target_left = wave_targets_for_arm(
                arm_name,
                get_wave_ready_pose(arm_name),
            )
            move_to_pose(
                target_right,
                target_left,
                1.5,
                f'Moving {arm_name} arm to wave ready...',
                lambda: prepare_wave_start(arm_name, on_done),
            )

        def prepare_wave_start(arm_name, on_done):
            target_right, target_left = wave_targets_for_arm(
                arm_name,
                get_wave_a_pose(arm_name),
            )
            move_to_pose(
                target_right,
                target_left,
                1.2,
                f'Moving {arm_name} arm to wave start...',
                lambda: run_joint2_joint5_wave(arm_name, on_done),
            )

        def run_joint2_joint5_wave(arm_name, on_done):
            base_right = list(node.r_pos)
            base_left = list(node.l_pos)
            (
                joint2_a,
                joint2_b,
                joint5_a,
                joint5_b,
                cycles,
            ) = get_wave_params(arm_name)

            wave_duration_sec = 3.0 * cycles
            wave_steps = steps_for_duration(wave_duration_sec)

            status_label.config(text=f'{arm_name.title()} arm joint2/joint5 wave...')

            def wave_step(k=0):
                t = k / wave_steps
                phase = t * cycles

                # 0~1~0 형태의 부드러운 왕복
                a = 0.5 - 0.5 * math.cos(2.0 * math.pi * phase)

                r_values = list(base_right)
                l_values = list(base_left)
                target_values = r_values if arm_name == 'right' else l_values

                target_values[1] = joint2_a + (joint2_b - joint2_a) * a
                target_values[4] = joint5_a + (joint5_b - joint5_a) * a

                set_pose(r_values, l_values)

                if k < wave_steps:
                    schedule_after(int(CONTROL_DT_SEC * 1000), lambda: wave_step(k + 1))
                else:
                    return_to_heart_after_wave(arm_name, on_done)

            wave_step(0)

        def run_heart_shake():
            move_to_pose(
                list(HEART_SHAKE_A_RIGHT),
                list(HEART_SHAKE_A_LEFT),
                1.5,
                'Moving to heart shake start...',
                start_heart_shake,
            )

        def start_heart_shake():
            start_right = list(HEART_SHAKE_A_RIGHT)
            start_left = list(HEART_SHAKE_A_LEFT)
            end_right = list(HEART_SHAKE_B_RIGHT)
            end_left = list(HEART_SHAKE_B_LEFT)
            pose_delta = max(
                max(abs(b - a) for a, b in zip(start_right, end_right)),
                max(abs(b - a) for a, b in zip(start_left, end_left)),
            )
            single_cycle_sec = math.pi * pose_delta / MAX_JOINT_SPEED_RAD_S
            duration_sec = max(2.0, single_cycle_sec) * HEART_SHAKE_CYCLES
            steps = steps_for_duration(duration_sec)
            status_label.config(text='Heart shake...')

            def shake_step(k=0):
                phase = (k / steps) * HEART_SHAKE_CYCLES
                a = 0.5 - 0.5 * math.cos(2.0 * math.pi * phase)
                r_values = [
                    s + (e - s) * a for s, e in zip(start_right, end_right)
                ]
                l_values = [
                    s + (e - s) * a for s, e in zip(start_left, end_left)
                ]
                set_pose(r_values, l_values)

                if k < steps:
                    schedule_after(int(CONTROL_DT_SEC * 1000), lambda: shake_step(k + 1))
                else:
                    move_to_pose(
                        list(HEART_MODE_RIGHT),
                        list(HEART_MODE_LEFT),
                        1.5,
                        'Returning to final heart pose...',
                        lambda: status_label.config(text='Heart sequence complete'),
                    )

            shake_step(0)

        def run_left_then_right_wave():
            prepare_wave_ready(
                'left',
                lambda: prepare_wave_ready(
                    'right',
                    # lambda: schedule_after(HEART_HOLD_MS, run_heart_shake),
                    lambda: status_label.config(text='Heart sequence complete'),
                ),
            )

        move_to_pose(
            r_heart,
            l_heart,
            2.0,
            'Moving to heart mode (smooth)...',
            lambda: schedule_after(HEART_HOLD_MS, run_left_then_right_wave),
        )

    def go_heart_shake_only():
        cancel_motion(None)

        def set_pose(r_values, l_values):
            for i in range(COMMAND_JOINT_COUNT):
                node.r_pos[i] = r_values[i]
                node.l_pos[i] = l_values[i]
                r_scales[i].set(r_values[i])
                l_scales[i].set(l_values[i])

        def move_to_pose(target_right, target_left, minimum_sec, status_text, on_done):
            start_right = list(node.r_pos)
            start_left = list(node.l_pos)
            duration_sec = speed_limited_duration(
                start_right + start_left,
                target_right + target_left,
                minimum_sec=minimum_sec,
            )
            steps = steps_for_duration(duration_sec)
            status_label.config(text=status_text)

            def step(k=0):
                t = k / steps
                a = smoothstep(t)
                r_values = [
                    s + (e - s) * a for s, e in zip(start_right, target_right)
                ]
                l_values = [
                    s + (e - s) * a for s, e in zip(start_left, target_left)
                ]
                set_pose(r_values, l_values)
                if k < steps:
                    schedule_after(int(CONTROL_DT_SEC * 1000), lambda: step(k + 1))
                else:
                    on_done()

            step(0)

        def start_heart_shake():
            start_right = list(HEART_SHAKE_A_RIGHT)
            start_left = list(HEART_SHAKE_A_LEFT)
            end_right = list(HEART_SHAKE_B_RIGHT)
            end_left = list(HEART_SHAKE_B_LEFT)
            pose_delta = max(
                max(abs(b - a) for a, b in zip(start_right, end_right)),
                max(abs(b - a) for a, b in zip(start_left, end_left)),
            )
            single_cycle_sec = math.pi * pose_delta / MAX_JOINT_SPEED_RAD_S
            duration_sec = max(2.0, single_cycle_sec) * HEART_SHAKE_CYCLES
            steps = steps_for_duration(duration_sec)
            status_label.config(text='Heart shake only...')

            def shake_step(k=0):
                phase = (k / steps) * HEART_SHAKE_CYCLES
                a = 0.5 - 0.5 * math.cos(2.0 * math.pi * phase)
                r_values = [
                    s + (e - s) * a for s, e in zip(start_right, end_right)
                ]
                l_values = [
                    s + (e - s) * a for s, e in zip(start_left, end_left)
                ]
                set_pose(r_values, l_values)

                if k < steps:
                    schedule_after(int(CONTROL_DT_SEC * 1000), lambda: shake_step(k + 1))
                else:
                    move_to_pose(
                        list(HEART_MODE_RIGHT),
                        list(HEART_MODE_LEFT),
                        1.5,
                        'Returning to final heart pose...',
                        lambda: status_label.config(text='Heart shake complete'),
                    )

            shake_step(0)

        move_to_pose(
            list(HEART_SHAKE_A_RIGHT),
            list(HEART_SHAKE_A_LEFT),
            1.5,
            'Moving to heart shake start...',
            start_heart_shake,
        )

    button_row = tk.Frame(root)
    button_row.pack(pady=4)
    go_encoder_missing_btn = tk.Button(
        button_row,
        text='Encoder Missing',
        command=go_encoder_missing_smooth,
        width=16,
    )
    go_encoder_missing_btn.pack(side='left', padx=6)
    go_custom_btn = tk.Button(
        button_row,
        text='Go Custom 11',
        command=go_custom_mode_smooth,
        width=14,
    )
    go_custom_btn.pack(side='left', padx=6)
    go_custom2_btn = tk.Button(
        button_row,
        text='Go Custom 12',
        command=go_custom2_mode_smooth,
        width=14,
    )
    go_custom2_btn.pack(side='left', padx=6)
    go_btn = tk.Button(button_row, text='Go Drive Mode', command=go_drive_mode_smooth, width=14)
    go_btn.pack(side='left', padx=6)
    go_action_btn = tk.Button(button_row, text='Go Action Mode', command=go_action_mode_smooth, width=14)
    go_action_btn.pack(side='left', padx=6)
    go_heart_btn = tk.Button(button_row, text='Go Heart Mode', command=go_heart_mode_smooth, width=14)
    go_heart_btn.pack(side='left', padx=6)
    go_heart_shake_btn = tk.Button(
        button_row,
        text='Heart Shake',
        command=go_heart_shake_only,
        width=14,
    )
    go_heart_shake_btn.pack(side='left', padx=6)
    stop_btn = tk.Button(button_row, text='Stop', command=cancel_motion, width=8)
    stop_btn.pack(side='left', padx=6)

    status_label = tk.Label(root, text='Drive mode not saved yet')
    status_label.pack(pady=2)

    tip = tk.Label(root, text='Range: -3.14 ~ 3.14 rad (-180° ~ 180°), publishing commands to /joint_states')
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

    def close_from_sigint(_signum, _frame):
        try:
            root.after(0, root.destroy)
        except tk.TclError:
            pass

    signal.signal(signal.SIGINT, close_from_sigint)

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
