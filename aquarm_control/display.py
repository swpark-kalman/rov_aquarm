import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.qos import QoSProfile, DurabilityPolicy
import subprocess
import os
import tempfile


SCRIPT_DIR = os.path.dirname(__file__)
REPO_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, '..'))
AQUARM_URDF = os.path.join(REPO_DIR, 'bluerov_rviz', 'aquarm_origin_local.urdf')
AQUARM_MESH_ROOT = os.path.join(REPO_DIR, 'aquarm') + os.sep

class DisplayNode(Node):
    def __init__(self):
        super().__init__('display_urdf')

        # URDF 파일 읽기
        with open(AQUARM_URDF, 'r') as f:
            urdf = f.read().replace('file://../aquarm/', f'file://{AQUARM_MESH_ROOT}')

        # joint_state_publisher_gui에서 tool 값을 조절할 수 있도록 fixed -> continuous 변환
        # urdf = urdf.replace(
        #     '<joint name="tool_joint" type="fixed">\n'
        #     '    <origin rpy="0 0 0" xyz="0 0 0.1"/>\n'
        #     '    <parent link="link_6"/>\n'
        #     '    <child link="tool"/>\n'
        #     '  </joint>',
        #     '<joint name="tool_joint" type="continuous">\n'
        #     '    <origin rpy="0 0 0" xyz="0 0 0.1"/>\n'
        #     '    <parent link="link_6"/>\n'
        #     '    <child link="tool"/>\n'
        #     '    <axis xyz="0 0 1"/>\n'
        #     '  </joint>'
        # )

        # 임시 URDF 파일 생성
        with tempfile.NamedTemporaryFile(mode='w', suffix='.urdf', delete=False) as f:
            f.write(urdf)
            temp_urdf_path = f.name

        # robot_description 토픽에 publish with QoS
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(String, 'robot_description', qos)
        self.publisher.publish(String(data=urdf))

        # robot_state_publisher 실행 with parameter
        cmd = f'ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat {temp_urdf_path})"'
        subprocess.Popen(['sh', '-c', cmd])

        # joint_state_publisher 실행
        subprocess.Popen(['ros2', 'run', 'joint_state_publisher_gui', 'joint_state_publisher_gui'])

        # rviz 실행
        config_name = 'rviz.rviz'
        config_path = os.path.join(SCRIPT_DIR, config_name)
        subprocess.Popen(['ros2', 'run', 'rviz2', 'rviz2'] + ['-d', config_path])

def main(args=None):
    rclpy.init(args=args)
    node = DisplayNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
