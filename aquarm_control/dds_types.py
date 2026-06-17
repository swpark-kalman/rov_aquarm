from cyclonedds.idl import IdlStruct
from cyclonedds.idl import types as pt
from dataclasses import dataclass

# ---- ROS2-compatible DDS type definitions ----------------------------------


@dataclass
class Time_(IdlStruct, typename="builtin_interfaces::msg::dds_::Time_"):
    sec: pt.int32
    nanosec: pt.uint32


@dataclass
class Header_(IdlStruct, typename="std_msgs::msg::dds_::Header_"):
    stamp: Time_
    frame_id: str


@dataclass
class String_(IdlStruct, typename="std_msgs::msg::dds_::String_"):
    data: str


@dataclass
class Vector3_(IdlStruct, typename="geometry_msgs::msg::dds_::Vector3_"):
    x: float
    y: float
    z: float


@dataclass
class Quaternion_(IdlStruct, typename="geometry_msgs::msg::dds_::Quaternion_"):
    x: float
    y: float
    z: float
    w: float


@dataclass
class Point_(IdlStruct, typename="geometry_msgs::msg::dds_::Point_"):
    x: float
    y: float
    z: float


@dataclass
class Pose_(IdlStruct, typename="geometry_msgs::msg::dds_::Pose_"):
    position: Point_
    orientation: Quaternion_


@dataclass
class PoseWithCovariance_(IdlStruct, typename="geometry_msgs::msg::dds_::PoseWithCovariance_"):
    pose: Pose_
    covariance: pt.array[float, 36]


@dataclass
class Twist_(IdlStruct, typename="geometry_msgs::msg::dds_::Twist_"):
    linear: Vector3_
    angular: Vector3_


@dataclass
class TwistWithCovariance_(
    IdlStruct,
    typename="geometry_msgs::msg::dds_::TwistWithCovariance_",
):
    twist: Twist_
    covariance: pt.array[float, 36]


@dataclass
class TwistStamped_(IdlStruct, typename="geometry_msgs::msg::dds_::TwistStamped_"):
    header: Header_
    twist: Twist_


@dataclass
class PoseStamped_(IdlStruct, typename="geometry_msgs::msg::dds_::PoseStamped_"):
    header: Header_
    pose: Pose_


@dataclass
class Odometry_(IdlStruct, typename="nav_msgs::msg::dds_::Odometry_"):
    header: Header_
    child_frame_id: str
    pose: PoseWithCovariance_
    twist: TwistWithCovariance_


@dataclass
class JointState_(IdlStruct, typename="sensor_msgs::msg::dds_::JointState_"):
    header: Header_
    name: pt.sequence[str]
    position: pt.sequence[float]
    velocity: pt.sequence[float]
    effort: pt.sequence[float]


@dataclass
class Joy_(IdlStruct, typename="sensor_msgs::msg::dds_::Joy_"):
    header: Header_
    axes: pt.sequence[pt.float32]
    buttons: pt.sequence[pt.int32]


@dataclass
class Imu_(IdlStruct, typename="sensor_msgs::msg::dds_::Imu_"):
    header: Header_
    orientation: Quaternion_
    orientation_covariance: pt.array[float, 9]
    angular_velocity: Vector3_
    angular_velocity_covariance: pt.array[float, 9]
    linear_acceleration: Vector3_
    linear_acceleration_covariance: pt.array[float, 9]


@dataclass
class PointField_(IdlStruct, typename="sensor_msgs::msg::dds_::PointField_"):
    name: str
    offset: pt.uint32
    datatype: pt.uint8
    count: pt.uint32


@dataclass
class PointCloud2_(IdlStruct, typename="sensor_msgs::msg::dds_::PointCloud2_"):
    header: Header_
    height: pt.uint32
    width: pt.uint32
    fields: pt.sequence[PointField_]
    is_bigendian: bool
    point_step: pt.uint32
    row_step: pt.uint32
    data: pt.sequence[pt.uint8]
    is_dense: bool


@dataclass
class Image_(IdlStruct, typename="sensor_msgs::msg::dds_::Image_"):
    header: Header_
    height: pt.uint32
    width: pt.uint32
    encoding: str
    is_bigendian: pt.uint8
    step: pt.uint32       # row length in bytes (width * bytes_per_pixel)
    data: pt.sequence[pt.uint8]


@dataclass
class CompressedImage_(IdlStruct, typename="sensor_msgs::msg::dds_::CompressedImage_"):
    header: Header_
    format: str            # e.g. "jpeg", "png"
    data: pt.sequence[pt.uint8]

# ---- Topics ---------------------------------------------------------------


class Topics:
    IMU = "rt/imu"
    JOINT_STATES = "rt/joint_states"
    JOY = "rt/joy"
    CMD_VEL = "rt/cmd_vel"
    CMD_VEL_STAMP = "rt/cmd_vel_stamped"
    POSE = "rt/pose"
    ODOM = "rt/odom"
    CHATTER = "rt/chatter"
    POINTCLOUD2 = "rt/points"
    IMAGE_RAW = "rt/image_raw"
    IMAGE_RAW_COMPRESSED = "rt/image_raw/compressed"
