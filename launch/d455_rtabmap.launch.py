import math
import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def euler_to_quaternion(roll: float, pitch: float, yaw: float):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return qx, qy, qz, qw


def make_static_tf_node(
    name: str,
    parent_frame: str,
    child_frame: str,
    x: float = 0.0,
    y: float = 0.0,
    z: float = 0.0,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
    use_sim_time=False,
):
    qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
        arguments=[
            "--x", str(x),
            "--y", str(y),
            "--z", str(z),
            "--qx", str(qx),
            "--qy", str(qy),
            "--qz", str(qz),
            "--qw", str(qw),
            "--frame-id", parent_frame,
            "--child-frame-id", child_frame,
        ],
    )


launch_args = [
    DeclareLaunchArgument(
        name="driver_enable",
        default_value="true",
        description="Start realsense2_camera. Disable when the D455 topics are already published.",
    ),
    DeclareLaunchArgument(
        name="rviz_enable",
        default_value="true",
        description="Start RViz2 with the RTAB-Map RGB-D configuration.",
    ),
    DeclareLaunchArgument(
        name="rtabmap_viz",
        default_value="false",
        description="Start the RTAB-Map Qt visualization window.",
    ),
    DeclareLaunchArgument(
        name="camera_namespace",
        default_value="",
        description="Optional RealSense namespace. Empty gives /<camera_name>/... topics.",
    ),
    DeclareLaunchArgument(
        name="camera_name",
        default_value="d455",
        description="RealSense camera name and topic prefix.",
    ),
    DeclareLaunchArgument(
        name="serial_no",
        default_value="",
        description="RealSense serial number. Empty selects the first available device.",
    ),
    DeclareLaunchArgument(
        name="frame_id",
        default_value="",
        description="RTAB-Map base frame. Empty uses <camera_name>_link.",
    ),
    DeclareLaunchArgument(
        name="map_frame_id",
        default_value="map",
        description="RTAB-Map map frame.",
    ),
    DeclareLaunchArgument(
        name="color_profile",
        default_value="848x480x30",
        description="RealSense color profile WxHxFPS. Use 640x480x30 on USB2.",
    ),
    DeclareLaunchArgument(
        name="depth_profile",
        default_value="848x480x30",
        description="RealSense depth profile WxHxFPS. Use 640x480x30 on USB2.",
    ),
    DeclareLaunchArgument(
        name="gyro_fps",
        default_value="400",
        description="RealSense gyro rate.",
    ),
    DeclareLaunchArgument(
        name="accel_fps",
        default_value="250",
        description="RealSense accelerometer rate.",
    ),
    DeclareLaunchArgument(
        name="unite_imu_method",
        default_value="2",
        description="RealSense IMU fusion method: 2 is linear interpolation.",
    ),
    DeclareLaunchArgument(
        name="initial_reset",
        default_value="false",
        description="Reset the RealSense device on startup.",
    ),
    DeclareLaunchArgument(
        name="database_path",
        default_value="~/.ros/rtabmap_d455.db",
        description="RTAB-Map database file. Use the same file to reopen or localize in a map.",
    ),
    DeclareLaunchArgument(
        name="rtabmap_config",
        default_value="",
        description="RTAB-Map .ini configuration. Empty uses this package's d455_rtabmap.ini.",
    ),
    DeclareLaunchArgument(
        name="delete_db",
        default_value="false",
        description="Delete the RTAB-Map database before starting.",
    ),
    DeclareLaunchArgument(
        name="localization",
        default_value="false",
        description="Run in localization mode using an existing database.",
    ),
    DeclareLaunchArgument(
        name="rtabmap_args",
        default_value="",
        description="Additional RTAB-Map command-line arguments.",
    ),
    DeclareLaunchArgument(
        name="odom_args",
        default_value="",
        description="Additional RTAB-Map odometry command-line arguments.",
    ),
    DeclareLaunchArgument(
        name="approx_sync",
        default_value="true",
        description="Use approximate time synchronization for RGB, depth, camera info, and IMU.",
    ),
    DeclareLaunchArgument(
        name="approx_sync_max_interval",
        default_value="0.04",
        description="Maximum RGB/depth time difference in seconds for approximate sync (0 = infinite).",
    ),
    DeclareLaunchArgument(
        name="rgbd_sync",
        default_value="true",
        description="Pre-synchronize RGB and depth into one RTAB-Map image topic.",
    ),
    DeclareLaunchArgument(
        name="odom_frame_policy",
        default_value="0",
        description="RTAB-Map odometry frame policy (0 = process every frame in order).",
    ),
    DeclareLaunchArgument(
        name="queue_size",
        default_value="30",
        description="Synchronizer queue size.",
    ),
    DeclareLaunchArgument(
        name="topic_queue_size",
        default_value="30",
        description="Per-topic subscriber queue size.",
    ),
    DeclareLaunchArgument(
        name="qos",
        default_value="2",
        description="Sensor QoS: 0=system default, 1=reliable, 2=best effort.",
    ),
    DeclareLaunchArgument(
        name="use_imu",
        default_value="false",
        description=(
            "Feed IMU to RTAB-Map. The raw RealSense IMU has no orientation and is ignored; "
            "enable imu_filter_enable or pass a pre-filtered imu_topic."
        ),
    ),
    DeclareLaunchArgument(
        name="imu_topic",
        default_value="",
        description=(
            "IMU topic with orientation. Empty uses <prefix>/imu when use_imu is true, or "
            "<prefix>/imu_filtered when imu_filter_enable is true."
        ),
    ),
    DeclareLaunchArgument(
        name="imu_filter_enable",
        default_value="false",
        description="Start imu_filter_madgwick to add orientation to the raw RealSense IMU.",
    ),
    DeclareLaunchArgument(
        name="wait_imu_to_init",
        default_value="true",
        description="Wait for IMU data before initializing odometry (only when use_imu is true).",
    ),
    DeclareLaunchArgument(
        name="always_check_imu_tf",
        default_value="true",
        description="Continuously validate the IMU-to-base transform (only when use_imu is true).",
    ),
    DeclareLaunchArgument(
        name="odom_sensor_sync",
        default_value="true",
        description="Compensate sensor timestamps using the odometry transform.",
    ),
    DeclareLaunchArgument(
        name="use_sim_time",
        default_value="false",
        description="Use simulation/rosbag time.",
    ),
]


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ("1", "true", "yes", "on")


def _as_int(context, name):
    try:
        return int(LaunchConfiguration(name).perform(context))
    except (TypeError, ValueError):
        return 0


def _topic_prefix(camera_namespace, camera_name):
    parts = [part for part in (camera_namespace.strip("/"), camera_name.strip("/")) if part]
    return "/" + "/".join(parts)


def _package_launch(package, filename):
    return os.path.join(get_package_share_directory(package), "launch", filename)


def launch_setup(context):
    camera_name = LaunchConfiguration("camera_name").perform(context).strip()
    camera_namespace = LaunchConfiguration("camera_namespace").perform(context).strip()
    prefix = _topic_prefix(camera_namespace, camera_name)
    use_sim_time = _is_true(context, "use_sim_time")

    base_link = "{}_link".format(camera_name)
    frame_id = LaunchConfiguration("frame_id").perform(context).strip()
    if not frame_id:
        frame_id = base_link

    database_path = LaunchConfiguration("database_path").perform(context).strip()
    if not database_path:
        database_path = "~/.ros/rtabmap_d455.db"
    database_path = os.path.abspath(os.path.expanduser(database_path))
    if os.path.dirname(database_path):
        os.makedirs(os.path.dirname(database_path), exist_ok=True)

    config_copied = False
    rtabmap_config = LaunchConfiguration("rtabmap_config").perform(context).strip()
    if rtabmap_config:
        rtabmap_config = os.path.abspath(os.path.expanduser(rtabmap_config))
        if not os.path.isfile(rtabmap_config):
            return [LogInfo(msg="ERROR: RTAB-Map config file does not exist: {}".format(rtabmap_config))]
    else:
        packaged_config = os.path.join(
            get_package_share_directory("d455_rtabmap"), "config", "d455_rtabmap.ini"
        )
        if not os.path.isfile(packaged_config):
            return [LogInfo(msg="ERROR: packaged RTAB-Map config does not exist: {}".format(packaged_config))]
        rtabmap_config = os.path.abspath(os.path.expanduser("~/.ros/d455_rtabmap.ini"))
        os.makedirs(os.path.dirname(rtabmap_config), exist_ok=True)
        shutil.copyfile(packaged_config, rtabmap_config)
        config_copied = True

    use_imu = _is_true(context, "use_imu")
    imu_filter_enable = _is_true(context, "imu_filter_enable")
    imu_topic = LaunchConfiguration("imu_topic").perform(context).strip()

    if imu_filter_enable:
        use_imu = True
        if not imu_topic:
            imu_topic = "{}/imu_filtered".format(prefix)
    elif use_imu and not imu_topic:
        imu_topic = "{}/imu".format(prefix)

    imu_streams = use_imu or imu_filter_enable

    messages = []
    if config_copied:
        messages.append(
            LogInfo(msg="Using writable RTAB-Map config copy: {}".format(rtabmap_config))
        )
    if imu_filter_enable:
        try:
            get_package_share_directory("imu_filter_madgwick")
        except Exception:
            return [
                LogInfo(
                    msg="ERROR: package 'imu_filter_madgwick' not found. Install "
                    "'ros-humble-imu-filter-madgwick' or set imu_filter_enable:=false."
                )
            ]

    if use_imu and not imu_filter_enable and imu_topic == "{}/imu".format(prefix):
        messages.append(
            LogInfo(
                msg="WARNING: raw RealSense IMU has no orientation, RTAB-Map will ignore it. "
                "Enable imu_filter_enable:=true or pass a filtered imu_topic."
            )
        )

    rviz_enable = _is_true(context, "rviz_enable")
    if rviz_enable and not os.environ.get("DISPLAY"):
        rviz_enable = False
        messages.append(
            LogInfo(msg="WARNING: rviz_enable:=true but DISPLAY is not set; starting without RViz2.")
        )

    rtabmap_viz = _is_true(context, "rtabmap_viz")
    if rtabmap_viz and not os.environ.get("DISPLAY"):
        rtabmap_viz = False
        messages.append(
            LogInfo(
                msg="WARNING: rtabmap_viz:=true but DISPLAY is not set; starting without rtabmap_viz."
            )
        )

    if _is_true(context, "driver_enable"):
        try:
            get_package_share_directory("realsense2_camera")
        except Exception:
            return [
                LogInfo(
                    msg="ERROR: package 'realsense2_camera' not found. Install "
                    "'ros-humble-realsense2-camera' or set driver_enable:=false."
                )
            ]

    try:
        rtabmap_launch = _package_launch("rtabmap_launch", "rtabmap.launch.py")
    except Exception:
        return [
            LogInfo(
                msg="ERROR: package 'rtabmap_launch' not found. Install "
                "'ros-humble-rtabmap-ros'."
            )
        ]

    rtabmap_args = LaunchConfiguration("rtabmap_args").perform(context).strip()
    if _is_true(context, "delete_db"):
        rtabmap_args = "{} --delete_db_on_start".format(rtabmap_args).strip()

    actions = list(messages)

    if _is_true(context, "driver_enable"):
        actions.append(
            Node(
                package="realsense2_camera",
                executable="realsense2_camera_node",
                name=camera_name,
                namespace=camera_namespace,
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "camera_name": camera_name,
                        "serial_no": LaunchConfiguration("serial_no").perform(context),
                        "enable_color": True,
                        "rgb_camera.color_profile": LaunchConfiguration("color_profile").perform(context),
                        "enable_depth": True,
                        "depth_module.depth_profile": LaunchConfiguration("depth_profile").perform(context),
                        "enable_infra1": False,
                        "enable_infra2": False,
                        "align_depth.enable": True,
                        "enable_sync": True,
                        "pointcloud.enable": False,
                        "enable_gyro": imu_streams,
                        "enable_accel": imu_streams,
                        "gyro_fps": _as_int(context, "gyro_fps") if imu_streams else 0,
                        "accel_fps": _as_int(context, "accel_fps") if imu_streams else 0,
                        "unite_imu_method": _as_int(context, "unite_imu_method") if imu_streams else 0,
                        "initial_reset": _is_true(context, "initial_reset"),
                        "publish_tf": True,
                        "tf_publish_rate": 0.0,
                    }
                ],
                arguments=["--ros-args", "--log-level", "info"],
            )
        )

    # Connect custom frame_id (e.g., "d455") to RealSense's base frame ("d455_link") if different.
    if frame_id != base_link:
        actions.append(
            make_static_tf_node(
                name="{}_to_{}".format(frame_id, base_link),
                parent_frame=frame_id,
                child_frame=base_link,
                use_sim_time=use_sim_time,
            )
        )

    # Fallback static TF to IMU frame when driver_enable is false (e.g., bag playback without TF).
    if not _is_true(context, "driver_enable") and imu_streams:
        actions.append(
            make_static_tf_node(
                name="{}_to_imu_optical".format(base_link),
                parent_frame=base_link,
                child_frame="{}_imu_optical_frame".format(camera_name),
                use_sim_time=use_sim_time,
            )
        )

    if imu_filter_enable:
        actions.append(
            Node(
                package="imu_filter_madgwick",
                executable="imu_filter_madgwick_node",
                name="imu_filter_madgwick",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": LaunchConfiguration("use_sim_time"),
                        "use_mag": False,
                        "publish_tf": False,
                        "world_frame": "enu",
                        "gain": 0.1,
                    }
                ],
                remappings=[
                    ("imu/data_raw", "{}/imu".format(prefix)),
                    ("imu/data", imu_topic),
                ],
            )
        )

    rtabmap_launch_arguments = [
        ("stereo", "false"),
        ("localization", LaunchConfiguration("localization").perform(context)),
        ("rtabmap_viz", "true" if rtabmap_viz else "false"),
        ("rviz", "true" if rviz_enable else "false"),
        ("use_sim_time", LaunchConfiguration("use_sim_time").perform(context)),
        ("frame_id", frame_id),
        ("map_frame_id", LaunchConfiguration("map_frame_id").perform(context)),
        ("database_path", database_path),
        ("cfg", rtabmap_config),
        ("rgb_topic", "{}/color/image_raw".format(prefix)),
        ("depth_topic", "{}/aligned_depth_to_color/image_raw".format(prefix)),
        ("camera_info_topic", "{}/color/camera_info".format(prefix)),
        ("approx_sync", LaunchConfiguration("approx_sync").perform(context)),
        ("approx_sync_max_interval", LaunchConfiguration("approx_sync_max_interval").perform(context)),
        ("rgbd_sync", LaunchConfiguration("rgbd_sync").perform(context)),
        ("odom_frame_policy", LaunchConfiguration("odom_frame_policy").perform(context)),
        ("queue_size", LaunchConfiguration("queue_size").perform(context)),
        ("topic_queue_size", LaunchConfiguration("topic_queue_size").perform(context)),
        ("qos", LaunchConfiguration("qos").perform(context)),
        ("odom_sensor_sync", LaunchConfiguration("odom_sensor_sync").perform(context)),
        ("publish_tf_odom", "true"),
        ("publish_tf_map", "true"),
        ("rtabmap_args", rtabmap_args),
        ("odom_args", LaunchConfiguration("odom_args").perform(context)),
    ]

    if use_imu:
        rtabmap_launch_arguments.extend(
            [
                ("imu_topic", imu_topic),
                ("wait_imu_to_init", LaunchConfiguration("wait_imu_to_init").perform(context)),
                ("always_check_imu_tf", LaunchConfiguration("always_check_imu_tf").perform(context)),
            ]
        )
    else:
        rtabmap_launch_arguments.extend(
            [
                ("imu_topic", "{}/imu_unused".format(prefix)),
                ("wait_imu_to_init", "false"),
                ("always_check_imu_tf", "false"),
            ]
        )

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rtabmap_launch),
            launch_arguments=rtabmap_launch_arguments,
        )
    )

    return actions


def generate_launch_description():
    return LaunchDescription(launch_args + [OpaqueFunction(function=launch_setup)])
