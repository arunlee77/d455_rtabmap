import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ("1", "true", "yes", "on")


def _topic_prefix(camera_namespace, camera_name):
    parts = [p for p in (camera_namespace.strip("/"), camera_name.strip("/")) if p]
    return "/" + "/".join(parts)


def euler_to_quaternion(roll, pitch, yaw):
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


def make_static_tf_node(name, parent_frame, child_frame, use_sim_time=False):
    qx, qy, qz, qw = euler_to_quaternion(0.0, 0.0, 0.0)
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "0.0",
            "--qx", str(qx), "--qy", str(qy), "--qz", str(qz), "--qw", str(qw),
            "--frame-id", parent_frame,
            "--child-frame-id", child_frame,
        ],
    )


def launch_setup(context):
    camera_namespace = LaunchConfiguration("camera_namespace").perform(context)
    camera_stream = LaunchConfiguration("camera_stream").perform(context).strip().lower()
    prefix = _topic_prefix(camera_namespace, "d455")

    frame_id = LaunchConfiguration("frame_id").perform(context).strip()
    if not frame_id:
        frame_id = "d455"
    base_link = "d455_link"

    database_path = LaunchConfiguration("database_path").perform(context).strip()
    if not database_path:
        database_path = "~/.ros/rtabmap_d455.db"
    database_path = os.path.abspath(os.path.expanduser(database_path))

    rtabmap_config = LaunchConfiguration("rtabmap_config").perform(context).strip()
    rtabmap_args = LaunchConfiguration("rtabmap_args").perform(context).strip()
    if _is_true(context, "delete_db"):
        rtabmap_args = "{} --delete_db_on_start".format(rtabmap_args).strip()

    config_path = LaunchConfiguration("config_path").perform(context).strip()
    if not config_path:
        config_dir = os.path.join(get_package_share_directory("ov_msckf"), "config")
        cfg = LaunchConfiguration("config").perform(context).strip()
        config_path = os.path.join(config_dir, cfg, "estimator_config.yaml")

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
    camera_topic = "{}/color/image_raw".format(prefix)

    rtabmap_enable = _is_true(context, "rtabmap_enable")
    ov_enable = _is_true(context, "ov_enable")

    actions = []

    if _is_true(context, "driver_enable"):
        try:
            rs_share = get_package_share_directory("realsense2_camera")
        except Exception:
            return [
                LogInfo(
                    msg="ERROR: package 'realsense2_camera' not found - install it first "
                    "('sudo apt install ros-humble-realsense2-camera') or set driver_enable:=false"
                )
            ]
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(rs_share, "launch", "rs_launch.py")),
                launch_arguments=[
                    ("camera_namespace", ""),
                    ("camera_name", "d455"),
                    ("enable_color", "true"),
                    ("enable_depth", "true" if rtabmap_enable else "false"),
                    ("align_depth.enable", "true" if rtabmap_enable else "false"),
                    ("enable_infra1", "false"),
                    ("enable_infra2", "false"),
                    ("enable_gyro", "true" if imu_streams else "false"),
                    ("enable_accel", "true" if imu_streams else "false"),
                    ("gyro_fps", LaunchConfiguration("gyro_fps").perform(context)),
                    ("accel_fps", LaunchConfiguration("accel_fps").perform(context)),
                    ("unite_imu_method", LaunchConfiguration("unite_imu_method").perform(context)),
                    ("rgb_camera.color_profile", LaunchConfiguration("color_profile").perform(context)),
                    ("depth_module.depth_profile", LaunchConfiguration("depth_profile").perform(context)),
                    ("pointcloud.enable", "false"),
                ],
            )
        )

    use_sim_time = _is_true(context, "use_sim_time")
    if ov_enable and not rtabmap_enable:
        actions.append(
            make_static_tf_node(
                name="global_to_{}".format(frame_id),
                parent_frame="global",
                child_frame=frame_id,
                use_sim_time=use_sim_time,
            )
        )
    if frame_id != base_link:
        actions.append(
            make_static_tf_node(
                name="{}_to_{}".format(frame_id, base_link),
                parent_frame=frame_id,
                child_frame=base_link,
                use_sim_time=use_sim_time,
            )
        )

    if _is_true(context, "imu_filter_enable"):
        actions.append(
            Node(
                package="imu_filter_madgwick",
                executable="imu_filter_madgwick_node",
                name="imu_filter_madgwick",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": _is_true(context, "use_sim_time"),
                        "use_mag": False,
                        "publish_tf": False,
                        "world_frame": "enu",
                        "gain": 0.1,
                    }
                ],
                remappings=[
                    ("imu/data_raw", "/d455/imu"),
                    ("imu/data", imu_topic),
                ],
            )
        )

    if _is_true(context, "ov_enable"):
        ov_imu_topic = "{}/imu".format(prefix)
        actions.append(
            Node(
                package="ov_msckf",
                executable="run_subscribe_msckf",
                condition=IfCondition(LaunchConfiguration("ov_enable")),
                namespace=LaunchConfiguration("namespace"),
                output="screen",
                parameters=[
                    {"verbosity": LaunchConfiguration("verbosity")},
                    {"config_path": config_path},
                    {"max_cameras": 1},
                    {"use_stereo": False},
                    {"calib_cam_extrinsics": False},
                    {"calib_cam_intrinsics": False},
                    {"calib_cam_timeoffset": _is_true(context, "calib_cam_timeoffset")},
                    {"calib_imu_intrinsics": False},
                    {"calib_imu_g_sensitivity": False},
                    {"try_zupt": _is_true(context, "try_zupt")},
                    {"save_total_state": _is_true(context, "save_total_state")},
                    {"cam0_rostopic": camera_topic},
                    {"imu0_rostopic": ov_imu_topic},
                ],
                remappings=[
                    ("/ov_msckf/odomimu", "/mavros/odometry"),
                    ("/ov_msckf/poseimu", "/mavros/pose"),
                ],
            )
        )

    if rtabmap_enable:
        rtabmap_launch_arguments = [
            ("stereo", "false"),
            ("localization", LaunchConfiguration("localization").perform(context)),
            ("rtabmap_viz", "true" if _is_true(context, "rtabmap_viz") else "false"),
            ("rviz", "false"),
            ("use_sim_time", LaunchConfiguration("use_sim_time").perform(context)),
            ("frame_id", frame_id),
            ("odom_frame_id", "global"),
            ("map_frame_id", LaunchConfiguration("map_frame_id").perform(context)),
            ("visual_odometry", "false" if ov_enable else "true"),
            ("icp_odometry", "false"),
            ("odom_topic", "/mavros/odometry" if ov_enable else "odom"),
            ("database_path", database_path),
            ("cfg", LaunchConfiguration("rtabmap_config").perform(context)),
            ("rgb_topic", camera_topic),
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
            ("publish_tf_odom", "false" if ov_enable else "true"),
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
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory("rtabmap_launch"),
                        "launch",
                        "rtabmap.launch.py",
                    )
                ),
                launch_arguments=rtabmap_launch_arguments,
            )
        )

    if _is_true(context, "rviz_enable"):
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                condition=IfCondition(LaunchConfiguration("rviz_enable")),
                parameters=[{"use_sim_time": _is_true(context, "use_sim_time")}],
                arguments=[
                    "-d/home/nestai/work/vio/src/d455_rtabmap/rviz/d455_simple.rviz",
                    "--ros-args",
                    "--log-level",
                    "warn",
                ],
            )
        )

    return actions


def generate_launch_description():
    launch_args = [
        DeclareLaunchArgument(name="driver_enable", default_value="true", description="start realsense2_camera driver"),
        DeclareLaunchArgument(name="imu_filter_enable", default_value="true", description="start imu_filter_madgwick"),
        DeclareLaunchArgument(name="ov_enable", default_value="true", description="start OpenVINS estimator"),
        DeclareLaunchArgument(name="rtabmap_enable", default_value="false", description="start RTAB-Map"),
        DeclareLaunchArgument(name="rviz_enable", default_value="false", description="start RViz2"),
        DeclareLaunchArgument(name="namespace", default_value="ov_msckf", description="OpenVINS node namespace"),
        DeclareLaunchArgument(name="config", default_value="rs_d455", description="OpenVINS config folder"),
        DeclareLaunchArgument(name="config_path", default_value="", description="OpenVINS estimator config path"),
        DeclareLaunchArgument(name="verbosity", default_value="INFO", description="ALL, DEBUG, INFO, WARNING, ERROR, SILENT"),
        DeclareLaunchArgument(name="save_total_state", default_value="false", description="save total state"),
        DeclareLaunchArgument(name="camera_namespace", default_value="", description="realsense camera namespace"),
        DeclareLaunchArgument(name="camera_stream", default_value="color", description="color or infra1"),
        DeclareLaunchArgument(name="color_profile", default_value="848x480x30", description="color profile"),
        DeclareLaunchArgument(name="depth_profile", default_value="848x480x30", description="depth profile"),
        DeclareLaunchArgument(name="gyro_fps", default_value="400", description="gyro fps"),
        DeclareLaunchArgument(name="accel_fps", default_value="250", description="accel fps"),
        DeclareLaunchArgument(name="unite_imu_method", default_value="2", description="imu fusion method"),
        DeclareLaunchArgument(name="initial_reset", default_value="false", description="initial reset"),
        DeclareLaunchArgument(name="database_path", default_value="~/.ros/rtabmap_d455.db", description="rtabmap db"),
        DeclareLaunchArgument(name="rtabmap_config", default_value="", description="rtabmap ini"),
        DeclareLaunchArgument(name="delete_db", default_value="false", description="delete db on start"),
        DeclareLaunchArgument(name="localization", default_value="false", description="localization mode"),
        DeclareLaunchArgument(name="rtabmap_viz", default_value="false", description="rtabmap viz"),
        DeclareLaunchArgument(name="rtabmap_args", default_value="", description="rtabmap args"),
        DeclareLaunchArgument(name="odom_args", default_value="", description="odom args"),
        DeclareLaunchArgument(name="approx_sync", default_value="true", description="approx sync"),
        DeclareLaunchArgument(name="approx_sync_max_interval", default_value="0.04", description="approx sync max interval"),
        DeclareLaunchArgument(name="rgbd_sync", default_value="true", description="rgbd sync"),
        DeclareLaunchArgument(name="odom_frame_policy", default_value="0", description="odom frame policy"),
        DeclareLaunchArgument(name="queue_size", default_value="30", description="queue size"),
        DeclareLaunchArgument(name="topic_queue_size", default_value="30", description="topic queue size"),
        DeclareLaunchArgument(name="qos", default_value="2", description="qos"),
        DeclareLaunchArgument(name="odom_sensor_sync", default_value="true", description="odom sensor sync"),
        DeclareLaunchArgument(name="use_sim_time", default_value="false", description="use sim time"),
        DeclareLaunchArgument(name="frame_id", default_value="d455", description="rtabmap frame id"),
        DeclareLaunchArgument(name="map_frame_id", default_value="map", description="rtabmap map frame"),
        DeclareLaunchArgument(name="use_imu", default_value="true", description="use imu"),
        DeclareLaunchArgument(name="imu_topic", default_value="", description="imu topic"),
        DeclareLaunchArgument(name="imu_filter_enable", default_value="true", description="imu filter enable"),
        DeclareLaunchArgument(name="wait_imu_to_init", default_value="true", description="wait imu to init"),
        DeclareLaunchArgument(name="always_check_imu_tf", default_value="true", description="always check imu tf"),
        DeclareLaunchArgument(name="try_zupt", default_value="true", description="try zupt"),
        DeclareLaunchArgument(name="calib_cam_timeoffset", default_value="false", description="estimate camera-IMU time offset online"),
    ]

    return LaunchDescription(launch_args + [OpaqueFunction(function=launch_setup)])
