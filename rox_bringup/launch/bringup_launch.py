# Neobotix GmbH
# Author: Pradheep Padmanabhan
# Contributor: Adarsh Karan K P

import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch.launch_context import LaunchContext
from launch.conditions import IfCondition, UnlessCondition
import os
from pathlib import Path
import xacro

def execution_stage(context: LaunchContext,
                    robot_namespace,
                    rox_type,
                    arm_type,
                    scanner_type,
                    scanner_enable,
                    use_imu,
                    ur_dc,
                    mock_arm,
                    initial_controller_arm,
                    robot_ip,
                    controllers_yaml,
                    gripper_type,
                    ioboard,
                    rs_camera_enable,
                    rosbridge_enable,
                    nbx_log_bridge_enable):

    rox = get_package_share_directory('rox_bringup')
    
    rox_typ = str(rox_type.perform(context))
    scanner_typ = str(scanner_type.perform(context))
    scanners_enabled = IfCondition(scanner_enable).evaluate(context)
    imu_enable = str(use_imu.perform(context))
    ioboard_enable = str(ioboard.perform(context))
    rs_camera_enable = str(rs_camera_enable.perform(context))
    rosbridge_enabled = str(rosbridge_enable.perform(context)).lower() == 'true'
    nbx_log_bridge_enabled = str(nbx_log_bridge_enable.perform(context)).lower() == 'true'

    # Manipulator launch arguments
    arm_typ = str(arm_type.perform(context))
    use_ur_dc = str(ur_dc.perform(context))
    use_mock = str(mock_arm.perform(context))
    gripper_typ = str(gripper_type.perform(context))
    initial_controller_arm_name = str(initial_controller_arm.perform(context))

    launch_actions = []

    joint_type = "revolute"
    if use_mock.lower() == "true":
        joint_type = "fixed"

    rp_ns = ""
    if (robot_namespace.perform(context) != "/"):
        rp_ns = robot_namespace.perform(context) + "/"

    urdf = os.path.join(get_package_share_directory('rox_description'), 
                        'urdf', 
                        'rox.urdf.xacro')

    xacro_args = [
        "xacro", " ", urdf,
        " ", 'rox_type:=', rox_typ,
        " ", 'arm_type:=', arm_typ,
        " ", 'robot_ip:=', robot_ip,
        " ", 'gripper_type:=', gripper_typ,
        " ", 'use_mock_hardware:=', use_mock,
        " ", 'use_mock_sensor_commands:=', use_mock,
        " ", 'scanner_type:=', scanner_typ,
        " ", 'use_imu:=', imu_enable,
        " ", 'use_ur_dc:=', use_ur_dc,
        " ", 'joint_type:=', joint_type,
        " ", 'use_d435:=', rs_camera_enable
    ]
    if arm_typ != "":
        xacro_args.extend([" include_arm_ros2_control:=", "true"]) # Include only the arm ros2_control tags

    # If user wants to deliberately set it to True, then they have to change it manually in the configs
    if ioboard_enable.lower() == 'true':
        file_path = (
            "/home/neobotix/ros2_workspace/src/rox/rox_bringup/configs/"
            "neo_relayboard_v3/generic/RelayBoardV3Node/remote_config/enable_io_board"
        )
        with open(file_path, "w") as file:
            file.write("true")

    start_robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(Command(xacro_args), value_type=str),
            'frame_prefix': rp_ns
        }],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ],
    )

    if rosbridge_enabled:
        launch_actions.append(
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('rosbridge_server'),
                        'launch',
                        'rosbridge_websocket_launch.xml'
                    )
                ),
                launch_arguments={
                    'default_call_service_timeout': '15.0',
                }.items(),
            )
        )

    if nbx_log_bridge_enabled:
        launch_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('nbx_log_bridge'),
                        'launch',
                        'nbx_log_bridge.launch.py'
                    )
                )
            )
        )

    launch_actions.append(start_robot_state_publisher_cmd)

    #  Launch hardware nodes
    # 1. Relayboard
    relayboard = Node(
        package='neo_relayboard_v3', 
        executable='relayboardv3_node',
        output='screen',
        name='neo_relayboard_v3_node',
        parameters = [os.path.join(rox,'configs/neo_relayboard_v3', 'relayboard_v3.yaml')],
        condition=UnlessCondition(mock_arm)
    )

    launch_actions.append(relayboard)
                    
    # 2. Kinematics
    if (rox_typ == "argo" or rox_typ == "argo-trio"):
        kinematics = Node(
            package='rox_argo_kinematics',
            executable='rox_argo_kinematics_node',
            output='screen',
            name='argo_kinematics_node',
            parameters = [os.path.join(rox,'configs/kinematics', f'{rox_typ}_kinematics.yaml')],
            condition=UnlessCondition(mock_arm)
        )

        launch_actions.append(kinematics)

    if (rox_typ == "diff" or rox_typ == "trike"):
        kinematics = Node(
            package='rox_diff_kinematics',
            executable='rox_diff_kinematics_node',
            output='screen',
            name='diff_kinematics_node',
            parameters = [os.path.join(rox,'configs/kinematics', f'{rox_typ}_kinematics.yaml')],
            condition=UnlessCondition(mock_arm)
        )

        launch_actions.append(kinematics)

    # 3. Teleop
    teleop = Node(
        package='neo_teleop2',
        executable='neo_teleop2_node',
        output='screen',
        name='neo_teleop2_node',
        parameters = [os.path.join(rox,'configs/teleop', f'{rox_typ}_teleop.yaml')],
        condition=UnlessCondition(mock_arm)
    )

    launch_actions.append(teleop)

    # Joy
    joy = Node(
            package='joy', 
            executable='joy_node', 
            output='screen',
            name='joy_node',
            parameters = [{'dev': "/dev/input/js0"}, {'deadzone':0.12}],
            condition=UnlessCondition(mock_arm)
        )

    launch_actions.append(joy)

    # 4. Laser - Nanoscan
    if scanners_enabled and scanner_typ == "nanoscan":
        scan1 = Node(
                package="sick_safetyscanners2",
                executable="sick_safetyscanners2_node",
                name="lidar_1_node",
                output="screen",
                emulate_tty=True,
                parameters=[os.path.join(rox, 
                                'configs/sick_lidar', 
                                'nanoscan_1.yaml')],
                condition=UnlessCondition(mock_arm),
                remappings=[
                    ('/scan', '/lidar_1/scan_filtered'),
                    ('/extended_scan', '/lidar_1/extended_scan'),
                    ('/output_paths', '/lidar_1/output_paths'),
                    ('/raw_data', '/lidar_1/raw_data'),
                    ('/field_data', '/lidar_1/field_data'),
                    ('/diagnostics', '/lidar_1/diagnostics')
                ]
            )

        launch_actions.append(scan1)

        scan2 = Node(
                package="sick_safetyscanners2",
                executable="sick_safetyscanners2_node",
                name="lidar_2_node",
                output="screen",
                emulate_tty=True,
                parameters=[os.path.join(rox, 
                                'configs/sick_lidar', 
                                'nanoscan_2.yaml')],
                condition=UnlessCondition(mock_arm),
                remappings=[
                    ('/scan', '/lidar_2/scan_filtered'),
                    ('/extended_scan', '/lidar_2/extended_scan'),
                    ('/output_paths', '/lidar_2/output_paths'),
                    ('/raw_data', '/lidar_2/raw_data'),
                    ('/field_data', '/lidar_2/field_data'),
                    ('/diagnostics', '/lidar_2/diagnostics')
                ]
            )

        launch_actions.append(scan2)

    # Laser - PsenScan
    elif scanners_enabled and scanner_typ == "psenscan":
        scan = IncludeLaunchDescription(
            XMLLaunchDescriptionSource(
                os.path.join(get_package_share_directory('psen_scan_v2'),
                    'launch',
                    'psen_scan_v2.launch.xml')
            ),
            condition=UnlessCondition(mock_arm),
            launch_arguments={
                'sensor_ip': "192.168.1.30",
                'host_ip': "192.168.1.10"
            }.items()
        )

        launch_actions.append(scan)

    # 5. IMU
    if imu_enable.lower() == 'true':
        imu = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(rox, 
                    'configs/phidget_imu', 
                    'imu_launch.py')
            ),
            launch_arguments={
                'namespace': robot_namespace
            }.items(),
            condition=UnlessCondition(mock_arm)
        )

        launch_actions.append(imu)

    # 6. Realsense Camera
    if rs_camera_enable.lower() == 'true':
        rs_camera = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(rox, 
                    'configs/realsense', 
                    'rs_launch.py')
            ),
            launch_arguments={
                'namespace': robot_namespace
            }.items(),
            condition=UnlessCondition(mock_arm)
        )

        launch_actions.append(rs_camera)

    # 7. Arm - Bringing up drivers for Universal Arm
    # TODO: Add support for Elite Robots
    # TODO: Add support for namespacing
    if (arm_typ == "ur5" or
        arm_typ == "ur10" or
        arm_typ == "ur5e" or
        arm_typ == "ur10e"):

        # Mock hardware supports only `joint_trajectory_controller`
        if use_mock.lower() == 'true':
            initial_controller_arm_name = "joint_trajectory_controller"
            
        ur_arm = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(rox,
                        'configs/ur',
                        'ur_control.launch.py') 
                ),
                launch_arguments={
                    'ur_type': arm_typ,
                    'robot_ip': robot_ip,
                    'tf_prefix': arm_typ,
                    'use_mock_hardware': mock_arm,
                    'mock_sensor_commands': mock_arm,
                    'initial_joint_controller': initial_controller_arm_name,
                    'controllers_file': controllers_yaml,
                }.items()
            )

        launch_actions.append(ur_arm)

        # Conditionally add grippers
        if gripper_typ != "":
            gripper_xacro_args = xacro_args.copy()
            gripper_xacro_args.extend([
                " include_gripper_ros2_control:=", "true",# Include only the gripper ros2_control tags
                " include_arm_ros2_control:=", "false"])

            # For 2f_140
            if (gripper_typ == "2f_140" or gripper_typ == "2f_85"):
                robotiq_2f_gripper = IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(rox,
                                'configs/robotiq',
                                'robotiq_control.launch.py')
                        ),
                        launch_arguments={
                            'robot_description_content': Command(gripper_xacro_args),
                            'use_mock_hardware': use_mock,
                            'model': os.path.join(get_package_share_directory('robotiq_description'),
                                            "urdf", 
                                            f"robotiq_{gripper_typ}_gripper.urdf.xacro"
                                            ),
                            'controllers_file': f"robotiq_{gripper_typ}_controllers.yaml"
                        }.items()
                    )

                launch_actions.append(robotiq_2f_gripper)

            # For Epick
            elif (gripper_typ == "epick"):
                gripper_epick = IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(rox,
                                'configs/robotiq',
                                'robotiq_epick_control.launch.py')
                        )
                    )

                launch_actions.append(gripper_epick)

    # Relaying lidar data to /scan topic
    relay_topic_lidar1 = Node(
        package='topic_tools',
        executable='relay',
        name='relay_lidar1',
        namespace=rp_ns,
        output='screen',
        parameters=[{'input_topic': rp_ns + "lidar_1/scan_filtered",'output_topic': rp_ns + "scan"}],
        condition=UnlessCondition(mock_arm)
    )

    relay_topic_lidar2 = Node(
        package='topic_tools',
        executable='relay',
        name='relay_lidar2',
        namespace=rp_ns,
        output='screen',
        parameters=[{'input_topic': rp_ns + "lidar_2/scan_filtered",'output_topic': rp_ns + "scan"}],
        condition=UnlessCondition(mock_arm)
    )

    # Relay drive/joint_states topic to joint_states
    relay_topic_joint_states = Node(
        package='topic_tools',
        executable='relay',
        name='relay_joint_states',
        output='screen',
        parameters=[{'input_topic': "drive/joint_states",'output_topic': "joint_states"}],
        condition=UnlessCondition(mock_arm)
    )

    if scanners_enabled:
        launch_actions.append(relay_topic_lidar1)
        launch_actions.append(relay_topic_lidar2)
    launch_actions.append(relay_topic_joint_states)

    return launch_actions

def generate_launch_description():

    declare_namespace_cmd = DeclareLaunchArgument(
            'robot_namespace', default_value='', description='Top-level namespace'
        )

    declare_rox_type_cmd = DeclareLaunchArgument(
            'rox_type', default_value='argo',
            choices = ['', 'argo', 'argo-trio', 'diff', 'trike'],
            description='Robot type\n\t'
        )

    declare_imu_cmd = DeclareLaunchArgument(
            'imu_enable', default_value='False',
            description='Enable IMU - Options: True/False'
        )

    declare_scanner_cmd = DeclareLaunchArgument(
            'scanner_type', default_value='nanoscan',
            description='Scanner options available: nanoscan/psenscan'
        )

    declare_scanner_enable_cmd = DeclareLaunchArgument(
            'scanner_enable', default_value='True',
            description='Enable scanner drivers and scan topic relays - Options: True/False'
        )

    declare_arm_cmd = DeclareLaunchArgument(
            'arm_type', default_value='',
            choices=['', 'ur5', 'ur10', 'ur5e', 'ur10e', 'ur8long'],
            description='Arm used in the robot - currently only Universal Robotics arms are supported\n\t'
        )

    declare_ur_pwr_variant_cmd = DeclareLaunchArgument(
            'use_ur_dc', default_value='False',
            description='Set this argument to True if you have an UR arm with DC variant'
        )

    declare_mock_arm_cmd = DeclareLaunchArgument(
            'use_mock_arm', default_value='False',
            description="Mock arm and gripper (if available)"
        )

    declare_initial_controller_arm_cmd = DeclareLaunchArgument(
            'initial_controller_arm', default_value='scaled_joint_trajectory_controller',
            choices=['', 'joint_trajectory_controller', 'scaled_joint_trajectory_controller'],
            description='Initial controller for the arm\n\t'
        )

    declare_robot_ip_cmd = DeclareLaunchArgument(
            'robot_ip', default_value='192.168.1.102',
            description='IP address of the robot arm.'
        )

    declare_controllers_file_cmd = DeclareLaunchArgument(
            'controllers_file',
            default_value=os.path.join(
                get_package_share_directory('rox_bringup'),
                'configs/ur/ur_controllers.yaml'
            ),
            description='YAML file with the arm controllers configuration.',
        )

    declare_robotiq_cmd = DeclareLaunchArgument(
            'gripper_type', default_value='',
            choices=['', '2f_140', '2f_85', 'epick'],
            description="Enables gripper and it's controllers"
        )

    declare_enable_ioboard = DeclareLaunchArgument(
            'enable_io_board', default_value='False',
            choices=['True', 'False'],
            description="Enables or Disables IOBoard if present - might require restart of the robot"
        )
    
    declare_rs_camera_enable = DeclareLaunchArgument(
            'use_d435', default_value='False',
            choices=['True', 'False'],
            description="Enables or Disables Realsense Camera if present - might require restart of the robot"
        )

    declare_rosbridge_enable_cmd = DeclareLaunchArgument(
            'rosbridge_enable', default_value='False',
            description='Launch the rosbridge WebSocket server - Options: True/False'
        )

    declare_nbx_log_bridge_enable_cmd = DeclareLaunchArgument(
            'nbx_log_bridge_enable', default_value='False',
            description='Launch the NBX Lemma log bridge - Options: True/False'
        )

    opq_function = OpaqueFunction(
        function=execution_stage,
        args=[
            LaunchConfiguration('robot_namespace'),
            LaunchConfiguration('rox_type'),
            LaunchConfiguration('arm_type'),
            LaunchConfiguration('scanner_type'),
            LaunchConfiguration('scanner_enable'),
            LaunchConfiguration('imu_enable'),
            LaunchConfiguration('use_ur_dc'),
            LaunchConfiguration('use_mock_arm'),
            LaunchConfiguration('initial_controller_arm'),
            LaunchConfiguration('robot_ip'),
            LaunchConfiguration('controllers_file'),
            LaunchConfiguration('gripper_type'),
            LaunchConfiguration('enable_io_board'),
            LaunchConfiguration('use_d435'),
            LaunchConfiguration('rosbridge_enable'),
            LaunchConfiguration('nbx_log_bridge_enable')
            ])  

    ld = LaunchDescription([
        declare_namespace_cmd,
        declare_rox_type_cmd,
        declare_arm_cmd,
        declare_scanner_cmd,
        declare_scanner_enable_cmd,
        declare_imu_cmd,
        declare_ur_pwr_variant_cmd,
        declare_mock_arm_cmd,
        declare_initial_controller_arm_cmd,
        declare_robot_ip_cmd,
        declare_controllers_file_cmd,
        declare_robotiq_cmd,
        declare_enable_ioboard,
        declare_rs_camera_enable,
        declare_rosbridge_enable_cmd,
        declare_nbx_log_bridge_enable_cmd,
        opq_function
    ])
    return ld
