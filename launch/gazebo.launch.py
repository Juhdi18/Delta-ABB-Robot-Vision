"""
Gazebo (gz sim) untuk IRB 390 -- kinematic replay via ros2_control.

  ros2 launch delta_juhdi gazebo.launch.py                 # demo lingkaran
  ros2 launch delta_juhdi gazebo.launch.py mode:=topic     # ikut /delta_target_offset (pakai delta_slider_gz.py)
  ros2 launch delta_juhdi gazebo.launch.py mode:=pick_place            # demo ambil-taruh 3 kubus dgn gripper vakum
  ros2 launch delta_juhdi gazebo.launch.py mode:=pick_place loop:=true # ulang terus (bolak-balik)
  ros2 launch delta_juhdi gazebo.launch.py rviz:=true      # + RViz (Fixed Frame = world) + tampilan 2 kamera
  ros2 launch delta_juhdi gazebo.launch.py gz_flavor:=gz   # paksa Harmonic (default: auto dari $ROS_DISTRO)

gz_flavor: ignition = Gazebo Fortress (ROS 2 Humble: ros-humble-ros-gz + ros-humble-ign-ros2-control)
           gz       = Gazebo Harmonic/Ionic (ROS 2 Jazzy+: ros-<distro>-ros-gz + ros-<distro>-gz-ros2-control)
"""
import os
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

FLAVORS = {
    'ignition': dict(
        hw='ign_ros2_control/IgnitionSystem', lib='ign_ros2_control-system',
        name='ign_ros2_control::IgnitionROS2ControlPlugin',
        clock='/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        msgs='ignition.msgs', pfx='ignition-gazebo', ns='ignition::gazebo',
        envs=('IGN_GAZEBO_RESOURCE_PATH',)),
    'gz': dict(
        hw='gz_ros2_control/GazeboSimSystem', lib='gz_ros2_control-system',
        name='gz_ros2_control::GazeboSimROS2ControlPlugin',
        clock='/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        msgs='gz.msgs', pfx='gz-sim', ns='gz::sim',
        envs=('GZ_SIM_RESOURCE_PATH',)),
}


def _setup(context):
    share = get_package_share_directory('delta_juhdi')
    flavor = LaunchConfiguration('gz_flavor').perform(context)
    if flavor == 'auto':
        flavor = 'ignition' if os.environ.get('ROS_DISTRO', '') in ('foxy', 'galactic', 'humble') else 'gz'
    fl = FLAVORS[flavor]

    # URDF template -> URDF final (placeholder + mesh package:// -> file:// absolut)
    urdf = open(os.path.join(share, 'urdf', 'irb390_gazebo.urdf.in')).read()
    for k, v in {'@HW_PLUGIN@': fl['hw'], '@SIM_PLUGIN_LIB@': fl['lib'], '@SIM_PLUGIN_NAME@': fl['name'],
                 '@DJ_LIB@': fl['pfx'] + '-detachable-joint-system', '@DJ_NAME@': fl['ns'] + '::systems::DetachableJoint',
                 '@CONTROLLERS_YAML@': os.path.join(share, 'config', 'delta_controllers.yaml')}.items():
        urdf = urdf.replace(k, v)
    urdf = urdf.replace('package://delta_juhdi/', 'file://' + share + '/')

    actions = []
    for var in fl['envs']:                       # cadangan bila ada URI package:// lain
        old = os.environ.get(var, '')
        actions.append(SetEnvironmentVariable(var, os.path.dirname(share) + (os.pathsep + old if old else '')))

    scene = yaml.safe_load(open(os.path.join(share, 'config', 'pick_place.yaml')))
    mode = LaunchConfiguration('mode').perform(context)
    world = LaunchConfiguration('world').perform(context)
    own_world = world == 'pick_place'
    if own_world:                                # world bawaan paket: isi placeholder -> file sementara
        w = open(os.path.join(share, 'worlds', 'delta_pick_place.sdf.in')).read()
        w = w.replace('@GZ_PFX@', fl['pfx']).replace('@GZ_NS@', fl['ns'])
        world = os.path.join(tempfile.gettempdir(), 'delta_juhdi_world_%s.sdf' % flavor)
        open(world, 'w').write(w)
    gz_args = '-r ' + ('-s ' if LaunchConfiguration('headless').perform(context) == 'true' else '') + world
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()))

    actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
                        parameters=[{'robot_description': urdf, 'use_sim_time': True}]))
    # --- bridge Gazebo <-> ROS: clock, 2 kamera, kontrol attach/detach vakum, pose objek
    M = fl['msgs']
    bridge = [fl['clock']]
    for cam in ('hand', 'scene'):                # kamera tangan ada di URDF; kamera tetap ada di world bawaan
        if cam == 'scene' and not own_world:
            continue
        t = scene['cameras'][cam]['topic']
        bridge += ['%s@sensor_msgs/msg/Image[%s.Image' % (t, M),
                   '%s@sensor_msgs/msg/CameraInfo[%s.CameraInfo' % (t.rsplit('/', 1)[0] + '/camera_info', M)]
    for o in scene['objects']:
        n = o['name']
        bridge += ['/vacuum/%s/attach@std_msgs/msg/Empty]%s.Empty' % (n, M),
                   '/vacuum/%s/detach@std_msgs/msg/Empty]%s.Empty' % (n, M),
                   '/vacuum/%s/state@std_msgs/msg/String[%s.StringMsg' % (n, M)]
    if own_world:
        bridge.append('/world/%s/pose/info@tf2_msgs/msg/TFMessage[%s.Pose_V' % (scene['world_name'], M))
    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridge, output='screen'))

    create = Node(package='ros_gz_sim', executable='create', output='screen',
                  arguments=['-name', 'irb390', '-topic', 'robot_description'])

    def spawner(name):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '--controller-manager', '/controller_manager', '--controller-manager-timeout', '60'])

    spawn_jsb, spawn_ctrl = spawner('joint_state_broadcaster'), spawner('delta_position_controller')
    tool_rate = LaunchConfiguration('tool_rate').perform(context)
    if tool_rate == 'auto':                      # tool hanya berputar di demo lingkaran; saat memegang objek harus diam
        tool_rate = '1.0' if mode == 'circle' else '0.0'
    cparams = {'use_sim_time': True, 'mode': 'topic' if mode == 'pick_place' else mode, 'tool_rate': float(tool_rate)}
    if mode == 'pick_place':
        cparams['max_speed'] = 1.0               # profil kecepatan diatur delta_pick_place.py
    commander = Node(package='delta_juhdi', executable='delta_gz_commander.py', output='screen', parameters=[cparams])
    vacuum = Node(package='delta_juhdi', executable='vacuum_gripper.py', output='screen', parameters=[{'use_sim_time': True}])
    after_ctrl = [commander, vacuum]
    if mode == 'pick_place':
        after_ctrl.append(Node(package='delta_juhdi', executable='delta_pick_place.py', output='screen',
                               parameters=[{'use_sim_time': True,
                                            'loop': LaunchConfiguration('loop').perform(context) == 'true'}]))

    actions += [create,
                RegisterEventHandler(OnProcessExit(target_action=create, on_exit=[spawn_jsb])),
                RegisterEventHandler(OnProcessExit(target_action=spawn_jsb, on_exit=[spawn_ctrl])),
                RegisterEventHandler(OnProcessExit(target_action=spawn_ctrl, on_exit=after_ctrl))]

    actions.append(Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
                        arguments=['-d', os.path.join(share, 'rviz', 'delta_gazebo.rviz')],
                        parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gz_flavor', default_value='auto', description='auto | ignition | gz'),
        DeclareLaunchArgument('mode', default_value='circle', description='circle | topic | pick_place'),
        DeclareLaunchArgument('world', default_value='pick_place', description="'pick_place' = world bawaan paket (meja+kubus+kamera); atau nama/path world lain"),
        DeclareLaunchArgument('loop', default_value='false', description='mode:=pick_place -> ulangi terus'),
        DeclareLaunchArgument('tool_rate', default_value='auto', description='rad/s putaran tool (auto: circle=1, lainnya=0)'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
