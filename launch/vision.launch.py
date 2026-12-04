"""
Launch file untuk menjalankan node vision (getpos_vision.py) dan
node pick & place berbasis vision (delta_vision.py).

Contoh penggunaan:
  ros2 launch delta_juhdi vision.launch.py
  ros2 launch delta_juhdi vision.launch.py capture_offset:="[0.0, 0.0, 0.3]" start_delay:=3.0
  ros2 launch delta_juhdi vision.launch.py show_camera:=false continuous:=false
  ros2 launch delta_juhdi vision.launch.py --show-args
"""
import ast
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(val: str) -> bool:
    return val.strip().lower() in ('true', '1', 'yes')


def _setup(context):
    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))

    # Parameter untuk getpos_vision.py
    getpos_params = {
        'use_sim_time': use_sim_time,
        'image_topic':  LaunchConfiguration('image_topic').perform(context),
        'continuous':   _as_bool(LaunchConfiguration('continuous').perform(context)),
        'show_sliders': _as_bool(LaunchConfiguration('show_sliders').perform(context)),
        'show_mask':    _as_bool(LaunchConfiguration('show_mask').perform(context)),
        'show_camera':  _as_bool(LaunchConfiguration('show_camera').perform(context)),
        'min_area':     int(LaunchConfiguration('min_area').perform(context)),
        'pick_z':       float(LaunchConfiguration('pick_z').perform(context)),
    }

    # Parameter untuk delta_vision.py
    capture_offset_raw = LaunchConfiguration('capture_offset').perform(context)
    capture_offset = [float(v) for v in ast.literal_eval(capture_offset_raw)]

    delta_vision_params = {
        'use_sim_time':   use_sim_time,
        'loop':           _as_bool(LaunchConfiguration('loop').perform(context)),
        'auto_capture':   _as_bool(LaunchConfiguration('auto_capture').perform(context)),
        'start_delay':    float(LaunchConfiguration('start_delay').perform(context)),
        'capture_offset': capture_offset,
    }

    getpos_node = Node(
        package='delta_juhdi',
        executable='getpos_vision.py',
        name='multi_color_object_tracker',
        output='screen',
        parameters=[getpos_params],
    )

    delta_vision_node = Node(
        package='delta_juhdi',
        executable='delta_vision.py',
        name='delta_vision',
        output='screen',
        parameters=[delta_vision_params],
    )

    return [getpos_node, delta_vision_node]


def generate_launch_description():
    return LaunchDescription([
        # Umum
        DeclareLaunchArgument('use_sim_time',   default_value='true', description='Gunakan /clock simulasi Gazebo (true | false)'),

        # Argumen getpos_vision.py
        DeclareLaunchArgument('image_topic',    default_value='/hand_camera/image_raw', description='Topik kamera input untuk deteksi OpenCV'),
        DeclareLaunchArgument('continuous',     default_value='false', description='false = proses 1x saat dipanggil service; true = proses setiap frame'),
        DeclareLaunchArgument('show_sliders',   default_value='false', description='Tampilkan window slider kalibrasi HSV (true | false)'),
        DeclareLaunchArgument('show_mask',      default_value='false', description='Tampilkan window mask HSV aktif (true | false)'),
        DeclareLaunchArgument('show_camera',    default_value='true', description='Tampilkan window hasil deteksi kamera (true | false)'),
        DeclareLaunchArgument('min_area',       default_value='500', description='Luas kontur minimum (piksel) agar dianggap objek'),
        DeclareLaunchArgument('pick_z',         default_value='0.05', description='Nilai Z yang dipublikasikan pada topik deteksi [m]'),

        # Argumen delta_vision.py
        DeclareLaunchArgument('auto_capture',   default_value='true', description='Otomatis rekam 1x saat siap (true | false)'),
        DeclareLaunchArgument('start_delay',    default_value='2.0', description='Jeda tunggu di posisi rekam sebelum capture [detik]'),
        DeclareLaunchArgument('capture_offset', default_value='[0.0, 0.0, 0.3]', description='Offset posisi robot dari home saat mengambil gambar [x, y, z]'),
        DeclareLaunchArgument('loop',           default_value='false', description='Ulangi siklus pick & place terus-menerus (true | false)'),

        OpaqueFunction(function=_setup),
    ])

