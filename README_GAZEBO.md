# delta_juhdi di Gazebo (kinematic replay) + gripper vakum + kamera

## Prasyarat
**ROS 2 Humble + Gazebo Fortress** (launch memilih otomatis dari `$ROS_DISTRO`):
```bash
sudo apt install ros-humble-ros-gz ros-humble-ign-ros2-control ros-humble-ros2-controllers python3-tk \
                 ros-humble-tf2-ros ros-humble-rqt-image-view
```
**ROS 2 Jazzy+ + Gazebo Harmonic:** `ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers`
(Humble + Harmonic: tambahkan `gz_flavor:=gz`).

## Build & jalankan
```bash
cd ~/ros2_ws/src && cp -r /path/ke/delta_juhdi .
cd ~/ros2_ws && colcon build --packages-select delta_juhdi && source install/setup.bash

ros2 launch delta_juhdi gazebo.launch.py                  # demo lingkaran
ros2 launch delta_juhdi gazebo.launch.py mode:=topic      # kontrol slider
ros2 run delta_juhdi delta_slider_gz.py                   # (terminal lain, utk mode:=topic)
ros2 launch delta_juhdi gazebo.launch.py rviz:=true       # + RViz, Fixed Frame = world (+ tampilan 2 kamera)

ros2 launch delta_juhdi gazebo.launch.py mode:=pick_place            # DEMO AMBIL-TARUH 3 kubus (vakum)
ros2 launch delta_juhdi gazebo.launch.py mode:=pick_place loop:=true # ulang terus, arah bolak-balik
```
`display.launch.py` (RViz saja) tidak berubah.

## Pick & place dengan gripper vakum + kamera

### Scene (world `worlds/delta_pick_place.sdf.in`, semua angka di `config/pick_place.yaml`)
```
 tampak atas (meter, world)            y
                                       ^
   AMBIL (x=-0.28)    robot (0,0)      |      TARUH (x=+0.28)
   [merah ] y=-0.12                    |      [slot merah ]
   [hijau ] y= 0.00                    +--> x [slot hijau ]
   [biru  ] y=+0.12                           [slot biru  ]
```
Meja setinggi 0,10 m, kubus 5 cm (0,1 kg, bebas/dinamis), base robot di z=1,5 m. Ujung cup hanya turun sampai
tepat di atas kubus (z=0,153 m) -> semua titik terjangkau IK tanpa klem (dicek `tools/selfcheck.py`).

### Gripper vakum
* `urdf`: cup hisap (`vacuum_cup`, frame ujung `vacuum_cup_tip`) di bawah `tool0`.
* Gazebo tidak punya plugin "vacuum gripper" bawaan, jadi dipakai plugin **DetachableJoint** (joint *fixed* antara
  `tool_flange` dan kubus yg dibuat/dilepas lewat topik) + node `vacuum_gripper.py` sbg "pompa vakum":
  saat vakum ON dan sisi atas kubus masuk jangkauan cup (`attach_max_xy` / `attach_max_z`) -> kubus menempel;
  OFF -> kubus dilepas & jatuh. Cup yg jauh dari kubus **tidak** menghisap.
* Kontrol manual (mis. bersama `delta_slider_gz.py`, `mode:=topic`):
```bash
ros2 topic pub --once /vacuum_gripper/enable std_msgs/msg/Bool "{data: true}"    # ON
ros2 topic pub --once /vacuum_gripper/enable std_msgs/msg/Bool "{data: false}"   # OFF
ros2 topic echo /vacuum_gripper/holding                                          # objek yg sedang terhisap
```

### Kamera
| Kamera | Jenis | Topik | Keterangan |
|---|---|---|---|
| `hand_camera` | eye-in-hand | `/hand_camera/image_raw`, `/hand_camera/camera_info` | menempel di `platform` (tidak ikut berputar saat tool berputar), miring 20 deg ke arah cup |
| `scene_camera` | tetap (eye-to-hand) | `/scene_camera/image_raw`, `/scene_camera/camera_info` | memandang meja dari (1.1, -1.1, 0.9) |

Lihat gambar: `rviz:=true` (sudah ada 2 panel Image) atau `ros2 run rqt_image_view rqt_image_view`.
Resolusi/FOV/rate/posisi kamera diubah di `config/pick_place.yaml`.

### Mengubah scene
Ubah `config/pick_place.yaml` (posisi/ukuran/warna objek, slot tujuan, kecepatan, tinggi meja, kamera), lalu:
```bash
python3 tools/make_gazebo_urdf.py && python3 tools/make_world.py && python3 tools/selfcheck.py
cd ~/ros2_ws && colcon build --packages-select delta_juhdi
```
Bila ada titik lintasan di luar workspace, `delta_pick_place.py` menolak jalan dan mencetak titik bermasalah.

### Troubleshooting
* Kubus ikut tertarik saat start / tidak bisa diambil: lihat log `vacuum_gripper` (harus ada "SIAP"). Plugin
  DetachableJoint Gazebo <= Harmonic langsung *attach* saat start; node melepasnya otomatis ~3 detik pertama.
* Log "pose ... belum diterima": bridge `/world/delta_world/pose/info` belum jalan -> node memakai posisi nominal.
* Tidak ada gambar kamera: world harus memuat system *Sensors* (world bawaan sudah). `headless:=true` butuh GPU/EGL.
* Kubus tidak menempel: pastikan versi Gazebo punya `DetachableJoint` dengan `attach_topic` (Fortress/Garden/Harmonic terbaru).
* Memakai world lain (`world:=empty.sdf`): kubus & kamera scene tidak ada, hanya kamera tangan (butuh system Sensors).

## Cara kerja
* `urdf/irb390.urdf` tidak diubah (link `box` dekoratifnya dibuang hanya di versi Gazebo). `tools/make_gazebo_urdf.py` menghasilkan `urdf/irb390_gazebo.urdf.in`
  (+ inertial dari mesh, kolisi primitif, `ros2_control`, plugin) dan `config/delta_controllers.yaml`.
* Launch mengisi placeholder plugin sesuai flavor dan mengubah `package://` menjadi `file://`.
* `delta_gz_commander.py` menghitung IK lalu mengirim 25 joint ke `delta_position_controller`
  (ForwardCommandController, posisi). `/joint_states` kini dipublish `joint_state_broadcaster`.

## Batasan
* Ini **replay kinematik**, bukan simulasi dinamika delta loop-tertutup: batang (rod) tidak memaksa platform;
  platform digerakkan sendiri lewat joint virtual `delta_x/y/z`. Gravitasi link robot dimatikan.
* Massa = estimasi (lihat `MASS` di generator). Limit joint = placeholder dari URDF asli.
* Kolisi hanya platform dan tool_flange (+ objek di world). Lengan/rod/cup/kamera tanpa kolisi.
* Vakum = joint *fixed* kaku (tanpa model gaya hisap/kebocoran); objek terbawa tanpa batas massa. Peringatan: dicek di sandbox
  hanya secara statis + simulasi logika (`tools/selfcheck.py`); jalankan di Gazebo Anda utk konfirmasi visual.
* Envelope aman tanpa klem: tiap sumbu sendiri +-0,29 m; kombinasi sudut kubus +-0,3 m sebagian keluar workspace.
  Commander menahan pose terakhir (di luar workspace) atau menjepit ke limit, dan mencatat peringatan.
* Jalankan `python3 tools/selfcheck.py` (tanpa ROS) setelah mengubah URDF/mesh.
