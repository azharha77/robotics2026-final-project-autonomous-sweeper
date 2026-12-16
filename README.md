# Autonomous Sweeper

Final project mata kuliah Robotika (T). Autonomous Sweeper adalah robot pembersih differential drive yang membersihkan seluruh ruangan sendiri di simulasi Gazebo. Robot merencanakan coverage path (perimeter pass lalu zigzag), menghindari obstacle yang tidak ada di map, kembali ke path setelah obstacle terlewati, dan melaporkan coverage lewat ROS 2 Action.

Video demo: `<link>`

## Anggota kelompok

| Nama | NRP |
|---|---|
| Muhammad Khibban I'tishom | 5025231126 |
| Zaky Fathurrahman | 5025231105 |
| Azhar Hafiz Andanianto | 5025231118 |
| Irfan Priyo Putranto | 5025231230 |
| Rachmat Ramadhan | 5025231193 |
| Indhira Ayu Puspita Ningrum | 5025231316 |

## Peta sistem

```mermaid
graph LR
    GZ[Gazebo] -- /scan --> SP[sensor_processor]
    GZ -- /scan, /odom --> AMCL[amcl]
    SP -- /obstacle_distances --> MC[motion_controller]
    CP[coverage_planner] -- /coverage_path --> MC
    MC -- /plan_detour --> CP
    CP -- /map --> AMCL
    AMCL -- TF map ke odom --> MC
    MC -- /cmd_vel --> GZ
    MC -- /sweeper_status --> CM[cleaning_manager]
    CM -- /cleaning_enable --> MC
    CP -- /coverage_map --> CM
    U[User] -- /clean Action --> CM
```

| Node | Gunanya |
|---|---|
| `sensor_processor` | Mengubah `/scan` menjadi jarak obstacle di depan, kiri, kanan, dan free travel (seberapa jauh robot bisa maju sebelum menyentuh sesuatu) |
| `coverage_planner` | Membuat grid map ruangan, merencanakan coverage path, mem-publish `/map` untuk AMCL, dan menyediakan service `/plan_detour` |
| `motion_controller` | Menggerakkan robot mengikuti path, berhenti sebelum obstacle, dan meminta detour kalau jalannya terhalang |
| `cleaning_manager` | Menghitung area yang sudah bersih dan coverage, lalu menjalankan Action server `/clean` |
| `amcl` | Localization dari Nav2, supaya posisi robot tetap akurat walaupun odometri melenceng |

Graph node dan topic saat sistem berjalan, diambil dengan `rqt_graph`. `rqt_graph` hanya menampilkan topic, jadi service `/plan_detour` dan `/cleaning_enable` tidak terlihat di sini:

![Graph node dan topic dari rqt_graph](media/rosgraph.png)

## Dependensi

Yang dibutuhkan:

| Komponen | Versi |
|---|---|
| Ubuntu | 24.04 (native atau WSL2) |
| ROS 2 | Jazzy (`ros-jazzy-desktop`) |
| Gazebo | Harmonic, lewat `ros-jazzy-ros-gz` |
| Nav2 | `ros-jazzy-nav2-amcl`, `ros-jazzy-nav2-lifecycle-manager` |
| Lainnya | `ros-jazzy-xacro`, `ros-jazzy-joint-state-publisher-gui`, `colcon`, `rosdep`, `git` |

Kalau ROS 2 Jazzy belum terpasang, ikuti dulu panduan instalasi ROS 2 dan Gazebo dari modul praktikum. Setelah itu pasang paket tambahannya:

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-nav2-amcl ros-jazzy-nav2-lifecycle-manager \
  ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  python3-colcon-common-extensions python3-rosdep git
```

Selanjutnya, dependensi yang tercantum pada `package.xml` dapat diinstal secara otomatis menggunakan `rosdep`. Langkah-langkahnya dijelaskan pada bagian berikutnya.

## Instalasi

Buat workspace, lalu clone repository ini sebagai folder `src`:

```bash
mkdir -p ~/sweeper_ws
cd ~/sweeper_ws
git clone https://github.com/azharha77/robotics2026-final-project-autonomous-sweeper.git src
```

Pasang dependensi yang belum ada. Perintah `rosdep init` cukup dijalankan sekali seumur laptop. Kalau muncul pesan `already initialized`, lewati saja:

```bash
source /opt/ros/jazzy/setup.bash
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -y
```

Build workspace:

```bash
cd ~/sweeper_ws
colcon build --symlink-install
source install/setup.bash
```

Build dianggap berhasil kalau baris terakhirnya `Summary: 2 packages finished`. Supaya tidak perlu `source` di setiap terminal baru, tambahkan ke `~/.bashrc`:

```bash
echo "source ~/sweeper_ws/install/setup.bash" >> ~/.bashrc
```

Cek hasilnya:

```bash
ros2 pkg executables autonomous_sweeper
ros2 interface show autonomous_sweeper_interfaces/action/Clean
```

Perintah pertama harus menampilkan empat executable: `cleaning_manager`, `coverage_planner`, `motion_controller`, dan `sensor_processor`. Perintah kedua menampilkan isi Action `Clean`.

## Cara menjalankan

Semua bagian sistem dijalankan dengan satu perintah. Gazebo, AMCL, dan keempat node langsung berjalan. RViz terbuka sekitar 8 detik kemudian, supaya Gazebo sempat membuat window-nya lebih dulu.

Terminal 1:

```bash
ros2 launch autonomous_sweeper sweeper.launch.py
```

Robot belum bergerak. Robot menunggu dalam status `IDLE` sampai ada perintah membersihkan. Tunggu sampai RViz menampilkan map dan path berwarna hijau, lalu kirim goal.

Terminal 2:

```bash
ros2 action send_goal /clean autonomous_sweeper_interfaces/action/Clean "{target_coverage: 95.0}" --feedback
```

Robot mulai membersihkan. Terminal 2 menampilkan feedback setiap detik:

```
Feedback:
    status: CLEANING
coverage: 12.3
cleaned_area: 2.04
total_area: 16.55
remaining_area: 14.51
```

Saat coverage mencapai target, robot berhenti dan terminal 2 menampilkan `Goal finished with status: SUCCEEDED`.

Untuk menghentikan pembersihan di tengah jalan, jangan tekan Ctrl-C di terminal 2. Panggil cancel service dari terminal lain:

Terminal 3:

```bash
ros2 service call /clean/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```

Robot berhenti dan goal selesai dengan status `CANCELED`. Kalau goal dikirim lagi, robot melanjutkan dari posisi terakhirnya, bukan dari awal.

### Obstacle mendadak

Untuk menguji obstacle avoidance, jatuhkan sebuah kotak di jalur robot saat robot sedang membersihkan:

```bash
ros2 run ros_gz_sim create -world cleaning_room \
  -file "$(ros2 pkg prefix autonomous_sweeper)/share/autonomous_sweeper/worlds/obstacle_box.sdf" \
  -name surprise_box -x 2.5 -y 0.5
```

Robot berhenti di depan kotak, menunggu dua detik, lalu memutari kotak lewat detour (garis merah di RViz) dan kembali ke path.

### Launch argument

| Argument | Default | Gunanya |
|---|---|---|
| `rviz` | `true` | Membuka RViz. Matikan (`rviz:=false`) supaya simulasi lebih cepat |
| `perimeter_pass` | `true` | Membersihkan pinggir dinding dulu sebelum zigzag |
| `start_cleaning` | `false` | Mengirim goal otomatis 20 detik setelah start, tanpa terminal 2 |
| `target_coverage` | `95.0` | Target coverage (%) untuk goal otomatis |

Contoh menjalankan semuanya tanpa perlu mengetik goal:

```bash
ros2 launch autonomous_sweeper sweeper.launch.py start_cleaning:=true target_coverage:=95.0
```

Ada dua launch file lain untuk debugging. `sim.launch.py` hanya menjalankan simulasi dan AMCL, tanpa node. `display.launch.py` hanya menampilkan robot model di RViz.

## Screenshot

Dunia simulasi: ruangan 5 × 4 m berisi meja, kursi, lemari, dan pot tanaman.

![World Gazebo dari atas](media/world.png)

Robot model di RViz beserta frame TF-nya, dilihat dari atas dan dari bawah:

![Robot model dan TF di RViz, dari atas](media/robot-model_top.png)

![Robot model dan TF di RViz, dari bawah](media/robot-model_bottom.png)

Coverage path yang direncanakan `coverage_planner`. Area abu-abu adalah keep-out, yaitu daerah yang terlalu dekat ke dinding atau furnitur untuk titik pusat robot:

![Coverage path di RViz](media/coverage-path.png)

Detour saat ada obstacle mendadak:

![Detour di sekitar kotak](media/detour.png)

Hasil akhir: area berwarna adalah lantai yang sudah dibersihkan, dengan coverage 95 %:

![Cleaned map di akhir run](media/cleaned-map.png)

Status box dan hasil Action di terminal:

![Status box dan hasil Action](media/action-result.png)

## Struktur repository

```
.
├── README.md
├── LICENSE
├── .gitignore
├── media/                              screenshot untuk README
├── autonomous_sweeper/                 package ament_python
│   ├── autonomous_sweeper/
│   │   ├── sensor_processor.py
│   │   ├── coverage_planner.py
│   │   ├── motion_controller.py
│   │   └── cleaning_manager.py
│   ├── launch/
│   │   ├── sweeper.launch.py
│   │   ├── sim.launch.py
│   │   └── display.launch.py
│   ├── urdf/sweeper.urdf.xacro
│   ├── worlds/
│   │   ├── cleaning_room.sdf
│   │   └── obstacle_box.sdf
│   ├── config/
│   │   ├── sweeper_params.yaml
│   │   └── bridge.yaml
│   ├── rviz/sweeper.rviz
│   ├── package.xml
│   └── setup.py
└── autonomous_sweeper_interfaces/      package ament_cmake
    ├── action/Clean.action
    ├── CMakeLists.txt
    └── package.xml
```

| File | Gunanya |
|---|---|
| `sensor_processor.py` | Node: `/scan` menjadi `/obstacle_distances` (front, left, right, free travel) |
| `coverage_planner.py` | Node: grid map, coverage path, `/map` untuk AMCL, service `/plan_detour` |
| `motion_controller.py` | Node: mengikuti path, safety stop, meminta detour, mem-publish `/cmd_vel` dan `/sweeper_status` |
| `cleaning_manager.py` | Node: menghitung coverage, mem-publish `/cleaned_map`, Action server `/clean` |
| `sweeper.launch.py` | Launch utama, menjalankan semuanya dengan satu perintah |
| `sim.launch.py` | Gazebo, robot, bridge, RViz, dan AMCL saja |
| `display.launch.py` | Robot model di RViz saja, untuk memeriksa URDF |
| `sweeper.urdf.xacro` | Robot model beserta plugin DiffDrive, JointStatePublisher, dan LiDAR |
| `cleaning_room.sdf` | World berisi ruangan dan furnitur |
| `obstacle_box.sdf` | Kotak untuk obstacle mendadak |
| `sweeper_params.yaml` | Semua parameter node, termasuk ukuran ruangan dan posisi furnitur |
| `bridge.yaml` | Topic yang dihubungkan antara Gazebo dan ROS 2 |
| `sweeper.rviz` | Konfigurasi tampilan RViz |
| `Clean.action` | Definisi Action: goal `target_coverage`, feedback progress, result akhir |

## Lisensi

Apache-2.0
