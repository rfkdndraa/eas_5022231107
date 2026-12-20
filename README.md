# eas_5022231107: Robot Patroli Otonom TurtleBot3

EAS Sistem Robot Otonom (EE234755), Departemen Teknik Elektro ITS, semester gasal 2026/2027.
Oktavian Rifki Danendra (5022231107).

TurtleBot3 Burger di Gazebo (`turtlebot3_house`), ROS 1 Noetic. Robot memetakan rumah dengan gmapping, melokalisasi diri dengan AMCL, mengunjungi titik patroli lewat `move_base`, lalu kembali ke titik awal tanpa teleop.

## Daftar isi

- [Instalasi](#instalasi)
- [Soal 1: Arsitektur sistem](#soal-1-arsitektur-sistem)
- [Soal 2: Implementasi package ROS](#soal-2-implementasi-package-ros)
- [Soal 3: Pemetaan (SLAM)](#soal-3-pemetaan-slam)
- [Soal 4: Misi navigasi otonom](#soal-4-misi-navigasi-otonom)
- [Soal 5: Pose dan transformasi koordinat](#soal-5-pose-dan-transformasi-koordinat)
- [Soal 6: Dokumentasi, video, dan rosbag](#soal-6-dokumentasi-video-dan-rosbag)
- [Penggunaan AI](#penggunaan-ai)

## Instalasi

Ubuntu 20.04 + ROS Noetic (diuji di WSL2).

```bash
sudo apt install ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
  ros-noetic-gmapping ros-noetic-slam-gmapping ros-noetic-amcl ros-noetic-move-base \
  ros-noetic-map-server ros-noetic-dwa-local-planner ros-noetic-navfn
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc && source ~/.bashrc

mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/rfkdndraa/eas_5022231107.git
cd ~/catkin_ws && catkin_make && source devel/setup.bash
mkdir -p ~/eas_bags ~/eas_results
```

Struktur repositori:

```
eas_5022231107/
├── scripts/   mission_manager.py, safety_monitor.py, metrics_logger.py (node misi)
│              collect_waypoints.py (alat bantu ambil titik dari RViz)
├── msg/       ObstacleStatus.msg, PatrolStatus.msg
├── srv/       StartPatrol.srv
├── launch/    mapping.launch (Soal 3), patrol.launch (Soal 2 & 4)
├── config/    patrol_points.yaml
├── maps/      map.pgm, map.yaml
├── tools/     soal5_analisis.py, mission_times.py, which_spawn.py (analisis offline)
├── results/   hasil misi (CSV), peta, hasil analisis Soal 5
├── docs/      rqt_graph, pohon TF, screenshot RViz
├── CMakeLists.txt
└── package.xml
```

## Soal 1: Arsitektur sistem

### Diagram blok Sense–Think–Act

| Tahap | Blok | Node / paket ROS | Keluaran |
|---|---|---|---|
| Sense | Sensor | LDS-01 dan encoder roda (plugin Gazebo) | data mentah |
| Sense | Akuisisi | `/gazebo` | `/scan`, `/odom`, TF `odom→base_footprint` |
| Think | Persepsi | `safety_monitor`, costmap `move_base` | `/obstacle_status`, occupancy costmap |
| Think | Lokalisasi | `map_server`, `amcl` | `/map`, `/amcl_pose`, TF `map→odom` |
| Think | Perencanaan | `move_base` (global planner NavFn) | rencana jalur global |
| Think | Keputusan | `mission_manager` | goal `move_base` berikutnya, `/patrol_status` |
| Act | Kontrol | `move_base` (local planner DWA) | `/cmd_vel` |
| Act | Aktuator | plugin diff-drive Gazebo | gerak roda |

`metrics_logger` berjalan paralel sebagai pencatat metrik dan visualisasi jalur (`/odom_path`, `/amcl_path`).

### rqt_graph

![rqt_graph saat misi berjalan](docs/rqt_graph.png)

### Pohon TF

Hasil `rosrun tf view_frames` saat sistem berjalan: [docs/frames.pdf](docs/frames.pdf).
Rantai utamanya `map → odom → base_footprint → base_link → base_scan`.

| Frame | Peran | Transformasi dari induknya |
|---|---|---|
| `map` | frame global tetap, acuan peta hasil SLAM dan titik patroli | — (frame akar) |
| `odom` | frame odometri: kontinu dan halus, tetapi drift seiring waktu | `map→odom` oleh `amcl` (±5 Hz) |
| `base_footprint` | proyeksi pusat robot di lantai | `odom→base_footprint` oleh `/gazebo` (30 Hz) |
| `base_scan` | posisi sensor LDS, asal data `/scan` | statis dari URDF via `robot_state_publisher` |

Transformasi `map→odom` diperlukan karena odometri saja akan terus drift. AMCL mencocokkan `/scan` dengan peta, lalu tidak mengubah `/odom`, melainkan menerbitkan koreksi `map→odom`. Dengan begitu, pose robot di frame `map` tetap akurat, sementara `odom` tetap halus untuk kontrol jangka pendek.

## Soal 2: Implementasi package ROS

### Node buatan sendiri

| Node | Fungsi |
|---|---|
| `mission_manager` | membaca titik patroli dari parameter (YAML), mengirim goal berurutan ke `move_base` lewat actionlib, menangani timeout/retry, kembali ke home, menyimpan `patrol_results.csv` |
| `safety_monitor` | subscribe `/scan`, menghitung jarak dan sudut rintangan terdekat, publish `ObstacleStatus` |
| `metrics_logger` | publish `nav_msgs/Path` lintasan odom dan AMCL untuk RViz, mencatat jarak tempuh, durasi, rintangan terdekat, menyimpan `metrics_summary.csv` |

### Custom message dan service

- `msg/ObstacleStatus.msg`: `min_distance`, `angle` (rad, frame `base_scan`), `front_distance`, `level` (SAFE/WARNING/DANGER), `valid`
- `msg/PatrolStatus.msg`: `state`, `current_index`, `total`, `current_name`, `distance_to_goal`, `reached`, `failed`
- `srv/StartPatrol.srv`: request `names[]` + `geometry_msgs/Pose2D[] waypoints` (kosong = pakai YAML), response `success`, `message`, `n_waypoints`

Titik patroli tidak ditulis di kode. Titik diambil dari `config/patrol_points.yaml` (dimuat sebagai parameter) atau dikirim lewat service `/start_patrol`.

### Launch

`launch/patrol.launch` menjalankan dalam **satu perintah**: `map_server`, `amcl` (pose awal -2.988, 1.002, 0.008 rad), `move_base`, `robot_state_publisher`, ketiga node misi, dan perekam `rosbag`. Gazebo dan RViz dijalankan terpisah.

### Jalur komunikasi dan alasannya

| Jalur | Jenis | Alasan |
|---|---|---|
| `/scan`, `/odom`, `/amcl_pose` | topic | data sensor/pose mengalir terus, bisa banyak subscriber |
| `/obstacle_status`, `/patrol_status` | topic | status berkala, tidak butuh balasan |
| `/odom_path`, `/amcl_path` | topic (latched) | visualisasi RViz |
| `move_base` | action | goal berdurasi panjang, butuh feedback posisi, dan bisa dibatalkan |
| `/start_patrol` | service | perintah sekali kirim yang butuh konfirmasi berhasil/gagal |
| `/stop_patrol` | service (`std_srvs/Trigger`) | perintah sekali kirim |
| `/cmd_vel` | topic | keluaran local planner `move_base` ke diff-drive Gazebo |

## Soal 3: Pemetaan (SLAM)

Tiap perintah di terminal terpisah:

```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch          # T1: Gazebo
roslaunch eas_5022231107 mapping.launch                       # T2: gmapping + RViz + rekam ~/eas_bags/mapping.bag
roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch      # T3: teleop (hanya di tahap ini)
```

Setelah semua ruangan terjelajahi, simpan peta **sebelum** menutup T2:

```bash
rosrun map_server map_saver -f $(rospack find eas_5022231107)/maps/map
```

Tutup T2 (Ctrl+C) agar `mapping.bag` (`/scan`, `/odom`, `/tf`, `/tf_static`) tertutup rapi, lalu cek dengan `rosbag info ~/eas_bags/mapping.bag`.

![Peta turtlebot3_house hasil gmapping](results/peta.png)

Peta: `maps/map.pgm` dan `maps/map.yaml` (resolusi 0.05 m/piksel).

## Soal 4: Misi navigasi otonom

### Mengambil titik patroli

Pada TurtleBot3 Gazebo, odometri dimulai dari pose spawn di koordinat dunia (robot spawn di sekitar x = -3, y = 1). Karena gmapping memulai `map` berimpit dengan `odom`, koordinat `map` praktis sama dengan koordinat dunia Gazebo. Titik diambil dari peta di RViz:

```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch
roslaunch eas_5022231107 patrol.launch auto_start:=false record:=false
rviz -d $(rospack find turtlebot3_navigation)/rviz/turtlebot3_navigation.rviz
rostopic echo /clicked_point      # klik "Publish Point" di RViz, lalu klik di peta
```

Koordinat disalin ke `config/patrol_points.yaml`.

### Menjalankan misi

```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch                               # T1
rviz -d $(rospack find turtlebot3_navigation)/rviz/turtlebot3_navigation.rviz     # T2
roslaunch eas_5022231107 patrol.launch                                            # T3: SATU launch untuk semua
```

Misi langsung berjalan (`auto_start: true`) dan direkam ke `~/eas_bags/mission.bag` (`/odom /amcl_pose /scan /cmd_vel /tf /tf_static` + `/map`, goal, dan status). Untuk uji/demo tanpa menimpa bag, tambahkan `record:=false`.

Mode manual:

```bash
roslaunch eas_5022231107 patrol.launch auto_start:=false
rosservice call /start_patrol "{}"            # pakai titik dari YAML
rosservice call /stop_patrol                  # batalkan misi
```

### Hasil

Satu misi penuh tanpa teleop: 4 titik di 4 ruangan berbeda, lalu kembali ke titik awal. Semua titik tercapai pada percobaan pertama (`results/patrol_results.csv`).

| No | Titik | x (m) | y (m) | θ (°) | Status | Durasi (s) | Error akhir (m) |
|---|---|---|---|---|---|---|---|
| 1 | P1_kiri_bawah | -6.32 | -2.18 | 90.3 | SUCCEEDED | 49.7 | 0.050 |
| 2 | P2_kiri_atas | -6.35 | 3.58 | -5.4 | SUCCEEDED | 30.0 | 0.000 |
| 3 | P3_kanan_atas | 3.43 | 2.65 | -66.5 | SUCCEEDED | 63.4 | 0.040 |
| 4 | P4_kanan_bawah | 5.82 | -2.84 | 154.0 | SUCCEEDED | 45.0 | 0.012 |
| 5 | start (home) | -2.99 | 1.00 | 0.5 | SUCCEEDED | 62.7 | 0.038 |

Ringkasan (`results/metrics_summary.csv`): jarak tempuh 49.0 m, durasi 249.5 s, jarak rintangan terdekat 0.35 m, 0 kejadian DANGER.

![RViz saat misi patroli: peta, costmap, partikel AMCL, dan rencana jalur move_base](docs/rviz_misi.png)

## Soal 5: Pose dan transformasi koordinat

```bash
python3 tools/soal5_analisis.py --bag ~/eas_bags/mission.bag --map maps/map.yaml --out results/soal5
```

### 5a. Quaternion ke yaw

Pose robot 2D adalah (x, y, θ): posisi di bidang lantai dan arah hadap (yaw) terhadap sumbu x frame acuan. ROS menyatakan orientasi dalam quaternion karena satu representasi berlaku untuk 3D, bebas gimbal lock, mudah dikomposisi dan diinterpolasi, dan tidak bermasalah dengan lompatan ±180°.

Rumus umum (dari matriks rotasi, yaw = atan2(R₁₀, R₀₀)):

`θ = atan2(2(wz + xy), 1 − 2(y² + z²))`

Untuk robot 2D, qx = qy = 0, z = sin(θ/2), w = cos(θ/2), sehingga 2wz = sin θ dan 1 − 2z² = cos θ:

`θ = 2·atan2(z, w)`, lalu di-wrap ke [−180°, 180°].

Lima sampel `/odom` dari `mission.bag`, dibandingkan dengan `tf.transformations.euler_from_quaternion` dan `/amcl_pose` terdekat (`results/soal5/yaw_comparison.csv`):

| Sampel | t (s) | qz | qw | θ odom manual (°) | θ odom 2D (°) | θ odom tf (°) | \|manual − tf\| (°) | θ AMCL (°) | θ odom − θ AMCL (°) | Δposisi odom–AMCL (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 57.7 | -0.70748 | 0.70672 | -90.061 | -90.061 | -90.061 | 1.3e-14 | -90.241 | 0.18 | 0.032 |
| 2 | 115.5 | 0.68766 | 0.72602 | 86.892 | 86.892 | 86.892 | 1.3e-14 | 86.037 | 0.85 | 0.138 |
| 3 | 173.2 | 0.02043 | 0.99978 | 2.341 | 2.341 | 2.341 | 1.2e-15 | 0.830 | 1.51 | 0.147 |
| 4 | 230.9 | 0.71743 | 0.69662 | 91.686 | 91.686 | 91.686 | 1.3e-14 | 94.002 | -2.32 | 0.356 |
| 5 | 288.7 | -0.99007 | -0.14055 | 163.840 | 163.840 | 163.840 | 0 | 165.393 | -1.55 | 0.311 |

Rumus manual dan `euler_from_quaternion` identik (selisih hanya pembulatan floating point). Sampel 5 memiliki qw < 0: `2·atan2(z, w)` memberi −196°, yang setelah di-wrap sama dengan 163.84°.

### 5b. Lintasan odom vs AMCL

![Lintasan /odom dan /amcl_pose di atas peta](results/soal5/trajectory_on_map.png)

![Selisih odom–AMCL dan koreksi map→odom terhadap waktu](results/soal5/correction_vs_time.png)

| Besaran | Nilai |
|---|---|
| Panjang lintasan | odom 49.37 m, AMCL 49.31 m |
| Selisih posisi odom–AMCL | rata-rata 0.157 m, maks 0.366 m, akhir 0.220 m |
| Selisih yaw odom–AMCL | rata-rata 0.68°, maks 2.45° |
| Koreksi `map→odom` (`/tf`) | translasi maks 0.294 m, akhir 0.269 m; yaw akhir −1.55° |

Selisih odom–AMCL membesar seiring jarak tempuh karena odometri mengintegrasikan putaran roda tanpa koreksi. AMCL mencocokkan `/scan` ke peta dan menerbitkan `map→odom` untuk mengoreksi drift tersebut, sehingga robot tetap tiba di setiap titik dengan error ≤ 5 cm.

## Soal 6: Dokumentasi, video, dan rosbag

- Video demo (Gazebo dan RViz berdampingan, satu misi penuh): https://youtu.be/CV--aYYcESw?si=DRJQeMzR2Gse_p7q
- Rosbag (`mapping.bag`, `mission.bag`): https://drive.google.com/drive/folders/1OTMDC5SF3zzRR7VhOKmUJxaioid_3B36?usp=drive_link
- Laporan PDF: dikumpulkan di myITS Classroom

## Penggunaan AI

Pengembangan ini dibantu alat AI (Claude). Rincian ada di laporan.
