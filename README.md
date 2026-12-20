# eas_5022231107: Robot Patroli Otonom TurtleBot3

EAS Sistem Robot Otonom (EE234755), ITS. TurtleBot3 Burger di Gazebo (`turtlebot3_house`), ROS 1 Noetic.
Robot memetakan rumah (gmapping), melokalisasi diri (AMCL), mengunjungi titik patroli lewat `move_base`, lalu kembali ke titik awal tanpa teleop.

## Struktur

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
├── results/   hasil misi (CSV) dan gambar
├── CMakeLists.txt
└── package.xml
```

## Instalasi

Ubuntu 20.04 + ROS Noetic.

```bash
sudo apt install ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
  ros-noetic-gmapping ros-noetic-amcl ros-noetic-move-base ros-noetic-map-server \
  ros-noetic-dwa-local-planner ros-noetic-navfn
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc && source ~/.bashrc

cd ~/catkin_ws/src
git clone https://github.com/rfkdndraa/eas_5022231107.git
cd ~/catkin_ws && catkin_make && source devel/setup.bash
mkdir -p ~/eas_bags ~/eas_results
```

## Soal 3: Pemetaan

Tiap perintah di terminal terpisah:

```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch          # T1: Gazebo
roslaunch eas_5022231107 mapping.launch                              # T2: gmapping + RViz + rekam ~/eas_bags/mapping.bag
roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch      # T3: teleop (hanya di tahap ini)
```

Jelajahi semua ruangan pelan-pelan, lalu simpan peta **sebelum** menutup T2:

```bash
rosrun map_server map_saver -f $(rospack find eas_5022231107)/maps/map
```

Tutup T2 (Ctrl+C) agar `mapping.bag` tertutup rapi, lalu cek: `rosbag info ~/eas_bags/mapping.bag`.

## Mengambil titik patroli

Pada TurtleBot3 Gazebo, odometri dimulai dari pose spawn di koordinat dunia (robot spawn di sekitar x = -3, y = 1). Karena gmapping memulai `map` berimpit dengan `odom`, koordinat `map` praktis sama dengan koordinat dunia Gazebo. Ambil titik langsung dari peta:

```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch
roslaunch eas_5022231107 patrol.launch auto_start:=false record:=false
rviz -d $(rospack find turtlebot3_navigation)/rviz/turtlebot3_navigation.rviz
rostopic echo /clicked_point      # klik tombol "Publish Point" di RViz, lalu klik di peta
```

Salin `x, y` ke `config/patrol_points.yaml` (minimal 4 titik, minimal 3 ruangan). `yaw_deg` adalah arah hadap robot di titik itu. Pilih titik yang jauh dari dinding (> 0.4 m).

## Soal 4: Misi patroli

Robot harus di-spawn di posisi yang sama dengan saat mapping. Pose awal AMCL sudah diatur di `patrol.launch` (argumen `init_x`, `init_y`, `init_a`, default -2.988, 1.002, 0.008 rad), jadi tidak perlu 2D Pose Estimate.

```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch                                   # T1
roslaunch eas_5022231107 patrol.launch                                                       # T2: SATU launch untuk semua
rviz -d $(rospack find turtlebot3_navigation)/rviz/turtlebot3_navigation.rviz         # T3
```

Di RViz, tambahkan display **Path** untuk `/amcl_path` dan `/odom_path` (warna berbeda) untuk melihat jalur robot.

Mode manual:

```bash
roslaunch eas_5022231107 patrol.launch auto_start:=false
rosservice call /start_patrol "{}"            # pakai titik dari YAML
rosservice call /stop_patrol                  # batalkan misi
rostopic echo /patrol_status
rostopic echo /obstacle_status
```

Setelah misi selesai (log `misi selesai`), tutup T2 dengan Ctrl+C. Keluarannya:

| Berkas | Isi |
|---|---|
| `~/eas_bags/mission.bag` | `/odom /amcl_pose /scan /cmd_vel /tf /tf_static` + `/map`, goal, status |
| `~/eas_results/patrol_results.csv` | status tiap titik, jumlah percobaan, durasi, error posisi akhir |
| `~/eas_results/metrics_summary.csv` | jarak tempuh, durasi, rintangan terdekat, kejadian DANGER |

Selalu cek bag sebelum dikumpulkan: `rosbag info ~/eas_bags/mission.bag`.

## Soal 1: rqt_graph dan pohon TF

Saat misi berjalan:

```bash
rqt_graph
rosrun tf view_frames      # menghasilkan frames.pdf di folder aktif
```

## Soal 5: Analisis rosbag

```bash
python3 tools/soal5_analisis.py --bag ~/eas_bags/mission.bag --map maps/map.yaml --out results/soal5
```

Menghasilkan tabel yaw (rumus manual vs `tf.transformations.euler_from_quaternion`, sampel `/odom` dan `/amcl_pose`), plot lintasan `/odom` vs `/amcl_pose` dengan panah θ di atas peta, plot koreksi `map→odom`, dan ringkasan angka.

## Jalur komunikasi

| Jalur | Jenis | Alasan |
|---|---|---|
| `/scan`, `/odom`, `/amcl_pose` | topic | data sensor/pose mengalir terus, banyak subscriber |
| `/obstacle_status`, `/patrol_status` | topic | status berkala, tidak butuh balasan |
| `/odom_path`, `/amcl_path` | topic (latched) | visualisasi RViz |
| `move_base` | action | goal berdurasi panjang, butuh feedback posisi, dan bisa dibatalkan |
| `/start_patrol` | service | perintah sekali kirim yang butuh konfirmasi berhasil/gagal |
| `/stop_patrol` | service (`std_srvs/Trigger`) | perintah sekali kirim |
| `/cmd_vel` | topic | keluaran local planner `move_base` ke diff-drive Gazebo |

## Hasil

### Peta (Soal 3)

![Peta turtlebot3_house hasil gmapping](results/peta.png)

### Misi patroli (Soal 4)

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

### Arsitektur (Soal 1)

- `rqt_graph` saat misi berjalan: [`docs/rqt_graph.png`](docs/rqt_graph.png)
- Pohon TF (`rosrun tf view_frames`): [`docs/frames.pdf`](docs/frames.pdf), rantai `map → odom → base_footprint → base_link → base_scan`

### Quaternion ke yaw (Soal 5a)

Rumus umum: `θ = atan2(2(wz + xy), 1 − 2(y² + z²))`. Untuk robot 2D (qx = qy = 0): `θ = 2·atan2(z, w)`, lalu di-wrap ke [−180°, 180°].

Lima sampel `/odom` dari `mission.bag`, dibandingkan dengan `tf.transformations.euler_from_quaternion` dan `/amcl_pose` terdekat (`results/soal5/yaw_comparison.csv`):

| Sampel | t (s) | qz | qw | θ odom manual (°) | θ odom 2D (°) | θ odom tf (°) | \|manual − tf\| (°) | θ AMCL (°) | θ odom − θ AMCL (°) | Δposisi odom–AMCL (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 57.7 | -0.70748 | 0.70672 | -90.061 | -90.061 | -90.061 | 1.3e-14 | -90.241 | 0.18 | 0.032 |
| 2 | 115.5 | 0.68766 | 0.72602 | 86.892 | 86.892 | 86.892 | 1.3e-14 | 86.037 | 0.85 | 0.138 |
| 3 | 173.2 | 0.02043 | 0.99978 | 2.341 | 2.341 | 2.341 | 1.2e-15 | 0.830 | 1.51 | 0.147 |
| 4 | 230.9 | 0.71743 | 0.69662 | 91.686 | 91.686 | 91.686 | 1.3e-14 | 94.002 | -2.32 | 0.356 |
| 5 | 288.7 | -0.99007 | -0.14055 | 163.840 | 163.840 | 163.840 | 0 | 165.393 | -1.55 | 0.311 |

Rumus manual dan `euler_from_quaternion` identik (selisih hanya pembulatan floating point). Sampel 5 memiliki qw < 0: `2·atan2(z, w)` memberi −196°, yang setelah di-wrap sama dengan 163.84°.

### Lintasan odom vs AMCL (Soal 5b)

![Lintasan /odom dan /amcl_pose di atas peta](results/soal5/trajectory_on_map.png)

![Selisih odom–AMCL dan koreksi map→odom terhadap waktu](results/soal5/correction_vs_time.png)

| Besaran | Nilai |
|---|---|
| Panjang lintasan | odom 49.37 m, AMCL 49.31 m |
| Selisih posisi odom–AMCL | rata-rata 0.157 m, maks 0.366 m, akhir 0.220 m |
| Selisih yaw odom–AMCL | rata-rata 0.68°, maks 2.45° |
| Koreksi `map→odom` (`/tf`) | translasi maks 0.294 m, akhir 0.269 m; yaw akhir −1.55° |

Selisih odom–AMCL membesar seiring jarak tempuh karena odometri mengintegrasikan putaran roda tanpa koreksi. AMCL mencocokkan `/scan` ke peta dan menerbitkan `map→odom` untuk mengoreksi drift tersebut, sehingga robot tetap tiba di setiap titik dengan error ≤ 5 cm.

### Tautan

- Rosbag (mapping.bag, mission.bag): ISI_TAUTAN_CLOUD_DI_SINI
- Video demo: ISI_TAUTAN_YOUTUBE_DI_SINI

## Penggunaan AI
Pengembangan ini dibantu alat AI (Claude). Rincian ada di laporan.
