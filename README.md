# eas_5022231107: Robot Patroli Otonom TurtleBot3

EAS Sistem Robot Otonom (EE234755), ITS. TurtleBot3 Burger di Gazebo (`turtlebot3_house`), ROS 1 Noetic.
Robot memetakan rumah (gmapping), melokalisasi diri (AMCL), mengunjungi titik patroli lewat `move_base`, lalu kembali ke titik awal tanpa teleop.

## Struktur

```
eas_5022231107/
├── scripts/   mission_manager.py, safety_monitor.py, metrics_logger.py
├── msg/       ObstacleStatus.msg, PatrolStatus.msg
├── srv/       StartPatrol.srv
├── launch/    mapping.launch (Soal 3), patrol.launch (Soal 2 & 4)
├── config/    patrol_points.yaml
├── maps/      map.pgm, map.yaml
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
git clone <URL_REPO> eas_5022231107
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

Frame `map` beroriginkan posisi spawn robot saat mapping dimulai, jadi koordinatnya berbeda dari koordinat dunia Gazebo. Ambil titik langsung dari peta:

```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch
roslaunch eas_5022231107 patrol.launch auto_start:=false record:=false
rviz -d $(rospack find turtlebot3_navigation)/rviz/turtlebot3_navigation.rviz
rostopic echo /clicked_point      # klik tombol "Publish Point" di RViz, lalu klik di peta
```

Salin `x, y` ke `config/patrol_points.yaml` (minimal 4 titik, minimal 3 ruangan). `yaw_deg` adalah arah hadap robot di titik itu. Pilih titik yang jauh dari dinding (> 0.4 m).

## Soal 4: Misi patroli

Robot harus di-spawn di posisi yang sama dengan saat mapping, sehingga pose awal AMCL (0, 0, 0) sudah benar.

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
- Misi patroli: 4 titik di 4 ruangan + kembali ke home, semua SUCCEEDED (lihat `results/patrol_results.csv`).
- Analisis Soal 5: `tools/soal5_analisis.py` (plot di `results/`).
- Rosbag (mapping.bag, mission.bag): ISI_TAUTAN_CLOUD_DI_SINI
- Video demo: ISI_TAUTAN_YOUTUBE_DI_SINI

## Penggunaan AI
Pengembangan ini dibantu alat AI (Claude). Rincian ada di laporan.
