# eas_5022241023 — Robot Patroli Otonom TurtleBot3

EAS Sistem Robot Otonom (EE234755) — Charlie Antoni Yusup (5022241023), Teknik Elektro ITS.

TurtleBot3 Burger (Gazebo, ROS 1 Noetic) memetakan `turtlebot3_house` dengan gmapping, melokalisasi diri dengan AMCL,
lalu berpatroli otomatis ke titik-titik dari berkas YAML melalui `move_base` dan kembali ke titik awal.

## Struktur

```
eas_5022241023/
├── scripts/
│   ├── mission_manager.py   # urutan titik patroli, action client move_base, service /start_patrol
│   ├── safety_monitor.py    # /scan -> /obstacle_status (jarak & sudut rintangan terdekat)
│   ├── metrics_logger.py    # metrik per segmen + /amcl_path & /odom_path untuk RViz
│   └── point_picker.py      # alat bantu: klik "Publish Point" di RViz -> baris YAML
├── msg/ObstacleStatus.msg, msg/PatrolStatus.msg
├── srv/StartPatrol.srv
├── launch/mapping.launch    # Soal 3: gmapping + rosbag mapping.bag
├── launch/eas.launch        # Soal 2c/4: map_server + AMCL + move_base + semua node misi
├── config/patrol_points.yaml, config/nav_tuning.yaml
├── maps/map.pgm, maps/map.yaml
└── tools/analyze_bag.py     # Soal 5: quaternion->yaw, tabel, plot lintasan
```

## Instalasi

Ubuntu 20.04 + ROS Noetic, paket TurtleBot3 sudah terpasang.

```bash
sudo apt install ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
  ros-noetic-gmapping ros-noetic-amcl ros-noetic-move-base ros-noetic-map-server \
  ros-noetic-dwa-local-planner python3-matplotlib
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc && source ~/.bashrc

cd ~/catkin_ws/src
git clone https://github.com/antonnn27/eas_5022241023.git eas_5022241023      # atau salin folder ini
cd ~/catkin_ws && catkin_make && source devel/setup.bash
chmod +x src/eas_5022241023/scripts/*.py src/eas_5022241023/tools/*.py
mkdir -p ~/eas_bags ~/eas_results
```

## Menjalankan

Setiap terminal baru: `source ~/catkin_ws/devel/setup.bash` dan `export TURTLEBOT3_MODEL=burger`.

### 1. Pemetaan (Soal 3)
```bash
# T1
roslaunch turtlebot3_gazebo turtlebot3_house.launch
# T2  (gmapping + RViz + rekam ~/eas_bags/mapping.bag)
roslaunch eas_5022241023 mapping.launch
# T3  (teleop HANYA di tahap ini)
roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch
# setelah seluruh rumah terpetakan, JANGAN matikan T2 dulu:
rosrun map_server map_saver -f ~/catkin_ws/src/eas_5022241023/maps/map
# lalu Ctrl+C T2 (bag tertutup rapi), cek: rosbag info ~/eas_bags/mapping.bag
```

### 2. Menentukan titik patroli
```bash
# Restart Gazebo (robot kembali ke spawn), lalu:
roslaunch eas_5022241023 eas.launch          # T2
rosrun eas_5022241023 point_picker.py        # T3, klik "Publish Point" di RViz pada peta
# salin keluaran ke config/patrol_points.yaml, Ctrl+C eas.launch
```

### 3. Misi patroli (Soal 4) — satu perintah
```bash
# T1: restart Gazebo agar robot di posisi spawn
roslaunch turtlebot3_gazebo turtlebot3_house.launch
# T2: lokalisasi + navigasi + semua node misi + rekam ~/eas_bags/mission.bag
roslaunch eas_5022241023 eas.launch record:=true
# T3: mulai misi (titik dari YAML)
rosservice call /start_patrol "{names: [], xs: [], ys: [], yaws_deg: [], return_home: true}"
```
Alternatif tanpa service: `roslaunch eas_5022241023 eas.launch record:=true auto_start:=true`.

Contoh titik lewat service (tanpa YAML):
```bash
rosservice call /start_patrol "{names: [A, B], xs: [-5.5, 3.5], ys: [3.0, 1.5], yaws_deg: [0, 90], return_home: true}"
```

Pantau: `rostopic echo /patrol_status`, `rostopic echo /obstacle_status`.
Hasil: `~/eas_results/patrol_result.csv`, `~/eas_results/metrics_segments.csv`.

### 4. Analisis pose (Soal 5)
```bash
rosrun eas_5022241023 analyze_bag.py ~/eas_bags/mission.bag \
  $(rospack find eas_5022241023)/maps/map.yaml -o ~/eas_results/soal5 -n 5
```

### 5. Dokumentasi arsitektur (Soal 1)
```bash
rqt_graph                       # saat misi berjalan, screenshot
rosrun tf view_frames           # menghasilkan frames.pdf
```

## Antarmuka komunikasi

| Nama | Jenis | Tipe | Penerbit / server | Pelanggan / client |
|---|---|---|---|---|
| `/scan` | topic | sensor_msgs/LaserScan | Gazebo (LDS) | safety_monitor, amcl, move_base |
| `/obstacle_status` | topic | eas_5022241023/ObstacleStatus | safety_monitor | mission_manager, metrics_logger |
| `/patrol_status` | topic | eas_5022241023/PatrolStatus | mission_manager | metrics_logger |
| `/amcl_pose` | topic | geometry_msgs/PoseWithCovarianceStamped | amcl | mission_manager, metrics_logger |
| `/amcl_path`, `/odom_path` | topic | nav_msgs/Path | metrics_logger | RViz |
| `/cmd_vel` | topic | geometry_msgs/Twist | move_base | Gazebo |
| `/start_patrol` | service | eas_5022241023/StartPatrol | mission_manager | pengguna (rosservice) |
| `move_base` | action | move_base_msgs/MoveBaseAction | move_base | mission_manager |

## Troubleshooting
- **Robot salah posisi di RViz saat start:** pakai "2D Pose Estimate", atau ubah `initial_x/initial_y` di `eas.launch`.
- **Goal di dekat dinding gagal (ABORTED):** geser titik ke tengah ruangan, minimal 0,5 m dari dinding.
- **Robot berputar-putar di goal:** naikkan `xy_goal_tolerance` di `config/nav_tuning.yaml`.
- **Gazebo lambat di WSL:** tutup aplikasi lain; perbesar `goal_timeout` di `eas.launch`.

## Pernyataan penggunaan AI
Sebagian kerangka kode dan dokumentasi disusun dengan bantuan Claude (Anthropic), lalu diuji, disesuaikan, dan dijalankan oleh penulis.

## Hasil
- Video demo: https://www.youtube.com/watch?v=9YZ5sr29j_g
- Rosbag (mapping.bag, mission.bag): https://drive.google.com/drive/folders/17Z0RG22_m2FkV8pPnSSJuOKWTR72UAnw
