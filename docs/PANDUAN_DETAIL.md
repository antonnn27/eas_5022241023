# PANDUAN DETAIL — EAS SRO Robot Patroli TurtleBot3
Package: `eas_5022241023` · Platform: WSL Ubuntu 20.04 + ROS Noetic · Deadline: Minggu 20 Des 2026, 23.59 WIB

Ikuti bagian 0 sampai 9 secara berurutan. Setiap langkah punya **✅ Cek**, yaitu tanda langkah itu berhasil. Jangan lanjut sebelum cek lolos.

---

## 0. Persiapan sekali saja (±20 menit)

### 0.1 Pastikan paket ROS lengkap
```bash
sudo apt update
sudo apt install -y ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations \
  ros-noetic-turtlebot3-msgs ros-noetic-gmapping ros-noetic-amcl \
  ros-noetic-move-base ros-noetic-map-server ros-noetic-dwa-local-planner \
  ros-noetic-global-planner ros-noetic-rqt-graph ros-noetic-tf \
  python3-matplotlib python3-yaml zip unzip
```

### 0.2 Variabel lingkungan
```bash
grep -q TURTLEBOT3_MODEL ~/.bashrc || echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
grep -q catkin_ws/devel ~/.bashrc || echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```
✅ Cek: `echo $TURTLEBOT3_MODEL` menampilkan `burger`.

### 0.3 Pasang package
Unduh `eas_5022241023.zip` di Windows (misalnya ke Downloads), lalu di WSL:
```bash
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
cp /mnt/c/Users/<NAMA_USER_WINDOWS>/Downloads/eas_5022241023.zip .
unzip -o eas_5022241023.zip && rm eas_5022241023.zip
chmod +x eas_5022241023/scripts/*.py eas_5022241023/tools/*.py
cd ~/catkin_ws && catkin_make
source devel/setup.bash
mkdir -p ~/eas_bags ~/eas_results
```
> Nama user Windows bisa dicek dengan `ls /mnt/c/Users/`.

✅ Cek (ketiganya harus menampilkan isi, bukan error):
```bash
rospack find eas_5022241023
rosmsg show eas_5022241023/ObstacleStatus
rossrv show eas_5022241023/StartPatrol
```
❌ Jika `catkin_make` error `message_generation` → `sudo apt install ros-noetic-message-generation`, lalu ulangi.
❌ Jika `rospack find` tidak ketemu → `source ~/catkin_ws/devel/setup.bash` (wajib di setiap terminal baru, kecuali sudah ada di `.bashrc`).

### 0.4 Tes Gazebo dulu
```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch
```
✅ Cek: Gazebo terbuka dan tampak rumah beserta robot. Pembukaan pertama bisa makan 1–3 menit. Biarkan terbuka.

Sambil menunggu, catat posisi spawn di terminal lain:
```bash
grep -E "x_pos|y_pos" $(rospack find turtlebot3_gazebo)/launch/turtlebot3_house.launch
```
Nilai default yang diharapkan adalah `x_pos = -3.0` dan `y_pos = 1.0`. **Kalau berbeda**, ingat angkanya, karena nanti dipakai sebagai `initial_x/initial_y` dan `home` di YAML.

Cek juga sumber odometri (untuk pembahasan Soal 5b):
```bash
grep -n "odometrySource" $(rospack find turtlebot3_description)/urdf/turtlebot3_burger.gazebo.xacro
```
Catat hasilnya (`world` atau `encoder`).

Tutup Gazebo (Ctrl+C) sebelum lanjut.

---

## Aturan terminal
Kamu akan memakai 3–4 terminal WSL (Windows Terminal, tab baru dengan `Ctrl+Shift+T`). Sebutannya di panduan ini:
- **T1** = Gazebo
- **T2** = launch utama (mapping / eas)
- **T3** = teleop / perintah
- **T4** = monitor / alat bantu

**Penting:** Gazebo yang dijalankan pertama ikut menyalakan `roscore`. Kalau T1 ditutup, semua node lain ikut mati. Matikan dengan urutan terbalik (T3 → T2 → T1).

---

## 1. Soal 3 — Pemetaan (±45–60 menit)

### 1.1 Jalankan
```bash
# T1
roslaunch turtlebot3_gazebo turtlebot3_house.launch
```
Tunggu sampai Gazebo siap.
```bash
# T2 — gmapping + RViz + rekam ~/eas_bags/mapping.bag
roslaunch eas_5022241023 mapping.launch
```
✅ Cek: RViz terbuka dan peta abu-abu mulai terbentuk di sekitar robot. Di T2 ada baris `Recording to '/home/.../eas_bags/mapping.bag'`.

```bash
# T3
roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch
```
Klik terminal T3 agar input keyboard masuk ke sana.

### 1.2 Teknik mengemudi supaya peta bagus
- Tombol: `w/x` menambah/mengurangi kecepatan maju, `a/d` menambah/mengurangi kecepatan putar, `s` berhenti.
- **Pelan-pelan:** linear maksimal ±0,15 m/s, putar maksimal ±0,6 rad/s. Tekan `w` 1–2 kali saja.
- Masuk ke **setiap ruangan**, lalu di tengah ruangan putar 360° perlahan.
- Lewati pintu lurus di tengah, jangan menyerempet kusen.
- Di akhir, **kembali ke area start** dan lewati lagi bagian yang sudah dipetakan (loop closure) supaya peta tidak "dobel".
- Kalau dinding terlihat ganda atau miring, berhenti sebentar (`s`), lalu putar pelan di tempat agar gmapping mengoreksi.
- Selesai jika semua ruangan punya dinding hitam yang tegas dan lantai putih tanpa lubang abu-abu besar.

📸 **Screenshot:** RViz dengan peta yang sudah lengkap (untuk laporan Bab 3).

### 1.3 Simpan peta (JANGAN matikan T2 dulu)
```bash
# T4
rosrun map_server map_saver -f ~/catkin_ws/src/eas_5022241023/maps/map
```
✅ Cek: muncul `Done`, dan `ls ~/catkin_ws/src/eas_5022241023/maps/` menampilkan `map.pgm` dan `map.yaml`.

### 1.4 Tutup dan periksa bag
Ctrl+C di T3, lalu T2 (bag ditutup dengan rapi), lalu T1.
```bash
rosbag info ~/eas_bags/mapping.bag
```
✅ Cek: topik `/scan /odom /tf /tf_static` ada dan durasinya sesuai lama pemetaan.
❌ Jika yang ada `mapping.bag.active` → `rosbag reindex ~/eas_bags/mapping.bag.active && mv ~/eas_bags/mapping.bag.active ~/eas_bags/mapping.bag`.

Catat untuk laporan: durasi, jumlah pesan, dan isi `map.yaml` (`cat .../maps/map.yaml`).

---

## 2. Menentukan titik patroli (±20–30 menit)

### 2.1 Jalankan sistem navigasi tanpa misi
```bash
# T1
roslaunch turtlebot3_gazebo turtlebot3_house.launch
# T2
roslaunch eas_5022241023 eas.launch
```
✅ Cek di RViz:
- peta hasil Soal 3 tampil,
- awan partikel hijau (AMCL) dan model robot berada **di posisi robot yang sama dengan di Gazebo**,
- titik-titik merah laser **berimpit dengan dinding peta**.

❌ Jika laser tidak berimpit dengan dinding: klik **2D Pose Estimate** di RViz, klik posisi robot sebenarnya di peta, lalu tarik ke arah hadap robot. Jika ini selalu terjadi, ubah `initial_x/initial_y` di `launch/eas.launch` sesuai posisi spawn dari langkah 0.4.

### 2.2 Ambil koordinat
```bash
# T3
rosrun eas_5022241023 point_picker.py
```
Di RViz, klik tombol **Publish Point** di toolbar atas, lalu klik di peta. Ulangi untuk setiap titik (tombol harus diklik lagi sebelum setiap titik).

Aturan memilih titik:
- **minimal 4 titik di minimal 3 ruangan berbeda.** Aman memakai 4–5 titik di 4 ruangan.
- di **tengah ruangan**, minimal 0,5 m dari dinding atau perabot,
- urutkan supaya rute tidak bolak-balik (searah putaran rumah),
- jangan memilih titik yang hanya bisa dicapai lewat celah sempit.

T3 akan mencetak baris seperti:
```
  - {name: P1, x: -5.42, y: 2.97, yaw_deg: 0.0}   # frame map
```

### 2.3 Isi YAML
```bash
nano ~/catkin_ws/src/eas_5022241023/config/patrol_points.yaml
```
Ganti 4 baris contoh dengan hasil point_picker. Beri nama yang jelas, misalnya `P1_RuangTamu`, `P2_Dapur`, `P3_KamarA`, `P4_KamarB`. `yaw_deg` boleh tetap 0. Sesuaikan `home` dengan posisi spawn. Simpan dengan `Ctrl+O`, Enter, lalu `Ctrl+X`.

📸 **Screenshot:** RViz dengan peta (opsional: tandai titik dengan angka di editor gambar). Catat juga **nama ruangan** setiap titik untuk tabel laporan.

Matikan T3, lalu T2. Gazebo (T1) boleh tetap jalan untuk uji coba di langkah berikut.

---

## 3. Uji coba misi (gladi, tanpa rekam) (±15 menit)

Gladi ini mencegah `mission.bag` terbuang karena gagal di tengah jalan.
```bash
# T1: restart Gazebo agar robot kembali ke spawn
roslaunch turtlebot3_gazebo turtlebot3_house.launch
# T2
roslaunch eas_5022241023 eas.launch
```
Tunggu sampai T2 menampilkan `[mission_manager] move_base siap.`
```bash
# T4 — monitor
rostopic echo /patrol_status
# T3 — mulai
rosservice call /start_patrol "{names: [], xs: [], ys: [], yaws_deg: [], return_home: true}"
```
✅ Cek: service membalas `success: True`, robot mulai bergerak, dan T2 menampilkan log `(1/5) menuju P1_...`, lalu `TERCAPAI`, dan seterusnya, sampai `SELESAI: 5/5 titik tercapai`.

Cek node lain sambil jalan:
```bash
rostopic echo -n 1 /obstacle_status
rosnode list            # harus ada /mission_manager /safety_monitor /metrics_logger /amcl /move_base /map_server
```

❌ Masalah umum:
| Gejala | Solusi |
|---|---|
| Titik tertentu `ABORTED` terus | Geser titik itu 0,3–0,5 m ke arah tengah ruangan di YAML |
| Robot berputar-putar lama di goal | Di `config/nav_tuning.yaml` naikkan `xy_goal_tolerance` ke 0.2 dan `yaw_goal_tolerance` ke 0.4 |
| Robot macet di pintu | Turunkan `inflation_radius` ke 0.4 di `nav_tuning.yaml` |
| `TIMEOUT` karena Gazebo lambat | Di `eas.launch` naikkan `goal_timeout` ke 250 |
| Robot "teleport"/nyasar di RViz | Pose awal AMCL salah, lihat langkah 2.1 |
| Error `ModuleNotFoundError: eas_5022241023.msg` | `cd ~/catkin_ws && catkin_make && source devel/setup.bash` |

Setelah mengubah YAML atau launch tidak perlu `catkin_make`, cukup restart T2. Ulangi gladi sampai 100% tercapai.

---

## 4. Soal 4 — Misi resmi + rekam (±20–30 menit)

### 4.1 Siapkan rekam layar untuk video (Soal 6)
Atur jendela Gazebo di kiri dan RViz di kanan (Win+← / Win+→). Rekam dengan **Xbox Game Bar** (`Win+Alt+R`, hanya merekam 1 jendela aktif) atau lebih baik **OBS Studio** (Display Capture, merekam seluruh layar). Mulai rekam **sebelum** memanggil service.

### 4.2 Jalankan
```bash
# T1: restart Gazebo (robot di spawn)
roslaunch turtlebot3_gazebo turtlebot3_house.launch
# T2: semua sistem + rekam ~/eas_bags/mission.bag
roslaunch eas_5022241023 eas.launch record:=true
```
Di RViz, tambahkan tampilan jalur supaya terlihat di screenshot dan video: **Add → By topic → /amcl_path → Path** (beri warna merah), lalu **/odom_path → Path** (biru), dan **/obstacle_marker → Marker**.

Mulai rekam layar, lalu:
```bash
# T3
rosservice call /start_patrol "{names: [], xs: [], ys: [], yaws_deg: [], return_home: true}"
```
Sambil menunggu misi, ambil dokumentasi Soal 1:
```bash
# T4
rqt_graph
```
Di rqt_graph, pilih **Nodes/Topics (all)**, hilangkan centang *Debug* agar rapi, klik refresh.
📸 Screenshot rqt_graph.
```bash
# T4
cd ~/eas_results && rosrun tf view_frames
```
✅ Cek: `~/eas_results/frames.pdf` terbentuk (tunggu ±5 detik).

### 4.3 Setelah `SELESAI` muncul
📸 Screenshot RViz: peta + jalur lengkap + robot kembali di HOME.
Stop rekam layar. Ctrl+C di T2 (bag ditutup), lalu T1.

✅ Cek:
```bash
rosbag info ~/eas_bags/mission.bag      # wajib ada /odom /amcl_pose /scan /cmd_vel /tf /tf_static
cat ~/eas_results/patrol_result.csv
cat ~/eas_results/metrics_segments.csv
```
Kedua CSV inilah sumber tabel titik patroli dan metrik di laporan.

---

## 5. Soal 5 — Analisis pose (±10 menit + menulis)
```bash
rosrun eas_5022241023 analyze_bag.py ~/eas_bags/mission.bag \
  $(rospack find eas_5022241023)/maps/map.yaml -o ~/eas_results/soal5 -n 5
```
✅ Cek di `~/eas_results/soal5/`:
- `tabel_yaw_odom.md`: 5 sampel /odom, yaw manual vs tf (selisih ≈ 0)
- `tabel_odom_vs_amcl.md`: pose odom vs amcl pada waktu yang sama
- `lintasan_odom_amcl.png`: plot di atas peta dengan panah θ
- `error_odom_amcl.png`: selisih posisi dan yaw terhadap waktu
- `ringkasan.txt`: angka-angka untuk pembahasan

Buka dari Windows: `explorer.exe ~/eas_results` (atau salin seluruhnya, lihat langkah 8).

Verifikasi manual minimal 1 sampel untuk laporan (hitung tangan atau di kalkulator):
yaw = atan2(2(w·z + x·y), 1 − 2(y² + z²)). Untuk robot datar cukup 2·atan2(z, w). Tulis perhitungannya di laporan sebagai bukti "perhitungan manual".

Isi pembahasan 5b: bandingkan kedua lintasan memakai angka dari `ringkasan.txt`, kaitkan dengan hasil `odometrySource` dari langkah 0.4 (lihat draf Bab 5.5).

---

## 6. Video demo (±30 menit)
Syarat: ≤ 5 menit, Gazebo dan RViz berdampingan, satu misi penuh.
- Jika rekaman lebih dari 5 menit, percepat dengan ffmpeg (di WSL: `sudo apt install ffmpeg`):
```bash
# hitung faktor: durasi_target / durasi_asli, misal 270 s / 400 s = 0.675
ffmpeg -i rekaman.mp4 -filter:v "setpts=0.675*PTS" -an demo_eas.mp4
```
- Tambahkan teks di awal video (nama, NRP, judul) jika sempat (bisa dengan Clipchamp bawaan Windows), dan beri keterangan "dipercepat 1,5×" jika dipercepat.
- Unggah ke YouTube sebagai **Unlisted** (jangan Private, karena dosen tidak bisa menonton). Salin tautannya.

---

## 7. GitHub (±15 menit)
Soal meminta package `eas_<NRP>` di GitHub. Paling bersih: **repo baru bernama `eas_5022241023`** (publik), dengan isi akar repo = isi folder package.
```bash
cd ~/catkin_ws/src/eas_5022241023
git init
git add .
git commit -m "EAS SRO: robot patroli otonom TurtleBot3"
git branch -M main
git remote add origin https://github.com/antonnn27/eas_5022241023.git
git push -u origin main
```
(Buat repo kosongnya dulu di github.com tanpa README. Untuk login, pakai Personal Access Token sebagai password.)

Alternatif: masukkan ke repo `SRO` yang sudah ada sebagai folder `eas_5022241023/`, lalu kumpulkan tautan ke folder tersebut.

✅ Cek di browser: folder `scripts/ msg/ srv/ launch/ config/ maps/` (dengan `map.pgm` dan `map.yaml`), `CMakeLists.txt`, `package.xml`, `README.md` semuanya ada. File `.bag` sengaja tidak ikut (ada di `.gitignore`).

Lengkapi README: ganti `<URL_REPO_ANDA>` dengan URL repo, lalu tambahkan tautan video dan bag.

---

## 8. Kumpulkan file ke Windows dan cloud
```bash
mkdir -p /mnt/d/kuliah/SRO/EAS
cp ~/eas_bags/*.bag /mnt/d/kuliah/SRO/EAS/
cp -r ~/eas_results /mnt/d/kuliah/SRO/EAS/
```
Unggah `mapping.bag` dan `mission.bag` ke Google Drive/OneDrive. Atur akses ke **"Siapa saja yang memiliki link dapat melihat"**, lalu tes dengan membuka tautan di jendela incognito. Ingat: berkas yang tidak dapat dibuka dianggap tidak mengumpulkan.

---

## 9. Laporan (±2–3 jam)
Gunakan `docs/LAPORAN_DRAFT.md` sebagai kerangka dan salin ke **template kelas**. Mulai dengan kalimat pernyataan + tanda tangan dari halaman soal.

Checklist gambar dan tabel:
- [ ] Bab 1: diagram Sense–Think–Act (gambar ulang di draw.io dari mermaid draf), screenshot rqt_graph, frames.pdf + tabel peran frame
- [ ] Bab 2: tabel node/topic/service/action + alasan, isi .msg/.srv, potongan launch
- [ ] Bab 3: gambar peta, penjelasan proses, `rosbag info mapping.bag`
- [ ] Bab 4: screenshot RViz jalur, tabel titik patroli (dari `patrol_result.csv`) + nama ruangan, metrik
- [ ] Bab 5: penurunan rumus, 1 hitungan manual, `tabel_yaw_odom`, `tabel_odom_vs_amcl`, 2 plot, pembahasan drift/AMCL
- [ ] Bab 6: tautan GitHub, YouTube, bag
- [ ] Pernyataan penggunaan AI

### Checklist pengumpulan myITS Classroom
- [ ] Laporan `.pdf`
- [ ] Tautan GitHub
- [ ] Tautan YouTube (≤ 5 menit, Unlisted)
- [ ] Tautan cloud `mapping.bag` + `mission.bag` (sudah dites di incognito)

---

## Estimasi waktu total
| Bagian | Waktu |
|---|---|
| 0 Persiapan | 20 mnt |
| 1 Pemetaan | 45–60 mnt |
| 2 Titik patroli | 20–30 mnt |
| 3 Gladi | 15–30 mnt |
| 4 Misi resmi | 20–30 mnt |
| 5 Analisis | 10 mnt |
| 6 Video | 30 mnt |
| 7–8 GitHub & cloud | 30 mnt |
| 9 Laporan | 2–3 jam |
| **Total** | **±6–8 jam** |
