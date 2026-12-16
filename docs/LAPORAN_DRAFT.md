# DRAF ISI LAPORAN EAS — Robot Patroli Otonom TurtleBot3
Salin ke template kelas. Bagian bertanda **[ISI]** diisi dari hasil Anda sendiri, dan narasinya sebaiknya ditulis ulang dengan kalimat Anda.

---

## BAB 1 — Arsitektur Sistem (Soal 1)

### 1.1 Diagram blok Sense–Think–Act

```mermaid
flowchart LR
  subgraph SENSE
    S1[LDS-01 LiDAR<br/>plugin Gazebo] --> A1[/scan/]
    S2[Encoder roda<br/>diff_drive plugin] --> A2[/odom + TF odom→base_footprint/]
  end
  subgraph THINK
    A1 --> P[Persepsi<br/>safety_monitor<br/>costmap move_base]
    A1 --> L[Lokalisasi<br/>amcl + map_server]
    A2 --> L
    L --> PL[Perencanaan<br/>move_base: NavfnROS global<br/>DWA local]
    P --> D[Keputusan<br/>mission_manager]
    D -- goal actionlib --> PL
  end
  subgraph ACT
    PL --> C[Kontrol<br/>DWAPlannerROS → /cmd_vel]
    C --> M[Aktuator<br/>motor Dynamixel via plugin diff_drive]
  end
```

| Blok | Fungsi | Node / paket ROS |
|---|---|---|
| Sensor | LiDAR 360° dan encoder roda | Gazebo: `turtlebot3_burger` (plugin laser, diff_drive) |
| Akuisisi | Menerbitkan data mentah dan TF robot | `/scan`, `/odom`, `robot_state_publisher` (turtlebot3_remote) |
| Persepsi | Rintangan terdekat dan costmap | `safety_monitor` (buatan sendiri), costmap di `move_base` |
| Lokalisasi | Estimasi pose di peta | `amcl`, `map_server` |
| Perencanaan | Jalur global dan lokal | `move_base` (NavfnROS + DWAPlannerROS) |
| Keputusan | Urutan titik, retry, kembali ke HOME | `mission_manager` (buatan sendiri) |
| Kontrol | Perintah kecepatan | `move_base` → `/cmd_vel` |
| Aktuator | Motor roda | plugin `gazebo_ros_diff_drive` |
| Monitoring | Metrik dan visualisasi jalur | `metrics_logger` (buatan sendiri) |

### 1.2 rqt_graph dan pohon TF
**[ISI]** screenshot `rqt_graph` saat misi berjalan dan gambar `frames.pdf`.

Pohon TF: `map → odom → base_footprint → base_link → base_scan` (+ frame roda dan caster).

| Frame | Peran | Penerbit |
|---|---|---|
| `map` | Frame global tetap, berimpit dengan peta hasil SLAM. Titik patroli dinyatakan di frame ini. | `amcl` (map→odom) |
| `odom` | Frame lokal yang kontinu (tidak melompat), tetapi akumulasi error-nya membuat posisi bergeser (drift) seiring waktu | plugin diff_drive (odom→base_footprint) |
| `base_footprint` | Proyeksi pusat robot di lantai (z = 0). Pose 2D robot (x, y, θ) adalah pose frame ini. | — |
| `base_scan` | Posisi dan orientasi sensor LiDAR pada badan robot, dipakai untuk mentransformasi titik scan ke badan robot atau ke peta | `robot_state_publisher` (dari URDF) |

**Mengapa map → odom diperlukan:** odometri hanya mengintegrasikan putaran roda, sehingga error terakumulasi (drift). AMCL membandingkan `/scan` dengan peta untuk mengestimasi pose sebenarnya di `map`. Daripada mengubah `odom→base_footprint` (yang harus tetap mulus untuk kontrol lokal), AMCL menerbitkan koreksi sebagai transformasi `map→odom = T(map→base) · T(odom→base)⁻¹`. Hasilnya, kontroler lokal tetap memakai odometri yang halus, sedangkan perencana global memakai pose yang sudah terkoreksi di peta. Satu frame robot juga tidak boleh punya dua parent dalam pohon TF, sehingga koreksi harus disisipkan di atas `odom`.

---

## BAB 2 — Implementasi Perangkat Lunak (Soal 2)

### 2.1 Package
`eas_5022241023`: `scripts/`, `msg/`, `srv/`, `launch/`, `config/`, `maps/`, `tools/`, `CMakeLists.txt`, `package.xml`. **[ISI]** tautan GitHub.

### 2.2 Node buatan sendiri
1. **mission_manager**: membaca `~patrol_points` dari `config/patrol_points.yaml` (tidak ada koordinat di kode), menyediakan service `/start_patrol`, mengirim goal berurutan ke `move_base` melalui `actionlib.SimpleActionClient`, menangani timeout dan retry, lalu menambahkan HOME di akhir. Status diterbitkan ke `/patrol_status` dan hasil disimpan ke CSV.
2. **safety_monitor**: subscribe `/scan`, membuang nilai `inf/nan` dan nilai di luar `range_min..range_max`, mencari jarak minimum beserta sudutnya (`angle_min + i·angle_increment`), mengklasifikasikannya menjadi AMAN/WASPADA/BAHAYA dan sektor FRONT/LEFT/RIGHT/BACK, lalu publish `ObstacleStatus` dan marker di RViz.
3. **metrics_logger**: menghitung jarak tempuh, waktu, kecepatan rata-rata, dan jarak rintangan minimum per segmen, serta menerbitkan `/amcl_path` dan `/odom_path` untuk visualisasi jalur di RViz.

### 2.3 Custom message & service
- `ObstacleStatus.msg`: header, distance, angle, angle_deg, sector, level (+ konstanta SAFE/WARNING/DANGER)
- `PatrolStatus.msg`: state, index, total, point_name, target_x/y/yaw, elapsed
- `StartPatrol.srv`: request names[], xs[], ys[], yaws_deg[], return_home; response success, message, n_points. Jika array kosong, titik diambil dari YAML.

### 2.4 Tabel node dan alasan pemilihan jenis komunikasi
| Jalur | Jenis | Alasan |
|---|---|---|
| `/scan` → safety_monitor | Topic | Data sensor periodik (~5 Hz), satu penerbit dan banyak pelanggan, tidak butuh balasan |
| `/obstacle_status` | Topic | Status kontinu yang dipakai lebih dari satu node. Pesan lama tidak penting, yang dibutuhkan hanya nilai terbaru. |
| `/patrol_status` | Topic (latched) | Pemantauan progres. Dengan latch, node yang baru subscribe langsung mendapat status terakhir. |
| `/amcl_pose`, `/odom` | Topic | Aliran estimasi pose yang kontinu |
| `/start_patrol` | Service | Perintah sekali panggil yang butuh jawaban langsung (diterima/ditolak, jumlah titik). Proses misi sendiri berjalan di thread utama agar service tidak blocking. |
| `move_base` | Action | Tugas navigasi berlangsung lama (puluhan detik). Butuh feedback, hasil akhir (SUCCEEDED/ABORTED), dan bisa dibatalkan (`cancel_goal` saat timeout). Ketiganya tidak bisa dilakukan oleh service maupun topic. |
| `/cmd_vel` | Topic | Perintah kecepatan berfrekuensi tinggi. Cukup nilai terbaru, tanpa konfirmasi. |

### 2.5 Launch
`eas.launch` menjalankan `turtlebot3_remote` (TF robot), `map_server`, `amcl`, `move_base` (+ override `nav_tuning.yaml`), `safety_monitor`, `metrics_logger`, `mission_manager`, RViz (opsional), dan `rosbag record` (opsional) dalam satu perintah.

---

## BAB 3 — Pemetaan / SLAM (Soal 3)
**[ISI]** gambar `map.pgm` (screenshot RViz atau buka langsung).

Proses: Gazebo `turtlebot3_house` → `mapping.launch` (gmapping + RViz + rekam `/scan /odom /tf /tf_static`) → teleop mengelilingi seluruh ruangan dengan kecepatan rendah, berputar perlahan di tiap ruangan agar scan matching stabil, dan melewati ulang area awal (loop closure) → `map_saver`.
gmapping adalah SLAM berbasis Rao-Blackwellized particle filter. Tiap partikel membawa hipotesis lintasan robot beserta peta occupancy grid-nya sendiri. Partikel diberi bobot berdasarkan kecocokan scan dengan peta, lalu di-resample saat Neff turun.

**[ISI]** durasi pemetaan, ukuran peta (`rosbag info mapping.bag`, isi map.yaml: resolusi 0,05 m/piksel, origin), kendala (misalnya dinding tipis/kaca, area yang perlu dilewati ulang).

---

## BAB 4 — Misi Navigasi Otonom (Soal 4)
**[ISI]** screenshot RViz: peta, `/amcl_path` (jalur), plan global, dan posisi titik.

Tabel titik patroli (dari `~/eas_results/patrol_result.csv`):

| No | Nama | Ruangan | x (m) | y (m) | yaw (°) | Status | Durasi (s) | Error posisi (m) |
|---|---|---|---|---|---|---|---|---|
| 1 | P1 | **[ISI]** | | | | TERCAPAI | | |
| 2 | P2 | | | | | | | |
| 3 | P3 | | | | | | | |
| 4 | P4 | | | | | | | |
| 5 | HOME | Awal | -3.0 | 1.0 | 0 | | | |

Metrik per segmen (dari `metrics_segments.csv`): **[ISI]** total jarak, total waktu, jarak rintangan minimum.

---

## BAB 5 — Representasi Pose & Transformasi Koordinat (Soal 5)

### 5.1 Pose 2D dan quaternion
Pose 2D robot (x, y, θ): posisi titik `base_footprint` pada bidang lantai frame acuan (map/odom) dan sudut hadap θ (yaw), yaitu sudut antara sumbu x robot dan sumbu x frame acuan, CCW positif, rentang (−π, π].

ROS memakai quaternion karena TF dan semua pesan geometri dirancang untuk 3D (6-DOF):
- tidak mengalami gimbal lock seperti sudut Euler,
- tidak ambigu soal urutan rotasi (RPY vs YPR dsb.),
- komposisi rotasi cukup dengan perkalian quaternion (murah dan stabil secara numerik),
- interpolasi halus (slerp) dan normalisasi mudah,
- tidak ada diskontinuitas ±π saat dirata-rata atau diinterpolasi.

### 5.2 Penurunan rumus quaternion → yaw
Quaternion satuan q = (x, y, z, w) menghasilkan matriks rotasi:

R = | 1−2(y²+z²)   2(xy−wz)    2(xz+wy) |
    | 2(xy+wz)     1−2(x²+z²)  2(yz−wx) |
    | 2(xz−wy)     2(yz+wx)    1−2(x²+y²) |

Dengan konvensi ZYX (R = Rz(ψ)·Ry(θ)·Rx(φ)), kolom pertama R adalah (cosψ cosθ, sinψ cosθ, −sinθ)ᵀ, sehingga

  tan ψ = R₂₁ / R₁₁  ⇒  **yaw = atan2( 2(wz + xy), 1 − 2(y² + z²) )**

Kasus robot di bidang datar (roll = pitch = 0): q = (0, 0, sin(ψ/2), cos(ψ/2)), sehingga rumus di atas menjadi atan2(2 sin(ψ/2)cos(ψ/2), 1 − 2 sin²(ψ/2)) = atan2(sin ψ, cos ψ) = ψ. Pada kasus ini juga berlaku ψ = 2·atan2(z, w). Fungsi atan2 (bukan atan) dipakai agar kuadran benar dan hasilnya berada di (−π, π].

### 5.3 Perbandingan manual vs `tf.transformations.euler_from_quaternion`
**[ISI]** tempel `tabel_yaw_odom.md` (5 sampel /odom). Selisih yang diharapkan ≈ 0 (orde 1e-14°, hanya pembulatan floating point), karena `euler_from_quaternion` (sumbu 'sxyz') juga menghitung yaw sebagai atan2(R₂₁, R₁₁).

### 5.4 Tabel /odom vs /amcl_pose
**[ISI]** tempel `tabel_odom_vs_amcl.md` dan `ringkasan.txt`.

### 5.5 Plot lintasan dan analisis
**[ISI]** `lintasan_odom_amcl.png` dan `error_odom_amcl.png`.

Poin pembahasan (sesuaikan dengan data):
- `/odom` dihitung dengan dead-reckoning (integrasi kecepatan roda), sehingga errornya terakumulasi dan tidak pernah dikoreksi. Lintasannya mulus, tetapi bisa bergeser dari posisi sebenarnya (drift), terutama setelah banyak belokan, karena error yaw kecil berubah menjadi error posisi yang makin besar.
- `/amcl_pose` memakai particle filter yang mencocokkan scan dengan peta. Hasilnya tidak drift dalam jangka panjang, tetapi terlihat "patah-patah" karena AMCL hanya update setiap robot bergerak ±0,2 m atau berputar ±0,5 rad (`update_min_d/a`) dan berisi noise estimasi.
- Selisih kedua lintasan adalah koreksi map→odom yang diterbitkan AMCL.
- **Catatan simulasi:** cek `odometrySource` di `turtlebot3_burger.gazebo.xacro`. Jika bernilai `world`, odometri Gazebo diambil dari pose ground-truth sehingga drift-nya sangat kecil. Selisih yang terlihat lalu terutama berasal dari error inisialisasi pose AMCL dan noise estimasi AMCL, bukan drift odometri. Jelaskan hal ini secara jujur di laporan, karena pada robot nyata (slip roda, error diameter roda/wheelbase) drift odometri jauh lebih besar dan koreksi AMCL menjadi krusial.

---

## BAB 6 — Dokumentasi
- GitHub: **[ISI]** (README berisi instalasi dan cara menjalankan)
- Video YouTube (≤ 5 menit, Gazebo dan RViz berdampingan, satu misi penuh): **[ISI]**
- Rosbag (`mapping.bag`, `mission.bag`), tautan cloud: **[ISI]**

## Pernyataan Penggunaan AI
**[ISI sesuai kenyataan]** Contoh: "Kerangka kode node ROS, launch file, script analisis rosbag, dan draf struktur laporan disusun dengan bantuan Claude (Anthropic). Seluruh kode dijalankan, diuji, dan disesuaikan oleh penulis. Data, peta, rosbag, screenshot, dan analisis hasil berasal dari eksperimen penulis sendiri."
