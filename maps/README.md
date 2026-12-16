# Peta turtlebot3_house (Soal 3)

Peta dibuat dengan SLAM **gmapping** (`launch/mapping.launch`) di dunia Gazebo `turtlebot3_house`,
robot dikendalikan dengan teleop, lalu disimpan dengan `map_server/map_saver`.

| Parameter | Nilai |
|---|---|
| Berkas | `map.pgm` (occupancy grid), `map.yaml` (metadata) |
| Ukuran | 384 × 384 piksel |
| Resolusi | 0,05 m/piksel |
| Origin | (-10,0; -10,0; 0,0) |
| occupied_thresh / free_thresh | 0,65 / 0,196 |
| Durasi pemetaan | 22 menit 49 detik (rekaman `mapping.bag`) |

Peta ini dipakai oleh `map_server` dan AMCL pada `launch/eas.launch`.
