# Status misi patroli (diterbitkan oleh mission_manager)
Header header
string  state         # IDLE / NAVIGATING / REACHED / FAILED / DONE
int32   index         # indeks titik saat ini (0-based)
int32   total         # jumlah titik (termasuk HOME jika return_home)
string  point_name
float64 target_x
float64 target_y
float64 target_yaw    # [rad]
float64 elapsed       # detik sejak goal titik ini dikirim
