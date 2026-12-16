# Status rintangan terdekat dari /scan (diterbitkan oleh safety_monitor)
Header header
float32 distance      # jarak rintangan terdekat [m]
float32 angle         # sudut rintangan terdekat terhadap depan robot [rad], CCW positif
float32 angle_deg     # sudut yang sama dalam derajat
string  sector        # FRONT / LEFT / RIGHT / BACK
uint8   level         # 0 = AMAN, 1 = WASPADA, 2 = BAHAYA

uint8 SAFE=0
uint8 WARNING=1
uint8 DANGER=2
