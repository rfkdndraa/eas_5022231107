# Status rintangan terdekat dari /scan (dipublish oleh safety_monitor)
uint8 SAFE=0
uint8 WARNING=1
uint8 DANGER=2

Header header
bool valid             # false jika tidak ada pembacaan scan yang valid
float32 min_distance   # [m] jarak rintangan terdekat (360 derajat)
float32 angle          # [rad] sudut rintangan terdekat di frame base_scan, 0 = depan, + = kiri (CCW), rentang [-pi, pi]
float32 front_distance # [m] jarak terdekat di sektor depan (+-front_half_angle)
uint8 level            # SAFE / WARNING / DANGER, berdasarkan min_distance
