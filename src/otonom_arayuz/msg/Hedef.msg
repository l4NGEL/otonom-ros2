# odom cercevesinde bir hedef: sensorden gelen ham tespit ya da takipcinin kestirimi.
uint8 ADAY=0      # ham tespit ya da henuz onaylanmamis iz
uint8 ONAYLI=1    # iz onaylandi, son olcum yakin zamanda geldi
uint8 ONGORU=2    # olcum gelmiyor, konum modelden ongoruluyor

std_msgs/Header header
int32 takip_no                # ham tespitte -1
uint8 durum
geometry_msgs/Point konum
geometry_msgs/Vector3 hiz
float32 skor
float32 konum_belirsizligi    # m; ham tespitte sensor gurultusu, izde sqrt(Pxx + Pyy)
