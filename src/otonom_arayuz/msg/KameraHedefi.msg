# iha-takip goruntu hattindan UDP ile gelen hedef mesajinin ROS karsiligi.
std_msgs/Header header
uint32 sira
int32 takip_no                # -1: hedef yok
bool gecerli
bool olculdu                  # false: bu kare icin ongoru
float32 azimut_hatasi         # rad, + saga
float32 elevasyon_hatasi      # rad, + yukari
float32 skor
uint32 hat_gecikmesi_us
bool kutu_var
float32 kutu_cx               # kare genisligine oranla 0..1
float32 kutu_cy
float32 kutu_w
float32 kutu_h
