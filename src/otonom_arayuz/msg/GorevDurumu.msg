uint8 BEKLE=0
uint8 KALKIS=1
uint8 ARAMA=2
uint8 TAKIP=3
uint8 EVE_DONUS=4
uint8 INIS=5
uint8 ACIL=6

std_msgs/Header header
uint8 durum
string durum_adi
string son_gecis_nedeni
float32 hedef_mesafesi        # TAKIP'te araca yatay uzaklik (m), diger durumlarda NaN
bool odometri_saglikli
uint32 devriye_noktasi
