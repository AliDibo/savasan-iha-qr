# config.py — Tüm görev parametreleri için tek doğruluk kaynağı.
# Ayarlanabilir her sabit burada yaşar. Diğer modüller config'den import eder.

import math

# Dalış geometrisi ayrı, BAĞIMLILIKSIZ bir modülde hesaplanır:
# dive_geometry.py. PX4, MAVSDK, OpenCV ya da Gazebo gerektirmez, bu yüzden
# olduğu gibi başka bir projeye kopyalanabilir. Ayrı durmasının nedeni bu.
import dive_geometry

# Bağlantı
#
# ⚠️ 2026-08-05'TE ÖLÇÜLDÜ: bu eskiden 14541'di ve PX4 SITL'e HİÇ
#    bağlanmadı. PX4 SITL (instance 0) onboard MAVLink'ini şöyle açar:
#        mavlink mode: Onboard, ... on udp port 14580 remote port 14540
#    Yani telemetriyi 14540'a GÖNDERİR, bu yüzden MAVSDK orayı DİNLEMELİDİR.
#    İki port da canlı bir SITL'e karşı, projenin kendi araçları yerine
#    doğrudan MAVSDK ile denendi:
#        udp://:14540 -> BAĞLANDI, telemetri aktı (rel_alt, lat okunabilir)
#        udp://:14541 -> connect() zaman aşımına uğradı, tek bir paket gelmedi
#    14541 ile main.py bağlantıyı sonsuza kadar beklerdi. Hata yok, log
#    satırı yok - yalnızca açılışı hiç geçemeyen bir program.
SYSTEM_ADDRESS = "udp://:14540"

# FSM Zamanlaması
LOOP_HZ = 20.0  # FSM tik hızı (Hz)

# Otomatik başlatma
AUTO_START = True

# Hedef koordinatları
#
# SİMÜLASYON HEDEFİ. gz dünyasındaki qr_pad'e karşılık gelir:
#   dünya   : qr_target.sdf, qr_pad @ (X=500 m doğu, Y=0)   [ENU: X=Doğu, Y=Kuzey]
#   orijin  : dünyanın kendi <spherical_coordinates> etiketi
#           47.397971057728974 / 8.546163739800146
#   -> 500 m doğu  =>  47.3979711 / 8.5527992
#
# ⚠️ İKİ FARKLI "HOME" ORİJİNİ VAR - BUNLARI KARIŞTIRMAK 50 m'YE MAL OLUR
#    (ölçüldü):
#
#     1) PX4'ün belgelenmiş varsayılanı   47.397742 / 8.545594
#        (PX4_HOME_LAT / PX4_HOME_LON; gz DIŞINDAKİ simülatörlere uygulanır)
#     2) gz DÜNYA DOSYASININ kendi <spherical_coordinates> etiketi
#        47.397971 / 8.546164   <- gz altında geçerli olan budur
#
#    Aralarında 49.9 m var. Önceki değer (47.3977420 / 8.5522294) (1)'e
#    500 m eklenerek türetilmişti, yani pedin 49.9 m GÜNEYBATISINDAKİ bir
#    noktayı gösteriyordu:
#        dünya orijininden config hedefine : 457.8 m @ 93.2 derece
#        dünya orijininden gerçek pede     : 500.0 m @ 90.0 derece
#    QR pedi 2 m x 2 m, yani 49.9 m'lik hata kenar uzunluğunun 25 KATI.
#    Uçak boş çimene daldı.
#
#    Düzeltme tests/test_target_coordinate.py ile kilitlendi: test dünya
#    SDF'ini okur ve iki sayıyı da yeniden türetir. Dünya kayarsa test
#    başarısız olur - ikisi sessizce birbirinden kopamaz.
#
# ⚠️ GERÇEK GÖREVDE bu değer sunucudan gelir (/api/qr_koordinati);
#    mission.target_lat_lon() yer istasyonundan gelen değeri tercih eder ve
#    bu değere geri düşer.
TARGET_LATITUDE_DEG = 47.3979711
TARGET_LONGITUDE_DEG = 8.5527992

# Loiter Hizalama
LOITER_EXIT_ANGLE_THRESHOLD_DEG = 5.0   # iyi tik sayılması için azami yön hatası
LOITER_EXIT_REQUIRED_COUNT = 5          # geçişten önceki ardışık iyi tik sayısı
MIN_GROUND_SPEED_M_S = 8.0              # hizalamayı doğrulamak için asgari hız

# TEKRAR DALIŞ İÇİN YENİDEN KONUMLANMA
# ⚠️ SORUN: pull-up ~50 m'de ve hedefin hemen yanında biter; HOLD orada tur
#    atar. Hedefin çevresinde dönerken yer izi hedefe hiç dönük olmaz (hedef
#    hep yandadır) -> hizalama hiç tamamlanmaz ve uçak sonsuza dek döner.
#    Tamamlansa bile 50 m'de yaklaşma hemen dalış mesafesine girer ve
#    irtifa yetersiz diye ABORT olur.
# ÇÖZÜM: align geldiğinde uçak hedefe ALIGN_MIN_START_DISTANCE_M'den yakınsa
#    ya da APPROACH_SAFE_ALTITUDE_M - ALIGN_ALT_TOLERANCE_M'nin altındaysa,
#    önce hedeften ALIGN_REPOSITION_DISTANCE_M uzağa (uçağın bulunduğu tarafa)
#    ve APPROACH_SAFE_ALTITUDE_M'ye gider, orada tur atarken hizalanır.
#    Kalkıştan sonraki ilk align'da (hedef ~500 m, 120 m) bu adım atlanır.
ALIGN_MIN_START_DISTANCE_M = 350.0
ALIGN_REPOSITION_DISTANCE_M = 500.0
ALIGN_ALT_TOLERANCE_M = 10.0

# Yaklaşma
APPROACH_GHOST_DISTANCE_M = 400.0       # hedefin arkasındaki hayalet waypoint mesafesi

# ⚠️ Bu GÖRELİ bir irtifadır (kalkış sahasının üstünde).
#    vehicle.goto_location_rel() onu MAVSDK sınırında AMSL'ye çevirir.
#    Eskiden AMSL bekleyen goto_location()'a doğrudan veriliyordu, bu yüzden
#    deniz seviyesinde olmayan her kalkış sahasında dalış hiç tetiklenmiyordu.
#
# ⚠️ DALIŞ GİRİŞ EŞİĞİNİN ÜSTÜNDE KALMALIDIR. İkisi de eskiden 100.0'dı ve
#    HİÇ PAY bırakmıyordu: approach_state dalışa yalnızca
#    rel_alt >= DIVE_MIN_ENTRY_ALTITUDE_M iken izin verir, yani uçak tetik
#    mesafesine 100 m'nin birkaç santim altında ulaşırsa dalış reddediliyor
#    ve görev ABORT'a düşüyordu. 20 m pay eklendi.
APPROACH_SAFE_ALTITUDE_M = 120.0

# Kalkış irtifası. ⚠️ Bu eskiden takeoff_state.py:30'da SABİT KODLANMIŞTI
# (`self._target_alt_m = 100`) ve config'de hiç yoktu. Buraya taşındı
# çünkü dalış zincirinin parçası: bu üç değer ancak birlikte okununca
# anlam taşır
#   TAKEOFF_ALTITUDE_M >= APPROACH_SAFE_ALTITUDE_M > DIVE_MIN_ENTRY_ALTITUDE_M
TAKEOFF_ALTITUDE_M = 120.0

# Dalış (Emniyet Açısından Kritik)
#
# ⚠️ DALIŞ AÇISI İKİ KISITIN KESİŞİMİDİR
#
#  1) ALT SINIR - QR PLAKALARI. Yarışma şartnamesi (s.17) kodun "düz uçuşta
#     okunamayacak şekilde dört tarafından 45 derece açılı, 3 m yüksekliğinde
#     plakalarla çevrili" olmasını şart koşar.
#     45 derecelik bir plakada üst kenar tam kendi yüksekliği kadar taşar, bu
#     yüzden kodun TAMAMINI görmek en az 45 derecelik bir aşağı bakış açısı
#     gerektirir. Şartname (s.18) ayrıca QR'ın sınırlarının TAMAMEN hedef alan
#     içinde olması gerektiğini söyler ve tolerans tanımlamaz - yani bir plaka
#     herhangi bir kısmını kapatırsa o uçuş hiç puan almaz.
#
#  2) TUTARLILIK - dalış açısı hedefe olan GÖRÜŞ HATTI açısına eşit olmalıdır.
#     Eşit olduklarında QR tüm dalış boyunca optik eksende sabit kalır (sabit
#     kerteriz). Eşit olmadıklarında QR kare boyunca kayar ve hedef alandan
#     çıkar.
#     tan(angle) = altitude / ground_distance
#
#     Eski değerler bu kuralı bozuyordu: 100 m irtifa ve 105 m mesafede görüş
#     hattı 43.6 derecedir, oysa komut edilen pitch 65'ti. Sentetik bir render
#     sonucu gösterdi: eski geometride TEK bir geçerli kare yok - aşağı bakış
#     açısı dalış boyunca 43.6'dan 16.5 dereceye DÜŞÜYOR ve plakalar kodu
#     baştan sona kapatıyor.
#
# 55 derece seçildi: plaka sınırının üzerinde 10 derece pay bırakır ve tetik
# mesafesini makul tutar.
#
# ⚠️ BU YORUM BİR KEZ BAYATLADI. Eskiden "(100/tan55 = 70 m)" diyordu,
#    çünkü o sırada APPROACH_SAFE_ALTITUDE_M 100'dü. Bu sabit sonradan
#    120'ye çıkarıldı (dalış eşiğinin üstünde 20 m pay bırakmak için) ve
#    buradaki örnek güncellenmedi. Doğru değer şuydu:
#        APPROACH_DIVE_ARM_DISTANCE_M = 120 / tan(55) = 84.02 m
#    İroni şu: bu yorum bloğunun tamamı iki sabitin sessizce birbirinden
#    kopmasını önlemek için var ve yorumun kendisi koptu. Aşağıda hesaplanmış
#    bir sayı yerine TÜRETMENİN bulunmasının nedeni bu.
DIVE_PITCH_DEG = -55.0                  # burun-aşağı pitch komutu (negatif = aşağı)
# Dalışta HİÇBİR katmanın (QR merkezleme, takip, GPS) aşamayacağı burun-aşağı
# sınırı (pozitif derece). dive_state her tikte son komutu buna kırpar.
DIVE_MAX_NOSE_DOWN_DEG = 55.0
DIVE_ROLL_DEG = 0.0
DIVE_THROTTLE = 0.0                     # 0.0 - 1.0

# ⚠️ 20.0 -> 30.0  (ÖLÇÜLDÜ, 2026-08-05)
#
#    Pull-up komutundan SONRA kaybedilen irtifa 5 uçuşta ölçüldü:
#        14.93 / 15.55 / 15.84 / 16.17 / 16.46 m   (ortalama 15.79, en kötü 16.46)
#    Yani pull-up'ı 20 m'de komut etmek uçağın dibini 2.87 ile 4.00 m
#    arasına düşürüyordu. Simülasyonda bu çakılmaz - ama simülasyonda rüzgâr,
#    sensör gürültüsü, arazi eğimi ve gerçek atalet yok. Üç metre pratikte
#    sıfır paydır.
#
#    30 m seçildi: ölçülen en kötü 16.46 m'lik kayba karşı yaklaşık 13.5 m
#    bırakır.
#
#    ⚠️ BİR BEDELİ VAR: okuma penceresi kısalır. QR ancak yaklaşık 40 m'den
#       itibaren okunabilir hale gelir ve alçalma hızı ~32 m/s:
#           tetik 20 m -> pencere 0.63 s (~13 kare @20 FPS), pay  ~3.5 m
#           tetik 26 m -> pencere 0.44 s (~9  kare),         pay  ~9.5 m
#           tetik 30 m -> pencere 0.31 s (~6  kare),         pay ~13.5 m
#       Şartname TEK geçerli kare istiyor, yani 6 hâlâ yeterli.
#
#    ⚠️ BU BİR TABANDIR, hedef değil. QRDIVE_PULLUP_ON_QR True olduğu için
#       uçak QR okunduğu anda zaten dalıştan çıkar; bu değer yalnızca QR hiç
#       okunmadığında devreye giren emniyet
#       tabanıdır.
DIVE_PULL_UP_ALTITUDE_M = 30.0          # PULL_UP'ın tetiklendiği AGL (yerden) irtifa
# DÜZELTME: 20.0 -> 6.0 ve zaman aşımı artık ABORT yerine PULL_UP'a gidiyor.
#    ~32 m/s'de 120 m'den 30 m tabanına dalış yaklaşık 3 s sürer ve yer 4
#    s'den daha yakındır. 20 s'lik bir sınır çarpmadan önce asla tetiklenemezdi,
#    yani hiçbir şeyi korumuyordu. 6 s nominal dalışın yaklaşık iki katı:
#    yalnızca irtifa tabanı tetiklenemediğinde (donmuş ya da yanlış irtifa)
#    devreye girer, ki tam da gerektiği an budur.
DIVE_MAX_DURATION_S = 6.0               # kesin zaman aşımı - dalış bunu aşarsa PULL UP

# DÜZELTME: dalış sırasında KONUM telemetrisinin (rel_alt_m'yi taşıyan) azami
#    yaşı. Pull-up tabanı rel_alt_m'yi bir eşikle karşılaştırır; konum akışı
#    takılırsa rel_alt_m son değerinde donar ve taban hiç tetiklenmez. Bundan
#    eskiyse -> hemen, kör olarak pull-up yap.
#    ~32 m/s'de bir saniye ~32 m irtifa demektir, bu yüzden yukarıdaki payları
#    yeniden türetmeden bunu artırmayın. Otopilot bağlantısının gerçek konum
#    akış hızına göre ayarlayın.
DIVE_MAX_POSITION_AGE_S = 1.0

# ⚠️ Şartname (s.18) dalışın pistin en az 100 m üstünde başlamasını şart
#    koşar ve asgari dalış giriş irtifasının sağlanmamasının görevi başarısız
#    kıldığını belirtir. Önceki değer 80.0'dı, bu da kuralı açıkça
#    çiğniyordu.
DIVE_MIN_ENTRY_ALTITUDE_M = 100.0

# QR plakalarının zorladığı asgari aşağı bakış açısı (şartname s.17).
QR_PLATE_MIN_LOOKDOWN_DEG = 45.0

# QR'ın okunabilir olmaya başladığı irtifa. ⚠️ TAHMİN DEĞİL - ölçüm: gerçek
# algılama kodundan geçirilen bir gz render'ı, irtifa adım adım düşürülerek.
# 60 m'de ve 50 m'de 0/4 okuma, 40 m'de 4/4.
# Bu SABİT KAMERALI bir testten gelir ve tetik mesafesi türetmesini besler;
# temkinli olmanın doğru yeri de orasıdır.
QR_DECODE_ALTITUDE_M = 40.0

# ⚠️ UÇUŞTA ölçülen İLK TESPİT irtifası - yukarıdakinden farklı bir
#    sayı.
#
#    2026-08-06'da yeniden ölçüldü, 5 uçuş, güncel doku ve kod, headless:
#        38.1 / 40.6 / 42.8 / 42.9 / 44.1 m   (ortalama 41.7, 5'i de QR'ı
#                                              hedef alan içinde okudu)
#    Buradaki önceki değer 41.7'ydi; daha önceki 5'li bir setin en kötüsü
#    (41.7 / 42.0 / 42.8 / 43.6 / 46.6). O uçuşlar önceki QR dokusunu
#    kullanıyordu ve iki set, her biri yalnızca 5 örnekle büyük ölçüde örtüşüyor;
#    yani bu bir gerilemenin KANITI DEĞİL - beşli tek bir setin
#    gösterebileceğinden daha geniş bir dağılım.
#
#    ⚠️ EN KÖTÜ GÖZLEMİ KULLANIN. Bu tahminin önceki bir sürümü EN İYİSİNİ
#       (46.6) kullanıp "~10 kare" sonucuna varmıştı, bu iyimserdi.
#       Aynı kurala göre şimdi gözlenen en kötü değer olan 38.1 buraya aittir:
#       ölçülmüş 38.1 karşısında 41.7'yi tutmak, aynı hatayı ters yönde
#       yapmak olurdu.
#
#    ⚠️ 21 UÇUŞTA YENİDEN ÖLÇÜLDÜ (2026-08-09) VE DEĞER KIPIRDAMADI.
#       Aynı build üzerindeki on altı uçuş daha ilk tespiti 38.1 ile 44.2 m
#       arasına koydu, medyan 41.5, standart sapma 1.81. Hiçbiri 38.1'in
#       altına inmedi. Yani beş örnekten seçilen değer dört kat fazla kanıta
#       dayandı - buradaki yararlı sonuç bu, yeni bir sayıdan daha yararlı:
#       temkinli seçim şans eseri değildi.
QR_FIRST_DETECT_ALTITUDE_M = 38.1

# ⚠️ DALIŞIN GERÇEKLEŞEN UÇUŞ YOLU AÇISI - komut edilen pitch değil.
#
#    Bu projede bu ikisini karıştırmak pahalıya patladı. Fark:
#      DIVE_PITCH_DEG = -55  -> burnun BAKTIĞI yer (komut edilen)
#      bu değer       =  45  -> uçağın gerçekte GİTTİĞİ yer (ölçülen)
#
#    Anlık yol açısı dalışın ortasında ~50 dereceye ulaşır, komut edilen
#    pitch'in 1.7 derece yakınına. Ama ORTALAMA 45'tir, çünkü dalışın başında
#    burun henüz aşağı inmemiştir: çok yer kat edilir, az irtifa kaybedilir.
#    Tetik mesafesini belirleyen bu ORTALAMADIR.
#
#    Bir uçuş kaydından elde edildi (2026-08-05): eski 84.02 m'lik tetikle
#    uçak 120 m'den 40 m'ye inerken 80.1 m yer kat etti
#    -> atan(80.0/80.1) = 45.0 derece.
DIVE_EFFECTIVE_PATH_ANGLE_DEG = 45.0

# ⚠️ TÜRETİLMİŞTİR - elle düzenlemeyin.
#
#    ESKİ TÜRETME YANLIŞTI:
#        ARM = APPROACH_SAFE_ALTITUDE_M / tan(DIVE_PITCH_DEG) = 120/tan(55) = 84 m
#    İki kusuru vardı:
#      1. GERÇEKLEŞEN yol açısının yerine KOMUT EDİLEN pitch'i kullandı.
#      2. Tespiti değil varışı hedefledi - sanki önemli olan kameranın
#         onu okuması gereken an değil, uçağın hedefe vardığı
#         anmış gibi.
#
#    SONUCU ÖLÇÜLDÜ: uçak hedefin üstüne 40 m irtifada yalnızca 3.9 m
#    kalmışken vardı, oysa bu irtifada kamera yeri 17.2 m ile 54.0 m önde
#    görür. Hedef, tam okunabilir olması gereken anda karenin alt kenarının
#    ALTINDAYDI.
#    4879 kare, sıfır QR tespiti.
#
#    DOĞRU TÜRETMENİN İKİ PARÇASI VAR:
#      d_bore : okuma irtifasında optik eksende olması için hedefin ne kadar
#               önde olması gerektiği = h_decode / tan(pitch)
#      d_dive : giriş irtifasından okuma irtifasına inerken kat edilen yer
#               = (h_entry - h_decode) / tan(path_angle)
#
#      ARM = d_dive + d_bore
#          = (120-40)/tan(45) + 40/tan(55)
#          = 80.1 + 28.0 = 108.1 m
#
#    Kontrol: yeni tetikle hedef 40 m irtifada 28.0 m uzaktadır ve kamera bu
#    irtifada 14.5-47.9 m önünü görür - hedef tam optik eksenin
#    üzerindedir.
#    ⚠️ ARİTMETİK BURADA DEĞİL - dive_geometry.py'de. O modül bağımsız ve
#       taşınabilir (hiç bağımlılığı yok), böylece başka projeler kopyalayabilir.
#       Formülü iki yerde tutmak tam olarak bu projenin tekrarlayan hatası
#       olurdu: tek bir sabitin iki kopyası, sessizce birbirinden
#       kopuyor.
_DIVE_PROFILE = dive_geometry.DiveProfile(
    entry_altitude_m=APPROACH_SAFE_ALTITUDE_M,
    decode_altitude_m=QR_DECODE_ALTITUDE_M,
    pitch_deg=abs(DIVE_PITCH_DEG),
    path_angle_deg=DIVE_EFFECTIVE_PATH_ANGLE_DEG,
)
APPROACH_DIVE_ARM_DISTANCE_M = dive_geometry.trigger_distance_m(_DIVE_PROFILE)

# ==========================================
# İRTİFAYA GÖRE DALIŞ TETİĞİ
# ==========================================
# ⚠️ ÖLÇÜLEN SORUN (2026-12-02, zxinkadded kopyası, sim): 108 m'lik tetik
#    120 m giriş için türetildi ama dalışlar pratikte HEP ~110 m'den başladı
#    (kalkış sonrası HOLD ~110 m'de kalıyor; log: entry_alt=109.8 / 110.7).
#    Yeniden konumlanma uçağı gerçekten 120 m'ye çıkarınca (entry 118.4 /
#    118.5) iki dalışta da QR kadrajın ALTINDA kaldı (63 m'de ey=+0.83, hedef
#    alan dışı) ve uçak hedefi geçti.
#    Sebep: uçak tasarım açılarına ulaşmıyor. Aynı iki dalışın 100..60 m
#    aralığında ölçülen: burun -47.3° (komut -55°), yol açısı 44.0 / 43.2°.
#    Dikey merkezleme burnu -62°'ye istedi, uçak ~-45°'nin altına inmedi.
#
# ÇÖZÜM: tetik dalış başladığı andaki GERÇEK irtifadan, ÖLÇÜLEN açılarla
#    hesaplanır; QR'ın TRIGGER_AIM_ALTITUDE_M'de burun ekseninde olması
#    hedeflenir (zxing ilk okumayı ~57-63 m'de yapıyor):
#        110 m -> 110.6 m (çalıştığı bilinen 108'e yakın)
#        118.5 m -> 119.6 m
#    ⚠️ Açılar YALNIZCA iki sim dalışından ölçüldü; dalış sayısı arttıkça
#       güncelleyin. Gerçek uçakta uçuş kaydından yeniden çıkarılmalı.
#    Kapatmak (eski sabit 108 m): APPROACH_ALTITUDE_AWARE_TRIGGER = False.
APPROACH_ALTITUDE_AWARE_TRIGGER: bool = True
# 2026-12-04 GÜNCELLEME: 3 sim dalışı (giriş 118.8 / 117.4 / 119.9 m, tetik
#    ~118 m) 60 m'ye indiğinde hedef hep 46-49 m'deydi -> yol açısı
#    atan(58/71) = 39 derece (43.5 değil). Burun 3. sn'de -49.5'e çıkıp sonra hız
#    arttıkça -43'e geri geliyor (komut -55..-62 olsa da). 60 m'de burun ~-44
#    iken hedef 60/tan(44) = 62 m'de olmalıydı, 47 m'deydi: QR kadrajın
#    altında kaldı (ey=+0.55..+0.99), yalnızca 56-50 m arasında hedef alanda
#    okundu. Yeni değerlerle 118 m'de tetik ~118 -> ~134 m (dalış ~16 m erken).
# 2026-12-04 (3): GPS pitch yönlendirmesi açıkken 2 sim dalışı (giriş 117.8 /
#    118.5 m, tetik ~145 m, 35/44 ile) ÇOK ERKENDİ: QR kadrajın ÜSTÜNDE kaldı.
#    los_err dalış boyunca -5..-7.5 (hedef burnun üstünde), QR hiç
#    görülmedi (biri 6 sn zaman aşımı). Yönlendirme açıkken burun çok
#    tekrarlanabilir şekilde -46.2'de oturuyor (komut -48..-50 olsa da) ve
#    girişten 60 m'ye efektif yol açısı atan(58.4/73) = 38.7 derece. 60 m'de
#    hedef 72 m'deydi; -46.2 burun için 57.5 m olmalıydı -> ~14 m geç tetik.
#    Yeni değerlerle 118.5 m'de tetik ~146 -> ~132 m.
#    ⚠️ Önceki 44/39 ayarı (GPS pitch yönlendirmesi YOKKEN, burun ~-41)
#       QR'ı altta kaçırıyordu; o veriler artık geçerli değil.
#
# 2026-12-06: OKUMA SAYISINI EN ÇOKLAYAN MEKANİK (burun sınırı 55 derece).
#    ⚠️ Yukarıdaki 12-04 ölçümlerinin bir kısmı FW_ARSP_SCALE_EN=1 iledir: PX4
#       hız arttıkça elevator'ı kısıyor, burun -49.6'dan -40'a kalkıyordu.
#       12-04 18:50'den beri sim'de FW_ARSP_SCALE_EN=0 (parameters.bson'da
#       kalıcı): burun komutun ~3 derece gerisinde SABİT durur. Gerçek uçakta
#       bu parametre ve burun takibi ayrıca doğrulanmalı.
#    OKUMA EŞİĞİ (15 dalışta ölçüldü): QR'ın perspektifle kısalan kenarı
#       ~45 px olunca okunuyor -> ilk okuma irtifası h ~ 89 * sin^2(görüş).
#       Görüş açısı 44 -> h=43 m, 55.5 -> h=61 m. Okuma sayısı
#       = 30 fps * (h_ilk - 35 m) / v_down: hedefe DİK bakmak her şeydir.
#    TASARIM: komut sabit -55 (sınır), GPS dikey yönlendirme kapalı (sınırla
#       ancak burnu kaldırabilir). Tetik, hedef 35 m'de burnun 8 derece ALTINDA
#       kalacak şekilde: görüş açısı dalış boyunca 55 -> 60'a dikleşir, QR
#       kadrajın alt yarısına doğru kayar ama hedef alanda kalır.
#    SONUÇ (sim, 3 dalış, giriş 118-120 m, tetik 105.8-106.7 m):
#       ilk okuma 59.8 / 61.0 / 63.3 m, geçerli okuma 30 / 29 / 32, hedef alan
#       dışı 0. ey +0.10..+0.45 (sınır 0.80) -> ~4 derece pay.
#       Önceki ayar (12-06 sabahı, tetik ~131 m): ilk okuma 42-44 m, 11-12 okuma.
#       Burun -51.9..-52.9, dalış yol açısı (giriş->35 m) ~44.
#    ⚠️ TRIGGER_AIM_BELOW_NOSE_DEG'i artırmak okumayı yükseltir ama payı
#       azaltır: 8 -> 10 ile dalış sonunda ey ~0.65 olur (pay ~2 derece, GPS
#       hatasına dar).
TRIGGER_ACHIEVED_PITCH_DEG: float = 52.0     # gerçekleşen burun açısı (komut -55)
TRIGGER_PATH_ANGLE_DEG: float = 44.0         # gerçekleşen yol açısı (pozitif)
TRIGGER_AIM_ALTITUDE_M: float = 35.0         # = QRDIVE_QR_CONTINUE_ALTITUDE_M
# Nişan irtifasında hedefin burnun ne kadar ALTINDA olacağı (derece).
TRIGGER_AIM_BELOW_NOSE_DEG: float = 8.0


def approach_arm_distance_m(rel_alt_m) -> float:
    """O anki irtifaya göre dalış tetik mesafesi (yer mesafesi, m).

    Geçersiz irtifada (None, NaN, hedef irtifanın altı) ya da özellik
    kapalıysa sabit APPROACH_DIVE_ARM_DISTANCE_M döner.
    """
    if not APPROACH_ALTITUDE_AWARE_TRIGGER:
        return APPROACH_DIVE_ARM_DISTANCE_M
    try:
        alt = float(rel_alt_m)
    except (TypeError, ValueError):
        return APPROACH_DIVE_ARM_DISTANCE_M
    if not (alt == alt) or alt <= TRIGGER_AIM_ALTITUDE_M:
        return APPROACH_DIVE_ARM_DISTANCE_M
    return dive_geometry.trigger_distance_m(dive_geometry.DiveProfile(
        entry_altitude_m=alt,
        decode_altitude_m=TRIGGER_AIM_ALTITUDE_M,
        pitch_deg=TRIGGER_ACHIEVED_PITCH_DEG + TRIGGER_AIM_BELOW_NOSE_DEG,
        path_angle_deg=TRIGGER_PATH_ANGLE_DEG,
    ))

# Pull-up
PULL_UP_PITCH_DEG = 25.0
PULL_UP_THROTTLE = 0.8
PULL_UP_SAFE_ALTITUDE_M = 50.0         # pull-up'ın tamamlandığı AGL (yerden) irtifa
# DÜZELTME: pull-up için üst sınır. Tek çıkışı eskiden irtifa testiydi, bu
#    yüzden donmuş bir irtifada hiç bitmiyordu. Bu süreden sonra RTL'e devret.
#    Bilerek cömert: ~20 m'den 50 m'ye normal bir toparlanma birkaç saniye
#    sürer.
PULL_UP_MAX_DURATION_S = 15.0

# Emniyet Sınırları
MAX_TELEMETRY_AGE_S = 1.0
MIN_REL_ALT_M = 5.0
MAX_GROUNDSPEED_M_S = 80.0

# WebSocket
WS_HOST = "0.0.0.0"
WS_PORT = 8765

# QR tarayıcı
QR_SHOW_WINDOW: bool = True
CAMERA_INDEX: int = 0

# ==========================================
# HEDEF ALAN (AV) VE QR TARAMA BÖLGESİ
# ==========================================
# Hedef alan şartnamede iki görev tipi için de aynı tanımlanır: sağ ve
# solda %25, üstte ve altta %10 boşluk.
#
#   -> x in [0.25, 0.75],  y in [0.10, 0.90]
# ⚠️ HUD eskiden bu kutuyu `w // 6` (= %16.7) olarak çiziyordu, yanındaki
#    yorum ise %25 diyordu. Gerçek hedef alandan geniş bir kutu, alanın
#    DIŞINDAKİ hedefleri içeride olarak bildirir.
AV_MARGIN_X: float = 0.25
AV_MARGIN_Y: float = 0.10

# QR taraması artık tüm kareyi küçültmek yerine hedef alanı KIRPIYOR.
#
# NEDEN: eski kod `w > 800` olduğunda kareyi yarıya indiriyordu. Bu pyzbar'ı
# hızlandırır ama QR'ın piksel boyutunu da yarıya indirir, bu da okuma
# menzilini kısaltır - 12 mm lens ve 2 m QR ile ölçüldü, kayıp yaklaşık %30
# (89 m -> 62 m). Kırpma aynı hızlanmayı sağlar ve HİÇ çözünürlük kaybettirmez:
# hedef alan zaten genişliğin %50'si ile yüksekliğin %80'i, yani piksellerin
# yaklaşık %40'ı.
QR_SCAN_ENABLED_ROI: bool = True

# Hedef alandan ne kadar geniş taranacağı (karenin kesri olarak).
# ⚠️ Şartname (s.18) kamikaze uçuşu için QR'ın sınırlarının TAMAMEN hedef
#    alan içinde olmasını şart koşar ve tolerans tanımlamaz. Tam hedef alana
#    kırpmak bir tuzak olurdu: kenardan taşan bir QR kırpılmış kalıntısından
#    yine okunur, kutusu hedef alan sınırıyla aynı hizada görünür ve aslında
#    DIŞARIDA olan bir QR içeride olarak bildirilir. Bu yüzden geniş tarıyor
#    ve ardından KATI bir içerme testi
#    uyguluyoruz.
QR_SCAN_AV_PAD: float = 0.08

# Kırpılan bölgenin isteğe bağlı ek küçültülmesi (1 = küçültme yok).
# Kırpma zaten yeterli hızlanmayı sağlıyor, bu yüzden varsayılan 1.
QR_SCAN_DOWNSCALE: int = 1


# ==========================================
# KAMİKAZE - DALIŞ SIRASINDA GÖRSEL QR ORTALAMA
# ==========================================
# Orijinal dalış tamamen KÖRDÜ: sabit bir DIVE_ROLL_DEG / DIVE_PITCH_DEG
# gönderiyor ve kamerayı hiç kullanmıyordu.

QRDIVE_QR_CENTERING: bool = True

# Normalize hata (ex, ey [-1,1] içinde) -> açı komutu kazançları.
QRDIVE_QR_ROLL_GAIN: float  = 12.0   # ex=1.0 (QR karenin kenarında) -> 12 derece roll
QRDIVE_QR_PITCH_GAIN: float = 8.0    # ey=1.0 -> 8 derece pitch değişimi

# ⚠️ Sınırlar BİLEREK DAR: dalış görevin en riskli evresidir. Ortalama
#    küçük bir düzeltmedir, bir manevra değil.
QRDIVE_QR_MAX_ROLL_DEG: float        = 15.0   # +-
QRDIVE_QR_MAX_PITCH_DELTA_DEG: float = 10.0   # +- DIVE_PITCH_DEG etrafında

# ⚠️ EMNİYET: bundan eski QR verisinden asla komut üretilmez. Bayat bir
#    konumla dalışı düzeltmek, hedefin ESKİDEN bulunduğu yere yönelmek
#    demektir. Veri bayatken dalış sabit (kör) bir duruşa geri
#    döner.
QRDIVE_QR_MAX_AGE_S: float = 0.5

# QR okunduktan sonra dalışı bitir ve PULL_UP'a geç.
QRDIVE_PULLUP_ON_QR: bool = True

# ==========================================
# QR OKUNDUKTAN SONRA NE KADAR DEVAM EDİLECEĞİ
# ==========================================
# ⚠️ ÖLÇÜLEN SORUN: ilk geçerli tespitte pull-up yapmak uçuş başına tam
#    olarak TEK okunabilir kare topluyordu. Her kareyi tam çözünürlükte okuyan
#    bağımsız bir sayaç (sim/tools/flight_video.py) 3687 karede 1 tespit buldu
#    ve o karede QR 70 piksel genişliğindeydi - ölçülen okuma eşiğinin tam
#    ÜZERİNDE (40 m / 70 px'te 4/4, 50 m'de 0/4). Tek kare şartı karşılar,
#    yani uçuş geçer - sıfır payla. O tek kareyi sıkıştırmaya, zamanlamaya ya
#    da rüzgâra kaybedersen uçuş hiç
#    puan almaz.
#
# ŞARTNAME NE DİYOR (s.20): doğrulama kamikaze paketinde bildirilen dalış
#    bitiş zamanını kullanır ve iki saniyelik bir pencereyi kontrol eder - bir
#    saniye önce ve bir saniye sonra. Bu penceredeki en az BİR karede QR'ın
#    sınırları tamamen hedef alan içinde görünmelidir.
#    Alçalma hızı ~32 m/s, yani bir saniye 32 METRE irtifa demektir.
#    Pencere +-1 s olduğu için, dalış bitişinin 32 m üstünden 32 m altına
#    kadar her kare pencerenin İÇİNDEDİR. QR yaklaşık 46 m'den okunabilir,
#    yani devam etmenin pencere açısından HİÇBİR maliyeti yok - saf kazanç.
#
# NEDEN SÜRE DEĞİL DE İRTİFA:
#    Bağlayıcı kısıt bir İRTİFADIR. Şartname (s.29) asgari ve azami uçuş
#    irtifalarının takımlara duyurulacağını söyler - yani HENÜZ
#    BİLİNMİYORLAR. Ayrıca (s.21) kamikaze uçuşu sırasında uçuş irtifa
#    sınırının altına inmenin izin verilen alanın dışına çıkmak sayıldığını
#    söyler. "0.3 s daha devam et"in irtifa maliyeti alçalma hızıyla değişir
#    (hızlı dalışta 12 m, yavaşta 8 m), oysa bir irtifa tabanı
#    DETERMİNİSTİKTİR - ve bilinmeyen bir sınıra karşı öngörülebilir olmak
#    tam da önemli olan şeydir.
#
# 35 m seçildi:
#    ~46 m'den okunabilir -> 11 m devam eden alçalma -> 11/32 = 0.34 s
#    -> ~10 geçerli kare (30 FPS), QR 70'ten ~86 px'e büyür
#    pull-up 35 m'de komut edilir, ölçülen irtifa kaybı 13-16 m -> dip ~20 m
#
# ⚠️ BU DIVE_PULL_UP_ALTITUDE_M'NİN (30) ÜSTÜNDE KALMALIDIR. Daha alçak
#    olsaydı önce taban tetiklenir ve bu ayar hiçbir şey yapmazdı - hem de
#    sessizce. tests/test_gps_guidance.py bu sıralamayı kilitler.
QRDIVE_QR_CONTINUE_ALTITUDE_M: float = 35.0

# ==========================================
# QR DEKODER (zxing-cpp) VE ÇOKLU OKUMA TEYİDİ
# ==========================================
# zxing-cpp küçük QR'larda (modül başına ~3 px) pyzbar'dan az toleranslı;
# hedef alan kırpıntısı bulunamazsa bu katsayıyla CUBIC büyütülüp yeniden
# okunur. 2.0 sentetik testte pyzbar'ın okuma eşiğini yakaladı (~12 ms/kare).
# 1.0 = büyütme yok (yalnızca ham, ~4 ms).
QR_DECODE_UPSCALE: float = 2.0

# Algılama işlemeye yetişemezse soket tamponunda biriken eski kareleri at,
# yalnızca EN TAZE kareyi işle. Kapalıyken QR konumu gecikmeli gelir.
PERCEPTION_LATEST_FRAME_ONLY: bool = True

# Teyit: aynı metin en az bu kadar okunursa ve hiç farklı metin okunmamışsa
# paket qr_confirmed=True taşır. ⚠️ Paketi ENGELLEMEZ: tek okuma da gönderilir;
# çelişkide en çok okunan (eşitlikte ilk okunan) metin gider.
QRDIVE_QR_CONFIRM_READS: int = 2

# ==========================================
# DÜZELTME TABANI
# ==========================================
# Bu irtifanın ALTINDA dalışta HİÇBİR düzeltme yapılmaz (QR merkezleme, takip,
# GPS): uçak DIVE_ROLL_DEG / DIVE_PITCH_DEG ile sabit dalar. Okuma ve paket
# etkilenmez. QRDIVE_QR_CONTINUE_ALTITUDE_M'nin (35) üstünde olmalı, yoksa
# hiçbir şey yapmaz.
QRDIVE_CORRECTION_MIN_ALT_M: float = 40.0

# ==========================================
# QR TAKİBİ (EKSTRA SİSTEM - qr_tracker.py)
# ==========================================
# Okunamayan karelerde QR'ın konumunu son okumadan optical flow ile taşır.
# YALNIZCA dümeni besler; okuma/paket kararlarına asla girmez.
QR_TRACK_ENABLED: bool = True
QR_TRACK_MIN_ALT_M: float = 40.0        # altında takip dümene girmez
QR_TRACK_MAX_AGE_S: float = 0.3         # son GERÇEK okumadan bu kadar sonra takip düşer
QR_TRACK_MIN_POINTS: int = 8            # daha az takip noktası -> düş
QR_TRACK_MIN_INLIER_RATIO: float = 0.6  # noktalar tek cisim gibi hareket etmiyorsa -> düş
QR_TRACK_MAX_SCALE_STEP: float = 1.3    # kareden kareye alan oranı sınırı
QR_TRACK_MAX_JUMP: float = 0.15         # kareden kareye merkez sıçraması (kare genişliğinin oranı)


# ==========================================
# DALIŞ SIRASINDA GPS TABANLI YANAL YÖNLENDİRME
# ==========================================
# ⚠️ ÖLÇÜLEN SORUN (2026-08-05): dalış hedefi 42.5 m ISKALADI.
#    En alçak noktasında uçak 47.3978195/8.5533166'daydı, QR pedi ise
#    47.3979711/8.5527992'de. Ped 2x2 m, yani ıskalama kenar uzunluğunun
#    21 KATIYDI. 4879 kare sıfır QR tespiti üretti, çünkü ped kareye hiç
#    girmedi - her kare çimendi.
#
# NEDEN: dalış SABİT BİR DURUŞ koruyordu (DIVE_PITCH_DEG, DIVE_ROLL_DEG=0).
#    Hedefe doğru yanal düzeltme yoktu. Daha önce eklenen görsel ortalama
#    (QRDIVE_QR_CENTERING) bunu düzeltir, ama ancak QR'ı GÖREBİLDİĞİNDE.
#    Tavuk-yumurta: QR'ı görmek isabetli olmayı gerektiriyordu, isabetli
#    olmak da QR'ı görmeyi.
#
# ÇÖZÜM: öncelik sırasıyla üç katman.
#    1) QR görünüyor   -> görsel ortalama (en hassas, hedefi görür)
#    2) QR yok         -> GPS yanal yönlendirme (kerteriz hatası -> roll)
#    3) telemetri yok  -> kör dalış (eski davranış)
QRDIVE_GPS_GUIDANCE: bool = True

# Kerteriz hatası (derece) -> roll komutu kazancı.
# Bir derecelik kerteriz hatası kaç derece roll üretmeli?
QRDIVE_GPS_ROLL_GAIN: float = 1.5

# ⚠️ Bu sınır görsel ortalamanınkinden (15) GENİŞ, ama yine de dar.
#    Neden geniş: GPS yönlendirme dalışın BAŞINDA devreye girer ve anlamlı bir
#    yanal hatayı hızla kapatmalıdır. 120 m'den 30 m'ye dalış yaklaşık 2.8 s
#    sürer; bu sürede 40 m'lik bir sapmayı kapatmak gerçek bir yanal ivme
#    gerektirir.
#    Neden yine de dar: dalış görevin en riskli evresidir ve aşırı yatış hem
#    kareyi döndürür hem de gövdeye yük bindirir.
QRDIVE_GPS_MAX_ROLL_DEG: float = 25.0

# ⚠️ Hedefe bundan daha yakınken kerteriz hesabı ANLAMINI
#    YİTİRİR: birkaç metre içinde küçük bir konum hatası kerterizi 180 derece
#    savurabilir ve uçağı son anda sert yatışa sokabilir. Bu mesafenin
#    altında roll komutu DONDURULUR.
QRDIVE_GPS_MIN_DISTANCE_M: float = 25.0

# ==========================================
# DALIŞTA GPS İLE DİKEY (PITCH) YÖNLENDİRME
# ==========================================
# ⚠️ ÖLÇÜLEN SORUN (2026-12-04, sim, giriş 119 m): uçak -55 komutuna rağmen
#    burnu -49.6'dan -40.5'e kaldırıyor (hız arttıkça), oysa hedefe görüş
#    açısı 44'ten 49 dereceye dikleşiyor. Fark ~9 dereceye açılınca QR
#    kadrajın altında kalıyor, ilk okuma ancak 47.6 m'de; merkezlemeye 40 m
#    düzeltme tabanına kadar 1 sn'den az kalıyordu.
#    Uçak komut edilenden DAHA DİK inemiyor ama daha yatık inebiliyor. Bu
#    yüzden tetik bilerek biraz ERKEN (TRIGGER_PATH_ANGLE_DEG) ve QR görünmeden
#    önce GPS'ten "QR kameranın neresinde olmalı" hesaplanıp burun buna göre
#    kaldırılır/indirilir:
#        hata = görüş_açısı - gerçek_burun_açısı   (+: hedef burnun altında)
#        pitch_cmd = DIVE_PITCH_DEG - hata * KAZANÇ
#    QR'daki ey ile aynı işaret ve aynı +-QRDIVE_QR_MAX_PITCH_DELTA_DEG bandı.
#    QR görününce görsel merkezleme devralır. Kapatmak: False.
# 2026-12-06: KAPALI. DIVE_MAX_NOSE_DOWN_DEG=55 sınırıyla yalnızca burnu
#    KALDIRABİLİR; bu da görüş açısını yatıklaştırıp okumayı alçaltır
#    (bkz. TRIGGER_AIM_BELOW_NOSE_DEG notu). Açılırsa tetik yeniden ölçülmeli.
QRDIVE_GPS_PITCH_GUIDANCE: bool = False
QRDIVE_GPS_PITCH_GAIN: float = 1.0   # 1 derece görüş hatası -> 1 derece pitch

# ==========================================
# TAKİP (PURSUIT) DURUMU AYARLARI
# ==========================================
#
# ⚠️ BU BLOK ESKİDEN İKİ KEZ TANIMLIYDI (temel koddan miras).
#    Python'da aynı ismi iki kez atamak SON atamanın kazanması demektir -
#    yani üstteki blok TAMAMEN ÖLÜYDÜ. Oradaki bir değeri ayarlayan kişi hiçbir
#    etki görmezdi ve hiçbir test bunu yakalamazdı, çünkü iki blok da
#    tamamen geçerli Python.
#
#      sabit                     ölü blok     geçerli
#      PURSUIT_THROTTLE           0.8            0.65
#      PURSUIT_BASE_PITCH_DEG    -5.0           +2.0    <- İŞARET DEĞİŞİYOR
#      PURSUIT_PITCH_GAIN         0.1            0.5     <- 5x
#      PURSUIT_MAX_ROLL_DEG      35.0           45.0
#      PURSUIT_MIN_PITCH_DEG    -20.0          -15.0
#      PURSUIT_MAX_PITCH_DEG     15.0           20.0
#
#    Silinen ÜSTTEKİ (ölü) bloktur; aşağıdaki değerler zaten uçan değerlerdi,
#    yani bu temizlik davranışı DEĞİŞTİRMEZ.
#    ⚠️ Ölü blok PURSUIT_MIN_ROLL_DEG'i tanımlamıyordu, ama
#       pursuit_state.py onu kullanıyor - yani yanlış bloğu silmek PURSUIT'i
#       bir AttributeError ile çökertirdi. Doğrulandı: ikisinden biri
#       silinmeden önce iki blok da okundu.

# --- Gaz ---
# 0.0 ile 1.0 arasında bir değer.
# Seyir gazı: sabit kanadı stall'a sokmadan hedefi yakalamaya yetecek kadar.
PURSUIT_THROTTLE = 0.65

# --- Roll ---
# Uçağın hedefe dönmek için ne kadar agresif yatış yaptığı.
# Kazanç = yaw hatası -> roll: yaw hatasının her derecesi için kaç derece roll?
# 1.0 iyi bir başlangıç noktası; dönüş ağırsa artırın, uçak salınım yapıyorsa
# azaltın.
PURSUIT_ROLL_GAIN = 1.0        # açı hatası çarpanı
PURSUIT_MIN_ROLL_DEG = -45.0   # sola azami yatış (derece)
PURSUIT_MAX_ROLL_DEG = 45.0    # sağa azami yatış (derece)

# --- Pitch ---
# İrtifayı korumak için kullanılan burun yukarı/aşağı sınırları.
# Kazanç = irtifa hatası -> pitch: her 10 m hata için kaç derece pitch?
# 0 yapmak irtifa takibini tamamen kapatır ve geriye yalnızca yanal
# bir yaklaşma kalır.
PURSUIT_BASE_PITCH_DEG = 2.0   # irtifa kaybetmeden düz uçuş için trim açısı
PURSUIT_PITCH_GAIN = 0.5       # irtifa hatası çarpanı (geride kalıyorsa biraz artırın)
PURSUIT_MIN_PITCH_DEG = -15.0  # en dik alçalma (fazla negatifse hız kontrolden çıkar)
PURSUIT_MAX_PITCH_DEG = 20.0   # en dik tırmanma (fazla pozitifse uçak stall olur)

# ==========================================
# QR OKUMA RAPORU (dalış sonu özeti)
# ==========================================
# Her dalışın sonunda kaç okuma olduğu, hangi metnin kaç kez okunduğu, hedef
# alan içinde mi dışında mı okunduğu ve (biliniyorsa) metnin DOĞRU olup
# olmadığı loglanır. Yalnızca rapordur: paket kararını ETKİLEMEZ.
#
# Beklenen metin: sim'de pedin metni bilinir ("dive_pad"); sim_start.sh bunu
# QRDIVE_EXPECTED_QR ile verir. Yarışmada QR her müsabakada yenilenir ve
# bilinmez -> boş bırakılır, rapor "doğruluk bilinmiyor" der.
import os as _os
QRDIVE_QR_EXPECTED_TEXT: str = _os.environ.get("QRDIVE_EXPECTED_QR", "")
# Boş değilse her dalışın özeti bu dosyaya JSON satırı olarak da eklenir.
QR_READ_REPORT_PATH: str = _os.environ.get("QRDIVE_QR_REPORT", "")
