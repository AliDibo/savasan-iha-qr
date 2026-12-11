# savasan-iha-qr


Sabit kanat bir İHA'yı, yerdeki 2×2 m'lik bir QR hedefine otonom olarak
dalıp kodu okuyacak ve güvenle çıkacak şekilde yöneten uçuş görev yazılımı —
ve onu doğrulayan PX4 + Gazebo simülasyon ortamı.

**Buradaki her sayı bir ölçümden geldi ve ölçümün kendisi depoda duruyor.**
Yanlış çıkan sayılar sessizce düzeltilmedi; düzeltmesi yanına yazıldı.

*English documentation: **[README.en.md](README.en.md)***

## Hızlı başlangıç

```bash
git clone https://github.com/AliDibo/savasan-iha-qr.git
cd savasan-iha-qr
./kur.sh            # yalnızca ilk sefer: ~5 GB indirir, 30-60 dk sürer
```

Bitince **yeni bir terminal** aç:

| Terminal 1 | Terminal 2 |
|---|---|
| `k start` → `HAZIR` yazısını bekle | `k t` kalkış · `k a` dalış + QR okuma · `k exit` kapat |

| Bilgisayar | Durum |
|---|---|
| Linux (Ubuntu, Fedora, Arch, openSUSE…) | `./kur.sh` yeter. Her şey `qrsim` adlı Ubuntu 24.04 kutusuna (distrobox) kurulur |
| Windows | Önce PowerShell'de `wsl --install -d Ubuntu-24.04`; sonra Ubuntu penceresinde yukarıdakiler. Depoyu `/mnt/c` altına değil Linux ev klasörüne klonla |
| macOS | Desteklenmiyor |

En az 8 GB RAM, ~20 GB boş disk gerekir. Zayıf bilgisayarda: `k start --lite`.
Adım adım anlatım: **[KURULUM.md](KURULUM.md)** · Bütün komutlar: [docs/SIM_KULLANIM.md](docs/SIM_KULLANIM.md)

---

![Hedefe dalış](docs/dive.gif)

*Gerçek simülasyon uçuşu, kurgu yok. Hedef kadraja giriyor, uçak yaklaştıkça
merkeze doğru kayıyor ve okunuyor — 8 okunabilir kare, 7'si tamamen Hedef
Vuruş Alanı'nın içinde. Animasyon o yedincide bir an duruyor: 32 m/s'de
okunabilir pencerenin tamamı yarım saniye kadar sürüyor.*

---

**TEKNOFEST 2026 Savaşan İHA yarışmasının Kamikaze görevi için geliştirildi.**

Yarışmaya katılacak takımlar için not: aşağıdaki her sayı ölçümle bulundu ve
şartname maddeleriyle birlikte belgelendi. Özellikle **dalış tetik mesafesi
türetmesi** (`108 m` bölümü) ve **decode eşiği tablosu** doğrudan işinize
yarayabilir — ikisi de bizim baştan yanlış yaptığımız ve ölçerek düzelttiğimiz
şeyler.

Şartname atıfları V1.3 / 11.04.2026 sürümüne göredir.

> **Bu deponun ayırt edici yanı ölçüm.** Her karar bir sayıya dayanıyor ve o
> sayının nereden geldiği kodun içinde yazılı. Aşağıdaki hataların çoğu
> *sessizdi*: program çalışıyor, hata vermiyor, görev başarısız oluyordu.

---

## Mimari

Üç bağımsız süreç, aralarında kuyruklarla haberleşiyor:

| Süreç | Dosya | İşi |
|---|---|---|
| **Communication** | `processes/ground_communication.py` | Yer istasyonuyla WebSocket; komut alır, durum yayınlar |
| **Perception** | `processes/perception.py` | Kamera karesinden QR tespiti, 4 köşe çıkarımı, AV içi/dışı kararı |
| **Mission Controller** | `processes/mission_controller.py` | 20 Hz'de koşan sonlu durum makinesi (FSM) |

Görev zinciri:

```
IDLE ──(komut: takeoff)──► TAKEOFF ──otomatik──► HOLD ──(komut: align)──► LOITER_ALIGN
                                                                              │
                                                                          otomatik
                                                                              ▼
        HOLD ◄──otomatik── PULL_UP ◄──otomatik── DIVE ◄──otomatik── APPROACH
```

Dışarıdan yalnızca iki komut gerekiyor (`takeoff`, `align`); gerisi otonom.

---

## Dalış geometrisi — işin özü

Kamera burunda ve **gövde ekseniyle paralel** (şartname s.10 böyle istiyor).
Yani aşağı değil, **burnun baktığı yere** bakıyor. Bu tek kısıt her şeyi
belirliyor.

**QR'ın dört tarafı 45° eğimli, 3 m plakalarla çevrili** — düz uçuşta
okunmasın diye. QR'ın *tamamını* görmek için en az 45° dik açıyla bakmak
gerekiyor. 55° dalış seçildi (plaka sınırına 10° pay).

### Dalış tetik mesafesi neden 108 m

İlk türetme `120 / tan(55°) = 84 m` idi ve **yanlıştı**. İki sebepten:

1. **Komut edilen pitch, gerçekleşen yol açısı değildir.** Sabit kanatta
   kanat taşıma üretmeye devam eder; uçak burnunun gösterdiğinden daha yatık
   bir yol izler. Uçuş kaydından geri çözüldü: 120 m'den 40 m'ye inerken
   80 m düşüp **80.1 m yatay yol** alınmış → gerçekleşen yol açısı **45°**.
2. Formül uçağın hedefe **vardığı** anı hesaplıyordu. Oysa hedefin, uçak
   decode irtifasındayken kameranın **önünde** olması gerekiyor.

Doğru türetme iki parçalı:

```
d_bore = decode_irtifası / tan(pitch)             = 40 / tan(55°) = 28.0 m
d_dive = (giriş − decode) / tan(gerçek_yol_açısı) = 80 / tan(45°) = 80.1 m
TETİK  = 108.0 m
```

Sonuç — hedef dalış boyunca **kesintisiz kadrajda**:

| İrtifa | Kalan yatay | Görüş hattı | Kadrajda |
|---|---|---|---|
| 120 m | 108.0 m | 48.0° | ✅ |
| 80 m | 68.0 m | 49.6° | ✅ |
| **40 m** | **28.0 m** | **55.0°** | ✅ tam merkez |
| 30 m | 18.0 m | 59.0° | ✅ |

Yanlış tetikle uçak 40 m'de hedefe 3.9 m kala varıyordu; kamera ise
önündeki 17.2–54.0 m'yi gördüğü için hedef kadrajın altında kalıyordu.
**4879 karede 0 tespit.** Düzeltmeden sonra QR ilk kez okundu.

---

## QR'ın dört köşesi

<img src="docs/hud_rotated_45deg.png" width="560" alt="45 derece dönmüş hedefte HUD">

Dekoder (eskiden `pyzbar`, artık zxing-cpp) bir QR bulduğunda iki şey döndürür: `rect` (eksen hizalı
sınırlayıcı kutu) ve `polygon` (gerçek dört köşe). Taban kod `polygon`'u
atıyordu. Yukarıdaki görselde ince gri dikdörtgen eski çizim, yeşil dörtgen
gerçek hedef sınırı.

Eğik bakışta QR karede kare değil, **eğik bir dörtgen** görünür. Kutuya
sıkıştırmanın maliyeti ölçüldü:

| | Kutunun şişmesi |
|---|---|
| Eksen hizalı | 1.00× |
| Dalış perspektifi, dönmesiz | 1.02× |
| 15° dönme | 1.50× |
| 30° dönme | 1.87× |
| **45° dönme** | **2.00×** |

Şişmeyi yapan **dönme**, perspektif değil: 55°'lik bakış açısı tek başına
%2'ye mal oluyor, 45°'lik dönme ise alanı ikiye katlıyor.

> **Bu tablo burada doğruydu, `README.en.md`'de yanlıştı.** İngilizce sürüm bir
> ara "tam karşıdan 1.11×, 30° dönme 1.86×" diyordu; ikisi de yeniden
> üretilemiyor. `tests/test_corners.py` bu sahneleri çizip oranları her
> koşumda basıyor ve 1.00× ile 1.87× veriyor. Tek ölçümün iki kopyası
> ayrışmış — bu deponun en çok tekrarlanan hatası, ve önemli sayıların
> düzyazıya yazılmak yerine kodda türetilmesinin sebebi.

> **Bir iddia ölçüldü ve yanlış çıktı.** "Kutu QR'dan 2 kat büyük olduğu için
> geçerli bir vuruş *AV dışında* sanılabilir" denmişti. Yanlış: Hedef Vuruş
> Alanı **eksen hizalı bir dikdörtgen**, ve bir dörtgenin böyle bir
> dikdörtgenin içinde olması ⟺ dört köşesinin de içinde olması ⟺ köşelerin
> min/max'ının içinde olması — ki o da **kutunun kendisi**. İki test özdeş.
> 41 konum/açı denendi, **sıfır ayrışma**.
>
> Dört köşenin gerçek değeri başka yerde: **perspektif-doğru merkez**
> (köşegen kesişimi, kutu ortası değil), **`solvePnP` ile menzil/poz**, ve HUD.

Merkez farkı da ölçüldü: perspektifsiz 0.0 px · gerçekçi dalış **2.8 px** ·
agresif açı 9.2 px. 2.8 px = 0.075° = 30 m'den yerde 4 cm.

---

## Ölçümler

**QR decode eşiği** (gz render'ı + gerçek algı kodu, V1 doku, 55° bakış,
51.28° HFOV, 1920×1080). Tek komutla yeniden üretilir:

```bash
bash sim/tools/measure_alt.sh
```

| İrtifa | Eğik menzil | Ölçülen px | Decode |
|---|---|---|---|
| 60 m | 73.2 m | — | 0/4 |
| 50 m | 61.0 m | — | 0/4 |
| **40 m** | 48.8 m | **70** | **4/4** ← eşik |
| 30 m | 36.6 m | 93 | 4/4 |
| 25 m | 30.5 m | 112 | 4/4 |
| 20 m | 24.4 m | 140 | 4/4 |

Düzenek, bu irtifalara yerleştirilmiş ve her biri pad'e dalışın kendi bakış
açısıyla nişanlanmış **altı sabit kamera** — kendi dünyasında
(`sim/worlds/qr_measure.sdf`). Uçak yok: kameralar hareket etmediği için bu
ölçüm yalnızca render'ı ve algı kodunu ölçer, uçuşun dağılımını değil.

**Pull-up irtifa kaybı** (5 koşum): 14.93 / 15.55 / 15.84 / 16.17 / 16.46 m.
Bu yüzden pull-up tabanı 20 m'den **30 m**'ye çıkarıldı — 20 m'de uçak
2.87–4.00 m'ye kadar iniyordu, ki simülasyonda çarpmasa da gerçekte sıfır
paydır.

**Uçtan uca sonuç** (kamera zinciri açık, **21 koşum**): QR **38.1–44.2 m**
arasında okundu, ortanca 41.5 m, standart sapma 1.81 m. **21/21 başarı** —
her koşumda en az bir çözülmüş kare AV'nin tamamen içinde.

Bu iş beş koşumla başladı; beş koşum bir saçılmanın *var olduğunu* gösterir
ama biçimi hakkında bir şey söyleyemez. Aynı yapı üzerinde on altı koşum daha
yapıldı. Ne değişti, ne değişmedi:

| | 5 koşum | 21 koşum |
|---|---|---|
| İlk tespit | 38.1 – 44.1 m | 38.1 – **44.2** m |
| Ortanca | — | **41.5 m** |
| Standart sapma | — | **1.81 m** |
| Başarı | 5/5 | **21/21** |

**Hiçbiri 38.1 m'nin altına inmedi.** O değer, elde yalnızca beş koşum varken
`config.QR_FIRST_DETECT_ALTITUDE_M` için seçilmişti; on altı koşum daha onu
yerinden oynatamadı. Raporlanmaya değer sonuç sabitin *değişmemesi*: beş
örnekle yapılmış ihtiyatlı bir seçim, dört katı kanıta dayandı.

> **21/21, "%100 başarı" demek değildir ve öyle aktarılmamalı.** *n* denemede
> sıfır başarısızlık varsa üçler kuralı, başarısızlık oranının %95 üst sınırını
> kabaca 3/*n* verir — burada yaklaşık **%14**. 21 koşumun kazandırdığı şey
> dağılımın kullanılabilir bir resmi; güvenilirlik rakamı için bambaşka bir
> büyüklükte uçuş gerekir, ve onun yeri simülasyon değildir.

---

## QR okunduktan sonra devam

İlk geçerli tespitte hemen çıkılınca uçuş boyunca **yalnızca 1** çözülebilir
kare toplanıyordu — ve o karede QR 70 px, yani decode eşiğinin tam üstü.
Şartname tek kare istiyor, ama sıfır marjla çalışmak sahada kırılgan.

Şartname s.20: değerlendirme penceresi **dalış bitişinin ±1 saniyesi**.
Alçalma ~32 m/s → **1 saniye = 32 metre irtifa**. Yani çözülebilen tüm
kareler zaten pencerenin içinde; devam etmenin maliyeti yok.

`QRDIVE_QR_CONTINUE_ALTITUDE_M = 35.0` — zamana değil **irtifaya** bağlı,
çünkü bağlayıcı kısıt bir irtifa (minimum uçuş irtifası) ve zaman komutunun
irtifa maliyeti hıza göre değişir.

| | Önce | Sonra |
|---|---|---|
| Geçerli kare | 1 | **5 – 11** |
| En düşük irtifa | ~29.7 m | 19.05 / 19.08 m |

Burada bir ara "12" yazıyordu; o tek bir iyi uçuştu. 21 koşumda sayı
**5 ile 11 arasında, ortanca 8**. En kötü koşum bile gerekenin beş katını
topladı — kurulabilecek dürüst iddia bu, en iyisi değil.

---

## zxing geçişi, takip ve çoklu okuma teyidi

Bu kopyada QR okuyucu **pyzbar yerine zxing-cpp** (`qr_decoder.py`).

### Neden: sorun okuma mesafesi değil, gecikmeydi

Sentetik kıyas: 1080p kare, sim QR dokusu çimen zeminde; dönüş, perspektif,
bulanıklık, gürültü ve JPEG kaybı eklendi. Süreler bir Windows dizüstünde
ölçüldü, Xavier'in CPU'sunda daha yavaş olur.

| | Okumaya başladığı QR genişliği | Kare başına süre |
|---|---|---|
| pyzbar | ~60–70 px | ~78 ms |
| zxing-cpp, ham | ~100 px | ~6 ms |
| zxing-cpp + 2× cubic büyütme (**kullanılan**) | ~60–70 px | ~12 ms |

- zxing ham hâliyle küçük QR'da pyzbar'dan **daha kötü**. Büyütme bu farkı
  kapatıyor, ama sentetik testte pyzbar'ı geçmedi. Okuma mesafesi daha çok QR'ın
  piksel boyutuyla sınırlı.
- Asıl kazanç hız. pyzbar her kareye yetişemiyordu. Kareler soket tamponunda
  birikiyor ve dalış kontrolcüsüne giden QR konumu gecikmeli geliyordu.
  Gecikmeli hatayla merkezlemek salınım üretir. Artık
  (`PERCEPTION_LATEST_FRAME_ONLY`) tamponda bekleyen eski kareler atlanıyor ve
  her zaman en taze kare işleniyor.

### Takip (ekstra sistem, `qr_tracker.py`)

Okunamayan karelerde QR'ın konumu, son okumadan itibaren optical flow ile
taşınır. Takip metni okumaz; **yalnızca dümeni besler**. Okuma sayısı,
`in_av` ve kamikaze paketi kararları yalnızca gerçek okumalardan gelir.
Mesajda `decoded=False` taşır ve HUD'da camgöbeği "TRACKING" olarak çizilir.

Aşağıdaki durumlardan biri olursa takip düşer ve uçak eski davranışa (GPS
yönlendirmesi) döner:

- Son gerçek okumadan bu yana `QR_TRACK_MAX_AGE_S` (0,3 s) geçmişse,
- Takip noktası `QR_TRACK_MIN_POINTS` değerinden azsa,
- RANSAC iç nokta oranı `QR_TRACK_MIN_INLIER_RATIO` değerinin altındaysa
  (noktalar tek cisim gibi hareket etmiyorsa),
- Kareden kareye alan değişimi `QR_TRACK_MAX_SCALE_STEP` sınırını aşarsa,
- Merkez `QR_TRACK_MAX_JUMP` sınırından fazla sıçrarsa,
- Dörtgen dışbükey değilse.

Takip aktifken önce yalnızca QR'ın çevresindeki küçük pencerede okuma denenir.
Sentetik testte takipli kare ~8–10 ms, okunan kare ~18 ms sürdü (HUD dahil).
Tamamen kapatmak için `QR_TRACK_ENABLED = False`.

### 40 m düzeltme tabanı

`QRDIVE_CORRECTION_MIN_ALT_M = 40`: bu irtifanın altında **hiçbir düzeltme
yapılmaz** (QR merkezleme, takip ya da GPS). Uçak `DIVE_ROLL_DEG` /
`DIVE_PITCH_DEG` ile sabit dalar. Okuma ve paket bundan etkilenmez; okumalar
35 m'ye kadar toplanmaya devam eder. Takibin kendi tabanı da
`QR_TRACK_MIN_ALT_M = 40`.

### Çoklu okuma teyidi

Dalış boyunca hedef alan içindeki her gerçek okuma sayılır (`mission.qr_reads`).
Böylece bir FSM tikinde gelen birden çok okuma kaybolmaz.

- Pakete giden metin en çok okunan metindir; eşitlikte ilk okunan seçilir.
- **Tek okuma da gönderilir.** Teyit yalnızca ek bir önlemdir.
- Pakette ayrıca `qr_votes` (metin → sayı) ve `qr_confirmed` bulunur.
  `qr_confirmed`, aynı metin en az `QRDIVE_QR_CONFIRM_READS` (2) kez okunmuş
  ve hiç farklı metin okunmamışsa True olur.
- Farklı metin okunursa log'a `QR CONFLICT` yazılır.

Testler: `tests/test_zxing_tracker.py`.

---

## Taşınabilir modüller

İki dosya hiçbir şeye bağımlı değil (yalnızca standart kütüphane) ve olduğu
gibi başka bir projeye kopyalanabilir:

**`dive_geometry.py`** — yukarıdaki türetmenin çağrılabilir hâli. Lens ve
sensörden ya da FOV ve en-boy oranından kamera geometrisi; tetik mesafesi;
görüş hattı; yerdeki iz düşümü; görünür irtifa bandı; tespit penceresi.
İçinde `effective_path_angle_deg()` de var — uçuş kaydından *gerçekleşen* yol
açısını geri çözer, ki o sayıyı elde etmenin dürüst yolu budur.

**`server_time.py`** — bir görev sunucusu için saat farkı takibi ve zaman
damgası biçimleme. Tasarım kuralı şu: fark bir kez bile kurulmamışsa zaman
damgası üretmeyi **reddeder**, yerel saate düşmez. Sessizce yerel saate düşen
bir eksiklik tamamen normal görünür, her tip kontrolünden geçer ve kaydın
tamamını geçersiz kılar.

```bash
python3 dive_geometry.py     # calisir demo, yukaridaki tabloyu basar
python3 server_time.py
```

Bağımsızlıkları iddia değil, test edilmiş: `tests/test_dive_geometry.py`
modülü **ayrı bir süreçte** yükleyip hiçbir proje modülünü ya da ağır
bağımlılığı içeri almadığını doğruluyor, ve CI aynı iki dosyayı temiz bir
makinede çalıştırıyor.

---

## Simülasyon

> Başlatma, komut gönderme (`k t` / `k a`) ve durdurma:
> **[docs/SIM_KULLANIM.md](docs/SIM_KULLANIM.md)**.

Kurulum: [Hızlı başlangıç](#hızlı-başlangıç).

`gz_bridge` bu PX4 sürümünde Gazebo'yu **kendisi başlatmaz** — gz'yi ayrı
başlatıp `PX4_GZ_STANDALONE=1` ile px4'ü çalıştırmak gerekiyor. Gözle
izlemek için:

```bash
k start     # 1. terminal: log
k t         # 2. terminal: takeoff
```

### Araçlar

| | Ne yapar |
|---|---|
| `sim/camera.yaml` | **Kameranın kendisi.** Elle yazılır, geri kalan her şey bundan türetilir |
| `sim/tools/cam_params.py` | O YAML'ı okur; `--write-model` ile gz modelini yeniden üretir |
| `sim/tools/flight_video.py` | Uçuşu MP4'e alır + **her karede tam çözünürlükte** decode raporu |
| `sim/tools/altitude_limit.py` | "X metrenin altında kesintisiz kaç saniye kalındı" |
| `sim/tools/measure_alt.sh` | Yukarıdaki decode eşiği tablosu için **tek komut** |
| `sim/tools/measure_alt.py` | İrtifaya göre decode eşiği (düzeneği dünyadan okur) |
| `sim/tools/hud_preview.py` | Sentetik eğik hedefler üretip overlay'i sınar |
| `sim/tools/make_gif.py` | Kayıttan dalış anını GIF olarak keser |
| `sim/tools/build_world.py` | Dünya üretici (XML ağacıyla — regex ile **değil**); `--measure` kamera düzeneğini kurar |

### Kamera

**DFM 37UR0234-ML** · onsemi AR0234CS · 1/2.6" · 1920×1200 · 3.0 µm · 6 mm lens

```
HFOV = 2·arctan(5.76 / (2·6)) = 51.28°     VFOV = 30.22°
```

Sensör 1920×1200 = **16:10**, ama şartname yalnızca 4:3 / 5:4 / 16:9'a izin
veriyor → 1920×1080'e kırpmak **zorunlu**.

**Başka bir kamera kullanmak için tek dosya düzenlenir.** `sim/camera.yaml`
sensör genişliği, odak uzaklığı ve çözünürlüğü tutuyor — bilmiyorsan doğrudan
`hfov_deg` de yazabilirsin — ve Gazebo modeli ondan üretiliyor:

```bash
python3 sim/tools/cam_params.py --write-model
```

Parametreler eskiden Gazebo modelinin içinde duruyordu; simülasyonu
çalıştırmayan biri için yanlış biçimdi: elinde lens ve datasheet var, SDF
değil. YAML yoksa araçlar üretilmiş modele düşer ve bunu **söyler**; ikisi de
yoksa varsayılan uydurmak yerine çalışmayı reddederler — yanlış bir HFOV
tetik mesafesine, decode tablosuna ve ölçüm düzeneğine aynı anda sızar ve
hiçbir şey fark etmez.

---

## Testler

```bash
python3 -m pytest tests/ -q     # 59 fonksiyon / 211 alt-kontrol
```

Testlerin çoğu **gerçek bir hatadan sonra** yazıldı ve o hatanın nasıl
oluştuğu testin başında anlatılıyor:

- `test_target_coordinate.py` — hedef koordinatı sayıları elle yazmıyor,
  **dünya SDF'inden yeniden türetiyor**. Hedef bir ara pad'in 49.9 m
  güneybatısını gösteriyordu (iki farklı "home" karıştırılmıştı).
- `test_state_construction.py` — her FSM durumunu **kuruyor**. `takeoff_state.py`
  bir ara `import config` içermiyordu; uçak hiçbir koşulda kalkamıyordu ve
  bu yalnızca bir *uyarı* olarak loglanıyordu. Eskiden yalnızca komut
  tablosunu geziyordu — 9 durumun 6'sı — ve dalış zincirinin tamamı dışarıda
  kalıyordu; artık paketin kendisini geziyor.
- `test_approach_state.py` — dalışa **ne zaman** geçileceğine karar veren
  durum. Buradaki tek "hatadan sonra değil, ölçümden sonra" yazılmış test:
  kapsam ölçümü `approach_state.py`'ı %0'da gösterdi, test paketi onu hiç
  import etmiyordu. Sabiti kendine tekrarlatmak yerine, `DIVE`'a geçişin
  gerçekte hangi mesafede olduğunu ikili aramayla bulup config değeriyle
  karşılaştırıyor.
- `test_pull_up_state.py` — toparlanma. `update()` hiçbir testte çalışmamıştı
  ve iki arıza biçimi sessiz: pitch'te bir işaret hatası, adı hâlâ `PULL_UP`
  olan ve hâlâ "tırmanıyor" diye loglayan bir durumu yere çakar; bir tick'i
  atlamak da MAVSDK'yı toparlanmanın ortasında offboard'dan düşürür.
- `test_no_telemetry.py` — telemetri hiç gelmezse ne oluyor, ve *Bilinen
  açıklar*'daki kapalı emniyet denetleyicisi için bir tripwire.
- `test_gps_guidance.py` — dalıştaki yanal düzeltmenin **işaret yönünü**
  kilitler. Yanlış yöne yatan bir düzeltme sapmayı kapatmaz, büyütür.

> `check()` fonksiyonu bir ara `assert` etmiyordu — ekranda `FAIL` yazan
> kontrol varken pytest yeşil kalıyordu. Düzeltildi.

---

## Bilinen açıklar

**Emniyet denetleyicisi hiç çalışmıyor.** `safety.py` yazılmış, sınıfı
kurulmuş, sonra atlanmış: `processes/mission_controller.py` çağrıyı
`if False:` içine almış. Dolayısıyla uyguladığı üç kontrol — telemetri
bayatlığı (>1 sn), minimum bağıl irtifa (5 m) ve maksimum yer hızı
(80 m/s) — hiçbir uçuşun hiçbir tick'inde değerlendirilmiyor. Taban
sürümden geliyor ve hiç geri açılmamış.

Nedenini net yazmak gerekiyor, çünkü "unutulmuş" teşhisi yanlış ve yanlış
düzeltmeye götürür. Gerçek denetleyiciye karşı ölçüldü:

| bağıl irtifa | sonuç |
|---|---|
| 0.0 m — yerde | **ABORT** — "Altitude too low: 0.0m < min 5.0m" |
| 2.0 m — tırmanışın ilk saniyeleri | **ABORT** |
| 5.1 m ve üstü | geçer |

Görev denetleyicisi emniyet geçişinden yalnızca `IDLE` ve `ABORT`
durumlarını muaf tutuyor. Yani kontrol olduğu gibi açılırsa görev **her
kalkışta** abort eder. `if False:` taşıyıcı bir satır. Gerçekten devreye
almak, irtifa kontrolüne "yerde olmak" ve "tırmanışta olmak" kavramlarını
öğretmek demek — tek satır silmek değil.

Bunun listenin başında durmasının sebebi: `telemetry.py` kendi
varsayılanlarını *"emniyet denetleyicisi hiç güncellenmemiş bir
TelemetryData'yı reddetsin diye güvenli/geçersiz değerler"* diye
belgeliyor. Bu cümle, üç dosya ötede kapatılmış bir savunmayı anlatıyor.
Bugün depoda ona bel bağlayan bir şey yok — ve `tests/test_no_telemetry.py`
artık açığın iki yarısını da ölçüyor: denetleyici çalışsaydı ne derdi (her
kalkışta abort ettirecek olan irtifa reddi dahil), ve tick döngüsünde onu
okuyan bir şey olmadığı. Yani biri onu açtığında pistte değil, nedenini
anlatan bir testte düşer.

- **Sunucu saati bağlı değil** (`SERVER_TIME_OFFSET_S = 0`). Şartname s.13:
  *"sunucu saati yazmayan ya da farklı bir saat yazan görüntüler
  değerlendirilmeyecektir"* → üretilen kayıtlar hakem için geçersiz.
- **Minimum uçuş irtifası henüz açıklanmadı** (şartname s.29). Dalış için
  ölçülen süreler eleme eşiğinin (10 sn) çok altında, ama pull-up sonrası
  seyir irtifası 50 m — limit bunun üstünde çıkarsa gözden geçirilmeli.
- `LockEvaluator` (Savaşan görevi) ve NFZ kaçınma bu depoda yok.
- AV yüzdeleri (%25 yatay / %10 dikey) şartname **metninde geçmiyor**,
  yalnızca şekillerde; değer şeklin görüntüsünden ölçüldü.
- Uçtan uca sayılar 21 koşumdan geliyor: ortanca ve standart sapma için yeter,
  güvenilirlik rakamı için yetmez — yukarıdaki üçler kuralı notuna bakın.
  Decode eşiği tablosu ayrı bir ölçüm ve hâlâ irtifa başına dört örneğe
  dayanıyor.

---

## Lisans ve kaynak

Lisans: [LICENSE](LICENSE) (MIT).

Bu depo [g0rk/qr-dive-guidance](https://github.com/g0rk/qr-dive-guidance)
projesinden türetilmiştir (MIT, © 2026 g0rk) ve artık ondan bağımsız
gelişmektedir; orijinal commit geçmişi o depodadır. Her kararın gerekçesi **kodun
içinde**, açıkladığı şeyin yanında duruyor: dalış sabitleri için `config.py`,
kamera için `cam_params.py`, dünyalar için `build_world.py`, ve her testin
açılış yorumunda o testi yazdıran hatanın kendisi.
