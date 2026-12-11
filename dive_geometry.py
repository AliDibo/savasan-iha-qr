"""Burna monte edilmiş, gövdeye sabit bir kamera için son dalış geometrisi.

Bağımsız ve bağımlılıksız: yalnızca standart kütüphane. Otopilot yok,
simülatör yok, görüntü işleme kütüphanesi yok. Bu dosyayı herhangi bir
projeye kopyalayabilirsiniz.

BU MODÜL HANGİ SORUNU ÇÖZER
---------------------------
Bir uçak yerdeki bir hedefe dalış yapar ve o hedefi, burna cıvatalanmış ve
gövde ekseni boyunca bakan bir kamerayla GÖRMEK zorundadır. Kamera aşağı
bakmaz -- burun nereye bakıyorsa oraya bakar. Bu yüzden dalışın doğru
mesafede başlaması bir geometri problemidir ve hata sessizdir: uçak kusursuz
bir dalış yapar ama hedef karede yoktur.

BU MODÜLÜN ÖNLEMEK İÇİN VAR OLDUĞU İKİ HATA
-------------------------------------------
1. KOMUT EDİLEN PITCH'i UÇUŞ YOLU AÇISI gibi kullanmak.
   Sabit kanatlı bir uçakta kanat dalış boyunca taşıma kuvveti üretmeye
   devam eder, bu yüzden uçak burnun gösterdiğinden daha sığ bir çizgide
   ilerler. Gerçek bir uçuşta ölçüldü: komut edilen pitch -55 derece, anlık
   uçuş yolu açısı yaklaşık -50 derece, ama dalış boyunca ORTALAMA yalnızca
   45 derece -- çünkü dalışın başında burun henüz aşağı inmemiştir, uçak az
   irtifa kaybederken çok yer kat eder. Tetik mesafesini belirleyen ortalamadır.

2. TESPİT anını değil, VARIŞ anını hedeflemek.
   Uçak okuma (decode) irtifasına ulaştığında hedef kameranın ÖNÜNDE olmalıdır
   -- altında değil. Yalnızca "hedefin üstüne ne zaman varırım" diye soran bir
   türetme, hedefi tam okunabilir olması gereken anda karenin alt kenarının
   altına yerleştirir.

Bu modülün geldiği projede iki hata da yapıldı, ölçüldü ve düzeltildi.
Yanlış tetik mesafesiyle hedef 40 m irtifada 3.9 m öndeydi, kamera ise yeri
17.2 m ile 54.0 m arasında görüyordu: 4879 kare, sıfır tespit.

KURALLAR
--------
Tüm açılar derece, tüm mesafeler metre cinsindendir. Ufkun altındaki açılar
pozitiftir (55 derecelik bir dalış -55.0 değil 55.0 olarak verilir). Yatay
mesafe, eğik mesafe değil, hedefe olan yer mesafesi demektir.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

__all__ = [
    "CameraGeometry",
    "DiveProfile",
    "trigger_distance_m",
    "line_of_sight_deg",
    "visible_altitude_band",
    "detection_window",
    "effective_path_angle_deg",
    "ground_footprint_m",
]


# ---------------------------------------------------------------- kamera ---
@dataclass(frozen=True)
class CameraGeometry:
    """Gövdeye sabit bir kameranın görüş alanı (FOV).

    Dalış geometrisi için yalnızca dikey görüş alanı önemlidir; yatay FOV
    yanal toleransı belirler, kanatlar düzken yapılan bir dalışta hedefin
    karede olup olmadığını değil.

    `from_sensor` ile lens ve sensörden oluşturun ya da kamerayı kalibre
    ettiyseniz açıları doğrudan verin (önerilir -- kalibrasyon veri
    sayfasından iyidir).
    """

    hfov_deg: float
    vfov_deg: float

    @classmethod
    def from_sensor(cls, sensor_width_mm: float, sensor_height_mm: float,
                    focal_length_mm: float) -> "CameraGeometry":
        """İğne deliği (pinhole) modeli: fov = 2*atan(sensor_extent / (2*focal_length)).

        NOT: GERÇEKTEN OKUDUĞUNUZ sensör boyutunu kullanın. 16:10 bir sensörü
        16:9'a kırpmak (yaygındır, çünkü birçok video şartnamesi 16:10'a izin
        vermez) dikey boyutu ve dolayısıyla dikey FOV'u küçültür. Kırpılmış
        görüntüyü okurken tam sensör yüksekliğini vermek VFOV'u olduğundan büyük
        gösterir ve hedefi olduğundan daha görünür kılar.
        """
        f = float(focal_length_mm)
        if f <= 0:
            raise ValueError("focal_length_mm must be positive")
        return cls(
            hfov_deg=math.degrees(2 * math.atan(sensor_width_mm / (2 * f))),
            vfov_deg=math.degrees(2 * math.atan(sensor_height_mm / (2 * f))),
        )

    @classmethod
    def from_hfov_and_aspect(cls, hfov_deg: float, width_px: int,
                             height_px: int) -> "CameraGeometry":
        """VFOV'u HFOV'dan ve render/okuma en-boy oranından türetir."""
        h = math.radians(hfov_deg)
        v = 2 * math.atan(math.tan(h / 2) * height_px / width_px)
        return cls(hfov_deg=hfov_deg, vfov_deg=math.degrees(v))


# ------------------------------------------------------------------ dalış ---
@dataclass(frozen=True)
class DiveProfile:
    """Dalışı tanımlayan her şey, tek bir yerde.

    entry_altitude_m
        Dalışın başladığı yerden yükseklik.
    decode_altitude_m
        Hedefin ilk kez güvenilir şekilde tespit edilebildiği irtifa.
        BUNU ÖLÇÜN -- yalnızca piksel hesabından türetmeyin. Gerçek okuma;
        sıkıştırmaya, hareket bulanıklığına, dokuya ve ışığa bağlıdır.
    pitch_deg
        Dalış sırasında komut edilen burun-aşağı duruş (pozitif sayı).
        Kameranın optik ekseni (boresight) ufkun bu kadar altına bakar.
    path_angle_deg
        Dalış boyunca gerçekleşen ORTALAMA uçuş yolu açısı (pozitif sayı).
        Bu komut edilen pitch DEĞİLDİR. Uçuş kaydından elde etmek için
        `effective_path_angle_deg`'e bakın.
    """

    entry_altitude_m: float
    decode_altitude_m: float
    pitch_deg: float
    path_angle_deg: float

    def __post_init__(self) -> None:
        if not 0.0 < self.pitch_deg < 90.0:
            raise ValueError("pitch_deg must be in (0, 90), nose-down positive")
        if not 0.0 < self.path_angle_deg < 90.0:
            raise ValueError("path_angle_deg must be in (0, 90)")
        if self.decode_altitude_m >= self.entry_altitude_m:
            raise ValueError("decode_altitude_m must be below entry_altitude_m")
        if self.decode_altitude_m <= 0.0:
            raise ValueError("decode_altitude_m must be positive")


# ------------------------------------------------------------ fonksiyonlar ---
def effective_path_angle_deg(altitude_lost_m: float,
                             ground_distance_covered_m: float) -> float:
    """Gerçekleşen uçuş yolu açısını bir uçuş kaydından hesaplar.

    `DiveProfile.path_angle_deg` değerini elde etmenin dürüst yolu budur:
    dalışı bir kez uçun, iki nokta alın ve çözün. Tahmin etmeyin ve komut
    edilen pitch'i tekrar kullanmayın.

    Gerçek bir uçuştan örnek: uçak 80.1 m yer kat ederken 80.0 m irtifa
    kaybetti, bu da 45.0 derece eder -- komut edilen 55 derecelik pitch'ten
    on derece daha sığ.
    """
    if ground_distance_covered_m <= 0.0:
        raise ValueError("ground_distance_covered_m must be positive")
    return math.degrees(math.atan2(altitude_lost_m, ground_distance_covered_m))


def trigger_distance_m(profile: DiveProfile) -> float:
    """Dalışa başlanacak, hedefe olan yer mesafesi.

    İki parça:

        d_bore = decode_altitude / tan(pitch)
            Uçak okuma irtifasına ulaştığında hedefin hâlâ ne kadar
            önde olması gerektiği; böylece hedef uçağın altında değil,
            kameranın optik ekseni üzerinde durur.

        d_dive = (entry_altitude - decode_altitude) / tan(path_angle)
            Uçağın giriş irtifasından okuma irtifasına inerken gerçekte
            kat ettiği yer mesafesi.

        trigger = d_dive + d_bore

    `d_bore`'u atlamak klasik hatadır: hedefi tam okunabilir olması gereken
    anda uçağın hemen altına koyar.
    """
    d_bore = profile.decode_altitude_m / math.tan(math.radians(profile.pitch_deg))
    d_dive = ((profile.entry_altitude_m - profile.decode_altitude_m)
              / math.tan(math.radians(profile.path_angle_deg)))
    return d_dive + d_bore


def line_of_sight_deg(altitude_m: float, ground_distance_m: float) -> float:
    """Uçaktan hedefe, ufkun altındaki açı."""
    if ground_distance_m <= 0.0:
        return 90.0
    return math.degrees(math.atan2(altitude_m, ground_distance_m))


def ground_footprint_m(camera: CameraGeometry, pitch_deg: float,
                       altitude_m: float) -> tuple[float, float]:
    """Uçağın önünde görünen (en yakın, en uzak) yer mesafesi.

    Kamera ufkun `pitch - vfov/2` ile `pitch + vfov/2` altı arasındaki bir
    şeridi görür. Yakın kenardan daha yakın olan her şey uçağın altındadır ve
    kare dışındadır -- iyi uçulmuş bir dalışın bile boş yerden başka bir şey
    çekememesi tam olarak böyle olur.
    """
    top = pitch_deg - camera.vfov_deg / 2.0
    bottom = pitch_deg + camera.vfov_deg / 2.0
    if top <= 0.0:
        raise ValueError("camera sees above the horizon at this pitch")
    far = altitude_m / math.tan(math.radians(top))
    near = altitude_m / math.tan(math.radians(min(bottom, 89.999)))
    return near, far


def visible_altitude_band(camera: CameraGeometry, profile: DiveProfile,
                          trigger_m: float | None = None,
                          floor_altitude_m: float = 0.0,
                          steps: int = 200) -> tuple[float, float]:
    """Hedefin dikey FOV içinde kaldığı irtifa aralığı.

    Hedefin karede olduğu (en yüksek, en düşük) irtifayı döndürür.
    Doğru bir tetik mesafesi, hedefi dalış girişinden pull-up tabanına kadar
    kesintisiz görünür tutar; hedef karenin üst kısmından girer ve uçak
    yaklaştıkça merkeze doğru kayar.
    """
    trigger = trigger_distance_m(profile) if trigger_m is None else trigger_m
    top = profile.pitch_deg - camera.vfov_deg / 2.0
    bottom = profile.pitch_deg + camera.vfov_deg / 2.0
    tan_path = math.tan(math.radians(profile.path_angle_deg))

    highest = lowest = None
    lo = max(floor_altitude_m, 0.0)
    for i in range(steps + 1):
        alt = profile.entry_altitude_m - (profile.entry_altitude_m - lo) * i / steps
        remaining = trigger - (profile.entry_altitude_m - alt) / tan_path
        if remaining <= 0.0:
            break
        los = line_of_sight_deg(alt, remaining)
        if top <= los <= bottom:
            if highest is None:
                highest = alt
            lowest = alt
    if highest is None:
        return (0.0, 0.0)
    return (highest, lowest)


def detection_window(profile: DiveProfile, exit_altitude_m: float,
                     descent_rate_m_s: float, fps: float) -> tuple[float, int]:
    """Okuma irtifası ile dalıştan çıkış arasında kalan (saniye, kare).

    İlk tespitte mi pull-up yapılacağına yoksa birkaç kare daha alçalmaya mı
    devam edileceğine karar vermek için kullanın. Tek bir kullanılabilir kare
    şartnameyi karşılayabilir, ama tek kare aynı zamanda sıfır pay demektir:
    sıkıştırmaya ya da bir zamanlama aksaklığına kaybederseniz görev hiç puan
    almaz.

    `decode_altitude_m` olarak ÖLÇÜLEN ilk tespit irtifasını verin ve en iyi
    değil, EN KÖTÜ gözlemi kullanın.

    `fps`'i de ölçün, varsaymayın. Bunun geldiği projede yazılan değer 30'du,
    kamera zinciri ise gerçekte 22.3 veriyordu -- ondan türetilen her kare
    sayısı üçte bir fazlaydı ve koddaki hiçbir şey bunu yakalayamazdı.
    """
    if exit_altitude_m >= profile.decode_altitude_m:
        return (0.0, 0)
    if descent_rate_m_s <= 0.0:
        raise ValueError("descent_rate_m_s must be positive")
    seconds = (profile.decode_altitude_m - exit_altitude_m) / descent_rate_m_s
    return (seconds, int(seconds * fps))


# ------------------------------------------------------------------ demo ---
if __name__ == "__main__":
    # Bu modülün geldiği projede ölçülen değerler.
    cam = CameraGeometry.from_hfov_and_aspect(hfov_deg=51.28,
                                              width_px=1920, height_px=1080)
    dive = DiveProfile(entry_altitude_m=120.0, decode_altitude_m=40.0,
                       pitch_deg=55.0, path_angle_deg=45.0)

    trigger = trigger_distance_m(dive)
    print("camera   : HFOV %.2f deg, VFOV %.2f deg" % (cam.hfov_deg, cam.vfov_deg))
    print("recovered path angle from log: %.1f deg"
          % effective_path_angle_deg(80.0, 80.1))
    print("trigger distance: %.1f m" % trigger)
    print()
    print("  alt      remaining   LOS     in frame")
    for alt in (120, 100, 80, 60, 50, 40, 35, 30):
        remaining = trigger - (dive.entry_altitude_m - alt) / math.tan(
            math.radians(dive.path_angle_deg))
        los = line_of_sight_deg(alt, remaining)
        top = dive.pitch_deg - cam.vfov_deg / 2
        bottom = dive.pitch_deg + cam.vfov_deg / 2
        print("  %5.1f    %7.1f   %5.1f   %s"
              % (alt, remaining, los, "yes" if top <= los <= bottom else "NO"))
    print()
    hi, lo = visible_altitude_band(cam, dive, floor_altitude_m=30.0)
    print("target visible from %.1f m down to %.1f m" % (hi, lo))
    # 22.3 fps: bir veri sayfasından alınmadı, kaydedilen beş uçuşun kare
    # raporlarından sayıldı.
    secs, frames = detection_window(dive, exit_altitude_m=35.0,
                                    descent_rate_m_s=32.0, fps=22.3)
    print("detection window to 35 m exit: %.2f s -> %d frames" % (secs, frames))
