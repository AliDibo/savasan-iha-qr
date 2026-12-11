#!/usr/bin/env python3
"""
Bu deponun kullandığı gz dünyalarının üreticisi.

    # UÇUŞ dünyası
    python3 sim/tools/build_world.py \
        ~/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf \
        sim/worlds/qr_target.sdf

    # ÖLÇÜM dünyası
    python3 sim/tools/build_world.py --measure \
        ~/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf \
        sim/worlds/qr_measure.sdf

İkisi de PX4'ün hazır `default.sdf`'inden başlar ve aynı sahneyi ekler: çimen,
gökyüzü, dolgu ışığı ve (500, 0)'daki QR pedi. Yalnızca kameralarda ayrışırlar.

    qr_target.sdf   Uçak bunda uçar (PX4 onu oluşturur). Tek bir teşhis
                    kamerası pedi izler; böylece "montaj yanlış" ile "sahne
                    yanlış" birbirinden ayırt edilebilir.

    qr_measure.sdf  Hiç uçuş yok. Altı SABİT kamera MEASURE_ALTITUDES_M'deki
                    irtifalarda durur, her biri dalışın kendi aşağı bakış
                    açısıyla optik ekseni pede hizalı. measure_alt.py'nin
                    ihtiyaç duyduğu dünya budur ve o olmadan README'deki
                    okuma eşiği tablosunu kimse yeniden üretemezdi.

⚠️ NEDEN TEK DEĞİL İKİ DÜNYA. 10 Hz'de altı ek 1920x1080 kamera, uçağın
   kendi kamerasının render yükünün kabaca altı katıdır. Onları uçuş
   dünyasına koymak lockstep'i yavaşlatır ve bu deponun ölçtüğü zamanlama
   sayılarını bozardı - watch.sh'nin gz GUI'si açıkken ölçüm yapmaya karşı
   uyarmasıyla aynı neden. Ayrı tutmak ayrıca ölçümün PX4, MAVSDK ve uçuş
   gerektirmemesi demek: yalnızca gz.

⚠️ BURADA REGEX YOK. İlk deneme bir `<scene>.*?</scene>` deseni kullandı;
   bu dosyadaki İLK eşleşmeyi buldu - ki o da bir GUI eklentisinin içindeki
   <scene>scene</scene> dizesi çıktı. Sonuç: GUI bozuldu, dünyanın gerçek
   <scene>'ine hiç dokunulmadı, arka plan 0.7 griye takılı kaldı ve kamera
   düz gri bir kare üretti.
   Bu kod XML ağacını dolaşır ve <world>'ün DOĞRUDAN çocuğu olan <scene>'i
   hedefler.
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

# ⚠️ HFOV ve görüntü boyutu TEK KAYNAKTAN OKUNUR - asla elle
# kopyalanmaz. Gerekçe cam_params.py'de.
from cam_params import hfov_rad, image_size

# config.py görev parametrelerinin tek kaynağıdır ve aşağıdaki kameralar
# dalışın kendi pitch açısıyla yönlendirilir. Import etmek ucuzdur: config
# `math` ve bağımlılıksız dive_geometry dışında hiçbir şey çekmez.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))
import config

# Pedin dünyadaki konumu. ENU: X = Doğu, Y = Kuzey.
PAD_X, PAD_Y = 500.0, 0.0

# ⚠️ Aşağı bakış açısı DALIŞIN KOMUT EDİLEN PITCH'idir; elle yazılmaz,
#    config.py'den okunur. Eskiden burada 0.9599 (rad) sabiti olarak ve
#    measure_alt.py'de 55.0 olarak geçiyordu: tek bir sayının elle tutulan iki kopyası.
#
#    Doğru seçim uçuş yolu açısı değil pitch'tir: kamera gövde eksenine
#    cıvatalıdır, yani BURNUN baktığı yere bakar. Yol açısı (yaklaşık 45
#    derece) uçağın gittiği yerdir; bu farklı bir sorudur ve onun yerine
#    tetik mesafesi için kullanılır.
LOOK_DOWN_DEG = abs(config.DIVE_PITCH_DEG)

# Ölçüm dünyasının kamera yerleştirdiği irtifalar.
#
# ⚠️ Bu liste YALNIZCA BİR KEZ var. measure_alt.py onu tekrarlamaz - kameraları
#    pedle birlikte üretilen dünyadan geri okur ve her irtifayı ve eğik
#    mesafeyi dosyadaki gerçek pozlardan türetir. Yani araç ölçtüğü dünyadan
#    kopamaz.
MEASURE_ALTITUDES_M = [60, 50, 40, 30, 25, 20]


def frag(xml_text):
    return ET.fromstring(xml_text)


def camera_model(name, topic, altitude_m, update_rate=10):
    """`altitude_m` irtifasında, optik ekseni pede hizalı sabit bir kamera.

    Yer mesafesi doğrudan geometriden çıkar: LOOK_DOWN_DEG açısıyla aşağı
    bakıp pedi yine de optik eksende tutmak için kamera pedin

        d = altitude / tan(look_down)

    kadar gerisinde durmalıdır. 60 m ve 55 derecede bu 60 / tan(55) = 42.0 m,
    yani x = 500 - 42.0 = 458.0 - teşhis kamerasının hep durduğu yer; tek fark
    artık elle yazılmak yerine türetilmesi.

    SDF'de bir kamera kendi +X'i boyunca bakar ve +Y etrafındaki pozitif bir
    pitch +X'i -Z'ye doğru döndürür. Yani pitch radyan cinsinden +LOOK_DOWN_DEG'dir.
    """
    d = altitude_m / math.tan(math.radians(LOOK_DOWN_DEG))
    w, h = image_size()
    return frag("""
    <model name="%s">
      <static>true</static>
      <pose>%.4f %.4f %.4f 0 %.6f 0</pose>
      <link name="link">
        <sensor name="%s" type="camera">
          <camera>
            <horizontal_fov>%s</horizontal_fov>
            <image><width>%d</width><height>%d</height></image>
            <clip><near>0.1</near><far>3000</far></clip>
          </camera>
          <always_on>1</always_on>
          <update_rate>%d</update_rate>
          <topic>%s</topic>
        </sensor>
      </link>
    </model>""" % (name, PAD_X - d, PAD_Y, altitude_m,
                   math.radians(LOOK_DOWN_DEG), name, hfov_rad(), w, h,
                   update_rate, topic))


def main(src, dst, measure=False):
    ET.register_namespace("", "")
    tree = ET.parse(src)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        print("ERROR: no <world>"); return 1

    world.set("name", "qr_measure" if measure else "qr_target")

    # --- 1) DÜNYANIN sahnesi (GUI'ninki değil: <world>'ün doğrudan çocuğu) ---
    old = world.find("scene")          # find() yalnızca doğrudan çocuklara bakar
    if old is not None:
        world.remove(old)
    world.append(frag("""
    <scene>
      <sky>
        <clouds><speed>8</speed></clouds>
      </sky>
      <grid>false</grid>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.55 0.70 0.90 1</background>
      <shadows>true</shadows>
    </scene>"""))
    print("  world <scene> replaced (sky + shadows)")

    # --- 2) zemin rengi: doğal çimen ---
    n = 0
    for model in world.findall("model"):
        if model.get("name") != "ground_plane":
            continue
        for vis in model.iter("visual"):
            mat = vis.find("material")
            if mat is None:
                continue
            for tag, val in (("ambient", "0.30 0.38 0.20 1"),
                             ("diffuse", "0.42 0.55 0.27 1"),
                             ("specular", "0.02 0.02 0.02 1")):
                e = mat.find(tag)
                if e is None:
                    e = ET.SubElement(mat, tag)
                e.text = val
                n += 1
    print("  ground material updated (%d fields)" % n)

    # --- 3) dolgu ışığı, gölgeler tek yönden sert olmasın diye ---
    world.append(frag("""
    <light type="directional" name="sun_fill">
      <cast_shadows>false</cast_shadows>
      <pose>200 200 300 0 0 0</pose>
      <diffuse>0.35 0.35 0.40 1</diffuse>
      <specular>0.10 0.10 0.10 1</specular>
      <attenuation>
        <range>2000</range><constant>1</constant>
        <linear>0</linear><quadratic>0</quadratic>
      </attenuation>
      <direction>-0.3 -0.3 -0.9</direction>
    </light>"""))
    print("  fill light added")

    # --- 4) hedef: dokulu bir çimen parçası + qr_pad ---
    world.append(frag("""
    <include>
      <uri>model://grass_field</uri>
      <name>grass_field</name>
      <pose>%.1f %.1f 0 0 0 0</pose>
    </include>""" % (PAD_X, PAD_Y)))
    # ⚠️ qr_pad_v1, qr_pad DEĞİL.
    #    Temel qr_pad modeli, yaklaşık 0.2 modüllük sessiz bölgeye (quiet zone)
    #    sahip QR Sürüm 2'dir (standart 4 ister). Ölçüldü:
    #        qr_pad      QR dokunun %98'i, sessiz bölge 8 px  = 0.2 modül
    #        qr_pad_v1   QR dokunun %84'ü, sessiz bölge 80 px = 2 modül
    #    Yarışma Sürüm 1 kullanıyor ve 40 m okuma eşiği V1 dokusuna karşı
    #    ölçüldü.
    #    Düzeltilmiş model daha önce oluşturulmuştu ama DÜNYAYA HİÇ
    #    BAĞLANMAMIŞTI; kameralı uçuşun 0 QR tespiti üretmesinin nedeni buydu.
    #    <name> "qr_pad" olarak kalıyor: tests/test_target_coordinate.py config
    #    hedefini doğrulamak için pedi bu isimle arar, measure_alt.py de her
    #    kameranın ona ne kadar uzak olduğunu hesaplamak için.
    world.append(frag("""
    <include>
      <uri>model://qr_pad_v1</uri>
      <name>qr_pad</name>
      <pose>%.1f %.1f 0 0 0 0</pose>
    </include>""" % (PAD_X, PAD_Y)))
    print("  grass_field + qr_pad_v1 added @ (%.0f, %.0f)" % (PAD_X, PAD_Y))

    # --- 5) kameralar ---
    if measure:
        # Ölçüm düzeneği: irtifa başına bir kamera, /cam<alt> topic'inde.
        for alt in MEASURE_ALTITUDES_M:
            world.append(camera_model("cam%d" % alt, "cam%d" % alt, alt))
        print("  %d measurement cameras added: %s"
              % (len(MEASURE_ALTITUDES_M),
                 " ".join("cam%d" % a for a in MEASURE_ALTITUDES_M)))
    else:
        # TEŞHİS KAMERASI: QR'a bilinen bir pozdan bakan bağımsız bir kamera.
        # Uçağın kendi kamerası hiçbir şey görmediğinde "montaj yanlış" ile
        # "sahne yanlış"ı ayırmak için var.
        # HFOV'u uçağın kamerasıyla EŞLEŞMELİDİR, yoksa teşhis hiçbir şeyi temsil
        # etmez - cam_params'tan gelmesinin nedeni bu.
        world.append(camera_model("diag_cam", "diag_cam", 60))
        print("  diag_cam added @ 60 m, pitch=+%.0f deg -> /diag_cam"
              % LOOK_DOWN_DEG)
    print("  camera HFOV = %s rad, %dx%d (read from model.sdf)"
          % (hfov_rad(), image_size()[0], image_size()[1]))

    tree.write(dst, encoding="utf-8", xml_declaration=True)
    print("  written: %s" % dst)

    # doğrulama
    t2 = ET.parse(dst)
    w2 = t2.getroot().find("world")
    sc = w2.find("scene")
    cams = [m.get("name") for m in w2.findall("model")
            if m.find(".//sensor[@type='camera']") is not None]
    print()
    print("  VERIFICATION:")
    print("    world name      : %s" % w2.get("name"))
    print("    scene/sky       : %s" % ("present" if sc is not None and sc.find("sky") is not None else "MISSING"))
    print("    scene/background: %s" % (sc.find("background").text if sc is not None and sc.find("background") is not None else "?"))
    print("    include count   : %d" % len(w2.findall("include")))
    print("    light count     : %d" % len(w2.findall("light")))
    print("    cameras         : %s" % (" ".join(cams) or "NONE"))
    return 0


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--measure"]
    if len(args) != 2:
        print(__doc__)
        sys.exit(1)
    sys.exit(main(args[0], args[1], measure="--measure" in sys.argv[1:]))
