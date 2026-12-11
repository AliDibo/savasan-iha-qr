# tests/test_camera_params.py - kamera parametrelerinin tek kaynağı
#
#     python3 tests/test_camera_params.py
#
# sim/camera.yaml elle yazılır ve sim/models/nose_cam/model.sdf ondan
# üretilir. Bu düzende iki şey yanlış gidebilir ve hiçbiri kendi başına
# hata mesajı üretmez:
#
#   1. Üretilen dosya YAML'dan kopar, çünkü biri SDF'i doğrudan düzenledi ya
#      da yeniden üretmeyi unuttu. Her tüketici çalışmaya devam eder ve
#      sessizce bayat sayıyı kullanır.
#   2. İki dosya da okunamaz ve kod yerleşik bir varsayılana geri düşer.
#      Yanlış bir HFOV o zaman tetik mesafesine, okuma tablosuna ve ölçüm
#      düzeneğine aynı anda akar, hepsi de makul görünerek.
#
# İkisi de burada kontrol ediliyor. Üretilen modelin XML geçerliliği de;
# bu paranoya değil: üreticinin ilk sürümü yeniden üretme komutunu başlık
# yorumuna olduğu gibi yazıyordu, XML yorumunda art arda iki tire yasaktır
# ve gz kamerayı yüklemeyi reddederdi.

from __future__ import annotations

import importlib
import math
import os
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "sim", "tools"))

import cam_params

PASS = []


def check(label, cond, detail=""):
    PASS.append(bool(cond))
    print("  %-52s %s  %s" % (label, "PASS" if cond else "FAIL", detail))
    assert cond, "%s  %s" % (label, detail)


def _fresh():
    """Önbelleğe alınmış parametreler atılsın diye modülü yeniden yükler."""
    importlib.reload(cam_params)
    return cam_params


def test_yaml_is_the_source():
    print("\n1) camera.yaml IS THE SOURCE")
    m = _fresh()
    check("sim/camera.yaml exists", m.CAM_YAML.exists(), str(m.CAM_YAML))
    check("parameters come from the YAML, not the model",
          str(m.CAM_YAML) in m.source(), m.source())

    hfov = m.hfov_rad()
    w, h = m.image_size()
    check("HFOV is the 6 mm / 5.76 mm derivation",
          abs(hfov - 2 * math.atan(5.76 / 12.0)) < 1e-9,
          "%.9f rad = %.4f deg" % (hfov, math.degrees(hfov)))
    check("resolution is the cropped 16:9 readout", (w, h) == (1920, 1080),
          "%dx%d" % (w, h))
    check("VFOV is 30.22 deg, not the full sensor's 33.40",
          abs(math.degrees(m.vfov_rad()) - 30.22) < 0.01,
          "%.2f deg" % math.degrees(m.vfov_rad()))


def test_generated_model_matches():
    print("\n2) THE GENERATED MODEL HAS NOT DRIFTED")
    m = _fresh()
    check("model.sdf exists", m.CAM_SDF.exists(), str(m.CAM_SDF))

    # ⚠️ Ayrıştırmanın kendisi iyi biçimlilik kontrolüdür. Üretici bir gün
    #    başlık yorumuna yine '--' koyarsa burada ortaya çıkar - gz altında boş
    #    bir kamera akışı olarak değil, bir testte, gürültülü şekilde.
    try:
        root = ET.parse(m.CAM_SDF).getroot()
        parsed = True
        err = ""
    except ET.ParseError as e:
        root, parsed, err = None, False, str(e)
    check("the generated model is well-formed XML", parsed, err)

    cam = root.find(".//sensor/camera")
    sdf_hfov = float(cam.find("horizontal_fov").text)
    sdf_w = int(cam.find("image/width").text)
    sdf_h = int(cam.find("image/height").text)

    # Üretici 6 ondalık yazar, yani ikisi o kadar uyuşur, daha fazla değil.
    check("model HFOV matches the YAML derivation",
          abs(sdf_hfov - m.hfov_rad()) < 1e-6,
          "sdf %.6f vs yaml %.6f" % (sdf_hfov, m.hfov_rad()))
    check("model resolution matches the YAML",
          (sdf_w, sdf_h) == m.image_size(),
          "sdf %dx%d" % (sdf_w, sdf_h))
    check("the model says it is generated",
          b"GENERATED FILE" in m.CAM_SDF.read_bytes())


def test_it_refuses_to_guess():
    print("\n3) IT FAILS LOUDLY RATHER THAN GUESSING")
    m = _fresh()
    missing = m.CAM_YAML.parent / "does-not-exist.yaml"

    # İki kaynağı da hiçbir şeye yönlendir. Burada yerleşik bir varsayılana geri
    # düşen bir modül her tüketiciye sessizce yanlış bir sayı verirdi.
    m.CAM_YAML = missing
    m.CAM_SDF = missing
    m._cache = None
    try:
        m.hfov_rad()
        raised, detail = False, "returned a value with no source file"
    except SystemExit as e:
        raised, detail = True, str(e).splitlines()[0]
    check("no sources -> SystemExit, not a default", raised, detail)

    _fresh()  # sonra çalışacak her şey için gerçek yolları geri koy


def test_yaml_must_agree_with_itself():
    print("\n4) A SELF-CONTRADICTORY YAML IS AN ERROR")
    m = _fresh()
    # sensör+lens 51.28 derece diyor; hfov_deg 60 iddia ediyor. Birini sessizce
    # tercih etmek, birinin bir çiftin yarısını düzenlediği gerçeğini gizlerdi.
    doc = {"geometry": {"sensor_width_mm": 5.76, "focal_length_mm": 6.0,
                        "width": 1920, "height": 1080, "hfov_deg": 60.0}}
    try:
        m._from_yaml(doc)
        raised, detail = False, "accepted two different HFOVs"
    except SystemExit as e:
        raised, detail = True, str(e).splitlines()[0]
    check("mismatched hfov_deg is rejected", raised, detail)

    # Tutarlı bir hfov_deg içeren aynı dosya yine kabul edilmeli.
    doc["geometry"]["hfov_deg"] = math.degrees(2 * math.atan(5.76 / 12.0))
    hfov, w, h = m._from_yaml(doc)
    check("a consistent hfov_deg is accepted",
          abs(hfov - 2 * math.atan(5.76 / 12.0)) < 1e-9,
          "%.4f deg" % math.degrees(hfov))

    # Ve iki tanımı da olmayan bir dosya hiç kullanılamaz.
    bare = {"geometry": {"width": 1920, "height": 1080}}
    try:
        m._from_yaml(bare)
        raised = False
    except SystemExit:
        raised = True
    check("no lens and no hfov_deg is rejected", raised)


if __name__ == "__main__":
    test_yaml_is_the_source()
    test_generated_model_matches()
    test_it_refuses_to_guess()
    test_yaml_must_agree_with_itself()
    print("\n%d/%d checks passed" % (sum(PASS), len(PASS)))
