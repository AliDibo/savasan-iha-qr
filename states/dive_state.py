# states/dive_state.py — Duruş (attitude) kontrolüyle yapılan, emniyet açısından kritik kontrollü burun-aşağı dalış.

from __future__ import annotations

from typing import TYPE_CHECKING
from rich.live import Live
import logging
import time

from utils.geo_utils import (
    ground_speed_m_s,
    bearing_deg,
    angle_error_deg,
    distance_m,
)

from states.base_state import BaseState
from vehicle import VehicleCommandError

if TYPE_CHECKING:
    from processes.mission_controller import MissionController

import config

logger = logging.getLogger("DIVE")


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(val, hi))


class DiveState(BaseState):
    """
    Duruş set-point'leriyle kontrollü bir burun-aşağı dalış yürütür.

    ⚠️  Bu, görevdeki en yüksek riskli durumdur.

    Duruş komutu **her bir FSM tikinde** gönderilmelidir — komutlar gelmeyi
    keserse MAVSDK offboard kontrolü önceki moda geri döner.

    Çıkış koşulları (her tikte, öncelik sırasıyla kontrol edilir):
      1. Kesin süre sınırı           → PullUpState
      1b. Bayat konum/irtifa         → PullUpState
      2. İrtifa tabanı               → PullUpState
    """

    name = "DIVE"

    def __init__(self) -> None:
        self._entry_time: float = 0.0
        self._entry_wall: float = 0.0     # duvar saati - görev paketi için gerekli
        self._entry_alt_m: float = 0.0
        self._live = Live("", refresh_per_second=10, transient=True)
        # "QR okunduktan sonra devam et" davranışının durumu:
        self._qr_detection: dict | None = None   # EN SON geçerli (hedef alan içindeki) tespit
        self._qr_detect_count: int = 0        # kaç karede geçerli tespit oluştu
        self._qr_first_alt_m: float = 0.0  # ilk geçerli tespitin irtifası
        # Çoklu okuma teyidi: hedef alan içindeki her GERÇEK okumanın metni
        # sayılır. Sıra = ilk görülme sırası (eşitlikte ilk okunan kazanır).
        self._qr_votes: dict[str, int] = {}
        self._last_read_t: float = 0.0     # mission.qr_reads içinde nereye kadar okundu
        # Rapor: metin -> {in_av, out_av, alt_max, alt_min} (paketi etkilemez)
        self._read_stats: dict[str, dict] = {}

    def _fresh_qr(self, mission: MissionController):
        """
        BU DALIŞ SIRASINDA görülmüş ve BAYAT olmayan bir QR döndürür.

        İki filtre de emniyet için var:
          - t > _entry_time : yaklaşma sırasında okunmuş eski bir QR, daha yeni
            başlamış bir dalışı bitirmemelidir.
          - age <= QRDIVE_QR_MAX_AGE_S : bayat bir konumdan dalışı düzeltmek,
            hedefin ESKİDEN bulunduğu yere yönelmek demektir. Veri eskiyse kör
            dalışa geri dönülür.
        """
        qr = getattr(mission, "qr_result", None)
        if not qr or not qr.get("data") or "t" not in qr or "error" not in qr:
            return None
        if qr["t"] <= self._entry_time:
            return None
        if (time.monotonic() - qr["t"]) > config.QRDIVE_QR_MAX_AGE_S:
            return None
        return qr

    def _gps_roll(self, tel):
        """QR görünmüyorken yanal yönlendirme: kerteriz (bearing) hatası -> roll.

        NEDEN VAR: dalış eskiden sabit bir duruşu (roll=0) koruyordu ve hedefi
        42.5 m ıskalıyordu (2026-08-05'te ölçüldü). QR pedi yalnızca 2x2 m, bu
        yüzden kareye hiç girmedi - bu da görsel ortalamanın da hiç devreye
        giremeyeceği anlamına geliyordu. Tavuk-yumurta problemi.

        Döndürür: (roll_cmd, bearing_error_deg, distance_m) ya da
        hesaplanamıyorsa (None, None, None).

        ⚠️ SINIRLAR: dik bir dalışta roll, yönü düz uçuştaki kadar doğrudan
           değiştirmez - burun 55 derece aşağıdayken taşıma vektörü yana daha
           yakın döner. Bu yüzden kazanç ve sınır teoriyle değil, ÖLÇÜMLE
           ayarlanmalıdır. Başlangıç değerleri yalnızca bir başlangıç noktasıdır.
        """
        if not config.QRDIVE_GPS_GUIDANCE:
            return None, None, None

        # ⚠️ SAVUNMACI OKUMALAR. DALIŞIN ORTASINDA eksik bir alan yüzünden
        #    AttributeError fırlatmak kabul edilemez: update() çöker ve uçak
        #    komutsuz kalır. Bir alan yoksa çökmek yerine kör dalışa GERİ
        #    DÖNÜLÜR.
        lat = getattr(tel, "latitude_deg", None)
        lon = getattr(tel, "longitude_deg", None)
        hdg = getattr(tel, "heading_deg", None)
        if lat is None or lon is None or hdg is None:
            return None, None, None

        # Telemetri geçerli mi? 0/0 konumu "Gine Körfezi" demek değildir,
        # "veri yok" demektir - ondan kerteriz hesaplamak uçağı Afrika'ya
        # yönlendirirdi.
        if not lat and not lon:
            return None, None, None

        distance = distance_m(
            lat, lon,
            config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG,
        )
        # ⚠️ Çok yakında kerteriz anlamını yitirir: birkaç metre içinde küçük
        #    bir konum hatası onu 180 derece savurur ve uçak son anda sert
        #    yatış yapar. Bu yarıçapın içinde hiçbir düzeltme uygulanmaz.
        #
        if distance < config.QRDIVE_GPS_MIN_DISTANCE_M:
            return None, None, distance

        target_bearing = bearing_deg(
            lat, lon,
            config.TARGET_LATITUDE_DEG, config.TARGET_LONGITUDE_DEG,
        )
        error = angle_error_deg(target_bearing, hdg)
        roll = _clamp(
            error * config.QRDIVE_GPS_ROLL_GAIN,
            -config.QRDIVE_GPS_MAX_ROLL_DEG,
            +config.QRDIVE_GPS_MAX_ROLL_DEG,
        )
        return roll, error, distance

    def _gps_pitch(self, tel, distance):
        """QR görünmüyorken dikey yönlendirme: görüş açısı - gerçek burun açısı.

        Döndürür (pitch_cmd, hata_derece) ya da (None, None). Hata > 0: hedef
        burnun ALTINDA (QR'daki ey > 0 ile aynı işaret) -> burun daha aşağı.
        """
        if not getattr(config, "QRDIVE_GPS_PITCH_GUIDANCE", False):
            return None, None
        import math
        alt = getattr(tel, "rel_alt_m", None)
        pitch = getattr(tel, "pitch_deg", None)
        if alt is None or pitch is None or distance is None or distance <= 0:
            return None, None
        if not (alt == alt and pitch == pitch) or alt <= 0:
            return None, None
        los = math.degrees(math.atan2(alt, distance))   # yataydan aşağı, +
        err = los - (-pitch)
        cmd = _clamp(
            config.DIVE_PITCH_DEG - err * config.QRDIVE_GPS_PITCH_GAIN,
            config.DIVE_PITCH_DEG - config.QRDIVE_QR_MAX_PITCH_DELTA_DEG,
            config.DIVE_PITCH_DEG + config.QRDIVE_QR_MAX_PITCH_DELTA_DEG,
        )
        return cmd, err

    def _record_report_if_any(self, mission: MissionController) -> None:
        """Acil bir çıkışta kamikaze paketini zaman damgalar ve yayınlar.

        İrtifa tabanıyla aynı kural: dalıştan erken çıkmak, gerçekten okunmuş bir
        QR'ı çöpe atmamalıdır.
        """
        if self._qr_detection is None:
            return
        self._finalize_report(mission)

    def _finalize_report(self, mission: MissionController) -> None:
        """Paketi damgala: dalış bitiş zamanı, kare sayısı ve TEYİT bilgisi.

        Gönderilen metin oylamayla seçilir: en çok okunan metin; eşitlikte İLK
        okunan. Tek okuma varsa o metin aynen gider - teyit yalnızca EK bir
        önlemdir, paketi asla engellemez.
        """
        self._qr_detection["dive_end_wall"] = time.time()
        self._qr_detection["qr_frames"] = self._qr_detect_count
        self._qr_detection["qr_first_alt_m"] = self._qr_first_alt_m
        if self._qr_votes:
            best = max(self._qr_votes, key=self._qr_votes.get)  # eşitlikte ilk eklenen
            self._qr_detection["qr_text"] = best
            self._qr_detection["qr_votes"] = dict(self._qr_votes)
            need = int(getattr(config, "QRDIVE_QR_CONFIRM_READS", 2))
            self._qr_detection["qr_confirmed"] = (
                len(self._qr_votes) == 1 and self._qr_votes[best] >= need)
            if len(self._qr_votes) > 1:
                logger.warning("QR CONFLICT: different texts read in one dive "
                               "%r -> sending %r", self._qr_votes, best)
        mission.qr_dive_report = self._qr_detection

    def _register_read(self, qr: dict, tel) -> None:
        """Hedef alan içindeki tek bir GERÇEK okumayı kaydet."""
        text = qr.get("data")
        if not text:
            return
        if self._qr_detection is None:
            self._qr_first_alt_m = tel.rel_alt_m
            logger.info(
                "QR read and INSIDE the target area (%r) @ alt=%.1fm -- "
                "continuing down to %.1f m (to collect more valid frames)",
                text, tel.rel_alt_m, config.QRDIVE_QR_CONTINUE_ALTITUDE_M,
            )
        elif text not in self._qr_votes:
            logger.warning("QR read a DIFFERENT text %r (earlier: %r)",
                           text, list(self._qr_votes))
        self._qr_votes[text] = self._qr_votes.get(text, 0) + 1
        self._qr_detect_count += 1
        self._qr_detection = {
            "dive_start_wall": self._entry_wall,
            "qr_text":         text,
            "qr_box":          qr.get("box"),
            "entry_alt_m":     self._entry_alt_m,   # >=100 m kuralının kanıtı
            "alt_m":           tel.rel_alt_m,
        }

    def _collect_reads(self, mission: MissionController, tel, qr) -> None:
        """Bu tikten beri gelen bütün GERÇEK okumaları say.

        mission.qr_reads varsa oradan (bir tikte birden çok okuma gelebilir ve
        qr_result yalnızca sonuncusunu tutar). Yoksa eski davranış: taze
        qr_result tik başına bir okuma sayılır.
        Takip mesajları (decoded=False) burada ASLA sayılmaz.
        """
        reads = getattr(mission, "qr_reads", None)
        if reads is None:
            if qr is not None and qr.get("decoded", True):
                self._note_read(qr, tel)
                if qr.get("in_av"):
                    self._register_read(qr, tel)
            return
        for r in list(reads):
            t = r.get("t", 0.0)
            if t <= self._entry_time or t <= self._last_read_t:
                continue
            self._last_read_t = t
            if r.get("decoded", True):
                self._note_read(r, tel)
                if r.get("in_av"):
                    self._register_read(r, tel)

    def _note_read(self, r: dict, tel) -> None:
        """Rapor için HER gerçek okumayı (hedef alan içi/dışı) kaydet.
        Yalnızca istatistik; paket kararına girmez."""
        text = r.get("data")
        if not text:
            return
        in_av = bool(r.get("in_av"))
        alt = getattr(tel, "rel_alt_m", float("nan"))
        s = self._read_stats.setdefault(
            text, {"in_av": 0, "out_av": 0, "alt_max": alt, "alt_min": alt})
        s["in_av" if in_av else "out_av"] += 1
        s["alt_max"] = max(s["alt_max"], alt)
        s["alt_min"] = min(s["alt_min"], alt)
        expected = getattr(config, "QRDIVE_QR_EXPECTED_TEXT", "")
        verdict = ("" if not expected else
                   " DOGRU" if text == expected else f" YANLIS (beklenen {expected!r})")
        logger.info("QR okuma #%d: %r alt=%.1fm hedef_alan=%s%s",
                    sum(v["in_av"] + v["out_av"] for v in self._read_stats.values()),
                    text, alt, "ICINDE" if in_av else "DISINDA", verdict)

    def _read_report(self, mission: MissionController) -> dict:
        """Dalış sonu QR okuma özeti: logla ve (ayarlıysa) dosyaya JSON yaz."""
        expected = getattr(config, "QRDIVE_QR_EXPECTED_TEXT", "")
        dive_report = getattr(mission, "qr_dive_report", None) if self._qr_detection else None
        sent = dive_report.get("qr_text") if dive_report else None
        total_in = sum(v["in_av"] for v in self._read_stats.values())
        total_out = sum(v["out_av"] for v in self._read_stats.values())
        if sent is None:
            result = "OKUNAMADI" if not self._read_stats else "HEDEF ALAN DISINDA OKUNDU (gecersiz)"
        elif not expected:
            result = "OKUNDU (dogruluk bilinmiyor)"
        else:
            result = "DOGRU OKUNDU" if sent == expected else "YANLIS OKUNDU"
        report = {
            "dive_start_wall": self._entry_wall,
            "entry_alt_m": self._entry_alt_m,
            "result": result,
            "sent_text": sent,
            "expected_text": expected or None,
            "correct": (sent == expected) if (sent and expected) else None,
            "reads_in_av": total_in,
            "reads_out_av": total_out,
            "first_valid_alt_m": self._qr_first_alt_m if self._qr_detection else None,
            "texts": {k: dict(v, alt_max=round(v["alt_max"], 1),
                              alt_min=round(v["alt_min"], 1))
                      for k, v in self._read_stats.items()},
        }
        lines = [f"===== QR OKUMA RAPORU: {result} ====="]
        lines.append(f"  hedef alan icinde {total_in} okuma, disinda {total_out} okuma")
        for k, v in report["texts"].items():
            mark = "" if not expected else ("  [dogru]" if k == expected else "  [YANLIS]")
            lines.append(f"  {k!r}: icinde={v['in_av']} disinda={v['out_av']} "
                         f"irtifa {v['alt_max']}..{v['alt_min']} m{mark}")
        if sent is not None:
            lines.append(f"  gonderilen: {sent!r}  ilk gecerli okuma {self._qr_first_alt_m:.1f} m")
        for ln in lines:
            logger.info(ln)
        path = getattr(config, "QR_READ_REPORT_PATH", "")
        if path:
            try:
                import json
                with open(path, "a", encoding="utf-8") as f:
                    f.write(json.dumps(report, ensure_ascii=False) + "\n")
            except OSError as e:
                logger.warning("QR raporu dosyaya yazilamadi (%s): %s", path, e)
        return report

    async def on_enter(self, mission: MissionController) -> None:
        self._live.start()
        tel = mission.telemetry.get()

        # Giriş irtifası doğrulaması — çok alçaksa reddet
        if tel.rel_alt_m < config.DIVE_MIN_ENTRY_ALTITUDE_M:
            logger.error(
                "Dive entry rejected: alt %.1fm < min %.1fm",
                tel.rel_alt_m, config.DIVE_MIN_ENTRY_ALTITUDE_M,
            )
            raise ValueError("Insufficient altitude for dive")

        self._entry_time = time.monotonic()
        # Duvar saati burada yakalanmalı; sonradan yeniden oluşturmak kaymaya
        # açıktır. Bu, görev paketinin başlangıç zamanıdır.
        self._entry_wall = time.time()
        self._entry_alt_m = tel.rel_alt_m

        logger.info(
            "DIVE INITIATED — entry_alt=%.1fm, pitch=%.1f°, throttle=%.2f, "
            "pull_up_alt=%.1fm, max_duration=%.1fs",
            self._entry_alt_m,
            config.DIVE_PITCH_DEG,
            config.DIVE_THROTTLE,
            config.DIVE_PULL_UP_ALTITUDE_M,
            config.DIVE_MAX_DURATION_S,
        )

    async def on_exit(self, mission: MissionController) -> None:
        self._live.stop()
        elapsed = time.monotonic() - self._entry_time
        logger.info("Exiting DIVE after %.1fs", elapsed)
        # Rapor ASLA dalıştan çıkışı bozmamalı.
        try:
            self._read_report(mission)
        except Exception as e:  # noqa: BLE001
            logger.warning("QR raporu olusturulamadi: %s", e)

    async def update(self, mission: MissionController) -> None:
        tel = mission.telemetry.get()
        elapsed = time.monotonic() - self._entry_time

        # Okumalar HER ŞEYDEN ÖNCE toplanır: aşağıdaki erken çıkışlar (zaman
        # aşımı, bayat konum, taban) bu tikte gelen okumaları kaçırmasın.
        self._collect_reads(mission, tel, self._fresh_qr(mission))

        # 1. Kesin süre sınırı — dalış azami süreyi aşarsa PULL UP yap
        #    DÜZELTME: bu eskiden ABORT'a gidiyordu, o da burun 55 derece
        #    aşağıdayken ve hiç irtifa payı yokken RTL komutu veriyordu. Dalıştan
        #    tek güvenli çıkış pull-up'tır; sonrası onun ardından gelebilir.
        if elapsed > config.DIVE_MAX_DURATION_S:
            logger.error("DIVE timeout after %.1fs — PULL_UP", elapsed)
            self._record_report_if_any(mission)
            from states.pull_up_state import PullUpState

            await mission._change_state(PullUpState())
            return

        # 1b. DÜZELTME: bayat irtifa koruması.
        #     Aşağıdaki taban tel.rel_alt_m'ye güvenir. Konum akışı dalışın
        #     ortasında takılırsa bu sayı tabanın ÜSTÜNDE donar ve uçak artık
        #     doğru olmayan bir değere göre dalmaya devam eder.
        #     Savunmacı okunur (bkz. _gps_roll): alanı olmayan bir telemetri
        #     nesnesi dalışı çökertmemelidir.
        pos_t = getattr(tel, "position_update_time", None)
        if pos_t:
            pos_age = time.monotonic() - pos_t
            if pos_age > config.DIVE_MAX_POSITION_AGE_S:
                logger.error(
                    "Position telemetry stale in DIVE (%.2fs > %.2fs), last "
                    "alt=%.1fm — PULL_UP",
                    pos_age, config.DIVE_MAX_POSITION_AGE_S, tel.rel_alt_m,
                )
                self._record_report_if_any(mission)
                from states.pull_up_state import PullUpState

                await mission._change_state(PullUpState())
                return

        # 2. İrtifa tabanı koruması — pull-up'ı tetikle
        if tel.rel_alt_m <= config.DIVE_PULL_UP_ALTITUDE_M:
            # ⚠️ TABANA GEÇERLİ BİR TESPİTLE ULAŞIRSAK PAKETİ KAYBETME.
            #    Normalde 35 m devam eşiği (3b) önce tetiklenir. Ama hızlı bir
            #    alçalmada tek bir tik 36 m'den 29 m'ye atlayabilir ve o zaman
            #    önce BU dal çalışır. Paket burada da damgalanmazsa gerçekten
            #    okunmuş bir QR sessizce çöpe atılır.
            #
            if self._qr_detection is not None:
                self._finalize_report(mission)
                logger.info(
                    "Altitude floor (%.1fm) reached BEFORE the continue "
                    "threshold -- packet recorded anyway (%d valid frames, QR=%r)",
                    tel.rel_alt_m, self._qr_detect_count,
                    self._qr_detection.get("qr_text"),
                )
            else:
                logger.info(
                    "Pull-up altitude reached (%.1fm), QR NOT READ. -> PULL_UP",
                    tel.rel_alt_m,
                )
            from states.pull_up_state import PullUpState

            await mission._change_state(PullUpState())
            return

        qr = self._fresh_qr(mission)

        # 3. Görev hedefine ulaşıldı mı?
        #    ⚠️ Şartname (s.18) açıktır: QR'ı OKUMAK yeterli değildir.
        #       "QR kodun sınırları TAMAMEN hedef alan içinde olmalıdır" ve
        #       "sınır değerlendirmesinde tolerans tanınmaz". Bu yüzden geçiş
        #       `in_av`'ye bağlıdır. Hedef alan dışında okunan bir QR yine de
        #       ortalama için (ona yönelmek için) kullanılır ama görev tamamlandı
        #       SAYILMAZ - böyle birinde erken pull-up yapmak puanı çöpe atardı.
        #
        # 3a. GEÇERLİ TESPİTİ KAYDET, ama henüz çıkma.
        #     Her yeni tespit öncekinin üzerine yazar: uçak alçaldıkça QR büyür,
        #     bu yüzden EN SON tespit en güvenilir olandır.
        #
        # (Okumalar update() başında toplandı.)

        # 3b. TESPİTİMİZ VAR ve devam eşiğine ulaştık -> çık.
        #
        # ⚠️ Bu kontrol `qr is not None` bloğunun DIŞINDA olmalı: QR tespitten
        #    sonra kaybolsa bile (bulanıklık, kadraj) çıkış yine olmalıdır.
        #    İçeride olsaydı, son karede eksik bir QR uçağı dalmaya devam
        #    ettirirdi - sessizce ve ölümcül biçimde.
        #
        # dive_end_wall ilk tespitte değil BURADA damgalanır: şartnamedeki
        # +-1 s penceresi DALIŞ BİTİŞ zamanı etrafında tanımlıdır ve dalış
        # gerçekten burada biter. İlk tespit yaklaşık 0.34 s öncedir, rahatça
        # pencerenin içinde.
        if (self._qr_detection is not None and config.QRDIVE_PULLUP_ON_QR
                and tel.rel_alt_m <= config.QRDIVE_QR_CONTINUE_ALTITUDE_M):
            self._finalize_report(mission)
            logger.info(
                "CONTINUE complete @ alt=%.1fm -> PULL_UP  "
                "(first detection at %.1f m, %d valid frames total, QR=%r, "
                "votes=%r, confirmed=%s)",
                tel.rel_alt_m, self._qr_first_alt_m, self._qr_detect_count,
                self._qr_detection.get("qr_text"), self._qr_detection.get("qr_votes"),
                self._qr_detection.get("qr_confirmed"),
            )
            from states.pull_up_state import PullUpState

            await mission._change_state(PullUpState())
            return

        # 4. Duruş komutu - ÖNCELİK SIRASIYLA ÜÇ KATMAN
        #      1) QR görünüyor   -> görsel ortalama (en hassas)
        #      2) QR yok         -> GPS yanal yönlendirme
        #      3) telemetri yok  -> kör dalış (orijinal davranış)
        roll_cmd = config.DIVE_ROLL_DEG
        pitch_cmd = config.DIVE_PITCH_DEG
        centering = "blind"

        # TAKİP (okunmamış, yalnızca konum) mesajları yalnızca izin verilen
        # irtifanın ÜSTÜNDE dümene girer; aksi halde yokmuş gibi davranılır.
        if qr is not None and not qr.get("decoded", True):
            if (not getattr(config, "QR_TRACK_ENABLED", True)
                    or tel.rel_alt_m < getattr(config, "QR_TRACK_MIN_ALT_M", 40.0)):
                qr = None

        # ⚠️ DÜZELTME TABANI: bu irtifanın altında HİÇBİR yanal/dikey düzeltme
        #    yapılmaz (ne QR, ne takip, ne GPS); uçak sabit dalış duruşunu
        #    korur. Hedefe çok yakınken düzeltme kazanç sağlamaz, yalnızca son
        #    anda sert yatış riski getirir. Okuma ve paket bundan ETKİLENMEZ.
        correction_floor = getattr(config, "QRDIVE_CORRECTION_MIN_ALT_M", 40.0)
        if tel.rel_alt_m < correction_floor:
            qr = None
            centering = "frozen (alt<%.0f m)" % correction_floor
        elif qr is None:
            gps_roll, bearing_error, distance = self._gps_roll(tel)
            if gps_roll is not None:
                roll_cmd = gps_roll
                centering = "GPS err=%+.1f deg dist=%.0f m" % (
                    bearing_error, distance)
                gps_pitch, los_err = self._gps_pitch(tel, distance)
                if gps_pitch is not None:
                    pitch_cmd = gps_pitch
                    centering += " los_err=%+.1f" % los_err
            elif distance is not None:
                # Hedefe çok yakın: kerteriz anlamsız, bu yüzden düzeltme
                # dondurulur.
                centering = "GPS frozen (dist=%.0f m)" % distance

        if qr is not None and config.QRDIVE_QR_CENTERING:
            ex, ey = qr["error"]        # [-1,+1] aralığına normalize
            src = "QR" if qr.get("decoded", True) else "TRACK"

            # ex > 0 (QR sağda) -> sağa yatış -> POZİTİF roll
            roll_cmd = _clamp(
                ex * config.QRDIVE_QR_ROLL_GAIN,
                -config.QRDIVE_QR_MAX_ROLL_DEG,
                +config.QRDIVE_QR_MAX_ROLL_DEG,
            )
            # ey > 0 (QR aşağıda) -> burun daha aşağı -> pitch DAHA NEGATİF.
            # DIVE_PITCH_DEG etrafında dar bir banda sıkıştırılır.
            pitch_cmd = _clamp(
                config.DIVE_PITCH_DEG - ey * config.QRDIVE_QR_PITCH_GAIN,
                config.DIVE_PITCH_DEG - config.QRDIVE_QR_MAX_PITCH_DELTA_DEG,
                config.DIVE_PITCH_DEG + config.QRDIVE_QR_MAX_PITCH_DELTA_DEG,
            )
            centering = "%s ex=%+.2f ey=%+.2f in_av=%s" % (src, ex, ey, qr.get("in_av"))

        # ⚠️ KESİN BURUN-AŞAĞI SINIRI: hiçbir katman (QR, takip, GPS) burnu
        #    DIVE_MAX_NOSE_DOWN_DEG'den daha aşağı komut edemez.
        pitch_cmd = max(pitch_cmd, -config.DIVE_MAX_NOSE_DOWN_DEG)

        # Duruş komutu HER TİKTE gönderilmelidir - komut akışı durursa MAVSDK
        # offboard önceki moda geri döner.
        try:
            await mission.vehicle.set_attitude(
                roll_deg=roll_cmd,
                pitch_deg=pitch_cmd,
                yaw_rate_deg_s=0.0,
                thrust=config.DIVE_THROTTLE,
            )
        except VehicleCommandError as e:
            logger.error("Attitude command failed in DIVE: %s — aborting", e)
            from states.abort_state import AbortState

            await mission._change_state(AbortState())
            return

        dive_text = (
            f"[DIVE] alt={tel.rel_alt_m:.1f}m "
            f"elapsed={elapsed:.1f}s "
            f"pitch={tel.pitch_deg} "
            f"v_ground={ground_speed_m_s(tel.vel_north_m_s, tel.vel_east_m_s)} m/s "
            f"v_down={tel.vel_down_m_s} m/s "
            # ⚠️ HANGİ KATMANIN UÇTUĞU LOGLANMALIDIR: bu olmadan "dalış neden
            #    ıskaladı" sorusu kayıttan cevaplanamaz.
            f"| guidance={centering} roll={roll_cmd:+.1f} pitch_cmd={pitch_cmd:+.1f}"
        )

        self._live.update(dive_text)
        logger.info(dive_text, extra={"tick": True})
