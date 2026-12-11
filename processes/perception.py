from __future__ import annotations

from enum import Enum
import multiprocessing as mp
import logging
import socket
import struct
import time
import math
import datetime

import numpy as np
import cv2

from qr_decoder import decode_qr
from qr_tracker import QRTracker
from logger import setup_logger
import config

logger = logging.getLogger("Perception")


def polygon_to_corners(polygon, x0: int, y0: int, scale: int):
    """
    Dekoderin köşe listesi -> QR'ın 4 köşesi, TAM KARE koordinatlarında,
    tutarlı bir sırayla.

    Girdi noktaları (x, y) demeti ya da .x/.y alanlı nesne olabilir (zxing
    büyütülmüş görüntüde okuduğunda `scale` 1'den küçük bir float olur).

    NEDEN: `barcode.rect` eksene hizalı bir sınırlayıcı kutudur. 55 derecelik
    bir dalıştan bakıldığında, kod yerde döndürülmüşken, QR görüntüde bir KARE
    değil bir DÖRTGENDİR. Kutu bu dörtgeni kapsar, bu yüzden QR'dan büyüktür
    -- dönüş açısına bağlı olarak %41'e kadar. `barcode.polygon` QR'ın dört
    gerçek köşesini verir ve pyzbar bunu ZATEN döndürüyor. Biz çöpe atıyorduk.

    Döndürülen sıra: merkez etrafındaki açıya göre sıralanır (tutarlı bir
    dönüş yönü), sonra sol üste en yakın köşeden başlayacak şekilde döndürülür.
    Bu, aynı sahne için aynı çıktıyı garanti eder; hata ayıklamayı ve poz
    kestirimini yönetilebilir kılar.

    ⚠️ Bu sıra TUTARLIDIR ama KANONİK değildir: hangi köşenin QR'ın kendi
       "sol üstü" olduğunu söylemez. solvePnP buna ihtiyaç duyar ve bu bilgi
       bulucu desenlerden (finder pattern) gelmelidir.

    Döndürür: [[x,y] x 4]  ya da  None (dejenere tespit).
    """
    if polygon is None:
        return None
    # Dekoder hasarlı ya da çok çarpık kodlar için 4'ten farklı sayıda nokta
    # döndürebilir.
    if len(polygon) != 4:
        return None

    def _xy(p):
        return (p.x, p.y) if hasattr(p, "x") else (p[0], p[1])

    pts = [(x0 + _xy(p)[0] * scale, y0 + _xy(p)[1] * scale) for p in polygon]

    cx = sum(p[0] for p in pts) / 4.0
    cy = sum(p[1] for p in pts) / 4.0
    pts.sort(key=lambda p: math.atan2(p[1] - cy, p[0] - cx))

    # Deterministik başlangıç noktası: sol üste en yakın köşe (en küçük
    # x+y).
    start = min(range(4), key=lambda i: pts[i][0] + pts[i][1])
    pts = pts[start:] + pts[:start]

    return [[int(round(p[0])), int(round(p[1]))] for p in pts]


def quad_center(corners):
    """
    KÖŞEGENLERİN KESİŞİMİ = karenin görüntüde göründüğü haliyle gerçek merkezi.

    ⚠️ KÖŞELERİN ORTALAMASINI ALMAYIN. Perspektif altında bu yanlıştır.
       İzdüşümsel geometrinin koruduğu şey şudur: bir karenin merkezi
       köşegenlerinin kesişimidir -- ve düz çizgiler perspektif altında düz
       kaldığı için GÖRÜNTÜDEKİ köşegenlerin kesişimi merkezin görüntüsüdür.
       Köşelerin ortalaması ise ağırlık merkezidir ve bir yamukta ağırlık
       merkezi merkezden kayar.

    `corners` sıralı olmalıdır (polygon_to_corners'ın çıktı sırası), böylece
    p0-p2 ve p1-p3 köşegenler olur.

    Döndürür: (x, y) float  ya da  None.
    """
    if not corners or len(corners) != 4:
        return None
    (x1, y1), (x2, y2), (x3, y3), (x4, y4) = (
        corners[0], corners[1], corners[2], corners[3])

    # Köşegen 1: p0->p2   Köşegen 2: p1->p3   (a*x + b*y = c biçiminde)
    a1, b1 = y3 - y1, x1 - x3
    c1 = a1 * x1 + b1 * y1
    a2, b2 = y4 - y2, x2 - x4
    c2 = a2 * x2 + b2 * y2

    det = a1 * b2 - a2 * b1
    if abs(det) < 1e-9:          # dejenere: köşegenler paralel ya da çakışık
        return None
    return ((b2 * c1 - b1 * c2) / det, (a1 * c2 - a2 * c1) / det)


def quad_in_av(corners, av_x1, av_y1, av_x2, av_y2) -> bool:
    """
    QR'ın dört köşesinin hepsi hedef alanın içinde mi?

    ⚠️ DÜRÜST NOT - BU FONKSİYON HİÇBİR KARARI DEĞİŞTİRMEZ.
       Bu çalışmanın önceki bir sürümü "kutu QR'dan 2 kata kadar büyük olduğu
       için geçerli bir vuruş reddedilebilir" diye savunuyordu. Bu YANLIŞTI ve
       ölçüm bunu çürüttü (tests/test_center.py, 41 konum ve açı, sıfır
       uyuşmazlık).

       Nedeni: hedef alan EKSENE HİZALI bir dikdörtgendir. Dışbükey bir dörtgen
       böyle bir dikdörtgenin içindedir <=> dört köşesinin hepsi içindedir <=>
       o köşelerin min/max'ı içindedir. Köşelerin min/max'ı da tam olarak
       sınırlayıcı kutudur. Yani iki test MATEMATİKSEL OLARAK AYNIDIR; kutunun
       iki kat ALANA sahip olması bunu değiştirmez. Ölçüldü: pyzbar'ın `rect`'i
       polygon bbox'ına eşit, aradaki fark 0 px.

       Yine de duruyor çünkü: (a) niyeti belirtir -- test edilen şey QR'ın
       kendi sınırıdır, (b) hedef alan bir gün eksene hizalı olmaktan çıkarsa
       doğru kalır, (c) poz kestirimi köşelere zaten ihtiyaç duyar.
    """
    return all(av_x1 <= px <= av_x2 and av_y1 <= py <= av_y2
               for px, py in corners)

class PerceptionMode(Enum):
    QR   = "qr"
    YOLO = "yolo"
    BOTH = "both"

class PerceptionProcess(mp.Process):
    """
    Tek bir süreçte QR ve/veya YOLO tespiti, HUD bindirmesiyle birlikte.

    Komut kuyruğu mesajları:
        {"cmd": "start"}                            -> tespiti etkinleştir
        {"cmd": "stop"}                             -> tespiti durdur
        {"cmd": "set_mode", "mode": "qr|yolo|both"} -> modu değiştir
        {"cmd": "kill"}                             -> süreci sonlandır

    Sonuç kuyruğu mesajları:
        {"type": "qr",   "data": "<metin>"}
        {"type": "yolo", "data": [{"label": str, "conf": float, "box": [x,y,w,h]}, ...]}
    """

    def __init__(
        self,
        command_queue: mp.Queue,
        result_queue: mp.Queue,
        host: str = "127.0.0.1",
        port: int = 5005,
        mode: PerceptionMode = PerceptionMode.QR,
        yolo_model_path: str = "yolov8n.pt",
    ) -> None:
        super().__init__(name="perception_process", daemon=True)
        self.command_queue  = command_queue
        self.result_queue   = result_queue
        self.host           = host
        self.port           = port
        self._mode          = mode
        self.yolo_model_path = yolo_model_path

        self._start_event = mp.Event()
        self._stop_event  = mp.Event()
        # Mod süreçler arasında paylaşılabilsin diye Value + Lock.
        self._mode_value  = mp.Value("i", mode.value == "yolo" and 1 or
                                         mode.value == "both" and 2 or 0)

    # ------------------------------------------------------------------
    # Sürecin giriş noktası
    # ------------------------------------------------------------------
    def run(self) -> None:
        setup_logger(level=logging.INFO, log_to_file=False)

        # YOLO'yu yalnızca gerçekten gerektiğinde import et.
        yolo_model = self._load_yolo_if_needed()

        qr_seen = set()
        self._tracker = QRTracker()
        self._last_text = None
        self._frames_skipped = 0

        # FPS göstergesi için.
        prev_time    = time.time()
        fps_smoothed = 0.0

        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server_socket.bind((self.host, self.port))
        server_socket.listen(1)
        server_socket.settimeout(1.0)

        logger.info("PerceptionProcess listening on %s:%d  mode=%s", self.host, self.port, self._mode.value)

        if getattr(config, "QR_SHOW_WINDOW", False):
            cv2.namedWindow("Perception View", cv2.WINDOW_NORMAL)
            # WINDOW_NORMAL'ın varsayılanı 400x300: 1920x1080 kare ~5 kat
            # küçülüyor ve HUD yazıları okunmaz hâle geliyordu (WSLg'de
            # gözlendi, "MODE: QR" / "WAITING FOR START" seçilemiyordu).
            cv2.resizeWindow("Perception View", 960, 540)

        conn        = None
        data_buffer  = b""
        payload_size = struct.calcsize(">L")

        try:
            while not self._stop_event.is_set():
                self._drain_commands()

                if conn is None:
                    try:
                        conn, addr = server_socket.accept()
                        logger.info("Sender connected: %s", addr)
                        data_buffer = b""
                    except socket.timeout:
                        continue

                try:
                    data_buffer = self._recv_exactly(conn, data_buffer, payload_size)
                    msg_size    = struct.unpack(">L", data_buffer[:payload_size])[0]
                    data_buffer = data_buffer[payload_size:]

                    data_buffer = self._recv_exactly(conn, data_buffer, msg_size)
                    frame_data  = data_buffer[:msg_size]
                    data_buffer = data_buffer[msg_size:]

                    # ⚠️ YALNIZCA EN TAZE KARE. İşleme kameradan yavaşsa kareler
                    #    soket tamponunda birikir ve her işlenen kare bir
                    #    öncekinden daha ESKİ olur; dalış kontrolcüsüne giden QR
                    #    konumu saniyelerce geride kalabilir. Tamponda tam bir
                    #    sonraki kare hazırsa bu kare atlanır.
                    if getattr(config, "PERCEPTION_LATEST_FRAME_ONLY", True):
                        frame_data, data_buffer, skipped = self._latest_frame(
                            conn, frame_data, data_buffer, payload_size)
                        self._frames_skipped += skipped
                    frame_t = time.monotonic()

                    np_arr = np.frombuffer(frame_data, dtype=np.uint8)
                    frame  = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
                    if frame is None:
                        continue

                    # Kare merkezi, YOLO kilitlenme çizgisi tarafından kullanılır.
                    h, w = frame.shape[:2]
                    center_x, center_y = w // 2, h // 2

                    # --- FPS ---
                    now_t = time.time()
                    dt = now_t - prev_time
                    prev_time = now_t
                    if dt > 0:
                        inst_fps = 1.0 / dt
                        # Basit üstel yumuşatma, göstergenin titremesini
                        # önlemek için.
                        fps_smoothed = fps_smoothed * 0.9 + inst_fps * 0.1 if fps_smoothed > 0 else inst_fps

                    # --- Tespit: HER karede çalışır ---
                    # (Önceki bir sürüm bir scan_interval ile kare atlıyordu,
                    #  bu da davranışın tutarsız görünmesine yol açıyordu. Artık
                    #  start aktifken her kare işleniyor.)
                    if self._start_event.is_set():
                        mode = self._current_mode()

                        if mode in (PerceptionMode.QR, PerceptionMode.BOTH):
                            qr_seen = self._process_qr(frame, qr_seen, frame_t)
                        if mode in (PerceptionMode.YOLO, PerceptionMode.BOTH):
                            if yolo_model is None:
                                yolo_model = self._load_yolo_if_needed()
                            self._process_yolo(frame, yolo_model, center_x, center_y)
                    else:
                        self._draw_text(frame, "WAITING FOR START...", (w // 2 - 150, h // 2),
                                         0.8, (0, 0, 255), thickness=2)

                    # --- HUD bindirmesi (her zaman çizilir) ---
                    self._draw_hud(frame, w, h, fps_smoothed)

                    if getattr(config, "QR_SHOW_WINDOW", False):
                        cv2.imshow("Perception View", frame)
                        if cv2.waitKey(1) & 0xFF == ord("q"):
                            self._stop_event.set()

                except (socket.error, struct.error) as e:
                    logger.warning("Connection lost: %s  - waiting for reconnect.", e)
                    if conn:
                        conn.close()
                    conn = None

        except KeyboardInterrupt:
            pass
        finally:
            if conn:
                conn.close()
            server_socket.close()
            if getattr(config, "QR_SHOW_WINDOW", False):
                cv2.destroyAllWindows()

    # ------------------------------------------------------------------
    # HUD çizimi
    # ------------------------------------------------------------------
    def _draw_text(self, frame, text, org, scale, color, thickness=2):
        """
        Metni iki kez çiz: önce kalın siyah bir dış hat, sonra üstüne renkli
        karakterler. Bu, metni her arka planda -- çimen, gökyüzü ya da QR'ın
        kendisi -- keskin ve okunabilir tutar.
        """
        cv2.putText(frame, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale,
                    (0, 0, 0), thickness + 2, cv2.LINE_AA)
        cv2.putText(frame, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale,
                    color, thickness, cv2.LINE_AA)

    # Çizgi kalınlığı sınırı. Yarışma şartnamesi bindirme çizgilerini 3 px ile
    # sınırlar; buna uymanın bedeli yok ve ince bir bindirme hedefin daha azını
    # gizler; bu, QR okuma eşiğinde yalnızca ~70 px genişliğindeyken önemlidir.
    # 4 px'lik bir kutu eskiden onun kayda değer bir kısmını kapatıyordu.
    _MAX_LINE_PX = 3

    def _draw_qr_overlay(self, frame, corners, box, center, color,
                         data: str, in_av: bool, source: str,
                         decoded: bool = True) -> None:
        """Tespit edilen QR'ı çiz: gerçek dörtgen, köşegenler, merkez.

        NEDEN EKSENE HİZALI KUTU DEĞİL
        -----------------------------
        Dedektör QR'ın dört gerçek köşesini döndürür. Onun yerine sınırlayıcı
        kutuyu çizmek bunu çöpe atar ve kutu kötü bir vekildir: gerçek dörtgene
        göre ölçülen şişme, yalnızca perspektifte 1.02x ama 45 derece dönüşte
        2.00x. Kutuyu şişiren DÖNÜŞTÜR, perspektif değil. Dik bir dalışta
        çizilen kutu, çevrelediğini iddia ettiği şeyin iki katı alana sahip
        olabilir.

        Merkez işareti kutunun orta noktası değil, KÖŞEGENLERİN KESİŞİMİDİR.
        Perspektif altında uzak kenar kısalır, bu yüzden köşelerin ortalaması ona
        doğru kayar. Ölçülen fark: tam karşıdan 0.0 px, gerçekçi bir dalışta
        2.8 px, agresif açılarda 9.2 px.

        Dedektör dejenere bir polygon döndürdüğünde sınırlayıcı kutuya geri döner
        -- nadirdir, ama bindirme yok olmak yerine kademeli olarak kötüleşmelidir.
        """
        x, y, bw, bh = box
        cx, cy = center
        t = self._MAX_LINE_PX

        if corners:
            pts = np.array(corners, dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(frame, [pts], True, color, t, cv2.LINE_AA)
            # Köşegenler: perspektifi doğrudan gösterirler -- eğik bir hedefte
            # iki yarı gözle görülür şekilde eşitsizdir, ki sınırlayıcı kutunun
            # yok ettiği bilgi tam olarak budur.
            cv2.line(frame, tuple(corners[0]), tuple(corners[2]),
                     color, 1, cv2.LINE_AA)
            cv2.line(frame, tuple(corners[1]), tuple(corners[3]),
                     color, 1, cv2.LINE_AA)
            # Köşe indeks etiketleri sıralamayı görünür kılar. Sıralama
            # kozmetik değildir: solvePnP köşeleri bilinen bir sırada ister ve
            # sessizce döndürülmüş bir sıralama makul görünen ama yanlış bir
            # poz üretir.
            for i, (px, py) in enumerate(corners):
                cv2.circle(frame, (int(px), int(py)), 5, color, -1, cv2.LINE_AA)
                self._draw_text(frame, str(i), (int(px) + 8, int(py) - 8),
                                0.45, color, thickness=1)
        else:
            cv2.rectangle(frame, (x, y), (x + bw, y + bh), color, t, cv2.LINE_AA)

        # Merkez artısı, QR modüllerini kapatmasın diye ince çizilir.
        icx, icy = int(round(cx)), int(round(cy))
        cv2.line(frame, (icx - 12, icy), (icx + 12, icy), color, 1, cv2.LINE_AA)
        cv2.line(frame, (icx, icy - 12), (icx, icy + 12), color, 1, cv2.LINE_AA)

        # Ana etiket içerik (payload) değil, DURUMDUR.
        #
        # Taşıdığı ayrım görev kuralının ta kendisidir: QR'ı okumak yeterli
        # değildir, kod TAMAMEN hedef alan içinde olmalıdır. Kenardan taşan
        # bir QR'ı okuyan bir kare başarı gibi görünür ama değildir. İçeriği
        # başlık olarak basmak bunu bulanıklaştırıyordu -- metin her iki
        # durumda da aynı görünüyordu.
        if not decoded:
            status = "TRACKING (not decoded)"
        else:
            status = "MISSION COMPLETE" if in_av else "DECODED - OUTSIDE TARGET AREA"
        self._draw_text(frame, status, (x, y - 12), 0.8, color)

        # Okunan içerik kalıyor, bir satır aşağıda ve daha küçük. Görev
        # paketine giren değer budur, bu yüzden teşhis için görünür olmalıdır
        # -- yalnızca başlık olarak değil.
        #
        # Kaynak etiketi: dört köşe kullanılabildiğinde "quad", yedek yol
        # çalıştığında "box". Bu olmadan dejenere bir tespit kayıtta iyi bir
        # tespitle tıpatıp aynı görünür.
        self._draw_text(frame, "%s   src=%s" % (data[:24], source),
                        (x, y + bh + 22), 0.5, color, thickness=1)

    def _draw_hud(self, frame, w: int, h: int, fps: float) -> None:
        mode_str = f"MODE: {self._current_mode().name}"
        time_str = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-4]
        fps_str  = f"FPS: {fps:4.1f}"

        # Sol üst: mod
        self._draw_text(frame, mode_str, (20, 36), 0.75, (0, 255, 255))

        # Sağ üst: saat
        (tw, _), _ = cv2.getTextSize(time_str, cv2.FONT_HERSHEY_SIMPLEX, 0.75, 2)
        self._draw_text(frame, time_str, (w - tw - 20, 36), 0.75, (0, 255, 255))

        # Sağ alt: FPS
        (fw, _), _ = cv2.getTextSize(fps_str, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
        self._draw_text(frame, fps_str, (w - fw - 20, h - 20), 0.6, (200, 200, 200))

        # --- Hedef alan: sağ ve solda %25, üstte ve altta %10 boşluk ---
        # ⚠️ Bu eskiden `w // 6` (= %16.7) olarak çiziliyordu, yanındaki yorum ise
        #    %25 diyordu. QR taraması artık BU kutuya kırpılıyor, bu yüzden
        #    ikisi tek bir yerden gelmeli -- aksi halde ekranda gördüğünüz kutu
        #    ile gerçekte taranan bölge birbirinden kopar ve baktığınız şey
        #    `in_av` kararıyla örtüşmez olur.
        x1, y1, x2, y2 = self._av_bounds(w, h)

        box_color = (0, 255, 0)
        cv2.rectangle(frame, (x1, y1), (x2, y2), box_color, 2, cv2.LINE_AA)
        self._draw_text(frame, "AV", (x1 + 8, y1 + 26), 0.6, box_color, thickness=1)

        # --- QR tarama bölgesi (hedef alan + pay), kesikli gri ---
        # Görsel hata ayıklama: dekoderin gerçekte nereye baktığını gösterir.
        if getattr(config, "QR_SCAN_ENABLED_ROI", True):
            sx1, sy1, sx2, sy2 = self._scan_bounds(w, h)
            dash, gap = 18, 12
            for xx in range(sx1, sx2, dash + gap):
                x_end = min(xx + dash, sx2)
                cv2.line(frame, (xx, sy1), (x_end, sy1), (170, 170, 170), 1, cv2.LINE_AA)
                cv2.line(frame, (xx, sy2), (x_end, sy2), (170, 170, 170), 1, cv2.LINE_AA)
            for yy in range(sy1, sy2, dash + gap):
                y_end = min(yy + dash, sy2)
                cv2.line(frame, (sx1, yy), (sx1, y_end), (170, 170, 170), 1, cv2.LINE_AA)
                cv2.line(frame, (sx2, yy), (sx2, y_end), (170, 170, 170), 1, cv2.LINE_AA)
            self._draw_text(frame, "QR SCAN", (sx1 + 8, sy1 - 10), 0.5,
                            (170, 170, 170), thickness=1)

        # Kare merkezinde küçük bir nişangâh.
        cx, cy = w // 2, h // 2
        r = 10
        cv2.line(frame, (cx - r, cy), (cx + r, cy), box_color, 1, cv2.LINE_AA)
        cv2.line(frame, (cx, cy - r), (cx, cy + r), box_color, 1, cv2.LINE_AA)

    # ------------------------------------------------------------------
    # QR işleme
    # ------------------------------------------------------------------
    def _av_bounds(self, w: int, h: int):
        """
        Hedef alan sınırları (şartname: yatayda %25, dikeyde %10).

        Not: config'den `getattr` ile okunur, böylece bu dosya hedef alan
        sabitlerinden ÖNCEKİ eski bir config.py ile de çalışır -- şartname
        değerleri varsayılandır. Bu, iki dosyayı birbirinden bağımsız olarak
        taşınabilir tutar.
        """
        av_x1 = int(w * getattr(config, "AV_MARGIN_X", 0.25))
        av_y1 = int(h * getattr(config, "AV_MARGIN_Y", 0.10))
        return av_x1, av_y1, w - av_x1, h - av_y1

    def _scan_bounds(self, w: int, h: int):
        """
        QR taranacak bölge: hedef alan artı pay.

        Bilerek tam hedef alana KIRPMIYORUZ. Kenardan taşan bir QR kırpılmış
        kalıntısından yine okunur, kutusu sınırla aynı hizada görünür ve aslında
        DIŞARIDA olan bir QR içeride olarak bildirilir. Bu yüzden geniş tarıyor
        ve ardından katı bir içerme testi uyguluyoruz.
        """
        av_x1, av_y1, av_x2, av_y2 = self._av_bounds(w, h)
        pad = float(getattr(config, "QR_SCAN_AV_PAD", 0.08))
        pad_x = int(w * pad)
        pad_y = int(h * pad)
        return (max(0, av_x1 - pad_x), max(0, av_y1 - pad_y),
                min(w, av_x2 + pad_x), min(h, av_y2 + pad_y))

    def _process_qr(self, frame: np.ndarray, seen: set, frame_t: float | None = None) -> set:
        """
        Hedef alanı KIRPARAK QR tara.

        ⚠️ DEĞİŞTİ: eski kod `w > 800` olduğunda TÜM KAREYİ yarıya indiriyordu.
           Bu pyzbar'ı hızlandırır ama QR'ın piksel boyutunu da yarıya indirir,
           bu da okuma menzilini kısaltır -- yaklaşık %30'luk bir kayıp ölçüldü.
           Kırpma aynı hızlanmayı sağlar ve hiç çözünürlük kaybettirmez: hedef
           alan zaten genişliğin %50'si ile yüksekliğin %80'i, piksellerin
           yaklaşık %40'ı.
        """
        h, w = frame.shape[:2]
        av_x1, av_y1, av_x2, av_y2 = self._av_bounds(w, h)

        if getattr(config, "QR_SCAN_ENABLED_ROI", True):
            x0, y0, x3, y3 = self._scan_bounds(w, h)
        else:
            x0, y0, x3, y3 = 0, 0, w, h

        # Gri dönüşüm TAM karede bir kez: takip de aynı gri kareyi kullanır.
        gray_full = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        roi = gray_full[y0:y3, x0:x3]
        if roi.size == 0:
            return seen

        scale = max(1, int(getattr(config, "QR_SCAN_DOWNSCALE", 1)))
        if scale > 1:
            roi = cv2.resize(roi, (roi.shape[1] // scale, roi.shape[0] // scale),
                             interpolation=cv2.INTER_AREA)

        if frame_t is None:
            frame_t = time.monotonic()

        # QR'ın yeri biliniyorsa (takip aktif) önce YALNIZCA onun etrafındaki
        # küçük pencerede oku: tam ROI'nin 2x büyütülmüş taraması ~18 ms, küçük
        # pencere birkaç ms. Orada bulunamazsa bu karede tam tarama YAPILMAZ ve
        # takip devreye girer; takip düşerse sonraki kare yine tam taranır.
        results = None
        tracking = (getattr(config, "QR_TRACK_ENABLED", True)
                    and self._tracker.active and scale == 1)
        if tracking:
            wx0, wy0, wx1, wy1 = self._tracker.window(gray_full.shape)
            wx0, wy0 = max(wx0, x0), max(wy0, y0)
            wx1, wy1 = min(wx1, x3), min(wy1, y3)
            if wx1 > wx0 and wy1 > wy0:
                win = decode_qr(gray_full[wy0:wy1, wx0:wx1])
                # Köşeleri ROI koordinatlarına çevir (aşağıdaki ortak yol ROI
                # ofsetini (x0, y0) ekler).
                results = [(t, [(px + wx0 - x0, py + wy0 - y0) for px, py in pts])
                           for t, pts in win]
        if results is None:
            results = decode_qr(roi)

        for data, polygon in results:
            # ROI ofsetini ve küçültmeyi geri al -> TAM KARE köşeleri.
            corners = polygon_to_corners(polygon, x0, y0, scale)
            self._publish_qr(frame, data, corners, w, h, av_x1, av_y1, av_x2,
                             av_y2, frame_t, decoded=True)
            if corners and getattr(config, "QR_TRACK_ENABLED", True):
                self._tracker.on_decode(gray_full, corners, frame_t)
            self._last_text = data

            if data not in seen:
                seen.add(data)
                logger.info("QR locked: %s", data)
            # İlk geçerli QR yeterli (sahada tek yer hedefi var).
            return seen

        # --- Okuma YOK: son okumadan beri takip (ekstra sistem) ---
        # Yalnızca dümen için; mesaj decoded=False taşır ve dive_state onu
        # puan/paket için ASLA saymaz. İrtifa kapısı dive_state'tedir.
        if getattr(config, "QR_TRACK_ENABLED", True) and self._tracker.active:
            corners = self._tracker.track(gray_full, frame_t)
            if corners is not None:
                self._publish_qr(frame, self._last_text or "", corners, w, h,
                                 av_x1, av_y1, av_x2, av_y2, frame_t,
                                 decoded=False)
            else:
                logger.debug("QR track dropped: %s", self._tracker.last_fail)
        return seen

    def _publish_qr(self, frame, data, corners, w, h, av_x1, av_y1, av_x2,
                    av_y2, frame_t, decoded: bool) -> None:
        """Bir QR konumunu çiz ve göreve yayınla (okuma ya da takip)."""
        if corners:
            xs = [c[0] for c in corners]; ys = [c[1] for c in corners]
            x, y = min(xs), min(ys)
            bw, bh = max(xs) - x, max(ys) - y
        else:
            return

        # --- Merkez ve in_av, ikisi de gerçek dörtgenden ---
        # MERKEZ: kutunun orta noktası değil, köşegenlerin kesişimi.
        # Perspektif altında ikisi ayrışır (2.8 px gerçekçi dalışta, 9.2 px
        # agresif açıda ölçüldü). in_av: hedef alan eksene hizalı olduğu için
        # kutu testiyle aynıdır (bkz. quad_in_av).
        qc = quad_center(corners)
        if qc is not None:
            in_av = quad_in_av(corners, av_x1, av_y1, av_x2, av_y2)
            cx, cy = qc
            source = "quad" if decoded else "track"
        else:
            in_av = (x >= av_x1 and y >= av_y1
                     and (x + bw) <= av_x2 and (y + bh) <= av_y2)
            cx, cy = x + bw / 2.0, y + bh / 2.0
            source = "box" if decoded else "track"

        # Yeşil: okundu + hedef alan içinde. Turuncu: okundu ama dışarıda.
        # Camgöbeği: TAKİP (okunmadı, yalnızca konum).
        if not decoded:
            color = (255, 255, 0)
        else:
            color = (0, 255, 0) if in_av else (0, 165, 255)
        self._draw_qr_overlay(frame, corners, (x, y, bw, bh), (cx, cy),
                              color, data, in_av, source, decoded)

        # Normalize hata: ex>0 QR sağda, ey>0 aşağıda (görüntüde y aşağı büyür).
        ex = (cx - w / 2.0) / (w / 2.0)
        ey = (cy - h / 2.0) / (h / 2.0)

        # ⚠️ HER karede yayınlanır (eskiden yalnızca ilk görüldüğünde
        #    gönderiliyordu ve dalışı ortalamak imkânsızdı).
        # "frame_t": karenin ALINDIĞI an (monotonic). Görev bayatlığı buna
        # göre ölçer; kuyrukta bekleme süresi de yaşa dahil olur.
        self.result_queue.put_nowait({
            "type":    "qr",
            "data":    data,
            "decoded": bool(decoded),      # False = takip, puan için sayılmaz
            "box":     [int(x), int(y), int(bw), int(bh)],
            "corners": corners,            # [[x,y] x 4]
            "center":  [int(round(cx)), int(round(cy))],
            "error":   [round(ex, 4), round(ey, 4)],
            "frame":   [int(w), int(h)],
            "in_av":   bool(in_av),
            "src":     source,             # "quad" | "box" | "track"
            "frame_t": frame_t,
        })

    # ------------------------------------------------------------------
    # YOLO işleme
    # ------------------------------------------------------------------
    def _process_yolo(self, frame: np.ndarray, model, center_x: int, center_y: int) -> None:
        results     = model(frame, verbose=False)[0]
        detections  = []

        for box in results.boxes:
            label = model.names[int(box.cls[0])]
            conf  = float(box.conf[0])
            x1, y1, x2, y2 = map(int, box.xyxy[0])

            # Tespit edilen hedefin merkezi.
            target_cx = (x1 + x2) // 2
            target_cy = (y1 + y2) // 2

            detections.append({
                "label": label,
                "conf":  round(conf, 3),
                "box":   [x1, y1, x2 - x1, y2 - y1],
            })

            # Sınırlayıcı kutu ve etiket, keskin bir bindirme için kenar yumuşatmalı.
            cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 80, 0), 2, cv2.LINE_AA)
            self._draw_text(frame, f"{label} %{int(conf*100)}", (x1, y1 - 8), 0.6, (255, 80, 0))

            # Hedef merkezinde nokta.
            cv2.circle(frame, (target_cx, target_cy), 4, (0, 0, 255), -1, cv2.LINE_AA)

            # Kare merkezinden (uçak) hedefe kilitlenme çizgisi.
            cv2.line(frame, (center_x, center_y), (target_cx, target_cy), (0, 0, 255), 2, cv2.LINE_AA)

        if detections:
            logger.debug("YOLO detections: %d target(s)", len(detections))
            self.result_queue.put_nowait({"type": "yolo", "data": detections})

    # ------------------------------------------------------------------
    # Yardımcılar
    # ------------------------------------------------------------------
    def _load_yolo_if_needed(self):
        mode = self._current_mode()
        if mode not in (PerceptionMode.YOLO, PerceptionMode.BOTH):
            return None
        try:
            from ultralytics import YOLO
            model = YOLO(self.yolo_model_path)
            logger.info("YOLO model loaded: %s", self.yolo_model_path)
            return model
        except Exception as e:
            logger.error("YOLO model could not be loaded: %s", e)
            return None

    def _current_mode(self) -> PerceptionMode:
        v = self._mode_value.value
        return [PerceptionMode.QR, PerceptionMode.YOLO, PerceptionMode.BOTH][v]

    def _latest_frame(self, conn, frame_data: bytes, buf: bytes, hdr: int):
        """Sokette hazır bekleyen daha yeni TAM kareler varsa en sonuncusunu
        döndürür. Bloklamaz: yalnızca zaten gelmiş baytları okur, yarım kare
        tamponda kalır. Döndürür: (kare, kalan_tampon, atlanan_sayısı)."""
        conn.setblocking(False)
        try:
            while True:
                try:
                    chunk = conn.recv(1 << 20)
                except (BlockingIOError, InterruptedError):
                    break
                if not chunk:
                    raise socket.error("Connection closed")
                buf += chunk
        finally:
            conn.setblocking(True)

        skipped = 0
        while len(buf) >= hdr:
            size = struct.unpack(">L", buf[:hdr])[0]
            if len(buf) < hdr + size:
                break
            frame_data = buf[hdr:hdr + size]
            buf = buf[hdr + size:]
            skipped += 1
        return frame_data, buf, skipped

    @staticmethod
    def _recv_exactly(conn: socket.socket, buf: bytes, size: int) -> bytes:
        """Tampon en az `size` bayt tutana kadar soketten okur."""
        while len(buf) < size:
            packet = conn.recv(4096)
            if not packet:
                raise socket.error("Connection closed")
            buf += packet
        return buf

    def _drain_commands(self) -> None:
        while True:
            try:
                msg = self.command_queue.get_nowait()
                if not isinstance(msg, dict):
                    continue
                cmd = msg.get("cmd")
                if cmd == "start":
                    self._start_event.set()
                    logger.info("Perception active.")
                elif cmd == "stop":
                    self._start_event.clear()
                    logger.info("Perception stopped.")
                elif cmd == "set_mode":
                    raw = msg.get("mode", "qr")
                    try:
                        new_mode = PerceptionMode(raw)
                    except ValueError:
                        logger.warning("Unknown mode: %s", raw)
                        continue
                    self._mode_value.value = [PerceptionMode.QR, PerceptionMode.YOLO,
                                               PerceptionMode.BOTH].index(new_mode)
                    logger.info("Mode changed -> %s", new_mode.value)
                elif cmd == "kill":
                    self._stop_event.set()
            except Exception:
                break
