"""Yarışma sunucu saati: ofset takibi ve zaman damgası biçimlendirme.

Bağımsız: yalnızca standart kütüphane. Otopilot yok, ağ istemcisi yok.
Taşıma katmanı (HTTP, seri port, ne olursa) başka yerde yaşar ve okumaları
basitçe `sync()` üzerinden içeri besler.

NEDEN VAR
---------
Yarışma sunucusuna gönderilen her paket bizim değil, SUNUCUNUN saatinde
bir zaman damgası taşır. Bundan iki bağımsız hata modu doğar:

1. Yanlış saati gösteren bir hakem videosu hiç değerlendirilmez.
   Şartname bu konuda açıktır: sunucu saati olmayan ya da farklı bir saat
   gösteren kayıtlar geçersiz sayılır. Bir görev kusursuz uçulup hiç puan
   almayabilir.

2. Bir kamikaze vuruşu, bildirilen dalış bitiş zamanı etrafındaki +-1
   saniyelik bir pencerede doğrulanır. Bir saniyeden büyük bir ofset hatası
   o pencereyi hedefi gerçekten gösteren karelerin dışına kaydırır.

ÖNEMLİ OLAN TASARIM KURALI
--------------------------
Ofset hiç belirlenmemişse bu modül zaman damgası üretmeyi REDDEDER. Yerel
saate geri düşmez.

Bütün mesele bu reddediştir. Sessizce yerel saate düşen eksik bir ofset,
tamamen normal görünen, her tip kontrolünden geçen ve tüm kaydı geçersiz
kılan zaman damgaları üretir. İlk denemedeki gürültülü bir hata telafi
edilebilir; sessiz bir yanlış sayı edilemez.

SAAT SEÇİMİ
-----------
Ofset `time.time()`'a değil `time.monotonic()`'e göre tutulur. Duvar
saati sıçrayabilir: NTP düzeltmesi, elle değişiklik, yaz saati. Uçuşun
ortasında bir sıçrama, bir şey olduğuna dair hiçbir işaret olmadan sonraki
her zaman damgasını kaydırırdı. Monotonik zaman yalnızca sabit bir hızla
ileri gider.

BİÇİM
-----
Sunucu ayın günü artı saati kullanır; ay ve yıl yoktur:

    {"gun": 14, "saat": 11, "dakika": 29, "saniye": 4, "milisaniye": 653}

Alan adları iletişim protokolünün parçasıdır ve Türkçe kalır.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass

__all__ = ["ServerClockError", "ServerTime", "ServerClock"]


class ServerClockError(RuntimeError):
    """Saat senkronize edilmeden bir zaman damgası istendiğinde fırlatılır."""


@dataclass(frozen=True)
class ServerTime:
    """Sunucu saatinde tek bir an."""

    gun: int
    saat: int
    dakika: int
    saniye: int
    milisaniye: int

    def as_dict(self) -> dict:
        """Tam olarak sunucunun bir pakette beklediği biçim."""
        return {
            "gun": self.gun,
            "saat": self.saat,
            "dakika": self.dakika,
            "saniye": self.saniye,
            "milisaniye": self.milisaniye,
        }

    def __str__(self) -> str:
        return "%02d %02d:%02d:%02d.%03d" % (
            self.gun, self.saat, self.dakika, self.saniye, self.milisaniye)

    def overlay_text(self) -> str:
        """Hakem videosunun sağ üstü için milisaniye hassasiyetinde metin."""
        return "%02d:%02d:%02d.%03d" % (
            self.saat, self.dakika, self.saniye, self.milisaniye)


# Bir gündeki saniye sayısı, gece yarısında başa sarmak için kullanılır.
_DAY_S = 86400.0


class ServerClock:
    """Yerel monotonik saat ile sunucu saati arasındaki ofseti takip eder.

    Tipik kullanım:

        clock = ServerClock()
        # ... yer istasyonu sunucuyu okur ve şunu çağırır:
        clock.sync(gun=14, saat=11, dakika=29, saniye=4, milisaniye=653)
        # ... sonra, herhangi bir yerde:
        stamp = clock.now()

    Thread-safe: görev döngüsü, kaydedici ve paket oluşturucu hepsi onu farklı
    thread'lerden okur.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        # `_gun` gece yarısından bu yana geçen sunucu saniyesi eksi yerel monotonik.
        self._offset: float | None = None
        self._gun: int | None = None
        self._last_sync_monotonic: float | None = None
        self._sync_count = 0

    # ------------------------------------------------------------ senkron ---
    def sync(self, gun: int, saat: int, dakika: int, saniye: int,
             milisaniye: int, received_monotonic: float | None = None) -> None:
        """Bir sunucu okumasını kaydeder ve ofseti yeniden hesaplar.

        `received_monotonic`, okumanın geldiği ana olabildiğince yakın yakalanan
        yerel `time.monotonic()` değeridir. Okuma bir kuyruk ya da soket üzerinden
        geldiyse açıkça verin; zaten 200 ms eski olan bir okuma için "şimdi"yi
        kullanmak, o 200 ms'yi sonraki her zaman damgasına gömer.
        """
        # Aşağıdaki alan adları sunucuya ait, bu yüzden Türkçe kalıyorlar;
        # döngü değişkenleri bizim.
        for name, value, upper in (("saat", saat, 23), ("dakika", dakika, 59),
                                   ("saniye", saniye, 59),
                                   ("milisaniye", milisaniye, 999)):
            if not 0 <= value <= upper:
                raise ValueError("%s out of range: %r" % (name, value))
        if not 1 <= gun <= 31:
            raise ValueError("gun out of range: %r" % gun)

        t_local = time.monotonic() if received_monotonic is None else received_monotonic
        server_s = saat * 3600.0 + dakika * 60.0 + saniye + milisaniye / 1000.0
        with self._lock:
            self._offset = server_s - t_local
            self._gun = gun
            self._last_sync_monotonic = t_local
            self._sync_count += 1

    # ----------------------------------------------------------- sorgu ---
    @property
    def synced(self) -> bool:
        with self._lock:
            return self._offset is not None

    @property
    def age_s(self) -> float | None:
        """Son senkrondan bu yana geçen saniye, hiç senkron olmadıysa None."""
        with self._lock:
            if self._last_sync_monotonic is None:
                return None
            return time.monotonic() - self._last_sync_monotonic

    def now(self) -> ServerTime:
        """Şu anki sunucu saati.

        Hiç senkron olmadıysa `ServerClockError` fırlatır -- bilerek. Modül
        docstring'ine bakın.
        """
        return self.at(time.monotonic())

    def at(self, monotonic_s: float) -> ServerTime:
        """Geçmişteki bir yerel monotonik okumaya karşılık gelen sunucu saati.

        Kamikaze paketi için önemli olan budur: dalış bitiş anı, uçak hâlâ
        dalarken `time.monotonic()` ile yakalanır ve sonra dönüştürülür. Gönderim
        anında dönüştürmek, paketin oluşturulduğu anı bildirirdi; bu da yüzlerce
        milisaniye sonra olabilir.
        """
        with self._lock:
            offset, gun = self._offset, self._gun
        if offset is None or gun is None:
            raise ServerClockError(
                "server clock never synced -- refusing to invent a timestamp. "
                "Call sync() with a server reading first."
            )

        total = monotonic_s + offset
        gun_kaymasi, gun_ici = divmod(total, _DAY_S)
        # Gece yarısı devri: sunucu ay göndermiyor, bu yüzden gün yerel olarak
        # ilerletilir. 31'inin ötesine sarma modellenmedi -- bir yarışma turu
        # ay sınırını aşmaz ve aysız bir protokolden takvim aritmetiği uydurmak
        # tahmin olurdu.
        yeni_gun = gun + int(gun_kaymasi)

        saat, kalan = divmod(gun_ici, 3600.0)
        dakika, saniye_f = divmod(kalan, 60.0)
        saniye = int(saniye_f)
        milisaniye = int(round((saniye_f - saniye) * 1000.0))
        if milisaniye == 1000:            # yuvarlama onu taşırabilir
            milisaniye = 0
            saniye += 1
        return ServerTime(gun=yeni_gun, saat=int(saat), dakika=int(dakika),
                          saniye=saniye, milisaniye=milisaniye)

    # ------------------------------------------------------------ bilgi ---
    def status(self) -> dict:
        """Teşhis -- bunu yer istasyonu arayüzünde gösterin."""
        with self._lock:
            return {
                "synced": self._offset is not None,
                "sync_count": self._sync_count,
                "offset_s": self._offset,
                "age_s": (None if self._last_sync_monotonic is None
                          else time.monotonic() - self._last_sync_monotonic),
            }


# ------------------------------------------------------------------ demo ---
if __name__ == "__main__":
    clock = ServerClock()

    try:
        clock.now()
    except ServerClockError as e:
        print("before sync ->", e)

    clock.sync(gun=14, saat=11, dakika=29, saniye=4, milisaniye=653)
    print("after sync  ->", clock.now())
    print("packet      ->", clock.now().as_dict())
    print("overlay     ->", clock.now().overlay_text())

    # Geçmiş bir anı, kamikaze paketinin ihtiyaç duyduğu şekilde dönüştürme.
    t_dive_end = time.monotonic()
    time.sleep(0.25)
    print("dive end captured 0.25 s ago ->", clock.at(t_dive_end))
    print("status      ->", clock.status())
