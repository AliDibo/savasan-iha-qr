# Kurulum ve çalıştırma

Bilgisayarına bir kez kuracaksın, sonra iki terminalle uçuracaksın.

## 1. Gerekenler

- 64 bit Linux, ya da Windows 10/11 (WSL2 ile). macOS desteklenmiyor.
- En az 8 GB RAM, yaklaşık 20 GB boş disk, internet.
- `sudo` şifren (kurulum sırasında sorulur).

## 2. Kurulum (yalnızca ilk sefer)

### Linux

```bash
sudo apt install -y git        # Fedora: sudo dnf install git   Arch: sudo pacman -S git
git clone https://github.com/AliDibo/savasan-iha-qr.git
cd savasan-iha-qr
./kur.sh
```

Komutu `sudo` ile **çalıştırma**; gerektiğinde şifreyi kendisi sorar.
30-60 dakika sürebilir. `KURULUM BİTTİ` yazısını görünce tamamdır.

Gazebo ve derleme araçları ana sistemine değil, `qrsim` adlı bir kutuya kurulur.
PX4 ve Python ortamı ev klasörüne iner (`~/PX4-Autopilot`, `~/venvs`).

### Windows

1. **PowerShell**'i yönetici olarak aç: `wsl --install -d Ubuntu-24.04`
2. Bilgisayarı yeniden başlat, **Ubuntu 24.04**'ü aç, kullanıcı adı ve şifre belirle.
3. Ubuntu penceresinde yukarıdaki Linux komutlarını çalıştır.

Depoyu `/mnt/c/...` altına değil, Linux ev klasörüne klonla; yoksa çok yavaş olur.
Windows kurulumu henüz denenmedi; takılırsan hatanın son satırlarını gönder.

### Depo gizliyse

`git clone` kullanıcı adı/şifre sorar ama GitHub şifreni kabul etmez. Depoya davet
edildikten sonra önce şununla giriş yap:

```bash
sudo apt install -y gh && gh auth login
```

## 3. Çalıştırma

**Yeni** iki terminal aç.

| Sıra | Terminal | Yaz | Ne olur |
|---|---|---|---|
| 1 | Birinci | `k start` | Simülasyon açılır. `HAZIR` yazısını bekle |
| 2 | İkinci | `k t` | Uçak kalkar, 120 m'ye çıkıp tur atar (HOLD) |
| 3 | İkinci | `k a` | Hizalanır, dalar, QR'ı okur, yükselip HOLD'a döner |
| 4 | İkinci | `k exit` | Her şeyi kapatır |

`k a`'yı uçak **HOLD**'a geçtikten sonra yaz. Birinci terminaldeki logda
`QR OKUMA RAPORU: DOGRU OKUNDU` görürsen görev başarılıdır. Tekrar dalmak için
yine `k a`; yeniden kalkmak gerekmez.

Uçağı 3 boyutlu görmek için `k start --gui`, zayıf bilgisayarda `k start --lite`.
Diğer komutlar: [docs/SIM_KULLANIM.md](docs/SIM_KULLANIM.md).

## 4. Güncelleme

```bash
cd savasan-iha-qr
git pull
```

Kodu değiştirmek de bu kadar: `k start` klasördeki kodu çalıştırır.
`sim/models`, `sim/worlds`, `sim/airframes` ya da `requirements.txt` değiştiyse
`./kur.sh`'ı yeniden çalıştır.

## 5. Sorun çıkarsa

| Gördüğün | Yap |
|---|---|
| `k: command not found` | Yeni terminal aç. Olmazsa proje klasöründe `./sim/k start` |
| Kurulum yarıda kaldı | `./kur.sh` yeniden; kaldığı yerden sürer |
| `Kurulum yapılmamış` ya da `PX4 kurulu değil` | `./kur.sh` |
| `Simülasyon kapalı` | Önce birinci terminalde `k start` |
| `Gönderilemedi: görev henüz hazır değil` | `HAZIR` yazısını bekle |
| `RET: ...` | Komut o an uygun değil: `k t` yalnızca yerde, `k a` HOLD'da |
| `bellek yetersiz` | Açık programları kapat |
| Görüntü takılıyor | `k start --lite` |
| Proje klasörünü taşıdım | `./kur.sh` yeniden |

Çözülmezse `sim_logs/` içindeki en yeni klasörü gönder.
