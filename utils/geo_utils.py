# utils/geo_utils.py — Coğrafi hesaplama için saf matematik fonksiyonları.
# Yan etki yok, proje importu yok, MAVSDK bağımlılığı yok.

import math

EARTH_RADIUS_M = 6_378_137.0

def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """
    1. noktadan 2. noktaya ileri azimut.
    Kerterizi derece cinsinden [0, 360) aralığında döndürür.
    """
    lat1_r = math.radians(lat1)
    lat2_r = math.radians(lat2)
    dlon_r = math.radians(lon2 - lon1)

    x = math.sin(dlon_r) * math.cos(lat2_r)
    y = (math.cos(lat1_r) * math.sin(lat2_r)
         - math.sin(lat1_r) * math.cos(lat2_r) * math.cos(dlon_r))

    return math.degrees(math.atan2(x, y)) % 360.0

def ground_track_deg(vel_north: float, vel_east: float) -> float:
    """
    NED hız bileşenlerinden iz açısı.
    İzi derece cinsinden [0, 360) aralığında döndürür.
    """
    return math.degrees(math.atan2(vel_east, vel_north)) % 360.0

def ground_speed_m_s(vel_north: float, vel_east: float) -> float:
    """NED hız bileşenlerinden yatay hız büyüklüğü."""
    return math.hypot(vel_north, vel_east)

def angle_error_deg(target_deg: float, current_deg: float) -> float:
    """
    current'tan target'a en kısa açısal fark.
    [-180, +180] aralığında değer döndürür. Pozitif, hedefin current'a göre saat yönünde olduğu anlamına gelir.
    """
    diff = (target_deg - current_deg) % 360.0
    if diff > 180.0:
        diff -= 360.0
    return diff

def offset_lat_lon(lat_deg: float, lon_deg: float, north_m: float, east_m: float) -> tuple[float, float]:
    """
    Bir koordinatı K/D yönlerinde metre cinsinden kaydırır.
    Düz Dünya yaklaşımı kullanır (küçük kaymalar için geçerli, < ~10 km).
    """
    d_lat = north_m / EARTH_RADIUS_M
    d_lon = east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat_deg)))
    return lat_deg + math.degrees(d_lat), lon_deg + math.degrees(d_lon)


def point_from_bearing(lat_deg: float, lon_deg: float, bearing_deg_val: float, distance_m_val: float) -> tuple[float, float]:
    """
    Bir noktayı başlangıçtan kerteriz boyunca distance_m kadar ileri izdüşürür.
    Vincenty doğrudan formülünü kullanır (küresel yaklaşım).
    """
    lat_r = math.radians(lat_deg)
    lon_r = math.radians(lon_deg)
    brg_r = math.radians(bearing_deg_val)
    d_over_r = distance_m_val / EARTH_RADIUS_M

    lat2 = math.asin(
        math.sin(lat_r) * math.cos(d_over_r)
        + math.cos(lat_r) * math.sin(d_over_r) * math.cos(brg_r)
    )
    lon2 = lon_r + math.atan2(
        math.sin(brg_r) * math.sin(d_over_r) * math.cos(lat_r),
        math.cos(d_over_r) - math.sin(lat_r) * math.sin(lat2),
    )
    return math.degrees(lat2), math.degrees(lon2)

def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """İki coğrafi nokta arasındaki Haversine mesafesi, metre cinsinden."""
    lat1_r = math.radians(lat1)
    lat2_r = math.radians(lat2)
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)

    a = (math.sin(dlat / 2.0) ** 2
         + math.cos(lat1_r) * math.cos(lat2_r) * math.sin(dlon / 2.0) ** 2)
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))
    return EARTH_RADIUS_M * c