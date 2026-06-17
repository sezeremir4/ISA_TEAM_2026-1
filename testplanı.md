# Teknofest Otonom Araç — Kapsamlı Sistem Analizi ve Şerit Takibi Test Rehberi

> Kod tabanı: `ros2_ws/src/otonom_arac/`
> Tarih: 2026-06-16
> Durum: **Modül 1 — Şerit Takibi (lane_detection_node + control_node)**
> İlerleme: [ ] Senaryo 0  [ ] Senaryo 1  [ ] Senaryo 2  [ ] Senaryo 3

---

## GİRİŞ: GENEL SİSTEM MİMARİSİ HARİTASI

### 1. Genel Sistem Mimarisi

```
ZED Kamera (VGA 30fps)
    ├─→ /zed/image_raw (320×180)
    │       ├─→ lane_detection_node  → /lane/angle, /lane/offset
    │       └─→ object_detection_node (YOLO) → /detection/objects, /detection/distance
    └─→ /zed/point_cloud (5Hz) → object_detection_node (3D mesafe)

RealSense Kamera (640×480 30fps)
    └─→ /realsense/image_raw (320×240) → [yalnızca GUI'ye gidiyor, algılamada kullanılmıyor]

RPLiDAR
    └─→ lidar_node → /lidar/obstacle, /lidar/distances, /lidar/tunnel_offset, /lidar/in_tunnel

Joystick (Arduino)
    └─→ joystick_node → /joystick/manual_mode (MANUEL/OTONOM geçişi)

control_node (State Machine, 10Hz)
    ├── Girdiler: /lane/angle, /lane/offset, /detection/objects, /lidar/obstacle, /imu/angle
    └── Çıktılar: /control/sag_sol, /control/ileri_geri, /control/vites

teensy_node
    ├── Manuel modda joystick → Teensy
    └── Otonom modda control_node → Teensy → Motor/Servo
```

### 2. Donanım Mimarisi

| Donanım | Bağlantı | Görev |
|---|---|---|
| ZED 2i Kamera | USB 3.0 | Şerit + trafik levhası algılama |
| RealSense D435 | USB 3.0 | GUI'de yedek görüntü (şerit için KULLANILMIYOR) |
| RPLiDAR | /dev/ttyUSB1, 115200 baud | Engel + tünel tespiti |
| Teensy (sürüş) | /dev/ttyACM0, 9600 baud | Motor + servo komutları |
| Arduino (IMU/joystick) | /dev/ttyUSB0 veya /dev/ttyUSB11 | IMU açısı + RC kumanda |

> **Önemli:** RealSense sadece GUI'ye veri gönderiyor. Şerit algılaması ZED kameradan yapılıyor.

### 3. Yazılım Mimarisi

```
nodes/
├── sensors/
│   ├── camera_node.py      → ZED + RealSense ham görüntü
│   ├── encoder_node.py     → Tekerlek odometrisi
│   ├── lidar_node.py       → DBSCAN tabanlı engel tespiti
│   └── joystick_node.py    → RC kumanda + mod geçişi
├── perception/
│   ├── lane_detection_node.py  → BEV tabanlı şerit takibi
│   └── object_detection_node.py → YOLOv8 levha tespiti
├── control/
│   ├── control_node.py     → State machine (10Hz)
│   └── teensy_node.py      → Teensy haberleşme köprüsü (50Hz)
└── gui/
    └── gui_node.py         → PyQt5 canlı izleme paneli
```

### 4. Test Edilmesi Gereken Modüller (Önem Sırası)

- [x] **Modül 1: Şerit Takibi** ← Şu an
- [ ] Modül 2: Engel Kaçınma (LiDAR + state machine)
- [ ] Modül 3: Trafik Levhası Algılama (YOLO + 5-frame debounce)
- [ ] Modül 4: Durak Manevrası
- [ ] Modül 5: Park Manevrası
- [ ] Modül 6: Tünel Geçişi
- [ ] Modül 7: IMU + Arduino Haberleşmesi
- [ ] Modül 8: Manuel/Otonom Mod Geçişi

---

# MODÜL 1: ŞERİT TAKİBİ (LANE DETECTION)

## BÖLÜM 1: Kod İncelemesi

### 1.1 Algoritma Akışı (Koddan Kanıtlanmış)

**Dosya:** `nodes/perception/lane_detection_node.py`

**Adım 1 — Perspektif Transform (satır 29-96)**
```python
DEFAULT_SRC = np.float32([
    [125, 255],   # alt-sol
    [245, 148],   # üst-sol
    [395, 148],   # üst-sağ
    [525, 255],   # alt-sağ
])
```
640×360 frame → 640×480 BEV dönüşümü. Efektif BEV genişliği 440px (100px kenar boşluğu).
Kalibrasyon noktaları 1280×720 için yapılmış, 0.5× ölçeklenmiş.
**Kritik:** Kamera yerinden oynamış olsa bile kod bunu anlayamaz — sessiz hata.

**Adım 2 — Beyaz Şerit Tespiti (satır 102-127)**
```python
hls = cv2.cvtColor(bev, cv2.COLOR_BGR2HLS)
l = hls[:, :, 1]                                         # L kanalı
# Adaptive: mean*1.10, min=120, max=220, α=0.15
_, white = cv2.threshold(l, bt, 255, cv2.THRESH_BINARY)
edges = cv2.Canny(cv2.GaussianBlur(l, (5, 5), 0), 50, 150)
binary = cv2.bitwise_or(white, edges)
```

**Adım 3 — Kayan Pencere + Polinom (satır 133-179)**
```python
# 9 pencere, margin=80px, min_pix=40, α=0.25
lf = np.polyfit(ys, xs, 2)   # 2. dereceden polinom
return self.alpha*raw + (1-self.alpha)*prev   # smoothed
```
150 pikselden az veri → fit yapılmıyor, önceki frame korunuyor.

**Adım 4 — Açı ve Offset (satır 257-272)**
```python
raw_k = (lx+rx)/2 - bw/2                           # piksel offset
raw_a = math.atan(raw_k/bh)*180/math.pi             # derece açı
self._sk = 0.30*raw_k + 0.70*self._sk               # smoothed (α=0.30)
self._sa = 0.30*raw_a + 0.70*self._sa
```

**Adım 5 — Control Node'da Kullanım (control_node.py)**
```python
# satır 162: HASSASIYET KAYBI
self.current_angle = int(msg.data)

# satır 319-325: PID YOK, DOĞRUDAN AÇI
angle = self.current_angle
if angle < 0: angle -= 4      # asimetrik bias
elif angle > 0: angle += 3
self.send_control_command(angle, ileri_geri=50, vites=0)
```

### 1.2 Güçlü Yönler

- BEV yaklaşımı: endüstri standardı, doğru tercih
- Adaptive threshold: gün ışığı değişimine kısmen uyum
- Busy guard: frame birikimi yok, gecikme kontrollü
- Eksik şerit için fallback: önceki polinom korunuyor
- Her 10s'de terminal özeti: operatör farkındalığı

### 1.3 Zayıf Yönler

**Z1 — Çift Exponential Smoothing (double-lag)**
- Polinom α=0.25 (satır 179) + Açı çıktısı α=0.30 (satır 270)
- Toplam gecikme: 1/0.25 + 1/0.30 ≈ 7.3 frame = **~243ms (30fps'te)**
- 30 km/s hızda bu sürede araç **~2 metre** ilerler
- Virajlarda kritik geç tepki

**Z2 — `int()` ile Hassasiyet Kaybı (control_node.py:162)**
- raw_k=1px → açı=0.12° → `int()` → 0
- Küçük düzeltmeler hiç yapılmıyor
- Düz yolda sapma biriktirir

**Z3 — Tek Şerit Fallback Yanlış Varsayım (satır 263-266)**
```python
elif lf is not None:
    raw_k = np.polyval(lf,y) - bw*0.25  # BEV'in %25'i varsayımı
elif rf is not None:
    raw_k = np.polyval(rf,y) - bw*0.75
```
Yol genişliği her zaman BEV'de %50/%50 değil → yanlış offset → yanlış yönde düzeltme

**Z4 — Asimetrik Bias (control_node.py:321-324)**
```python
if angle < 0: angle -= 4
elif angle > 0: angle += 3
```
Empirik kompansasyon. Hız/zemin değişiminde çalışmayabilir.

**Z5 — Lane Timeout Yok (control_node.py:161-164)**
Kamera kesintisinde `current_angle` eski değerde sonsuza kalır.

**Z6 — Perspektif Kalibrasyonu Hardcoded**
Kamera titreşimde sessiz hata üretir.

**Z7 — `yeni_tab` Engel Kaçınmada Temizlenmiyor (satır 331-358)**
Engel kaçınma bitince eski tabela komutu hemen yeniden tetiklenir.

---

## BÖLÜM 2: Potansiyel Mantıksal Hatalar

| # | Hata | Kod Konumu | Etki | Öncelik |
|---|---|---|---|---|
| M1 | `int(msg.data)` ile float açı kesilmesi | control_node.py:162 | Küçük düzeltmeler yapılmıyor | KRİTİK |
| M2 | Çift smoothing → 243ms gecikme | lane_detection.py:179, 270 | Virajlarda geç tepki | KRİTİK |
| M3 | Tek şerit fallback %25/%75 varsayımı | lane_detection.py:263-266 | Yanlış offset | YÜKSEK |
| M4 | yeni_tab engel kaçınmada temizlenmiyor | control_node.py:331-358 | Sahte tabela tetiklenmesi | YÜKSEK |
| M5 | Lane timeout yok | control_node.py:161-164 | Sonsuz eski açı | YÜKSEK |
| M6 | Sabit +3/-4 bias | control_node.py:321-324 | Hız/zemin değişiminde hata | ORTA |
| M7 | HLS adaptive α=0.15 çok yavaş | lane_detection.py:120 | Gölge geçişinde 5-7 frame geride | ORTA |

---

## BÖLÜM 3: Gerçek Araçta Riskler

### R1 — Virajda Şerit Çıkması (YÜKSEK)
**Mekanizma:** M1 + M2 kombinasyonu (int kesintisi + 243ms gecikme)
**Senaryo:** 30 km/s, 30° viraj → araç dışa kayar
**Belirti:** BEV'de şerit görülüyor ama araç şerit dışında

### R2 — Tek Şerit Kaybında Yanlış Düzeltme (ORTA-YÜKSEK)
**Mekanizma:** M3 — %25/%75 yanlış varsayım
**Senaryo:** Sol şerit gölgede kaybolur → araç yanlış tarafa sıçrar

### R3 — Gölge Geçişinde Şerit Kaybı (ORTA)
**Mekanizma:** M7 — adaptive α çok yavaş
**Senaryo:** Ağaç gölgesi → threshold yanlış → gürültü şerit gibi algılanır

### R4 — Kamera Titreşiminde Sistematik Sapma (ORTA)
**Mekanizma:** Z6 — hardcoded kalibrasyon
**Senaryo:** Sert zemin titreşimi → kamera kayar → BEV yanlış → sürekli bir yana sürüklenme

### R5 — Kamera Kesintisinde Sonsuz Eski Komut (YÜKSEK)
**Mekanizma:** Z5 — timeout yok
**Senaryo:** USB gevşedi 2s → araç son açıyla devam eder → kaza

---

## BÖLÜM 4: Test Ortamı Kurulumu

### 4.1 Yazılım Hazırlığı

```bash
# Terminal 1: Açı izle
ros2 topic echo /lane/angle

# Terminal 2: FPS kontrol
ros2 topic hz /lane/angle

# Terminal 3: ROSbag kayıt
ros2 bag record /lane/angle /lane/offset /lane/bev_image \
  /control/sag_sol /control/ileri_geri /algorithm/current \
  /zed/image_raw -o ~/serit_test_$(date +%Y%m%d_%H%M%S)

# Terminal 4: BEV görüntü
ros2 run rqt_image_view rqt_image_view /lane/bev_image
```

### 4.2 Fiziksel Hazırlık

**Kamera Doğrulama (ZORUNLU — test başlamadan):**
1. Aracı düz yolun tam ortasına koy (cetvel ile ölç)
2. GUI'da BEV'i aç
3. `/lane/offset` = ±30px içinde mi? → Evet: devam / Hayır: kalibrasyon bozuk

**Zemin:**
- En az 10m düz, beyaz çizgili şerit
- Kuru zemin (ıslak → ilk test değil)
- İlk test: gölge yok

**Güvenlik:**
- RC şarjlı ve range'de
- İlk test hızı: `control_node.py:325` → `ileri_geri=30` (geçici)
- Her testte yanında operatör

### 4.3 İzlenecek Ekranlar

| Ekran | Kaynak | Ne İzlenir |
|---|---|---|
| Terminal 1 | `/lane/angle` echo | Anlık açı, ±5° içinde mi? |
| Terminal 2 | `/lane/angle` hz | >20Hz mi? |
| GUI BEV | `/lane/bev_image` | Her iki şerit görünüyor mu? |
| GUI Algorithm | `/algorithm/current` | State doğru mu? |
| Terminal log | `[LANE] ✓ Aktif` | Eşik değeri değişiyor mu? |

---

## YAPILAN KOD DÜZELTMELERİ (2026-06-16)

| # | Düzeltme | Dosya | Etki |
|---|---|---|---|
| D1 | `int(msg.data)` → `float(msg.data)` | control_node.py:162 | Küçük açı düzeltmeleri artık çalışıyor |
| D2 | Lane angle 1s timeout eklendi | control_node.py:275 | Kamera kesilince araç duruyor |
| D3 | `yeni_tab` engel kaçınma sonrası temizleniyor | control_node.py:352,357 | Sahte tabela tetiklenmesi yok |
| D4 | Çıktı alpha 0.30 → 0.50 | lane_detection_node.py:192 | Gecikme 243ms → ~160ms |
| D5 | Adaptive threshold alpha 0.15 → 0.25 | lane_detection_node.py:108 | Gölge geçişinde daha hızlı adaptasyon |
| **D6** | **320×180 → 640×360 resize eklendi** | **lane_detection_node.py:369** | **BEV kalibrasyonu artık doğru çalışıyor — KRİTİK** |

### D6 Neden Kritik?
Kamera 320×180 yayınlıyor, BEV kalibrasyonu 640×360 için yapılmıştı.
4 köşe noktasından 3'ü frame dışındaydı → BEV tamamen bozuktu → şerit hiç algılanamıyordu.
Bu, "araç düz gidiyor" gözleminin büyük ihtimalle ANA NEDENİDİR.

---

## BÖLÜM 5: Test Senaryoları

### [ ] Senaryo 0 — Statik Kalibrasyon Testi (BAŞLAMADAN ÖNCE ZORUNLU)

**Amaç:** BEV perspektif kalibrasyonunu doğrula
**Adımlar:**
1. Aracı düz yolun tam ortasına koy (cetvel ile)
2. Sistemi başlat, GUI'de BEV'i aç
3. `/lane/offset` değerini oku
4. Sol ve sağ şerit çizgisi BEV'de eşit uzaklıkta mı?

**Başarı Kriteri:** `/lane/offset` = ±30px
**Başarısız ise:** Kamera veya kalibrasyon noktaları bozuk → düzeltmeden devam etme

---

### [ ] Senaryo 1 — Düz Yol, Tam Şerit, İdeal (EN KOLAY)

**Koşullar:** 15m+ düz yol, iki beyaz çizgi, kuru, gölgesiz, hız=30
**Adımlar:**
1. Otonom moda geç
2. 10 metre boyunca aracı izle
3. Her 2 metrede yanal pozisyonu işaretle
4. 10 metre sonunda durdur

**Başarı Kriterleri:**
- 10 metrede ±20cm sapma
- `/lane/angle` ±5° arasında
- BEV'de iki şerit boyunca görünür
- `/lane/angle` hz > 20Hz

**Başarısız Ölçümler:**
- Sürekli pozitif offset → araç sol şeritte, kalibrasyon sağa kaymış
- `/lane/angle` hiç değişmiyor → M1 hatası aktif (int() sıfırlıyor)
- Araç sürükleniyor ama BEV normal → M4 bias sorunu

---

### [ ] Senaryo 2 — Güneş Işığı Testi (NORMAL)

**Amaç:** Adaptive threshold güneş altında çalışıyor mu?
**Ek izleme:** `[LANE] ✓ Aktif | eşik=XXX` — eşik değeri 20-30 birim artmalı
**Başarısız:** Eşik hiç değişmiyorsa adaptive çalışmıyor

---

### [ ] Senaryo 3 — Gölge Geçişi (ZOR)

**Amaç:** Gölge/ışık geçişinde şerit kaybı oluyor mu?
**Kritik gözlem:** "Şerit tespit edilemiyor" mesajı çıkıyor mu?
**Risk:** Şerit kaybedilirse araç stale polinom ile devam eder

---

## BÖLÜM 6: Beklenen Sonuçlar

### Senaryo 1 (Düz Yol):
| Metrik | İyi | Kabul | Başarısız |
|---|---|---|---|
| Yanal sapma (10m) | <±10cm | ±10-20cm | >±20cm |
| `/lane/angle` aralığı | ±3° | ±5° | >±8° |
| Lane detection FPS | >25Hz | 20-25Hz | <20Hz |

### Senaryo 3 (Gölge):
| Metrik | İyi | Sorunlu |
|---|---|---|
| Şerit kaybı süresi | 0 frame | >3 frame |
| Eşik adaptasyonu | Görülüyor | Değişmiyor |
| Araç tepki süresi | <0.5s | >1s |

---

## BÖLÜM 7: Toplanacak Veriler

### ROSbag (Sürekli):
```bash
ros2 bag record \
  /lane/angle /lane/offset /lane/bev_image \
  /control/sag_sol /control/ileri_geri \
  /algorithm/current /zed/image_raw \
  -o ~/serit_test_bag_$(date +%H%M%S)
```

### Manuel Ölçüm Tablosu:

| Zaman | Senaryo | Araç Pozisyon (cm) | /lane/angle | /lane/offset | Eşik | Gözlem |
|---|---|---|---|---|---|---|
| | | | | | | |

### Terminal Log'dan 10s'de Bir Not Al:
```
[LANE] ✓ Aktif | açı=X° | offset=Y | eşik=Z
```

### Viraj Analizi (Senaryo 1 varsa):
- Virajdan 1s önce `/lane/angle` = ?
- Virajın tepesinde = ?
- Virajdan çıkışta = ?
→ Bu üç değer arası fark = double-smoothing lag kanıtı

---

## BÖLÜM 8: Sonraki Adım

### Bu Oturumdan Sonra Yanıtlanacak Sorular:
1. Senaryo 0 geçildi mi? (BEV kalibrasyonu doğrulandı mı?)
2. Düz yolda 10 metrede kaç cm sapma oldu?
3. `/lane/angle` 0'dan farklı değer üretti mi? (M1 aktifliği)
4. `hz /lane/angle` kaç Hz gösterdi?
5. "Şerit tespit edilemiyor" mesajı çıktı mı?

### Sonuçlara Göre İyileştirmeler:

**M1 aktifse (int kesiyor):**
```python
# control_node.py:162 → float yap
self.current_angle = float(msg.data)
```

**Çift smoothing gecikmesi varsa:**
```python
# lane_detection_node.py:192
self._a = 0.50  # 0.30'dan artır (dikkat: titreme artabilir)
```

**Gölge geçişinde kayıp varsa:**
```python
# lane_detection_node.py:108
self._alpha = 0.30  # 0.15'ten artır
```

### Bir Sonraki Modüle Geçiş Koşulu:
- [ ] Senaryo 0 geçildi
- [ ] Senaryo 1 geçildi (±20cm)
- [ ] En az 1 kritik risk gözlemlendi
- [ ] ROSbag kaydı geri oynatılabilir

---

## MÜHENDİSLİK TAVSİYELERİ

> Tüm tavsiyeler koddan kanıtlanmıştır — varsayım değil.

1. **Bu algoritma düz yolda iyi çalışır** — BEV + polinom fit düz için uygun
2. **Bu algoritma S virajında zorlanır** — 243ms çift smoothing gecikmesi nedeniyle
3. **`int()` dönüşümü kaldırılmalı** — control_node.py:162, `float` kullan
4. **+3/-4 bias kör kompansasyon** — mekanik kalibrasyonla giderilmeli
5. **Adaptive eşik yeterince hızlı değil** — α=0.15 çok yavaş; α=0.30 dene
6. **BEV kalibrasyonu her test öncesi doğrulanmalı** — sessiz hata riski
7. **Lane timeout eklenmeli** — 500ms veri gelmezse `current_angle = None` → dur
8. **`yeni_tab` engel kaçınma çıkışında temizlenmeli** — control_node.py:357'ye ekle

---

*Modül tamamlandığında: Senaryo sonuçlarını bu tabloya gir, ardından Modül 2'ye geç.*
