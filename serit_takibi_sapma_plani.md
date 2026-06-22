# Şerit Takibi "Önce İyi, Sonra Sapma" Sorunu — Teşhis ve Plan

> Tarih: 2026-06-20
> Belirti: Otonom modda araç **ilk başta şeritleri güzelce takip ediyor**, bir süre sonra
> **sapıtmaya / şeritten çıkmaya** başlıyor. Statik haldeyken BEV açısı +2/-2 civarında
> (beklenen) salınıyor — yani başlangıç kalibrasyonu doğru.
> Operatör sezgisi: "BEV (kuş bakışı) görüntüsünün kalitesi ham ZED/RealSense'e göre kötü."

---

## 1. ÖZET TEŞHİS (önce bunu oku)

Belirti tek bir hatadan değil, **birbirini besleyen 3 katmandan** kaynaklanıyor.
Önem sırasına göre:

| # | Kök neden | Kanıt (dosya:satır) | Belirtiyle uyumu |
|---|---|---|---|
| **A** | **Kaynak görüntü 320×180 — şerit node'u bunu 640×360'a BÜYÜTÜYOR.** BEV uzak alanda gerçek detay yok. | `camera_node.py:534`, `lane_detection_node.py:381` | Operatörün "BEV kalitesi kötü" sezgisi DOĞRU. Yakın şerit nettir (başta iyi), uzak/viraj alanı bulanık (sonra sapar). |
| **B** | **Bayat polinom kilidi — `lf_prev/rf_prev` asla sıfırlanmıyor.** Şerit bir kez kaybolunca eski polinom sonsuza kadar kullanılıyor. | `lane_detection_node.py:170-173, 177-180` | "Önce iyi, sonra bozuldu ve düzelmedi" tam bu davranış. |
| **C** | **Adaptif eşik kayması + çift smoothing gecikmesi.** | `lane_detection_node.py:115-124, 180, 192` | Araç ilerledikçe ışık/zemin değişince eşik kayıyor; gecikme virajda sapma biriktiriyor. |

> **En kritik tek cümle:** `/zed/image_raw` topic'i performans için 320×180'e küçültülmüş
> (`camera_node.py:534`), şerit algılaması bunu tekrar 640×360'a büyütüyor
> (`lane_detection_node.py:381`). Büyütme **kaybolan detayı geri getirmez** —
> BEV'in uzak (yamuğun üst) kısmı 6× yatay esnetildiği için orada şerit birkaç bulanık
> blok piksele iner. Bu yüzden başta (yakın şerit net) iyi, hareket edip uzak alana
> bağımlı hale gelince (viraj/öngörü) sapıyor.

---

## 2. VERİ AKIŞI VE KANITLAR

### 2.1 Görüntü zinciri (çözünürlük kaybı)

```
ZED VGA capture  672×376
   │  camera_node.py:534  cv2.resize(..., (320,180), INTER_NEAREST)   ← DETAY BURADA ÖLÜYOR
   ▼
/zed/image_raw  320×180  ──► lane_detection_node (ŞERİT)
                         └─► object_detection_node (YOLO)
                         └─► gui_node (önizleme)
   │  lane_detection_node.py:381  cv2.resize(..., (640,360), INTER_LINEAR)  ← SAHTE BÜYÜTME
   ▼
640×360 (detay hâlâ 320×180 seviyesinde)
   │  PerspectiveTransformer.warp  INTER_NEAREST  (lane_detection_node.py:82)
   ▼
BEV 640×480   (uzak alanda ~6× yatay esnetme → bloklaşma)
```

**Neden başta iyi, sonra kötü?**
- Yamuğun **alt kenarı** (yakın şerit): 640-uzayında x=125..525 ≈ 320-uzayında 200 gerçek piksel → iyi çözünür. Araç dururken/düz başlarken buraya bakar → açı ±2°, takip iyi.
- Yamuğun **üst kenarı** (uzak şerit): 640-uzayında x=245..395 (150px) ≈ 320-uzayında sadece **~75 gerçek piksel**, BEV'de 440px'e esnetiliyor → **~6× büyütme**. INTER_NEAREST ile her gerçek piksel ~6px bloğa dönüşüyor; ince şerit çizgisi ya kayboluyor ya kalınlaşıp gürültüye karışıyor.
- Araç hareket edince viraj/öngörü için uzak alan kritik olur → polinom fit'i uzakta bozulur → sapma.

> Not: `testplanı.md`'deki **D6 düzeltmesi** (320×180→640×360 resize) yalnızca **kalibrasyon
> koordinatlarını** geçerli kıldı (4 köşe artık frame içinde). Ama **çözünürlüğü/detayı
> düzeltmedi.** "Araç artık şeritleri görüyor ama bir süre sonra sapıyor" tablosu tam da
> bu yarı-çözümün sonucu.

### 2.2 Bayat polinom kilidi (kod kanıtı)

`SlidingWindowFitter.fit` (lane_detection_node.py:168-175):
```python
lf = self._poly(ny[li], nx[li], self.lf_prev)
rf = self._poly(ny[ri], nx[ri], self.rf_prev)
if lf is not None: self.lf_prev = lf
elif self.lf_prev is not None: lf = self.lf_prev   # ← eski polinomu kullan
if rf is not None: self.rf_prev = rf
elif self.rf_prev is not None: rf = self.rf_prev    # ← eski polinomu kullan
```
`_poly` (satır 177-180): `len(xs) < 150` ise `None` döner (şerit bulunamadı).

**Sorun:** `lf_prev/rf_prev` hiçbir yerde tekrar `None`'a çekilmiyor, yaşlandırılmıyor.
Bir kez şerit kaybolunca **eski polinom sonsuza kadar** kullanılıyor.
- `_metrics` (satır 261-263) neredeyse her zaman "iki şerit de var" dalına girer:
  `raw_k = (lx+rx)/2 - bw/2`. Bir polinom **donmuş**, diğeri güncelleniyorsa merkez
  tahmini sürekli kayar → direksiyon sürüklenir → **sapma**.
- Kurtarma da yavaş: yeni fit gelince `_poly` %25 yeni + %75 eski karıştırır (α=0.25),
  yani temiz şerit geri gelse bile ~7 frame boyunca eski (yanlış) polinom etkisini sürdürür.

### 2.3 Adaptif eşik + çift smoothing

- `WhiteLaneDetector.detect` (satır 115-124): eşik = `clip(mean*1.10, 120, 220)`, α=0.25.
  Araç ilerleyip ışık/asfalt parlaklığı değişince eşik kayar → ya gürültü şerit sanılır
  ya şerit kaybolur (bu da §2.2 bayat kilidi tetikler).
- **Çift exponential smoothing:** polinom α=0.25 (satır 180) + açı çıkışı α=0.50 (satır 192).
  Toplam gecikme ~150-240ms. Virajda geç tepki → dışa kayma (`testplanı.md` Z1/M2/R1).

---

## 3. ŞERİT TAKİBİ DÜZELTME PLANI (sıralı, ölçüm önce)

> Felsefe: **önce ölç, sonra düzelt.** Hangi katmanın baskın olduğunu tek bir gözlemle ayır.

### FAZ 0 — Teşhis (kod değişikliği YOK, 1 test sürüşü)

Amaç: A / B / C katmanlarından hangisinin baskın olduğunu kanıtla.

1. Sistemi başlat, GUI'de **BEV penceresini** (`/lane/bev_image`) ve ham ZED'i yan yana aç.
2. Şu rosbag'i kaydet:
   ```bash
   ros2 bag record /zed/image_raw /lane/angle /lane/offset \
     /lane/bev_image /control/sag_sol /control/ileri_geri \
     -o ~/serit_sapma_$(date +%H%M%S)
   ```
3. Otonom moda al, **sapma anına kadar** sür. Sapma başladığı anda şunu gözlemle:

| Gözlem (sapma anında) | İşaret ettiği kök neden | Sonraki faz |
|---|---|---|
| BEV'deki yeşil şerit overlay'i **donmuş / gecikiyor / olmayan yerde** | **B** (bayat polinom) | FAZ 2 |
| Terminalde `[LANE] ⚠ Şerit tespit edilemiyor` çıkıyor | **B** (kayıp → bayat fallback) | FAZ 2 |
| BEV görüntüsü **çok bulanık**, uzak şerit seçilemiyor | **A** (çözünürlük) | FAZ 1 |
| BEV overlay doğru ama araç yine de sapıyor | Kontrol tarafı (bias/gecikme/`int`) | FAZ 3 |
| `[LANE] ✓ Aktif eşik=XXX` değeri sapma anında zıplıyor | **C** (eşik kayması) | FAZ 1.b |

> Bu tablo, "sorunu tam anlayamadım" dediğin noktayı tek sürüşte netleştirir.

### FAZ 1 — Çözünürlük düzeltmesi (operatör hipotezi; en yüksek beklenen kazanç)

**1.a — Algılamaya tam çözünürlük ver (camera_node)**
- ZED VGA (672×376) görüntüsünü algılama için **640×360 INTER_AREA** ile ayrı bir topic'te yayınla
  (ör. `/zed/lane_raw`), GUI önizlemesi için `/zed/image_raw` 320×180 kalsın.
  - `camera_node.py`: publish loop'ta 640×360 (INTER_AREA — küçültmede en kaliteli) ikinci mesaj.
  - `lane_detection_node.py:325`: `/zed/lane_raw`'a abone ol; satır 380-382'deki **upscale'i kaldır**
    (artık gerçek 640×360 geliyor).
- Alternatif (daha az iş, biraz daha bant): `/zed/image_raw`'ı 640×360'a çıkar, GUI'ye giden
  önizlemeyi GUI tarafında küçült. (Bant maliyeti: 173KB→691KB/frame; gerekirse lane topic'i 15-20fps'e sınırla.)

**1.b — Warp kalitesini artır**
- `PerspectiveTransformer.warp`: `INTER_NEAREST → INTER_LINEAR` (lane_detection_node.py:82).
  Sadece görselleştirme/3 kanal warp; CPU farkı küçük, uzak alan blok bozulması azalır.
- Adaptif eşik smoothing'i bir miktar hızlandır (α 0.25→0.30) — gölge/ışık geçişinde geç kalmasın.

**Beklenen sonuç:** Uzak şerit netleşir → fit uzakta bozulmaz → sapma büyük ölçüde azalır.
FAZ 0'da "BEV çok bulanık" gözlendiyse bu faz tek başına sorunu çözebilir.

### FAZ 2 — Bayat polinom / sağlamlık düzeltmesi

- **Yaşlandırma/güven:** `lf_prev/rf_prev` için ardışık başarısız frame sayacı tut.
  N (ör. 5) frame üst üste fit başarısızsa ilgili polinomu **None yap** — böylece donmuş
  polinomla sürüklenme yerine tek-şerit fallback (`_metrics` 264-272) veya
  "şerit yok → düz git / yavaşla" devreye girer.
- **Şerit-genişliği/paralellik sağlamlık testi:** sol ve sağ polinomun BEV'deki yatay
  mesafesi makul aralıkta değilse (çok yakın/çapraz/ıraksak) fit'i reddet — gürültü
  iki şeridi çaprazlaştırınca merkez saçmalıyor.
- **Hızlı kurtarma:** şerit yeniden yakalandığında `_poly` α'sını geçici artır (eski yanlış
  polinomdan çabuk kopsun).

### FAZ 3 — Kontrol tarafı ince ayar (gerekirse)

- `control_node.py`: float açı kullanımı (D1) ve 1s lane timeout (D2) zaten var — doğrula.
- Çift smoothing gecikmesini azalt (gerekirse polinom α'yı 0.25→0.35).
- `+3/-4` asimetrik bias'ı (satır 264-268) düz yolda ölç; mekanik kalibrasyonla değiştir.
- Hızı düşük tut (`base_speed`/`ileri_geri`=30) — gecikmenin etkisi hızla doğru orantılı.

### FAZ 4 — Yeniden test
- `testplanı.md` Senaryo 0 → 1 → 2 → 3 sırasıyla tekrar koş.
- Başarı kriteri: 10m'de ±20cm sapma, `/lane/angle` ±5°, BEV'de iki şerit boyunca görünür.

---

## 4. SONRAKİ ALGORİTMA TEST SIRASI (şerit takibinden sonra)

Mantık: **(1) bağımlılığı olmayan ve güvenlik-kritik olanı önce**, (2) eksik bağımlılığı
olanı (YOLO `best.pt` henüz yok) sonraya, (3) levhaya/sensöre bağlı manevraları en sona.

| Sıra | Modül | Neden bu sırada | Ön koşul |
|---|---|---|---|
| 1 | **Şerit Takibi** | Tüm state'ler `lane_following`'e döner — omurga | (bu doküman) |
| 2 | **Engel Kaçınma (LiDAR)** — Modül 2 | Kameradan bağımsız, güvenlik-kritik (acil dur). Eksik bağımlılık yok. | LiDAR çalışıyor |
| 3 | **Tünel Geçişi** — Modül 6 | Aynı sensör (LiDAR), Modül 2 ile aynı oturumda mantıklı | Modül 2 |
| 4 | **Trafik Levhası (YOLO)** — Modül 3 | Durak/park/dur manevralarının tetikleyicisi | **`best.pt` yüklenmeli** |
| 5 | **Durak Manevrası** — Modül 4 | Levha tespitine bağlı | Modül 3 |
| 6 | **Park Manevrası** — Modül 5 | Levha tespitine bağlı | Modül 3 |
| 7 | **IMU + Mod Geçişi** — Modül 7/8 | Çapraz-kesen; her testte zaten doğrulanır | — |

> **Özet öneri:** Şerit takibini bitir → **LiDAR engel kaçınma + tünel** (kameradan bağımsız,
> güvenlik) → `best.pt` yüklenince **YOLO levha** → levhaya bağlı **durak/park**.
> Böylece her adımda yalnızca bir değişken test edilir ve eksik bağımlılık (YOLO modeli)
> ilerlemeyi bloklamaz.

---

## 5. KARARLAR VE DURUM

- **Çözünürlük çözümü:** (A) Ayrı `/zed/lane_raw` 640×360 topic — GUI 320×180 kalır. ✔ SEÇİLDİ
- **Başlangıç:** Doğrudan FAZ 1 (BEV bulanıklığı zaten gözlemlenmiş). ✔ SEÇİLDİ

### FAZ 1 — UYGULANDI (2026-06-20)

| Değişiklik | Dosya | Açıklama |
|---|---|---|
| `/zed/lane_raw` 640×360 INTER_AREA topic eklendi | `camera_node.py` | Algılamaya tam çözünürlük; GUI `/zed/image_raw` 320×180 kalır |
| Şerit node'u `/zed/lane_raw`'a abone | `lane_detection_node.py:325` | Eski 320×180→640×360 upscale artık no-op (yalnız güvenlik fallback) |
| BEV warp `INTER_NEAREST → INTER_LINEAR` | `lane_detection_node.py:82` | Uzak alanda blok/aliasing azalır, Canny+eşik temizlenir |

> **TEST ÖNCESİ ZORUNLU:** `cd ~/ISA_TEAM_2026/ros2_ws && colcon build --symlink-install && source install/setup.bash`
> (install space stale; rebuild yapılmadan değişiklikler etkin olmaz)

**Test (FAZ 4):** `testplanı.md` Senaryo 0 → 1. GUI'de `/lane/bev_image` artık net olmalı,
özellikle yamuğun üst (uzak) kısmı. Sapma azalmazsa → FAZ 2 (bayat polinom sıfırlama).

### FAZ 2 — UYGULANDI (2026-06-20)

Dosya: `lane_detection_node.py` (`SlidingWindowFitter` + `LaneDetection._metrics` + node logu)

| Değişiklik | Açıklama |
|---|---|
| **A — Kayıp sayacı + serbest bırakma** | Her şerit için ardışık kayıp sayacı. 1–`max_miss`(6) kare kayıp → eski polinomu köprüle; >6 kare → `lf_prev/rf_prev = None` (donmuş polinomla sürüklenme biter) |
| **B — Şerit-genişliği/çapraz testi** | Yeni fit'lerde BEV altı sol-sağ mesafe `[200,620]` dışındaysa (çapraz/dar/aşırı geniş) kareyi reddet |
| **C — Doğru tek-şerit fallback** | İki şerit geçerliyken ölçülen gerçek genişlik kaydedilir; tek şerit kalınca sabit 220px yerine bu kullanılır |
| **D — Hızlı kurtarma** | Serbest bırakma sonrası şerit geri gelince ham fit'ten kurulur (eskiye yapışmaz) — (A)'nın doğal sonucu |
| **E — Terminal log** | `SOL/SAĞ şerit kayboldu (release)` / `geri geldi` geçiş logları |

Mantık saf-Python simülasyonuyla doğrulandı (`/tmp/faz2_sim.py`): köprüleme, serbest
bırakma, geri gelme, çapraz reddi — tüm senaryolar geçti.

> `max_miss`, `width_min`, `width_max` `SlidingWindowFitter.__init__`'te parametre — sahada ayarlanabilir.

### FAZ 1 DÜZELTME — Kamera FPS regresyonu (2026-06-20)

**Belirti:** GUI açılınca kamera FPS'i düştü. **Sebep:** FAZ 1'de eklenen `/zed/lane_raw`
(640×360, 691KB) yayını, GUI'ye giden `/zed/image_raw` (320×180) ile **aynı tek-thread
publish loop'ta her karede** yapılıyordu → loop yavaşladı + ~20MB/s ekstra DDS trafiği.

**Baseline (FAZ 1 öncesi):** `/zed/image_raw` ~30fps (VGA 30fps capture, tasarım hedefi).

**Düzeltme (`camera_node.py`):** `/zed/lane_raw` artık **hız-sınırlı** (`lane_raw_fps`
parametresi, default **15fps**). Şerit algılama busy-guard ile zaten ~15fps'ten fazlasını
işleyemiyor; bu yüzden GUI publish path'i çoğu iterasyonda hafif kalır, kamera FPS'i geri gelir.
Sahada: `ros2 run otonom_arac camera_node --ros-args -p lane_raw_fps:=10` ile ayarlanabilir (0=sınırsız).

### ŞERİT TAKİBİ FPS DÜZELTMESİ (2026-06-20)

**Belirti:** RealSense FPS çok iyi ama GUI'de şerit takibi FPS'i çok düşük.
**Hedef:** Şerit takibi FPS'ini RealSense seviyesine çıkar; FAZ 1/2 bozulmadan.

3 katmanlı çözüm (FAZ 1/2 mantığına dokunmadan):

| # | Değişiklik | Dosya | Etki |
|---|---|---|---|
| 1 | **Ölü iş kaldırıldı:** `/lane/debug_image` hiç publish edilmiyordu ama `_draw_orig`+`_hud`+`draw_roi` her karede hesaplanıyordu (frame.copy + 480-iter çizim + warpPerspective + perspectiveTransform) | `lane_detection_node.py` | **En büyük işleme kazancı** — sıfır görsel/mantık etkisi |
| 2 | `_draw_bev` 480-iter `cv2.line` döngüsü → tek `cv2.polylines` (çıktı birebir aynı) | `lane_detection_node.py` | BEV çizimi hızlandı |
| 3 | `/zed/lane_raw` yayını **ayrı thread**'e taşındı + hız 15→30; GUI publish'i artık bloklanmıyor | `camera_node.py` | Giriş hızı sınırı kalktı, kamera FPS korunur |

> FAZ 1 (640×360 INTER_AREA çözünürlük) ve FAZ 2 (yaşlandırma/genişlik) **aynen korundu** —
> sadece ölü görselleştirme kaldırıldı, çizim vektörize edildi, yayın thread'i ayrıştı.
> `lane_raw_fps` parametresi hâlâ var (DDS boğulursa düşür: `-p lane_raw_fps:=20`).

### ŞERİT TAKİBİ FPS — 2. tur (görüntü işleme, 2026-06-20)

GUI'de şerit takibi paneli kasıyordu. Lane node işleme hattındaki kalan ölü/ağır işler
temizlendi (FAZ 1/2 mantığına dokunmadan):

| # | Değişiklik | Etki |
|---|---|---|
| 1 | **`fit()` içindeki dead debug array kaldırıldı:** `dbg=np.dstack(binary×3)×255` + 18 `cv2.rectangle` + 2 fancy-index her karede üretilip atılıyordu (`sw_dbg` hiç kullanılmıyordu, ~921KB+işlem boşa) | **En büyük işleme kazancı** |
| 2 | **`_draw_bev` artık 320×240'ta çiziyor** (fillPoly/addWeighted/polylines 4× ucuz); detection tam 640×480'de kaldı (FAZ 1 netliği korunur) | BEV görselleştirme hızlandı |

> Detection (warp 640×480 + HLS + Canny + sliding-window) tam çözünürlükte; sadece
> görselleştirme GUI çözünürlüğüne indi. Açı/offset `_metrics`'ten (tam çözünürlük lf/rf)
> geliyor → şerit takibi doğruluğu **değişmedi**.
>
> Hâlâ kasarsa kalan tek büyük kaldıraç: **BEV detection çözünürlüğünü düşürmek**
> (640×480 → ör. 480×360). Açı korunur ama eşik sabitlerini (min_pix, 150, width) yeniden
> ölçeklemek gerekir → test gerektirir, ayrı ele alınacak.

### ŞERİT TAKİBİ FPS — 3. tur: BEV detection çözünürlüğü (2026-06-20)

Ölü işler temizlendikten sonra da kasıyordu → asıl yük: warp + HLS + Canny + sliding-window
hepsi **640×480'de** çalışıyor (piksel sayısıyla orantılı). Çözüm: **BEV detection
çözünürlüğünü düşür** — `bev_height` parametresi (referans 480).

**FAZ 1 BOZULMAZ:** Girdi hâlâ 640×360 (detay). FAZ 1 *girdi* çözünürlüğüdür; BEV *çıktı*
tuvali ayrı seçim. Warp yine detaylı girdiden örnekler, sadece daha az BEV pikseline.
**Direksiyon KORUNUR:** açı `atan(raw_k/bh)` oran-değişmez — bev küçülünce raw_k ve bh
aynı oranda küçülür → açı AYNI. Tüm piksel sabitleri (margin, min_pix, poly_min=150,
width, pos_thresh) `s=bev_h/480` ile orantılı türetilir.

| `bev_height` | BEV | Hız | Not |
|---|---|---|---|
| 480 | 640×480 | 1× | **Tam orijinal davranış** (güvenli geri dönüş) |
| **360 (default)** | 480×360 | ~1.8× | Mild, güvenli — detection sağlam |
| 240 | 320×240 | ~4× | Agresif — daha hızlı, çok düşükse tespit zayıflayabilir |

Sahada (rebuild'siz): `ros2 run otonom_arac lane_detection_node --ros-args -p bev_height:=240`

> Test: önce default (360) dene. Yetmezse 240. Tespit bozulursa 480'e dön.
> FAZ 2 (yaşlandırma/genişlik) mantığı aynen çalışıyor, sadece sabitler ölçekli.

### Sıradaki (FAZ 3 — kontrol tarafı, onay bekliyor)
- Çift smoothing gecikmesini azalt (virajda geç tepki) + `+3/-4` bias'ı ölç/mekanik kalibre et.
- **Önce FAZ 1+2 sahada test edilmeli;** sonuca göre FAZ 3 gerekip gerekmediği belli olur.
