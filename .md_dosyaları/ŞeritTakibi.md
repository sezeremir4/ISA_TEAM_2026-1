# Şerit Takibi — Kök Neden Analizi ve İyileştirme Planı

> **Tarih:** 2026-06-24
> **Kapsam:** Şerit takibi pipeline'ı (Kamera BEV → Şerit Tespiti → Kontrol → Teensy/Firmware)
> **Problem:** Araç sol şeride yaklaşıyor → tam sağa kırıyor → bu sefer şeridi kaçırıyor (salınım + overshoot + şerit kaçırma)
> **Yöntem:** 50 ajanlı çok-aşamalı analiz — 39 ham bulgu çıkarıldı, kod üzerinde adversaryel doğrulandı, **31 bulgu onaylandı / 8 elendi**

---

## İçindekiler
1. [Yönetici Özeti](#1-yönetici-özeti)
2. [Kök Neden Haritası](#2-kök-neden-haritası)
3. [Öncelikli Eylem Planı](#3-öncelikli-eylem-planı)
4. [Parametre Ayar Tablosu](#4-parametre-ayar-tablosu)
5. [Doğrulanmış Bulgular (31)](#5-doğrulanmış-bulgular-31)
6. [Dokunma Bölgesi (ADIM 1 / ADIM 3)](#6-dokunma-bölgesi)
7. [Kritik: Doğrulanamayan Polarite](#7-kritik-doğrulanamayan-polarite)
8. [Test Protokolü](#8-test-protokolü)

---

## 1. Yönetici Özeti

Senin tarif ettiğin **"sola yaklaşıyor → tam sağa kırıyor → şeridi kaçırıyor"** semptomu tek bir hatadan değil, **üç mekanizmanın üst üste binmesinden** geliyor:

### ① Aşırı faz gecikmesi *(en kritik)*
Sinyal arka arkaya 3 kez yavaşlatılıyor:
- Polinom EMA (α=0.15) → açı/offset EMA (α=0.25) → kontrol rate-limit (3°/döngü)
- Buna 10 FPS BEV üretimi eklenince **toplam ~1.2–1.5 saniye gecikme**

Araç şeridin *eski* pozisyonuna göre düzeltme yapıyor, geç kalıyor, merkezi aşıyor (overshoot), sonra ters yöne aynı şekilde aşıyor = **klasik gecikme kaynaklı salınım**.

İlgili bulgular: `filtre-1` (HIGH), `filtre-7`, `kontrol-5`, `filtre-6`

### ② Tek-şerit fallback sıçraması
İki şerit görünürken merkez `(sol+sağ)/2` ile hesaplanıyor; bir şerit kaybolunca aniden `tek_şerit ± yarı_genişlik`'e geçiyor. Bu geçişte hesaplanan merkez **zıplıyor** → ani büyük komut → "tam kırma".

Keskin virajda `width gating [100,310]` her iki şeridi birden reddedebiliyor; o anda merkez son değerde donuyor (`raw_k=_sk`) ve araç **son eğik komutu sürdürüp şeritten çıkıyor** = "şeridi kaçırma".

İlgili bulgular: `fallback-1`, `fallback-3`, `fallback-4` (HIGH), `filtre-5` (HIGH)

### ③ Sönümleme yok + yanlış sinyal
- Kontrol **saf P** — D-terimi (`steer_kd=0.0`) kapalı, overshoot'u frenleyecek hiçbir şey yok.
- Kontrolü süren `/lane/angle` aslında gerçek yön (heading) değil, **offset'in ölçeklenmiş kopyası**.
  - Kodun kendi yorumu: *"raw_a SADECE kaymadan türetilmiş SAHTE açı"*
  - Yani offset ve açı aynı fazda binip overshoot'u ikiye katlıyor.

İlgili bulgular: `kontrol-1`, `isaret-3` (HIGH), `filtre-4`

---

## 2. Kök Neden Haritası

```
ZED Kamera (672x376)
   │
   ▼  camera_node.py — BEV warp (640x360 → 320x240)
   │  ⚠ asimetrik trapez (-2.75px sola bias)   [geometri-1]
   │  ⚠ en yakın yol BEV'e girmiyor             [geometri-2]
   │  ⚠ borderMode yok → Canny sahte kenar      [geometri-5]
   │
   ▼  /zed/bev_raw (10 FPS)
   │
   ▼  lane_detection_node.py — şerit tespiti
   │  ⚠ adaptif eşik dalgalanması               [filtre-3]
   │  ⚠ polinom EMA α=0.15 (1. filtre)          [filtre-1]
   │  ⚠ width gating virajda reddediyor         [fallback-3]
   │  ⚠ max_miss=6 bayat polinom (~600ms)       [filtre-2, fallback-1]
   │  ⚠ tek-şerit fallback merkez sıçraması     [fallback-2,4,6]
   │  ⚠ açı/offset EMA _a=0.25 (2. filtre)      [filtre-1]
   │  ⚠ şerit yokken raw_k=_sk donuyor (DRIFT)  [filtre-5, fallback-4]
   │  ⚠ açı = offset kopyası, heading DEĞİL      [filtre-4, isaret-3]
   │
   ▼  /lane/angle (gerçek yön değil!)
   │
   ▼  control_node.py — _corrected_angle()
   │  ⚠ D-terimi KAPALI (saf P)                 [kontrol-1]
   │  ⚠ offset hiç kullanılmıyor                [kontrol-4]
   │  ⚠ rate-limit 3°/döngü yetişemiyor         [kontrol-5]
   │  ⚠ gain 0.4 + deadzone 3 → under-steer     [kontrol-7]
   │  ⚠ center_bias sabit -1.9                  [isaret-5]
   │
   ▼  /control/sag_sol → teensy_node.py → PC_ACI (-32..+32)
   │
   ▼  Firmware otonom()  ⛔ REPODA YOK
      ⚠ PC_ACI → yön (sağ/sol) eşlemesi doğrulanamıyor [isaret-1]
      → polarite tersse: POZİTİF FEEDBACK = şerit kaçırma
```

---

## 3. Öncelikli Eylem Planı

Sırayla, her biri bağımsız test edilebilir. **En yüksek etki / en düşük risk yukarıda.**

| # | Değişiklik | Neden | Beklenen Etki | Risk | Konum | Durum |
|---|-----------|-------|---------------|------|-------|-------|
| **1** | **Polinom EMA α**: 0.15 → 0.30 | İki EMA zinciri faz gecikmesini katlıyor | Tepki ~0.7 sn'ye iner (eskiden ~1.3 sn) | Gürültü biraz artar | `lane_detection_node.py:240-247` | ✅ **YAPILDI** (2026-06-25) |
| **2** | **D-terimini aç**: `steer_kd` 0.0 → 0.20 | Saf P sistemde overshoot sönümlemesi yok | Salınım belirgin azalır | Çok yüksek D titreşim yapar | `control_node.py:48` | ✅ **YAPILDI** (2026-06-25) |
| **3** | **rate-limit'i gevşet**: `steer_rate` 3.0 → 5.0°/döngü | Keskin virajda komuta yetişemiyor | Viraj tepkisi düzelir | Çok gevşek → sert kırma | `control_node.py:40` | ✅ **YAPILDI** (2026-06-25) |
| **4** | **Şerit kaybında `raw_k = 0.0`**: `raw_k=_sk` kaldırıldı | Şerit yokken son eğik komut donuyor → drift | EMA ile kademeli sönümleme, drift durur | — | `lane_detection_node.py:358` | ✅ **YAPILDI** (2026-06-25) |
| **5** | **width_max**: 310 → 360 px (`620*s` → `720*s`) | Virajda genişlik 310'u aşınca iki şerit birden reddediliyor | Virajda ani çift şerit kaybı önlenir | Çok geniş → çapraz fit | `lane_detection_node.py:244` | ✅ **YAPILDI** (2026-06-25) |
| **6** | **max_miss düşür**: 6 → 3 | Şerit gerçekte kaybolunca 600ms bayat polinom | Fallback geçişi erken/yumuşak | Çok düşük → kesik çizgi kopar | `lane_detection_node.py:143` | ⏳ **SAHADA TEST** |
| **7** | **gain/deadzone dengesi**: deadzone 3→2, gain 0.4→0.5 | İkisi birlikte under-steer (dış şeride kaçma) | Merkeze dönüş güçlenir | Çok yüksek → overshoot | `control_node.py:37,39` | ⏳ **SAHADA TEST** |
| **8** | **warp borderMode ekle** (`BORDER_CONSTANT`) | Trapez dışı siyah alanlar Canny'de sahte kenar | Kenar yanlış-tespiti azalır | — | `camera_node.py:667-668` | ⏳ **SAHADA TEST** |
| **9** | **BEV asimetri biası telafisi**: `steer_center_bias` artır veya src trapezini +2.75px sağa kaydır | Araç merkezdeyken sistematik -2.75px sola offset | Düz şeritte tek-yön çekme biter | Yanlış yön → kötüleşir | `camera_node.py:320-321` | ⏳ **SAHADA TEST** |

> ### ⚡ Test Stratejisi
> ADIM 1–5 **build edilerek** uygulandı. Yarın sahada tek seferde test edilecek.
> ADIM 6–9 sahada **gözleme göre** uygulanacak — önce sonuçları gör, sonra gereken adıma geç.

---

## 3a. Uygulanan Değişiklikler (2026-06-25)

### Değişen Dosyalar

**`lane_detection_node.py`**
- Satır 246: `alpha=0.30` eklendi (SlidingWindowFitter'a açık geçildi, eski default 0.15'ti)
- Satır 358: `raw_k = self._sk` → `raw_k = 0.0` (şerit yokken kademeli sönümleme)
- Satır 244: `width_max= int(round(620 * s))` → `int(round(720 * s))` (310→360 px)

**`control_node.py`**
- Satır 48: `steer_kd` default 0.0 → 0.20 (D-term aktif)
- Satır 40: `steer_rate` default 3.0 → 5.0 (rate-limit gevşetildi)

### Yarın Sahaya Gitmeden Önce
```bash
cd ~/ISA_TEAM_2026/ros2_ws
colcon build --packages-select otonom_arac
```

### Yarın Sahada ADIM 6–9 Sırası

```
İlk tur gözlemi → hangi soruna göre devam:

Salınım azaldı ama hâlâ var    → ADIM 6 (max_miss, canlı: sadece kod değişikliği + build)
Under-steer / merkeze dönememe → ADIM 7 (canlı: ros2 param set, build gerekmez)
BEV kenarında sahte şerit       → ADIM 8 (build gerekir)
Düz şeritte tek yöne çekme     → ADIM 9 (önce ros2 param set, sonra gerekirse build)
```

**ADIM 6 — Canlı test komutu (build gerekir):**
`lane_detection_node.py:143` — `max_miss=6` → `max_miss=3`
Dikkat: kesik çizgi varsa önce 4 dene.

**ADIM 7 — Build gerekmez, canlı:**
```bash
ros2 param set /control_node steer_gain 0.45    # önce bu
ros2 param set /control_node steer_deadzone 2.0
# İyiyse → gain 0.5'e çıkar
```

**ADIM 8 — Build gerekir:**
`camera_node.py:667-668` — `warpPerspective` çağrısına ekle:
`borderMode=cv2.BORDER_CONSTANT, borderValue=0`
Önce `/lane/bev_image` topic'ini `rqt_image_view` ile kontrol et: kenar bozukluğu var mı?

**ADIM 9 — Önce canlı dene, build gerekmez:**
```bash
ros2 param set /control_node steer_center_bias 4.65
# (mevcut 1.9 + ~2.75px bias)
# İyi değilse 3.5 dene, sonra gerekirse camera_node'da kalibrasyon
```

---

## 4. Parametre Ayar Tablosu

Sahada hızlı referans:

| Parametre | Dosya:satır | Eski | **Güncel** | Artırınca | Azaltınca |
|-----------|-------------|------|-----------|-----------|-----------|
| polinom EMA α | lane_detection_node.py:246 | 0.15 | ✅ **0.30** | Hızlı/gürültülü | Yavaş/gecikmeli |
| `steer_kd` (D) | control_node.py:48 | 0.0 | ✅ **0.20** | Daha çok sönümleme (titreyebilir) | Overshoot artar |
| `steer_rate` | control_node.py:40 | 3.0 | ✅ **5.0** | Sert kırmaya izin | Tepki gecikir |
| şerit yok `raw_k` | lane_detection_node.py:358 | `_sk` (dondur) | ✅ **0.0** (sönümle) | — | — |
| `width_max` | lane_detection_node.py:244 | 310 px | ✅ **360 px** | Virajı kabul | Sıkı/red |
| `max_miss` | lane_detection_node.py:143 | 6 | ⏳ **3** (sahada) | Uzun köprü/drift | Kesik çizgi kopar |
| `steer_gain` (P) | control_node.py:39 | 0.4 | ⏳ **0.45–0.5** (sahada) | Güçlü/overshoot | Zayıf/under-steer |
| `steer_deadzone` | control_node.py:37 | 3.0 | ⏳ **2.0** (sahada) | Merkezde sakin/ölü | Mikro-salınım |
| `steer_center_bias` | control_node.py:36 | 1.9 | ⏳ **~4.65** (sahada) | Merkez sağa | Merkez sola |
| açı EMA `_a` | lane_detection_node.py:254 | 0.25 | değişmedi | Hızlı tepki | Yumuşak/gecikmeli |

---

## 5. Doğrulanmış Bulgular (31)

### 🔴 HIGH (5)

| ID | Başlık | Konum |
|----|--------|-------|
| `filtre-1` | Çift katmanlı zincirleme EMA (polinom 0.15 + açı/offset 0.25) aşırı faz gecikmesi | lane:196,206,356-357 |
| `filtre-5` | Şerit tamamen kaybolunca `raw_k=_sk`: son eğik komut sıfırlanmadan korunuyor (drift) | lane:353-354 |
| `fallback-4` | Hiç şerit yokken `raw_k` son değerde donduruluyor → tek yöne drift / şerit dışı | lane:353-354 |
| `isaret-1` | Firmware PC_ACI→yön (sağ/sol) eşlemesi repoda YOK; kapalı-çevrim polaritesi doğrulanamıyor | teensy:198 + firmware (repoda yok) |
| `isaret-3` | Kontrol yalnızca `/lane/angle` kullanıyor ama angle zaten offset'in ölçekli kopyası (heading değil) | control:218-219,441-442 ; lane:355 |

### 🟠 MEDIUM (22)

| ID | Başlık | Konum |
|----|--------|-------|
| `geometri-1` | BEV trapezi optik merkeze göre asimetrik: araç merkezdeyken sistematik -2.75px (sola) offset biası | camera:320-321 vs lane:343 |
| `geometri-2` | En yakın yol alanı (105px) BEV'e hiç girmiyor: yüksek preview-gain, gecikmeli tepki, overshoot | camera:320 (y=148..255) |
| `geometri-5` | warpPerspective borderMode yok: trapez dışı siyah → Canny sahte kenar → margin'e sahte şerit | camera:667-668 |
| `filtre-2` | max_miss=6 köprüleme: şerit kaybında ~600ms bayat/donmuş polinomla sürüklenme | lane:143,201,211 |
| `filtre-3` | Adaptif eşik EMA (_alpha=0.25) viraj/gölge geçişinde maske dalgalanması → polinom titremesi | lane:112,122,124,125 |
| `filtre-4` | Açı `/lane/angle` gerçek heading değil, offset'in ölçeklenmiş kopyası — viraj öngörüsü yok | lane:355 |
| `filtre-6` | Frame-tabanlı EMA sabitleri + frame drop: değişken FPS'te filtre zaman sabiti kayıyor | lane:462-464,112,142,251 |
| `filtre-7` | Toplam pipeline gecikmesi ~1.2-1.5s (10fps BEV + çift EMA + 10Hz kontrol + 3°/döngü slew) | lane:356-357 + camera:399 + control:150 |
| `fallback-1` | max_miss bridging fallback'i geciktiriyor: 6 kare bayat polinom, sonra ANİ tek-şerit → raw_k zıplıyor | lane:201-212,341-352 |
| `fallback-2` | `_last_lane_width` None iken nominal half=110px; gerçek genişlik (~220px) ile uyumsuzsa sabit bias | lane:347,351 |
| `fallback-3` | width gating [100,310] dışında HER İKİ şeridi birden reddediyor: keskin virajda iki→sıfır şerit geçişi | lane:186-192,243-244 |
| `fallback-5` | raw_a (açı) heading değil; tek-şerit fallback'te offset bias'ı aynen açıya da yansır → overshoot katlanır | lane:355 |
| `fallback-6` | `_last_lane_width` sadece gate'i geçen iki-şerit karelerinde güncelleniyor; uzun tek-şeritte bayat genişlik | lane:189-190,347-352 |
| `fallback-7` | Polinom EMA 0.15 + açı/offset EMA 0.25 zincirleme: tek-şerit step iki filtreden geçip gecikmeli rampa → salınım | lane:196,206,356-357 |
| `kontrol-1` | D-terimi varsayılan KAPALI (steer_kd=0.0) — saf P kontrol, overshoot koruması yok | control:48,63,355-359 |
| `kontrol-3` | steer_max=32 = Teensy PC_ACI tavanı → efektif "tam kırma yasağı" clamp'i YOK | control:56,372-373 |
| `kontrol-4` | Lateral offset (`/lane/offset`) direksiyon kararında HİÇ kullanılmıyor — yalnız açıya bakılıyor | control:218-219,340,78 |
| `kontrol-5` | rate-limit (3°/döngü = 30°/sn) keskin virajda komuta yetişemiyor → faz gecikmesi + birikim → salınım | control:40,368-370 |
| `kontrol-7` | steer_gain=0.4 + deadzone=3 birlikte efektif kırışı çok zayıflatıyor (under-steer → dış şeride kaçma) | control:39,37,352 |
| `kontrol-9` | Tünel modu `_corrected_angle`'ı bypass edip ayrı kazanç/clamp/rate-limit-yok kullanıyor → geçişte sıçrama | control:435-440 |
| `isaret-5` | `steer_center_bias` daima POZİTİF çıkarılıyor (angle -= 1.9): bias işareti yanlışsa kalıcı tek-yön çekme | control:342 |

### 🟡 LOW (4)

| ID | Başlık | Konum |
|----|--------|-------|
| `geometri-3` | 672x376 ham frame'in 640x360'a anizotropik yeniden örneklenmesi src kalibrasyonunu kaydırıyor | camera:613,663 |
| `geometri-6` | İki dosyada ayrışan iki src/dst kalibrasyon seti: sessiz geometri ıraksaması riski | camera:320-322 vs lane:48-72,236-237 |
| `kontrol-6` | int() kuantizasyonu + deadzone kenarı → 0↔1 chattering (sürekli mikro-salınım) | control:344-348,352,375 |
| `kontrol-8` | steer_mech_bias>0 açılırsa deadzone kenarında basamak süreksizliği → over-correction | control:42,363-366 |
| `isaret-2` | Uçtan uca Python işaret zinciri tutarlı (offset+ = angle+ = sag_sol+) — Python tarafında ters düğüm YOK ✅ | lane:343,355 ; control:340,352 ; teensy:198 |

> **Not:** `isaret-2` aslında olumlu bir doğrulama — Python tarafında işaret zinciri **tutarlı**. Tehlike sadece firmware tarafında (`isaret-1`).

---

## 6. Dokunma Bölgesi

> ⛔ **"Son değişikliklerin mantığını değiştirme" kuralı gereği bunlara DOKUNULMADI — sadece bilgi.**

- **`isaret-3` / `filtre-4` (HIGH):** Kontrolü süren `/lane/angle` gerçek heading değil, offset'in kopyası. İdeal çözüm offset + gerçek heading'i birlikte kullanan **Stanley-tipi kontrol** olurdu (salınımı ciddi azaltır) — ama bu ADIM 1/3 sinyal mimarisine dokunur. **Mevcut yapı korunarak** §3'teki 1–9 ile iyileştirme yapılabilir.
- **`kontrol-9`:** Tünel modu `_corrected_angle`'ı bypass edip ayrı kazanç/clamp kullanıyor (rate-limit yok) → moda geçişte sıçrama olabilir. Tünel testi yapacaksan dikkat et.

---

## 7. Kritik: Doğrulanamayan Polarite

> ⚠️ **`isaret-1` (HIGH) — TESTE BAŞLAMADAN ÖNCE KONTROL ET**

Firmware `otonom()` fonksiyonunun **PC_ACI → direksiyon yönü (sağ/sol) eşlemesi repoda yok**. Pozitif PC_ACI'nin gerçekten sağa mı sola mı kırdığı koddan doğrulanamadı.

**Eğer bu polarite tersse:** tüm kapalı çevrim **pozitif feedback** olur → araç şeritten uzaklaştıkça **daha çok uzaklaşır** = "şeridi kaçırma"nın en tehlikeli açıklaması. Bu durumda hiçbir tuning işe yaramaz.

**İlk iş — manuel polarite testi:**
1. Aracı elle hafif **sola** koy
2. Otonom moda al
3. **İlk anlık tepki sağa mı?**
   - ✅ Sağaysa → polarite doğru, tuning'e geç
   - ❌ Solaysa → firmware'de `dumenyon1/dumenyon2` ters → önce onu düzelt

---

## 8. Test Protokolü

### Adım 1 — Polarite (60 sn)
Aracı elle sola kaydır, otonom moda al, ilk tepki sağa mı? (Bkz. §7)

### Adım 2 — Sinyal sağlığı (terminalde izle)
```
[LANE] ✓ İşleme FPS=.. | açı=..° | heading=..° | offset=.. | eşik=..
```
- `offset` işareti araç pozisyonuyla tutarlı mı? (sola kayınca tek yön)
- `açı` ile `offset` aynı işarette ve orantılı mı? (öyleyse açı=offset kopyası teyit)
- FPS ≥ 8 mi? Düşükse gecikme artar.

### Adım 3 — Salınım gözlemi (düz şeritte sür)

| Gözlenen Davranış | Olası Neden | Önce Dene |
|-------------------|-------------|-----------|
| Yavaş, büyük genlikli salınım | Gecikme problemi | **D-term (1)** + **EMA (2)** |
| Hızlı, küçük titreşim | Gain yüksek / deadzone chattering | **deadzone (7)**, gain düşür |
| Tek yöne sürekli çekme | BEV asimetri biası | **(9)** |
| Virajda ani şeritten çıkma | Fallback sıçraması / width gating | **(4), (5)** |

---

## Özet

Salınımın baskın nedeni: **çift EMA + rate-limit gecikmesi + D-term yokluğu**.

**Saha sıralaması:** `D-term aç → EMA tekle → rate-limit gevşet` üçlüsü → semptomun büyük kısmı çözülür.

Şeridi tamamen kaçırma davranışı için ayrıca **firmware polaritesini (§7)** ve §3'teki **4–5** numarayı kontrol et.

---

*Analiz: 50 ajan / 39 ham bulgu / 31 doğrulanmış / 8 elenmiş*




# 9. Uygulama ve Doğrulama Kuralları (ZORUNLU)

> Bu doküman üzerinde yapılacak tüm değişikliklerde aşağıdaki kurallar zorunludur. Hiçbir ajan, analiz veya kod üretim sistemi bu kuralları atlayamaz.

---

## Temel Kural

Hiçbir kod değişikliği varsayımsal olarak yapılmayacaktır.

Bir dosyada değişiklik yapıldığında:

1. Önce ilgili dosya okunacaktır.
2. Değiştirilecek satırlar bulunacaktır.
3. Gerçek kod parçası gösterilecektir.
4. Değişiklik uygulanacaktır.
5. Sonrasında dosya tekrar okunarak değişikliğin gerçekten gerçekleştiği kanıtlanacaktır.

Kod görülmeden değişiklik yapıldığı varsayılmayacaktır.

---

## Her Adım İçin Zorunlu Süreç

Her adım aşağıdaki sırayla yürütülecektir:

### Aşama 1 — Analiz

Claude aşağıdakileri açıklayacaktır:

* Neden bu değişiklik gerekli?
* Hangi problemi çözüyor?
* Beklenen etkisi nedir?
* Olası yan etkileri nelerdir?

Kod değiştirilmeden önce bunlar net şekilde açıklanacaktır.

---

### Aşama 2 — Hedef Kodun Bulunması

Claude:

* Dosya yolunu gösterecek.
* İlgili fonksiyonu gösterecek.
* Değiştirilecek satırları gösterecek.

Örnek:

BEFORE

```python
self.steer_kd = 0.0
```

Bu kod gerçekten dosyada bulunmadan değişiklik yapılmayacaktır.

---

### Aşama 3 — Değişikliğin Uygulanması

Claude yalnızca gerekli satırları değiştirecektir.

Örnek:

AFTER

```python
self.steer_kd = 0.20
```

Tam dosya yerine yalnızca değişen bölge gösterilecektir.

---

### Aşama 4 — Otomatik Doğrulama (ZORUNLU)

Her değişiklikten sonra Claude kendi kendine doğrulama yapacaktır.

Kontrol listesi:

* Doğru dosya mı değiştirildi?
* Doğru satır mı değiştirildi?
* Eski kod tamamen kaldırıldı mı?
* Yeni kod gerçekten dosyada mevcut mu?
* Sentaks hatası oluştu mu?
* İlgili değişken başka yerlerde bozuldu mu?

Bu kontrol yapılmadan sonraki adıma geçilmeyecektir.

---

### Aşama 5 — Kanıt Sunma (ZORUNLU)

Claude değişikliğin gerçekten yapıldığını gösterecektir.

Örnek:

BEFORE

```python
self.steer_kd = 0.0
```

AFTER

```python
self.steer_kd = 0.20
```

Bu karşılaştırma verilmeden adım tamamlanmış sayılmayacaktır.

---

### Aşama 6 — Teknik Açıklama

Claude sonrasında detaylı açıklama yapacaktır:

* Bu değişiklik sistem davranışını nasıl etkiler?
* Şerit takibinde ne değişecek?
* Hangi metriği iyileştirmesi bekleniyor?
* Olası riskler nelerdir?

Açıklama mühendislik seviyesinde yapılacaktır.

---

### Aşama 7 — Test

Her değişiklik sonrasında ilgili test çalıştırılacaktır.

Örnek:

* Syntax testi
* Build testi
* ROS node başlatma testi
* Topic testi
* Simülasyon testi
* Log doğrulaması

Test çalıştırılmadan değişiklik tamamlanmış sayılmayacaktır.

---

### Aşama 8 — Test Sonucu Kanıtı

Claude aşağıdaki formatta rapor verecektir:

Durum: BAŞARILI / BAŞARISIZ

Çalıştırılan Testler:

* ...
* ...
* ...

Sonuç:

* ...
* ...
* ...

Kanıt:

* Log çıktıları
* Terminal çıktıları
* Test çıktıları

---

## Yasaklar

Claude aşağıdakileri yapamaz:

❌ Dosyayı görmeden değişiklik yaptığını varsaymak

❌ Kodun var olduğunu varsaymak

❌ Test çalıştırmadan "çalışıyor" demek

❌ Log görmeden "başarılı" demek

❌ Derleme yapmadan "hata yok" demek

❌ Kanıt göstermeden değişikliğin tamamlandığını söylemek

❌ Tahmini satır numarası vermek

❌ Hayali terminal çıktısı üretmek

❌ Hayali benchmark sonucu üretmek

---

## Altın Kural

Her değişiklik aşağıdaki zinciri tamamlamak zorundadır:

Analiz
→ Kodun Bulunması
→ Değişiklik
→ Doğrulama
→ Kanıt
→ Teknik Açıklama
→ Test
→ Test Kanıtı
→ Sonraki Adım


Bu zincirin herhangi bir halkası eksikse değişiklik tamamlanmış kabul edilmeyecektir.