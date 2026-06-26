# Otonom Araç — Algoritma Test Sırası ve Saha Test Planı

> **Amaç:** Şerit takibinden sonra hangi algoritmayı, hangi sırayla, nasıl test edeceğimizi
> adım adım belirler. Bu doküman bir "Teknofest hocası" mantığıyla yazılmıştır: en güvenli ve
> en bağımsız modülden başlayıp, riski ve bağımlılığı artan görevlere doğru ilerler.
>
> **Referans kod:** `ros2_ws/src/otonom_arac/otonom_arac/nodes/control/control_node.py`
> (state machine, 10 Hz `control_loop`), `perception/object_detection_node.py` (YOLO tabela),
> `sensors/lidar_node.py` (engel/tünel).
>
> **Tarih:** 2026-06-26 · **Durum:** Şerit takibi sahada test ediliyor (bkz. `ŞeritTakibi.md`).

---

## 0. Test Felsefesi — Önce Bunu Oku

Bir hocanın ilk söyleyeceği şey: **"Algoritmayı değil, sırayı doğru kur."** Her modülü
rastgele değil, üç ilkeye göre sıralıyoruz:

1. **Bağımlılık sırası:** Bir görev başka bir modüle dayanıyorsa, önce o modül test edilir.
   Örn. hiçbir tabela manevrası (DUR, durak, park...) **YOLO tabela tanıma doğrulanmadan**
   test edilmez — yoksa hatanın algıdan mı karardan mı geldiğini ayıramazsın.
2. **Risk sırası:** Önce aracı **durduran** davranışlar (düşük risk), sonra **sabit açıyla
   kıran** manevralar (orta risk), en son **geri vites + çok adımlı** manevralar (yüksek risk).
3. **Kapalı çevrim sırası:** Önce **açık çevrim** (tekerlek havada, sadece topic/log izle),
   sonra **düşük hızda** saha, en son **tam hız görev** senaryosu.

### Her algoritma 3 katmanda test edilir

| Katman | Ne yapılır | Amaç |
|--------|-----------|------|
| **L1 — Bench / Açık çevrim** | Araç sehpada, tekerlek havada veya elde taşınır. Sadece `ros2 topic echo` + terminal logu izlenir. Motor hareketi sonucu önemsiz. | Algı doğru mu? Doğru state'e geçiyor mu? |
| **L2 — Düşük hız saha** | `base_speed` düşürülür (örn. 60-80), boş ve geniş alanda, **joystick kill-switch elde**. | Manevra geometrisi doğru mu? Zamanlama tutuyor mu? |
| **L3 — Tam hız görev** | Gerçek pist, `base_speed=119`, tabela/engel gerçek konumda. | Görev senaryosu uçtan uca çalışıyor mu? |

### Değişmez güvenlik kuralları (her testte)

- **Kill-switch hazır:** `joystick_node` ile manuel moda anında geçebilmelisin
  (`/joystick/manual_mode`). El joystick'te, parmak tetikte.
- **Önce küçük adım:** Yeni bir state'i ilk kez test ederken `base_speed`'i düşür.
- **Tek değişken kuralı:** Bir testte sadece bir parametreyi değiştir, sonucu yaz.
- **Kanıtsız "çalışıyor" deme:** Her testin `ros2 topic echo` / terminal log kanıtı olacak
  (bkz. `ŞeritTakibi.md §9` — bu projenin zorunlu doğrulama süreci).
- **Her state'in çıkışı `lane_following`'e döner.** Test ederken "geri döndü mü?"yi de doğrula,
  yoksa bir sonraki görev tetiklenmez.

### Genel izleme komutları (her fazda işine yarar)

```bash
# Hangi state'teyiz? (control_node her geçişte yayınlar)
ros2 topic echo /algorithm/current

# Araca giden son komut (teensy'ye gidenler)
ros2 topic echo /control/sag_sol
ros2 topic echo /control/ileri_geri

# Şerit / tabela / engel girdileri
ros2 topic echo /lane/angle
ros2 topic echo /detection/objects
ros2 topic echo /lidar/obstacle      # 0=yok 1=durağan 2=hareketli
ros2 topic echo /lidar/distances     # [ön, sol, sağ] mm

# Canlı parametre değiştirme (rebuild gerekmez)
ros2 param set /control_node steer_gain 0.6
```

> **Zamanlama notu:** `control_loop` **10 Hz** çalışır (`create_timer(0.1, ...)`).
> Yani koddaki `state_counter >= 50` demek **50 × 0.1 = 5 saniye** demektir. Aşağıda her
> manevranın süresini bu formülle veriyoruz.

---

## Test Sırası — Özet Yol Haritası

```
FAZ 0  Şerit Takibi (lane_following) ............. TEMEL — sürüyor (ŞeritTakibi.md)
   │
FAZ 1  Algı Doğrulama (hareketsiz / açık çevrim)
   ├─ 1A  Lidar engel tespiti (0/1/2 + mesafeler)
   └─ 1B  YOLO tabela tanıma (conf + 5-frame onay + mesafe)
   │
FAZ 2  Durduran davranışlar (en düşük risk)
   ├─ 2A  Acil fren: hareketli engel → DUR  (engel_durumu==2)
   └─ 2B  DUR tabelası → 8 sn dur            (dur_bekle)
   │
FAZ 3  Sabit açılı basit manevralar
   ├─ 3A  Sağ dön    (sag_don → sag_serit)
   └─ 3B  Girilmez   (girilmez_sol → girilmez_serit)
   │
FAZ 4  Mesafeye dayalı çok adımlı manevra
   └─ 4A  Durak      (durak_yaklas → sag → serit → dur(30sn) → sol)
   │
FAZ 5  Engel kaçınma manevrası (durağan engel, lidar korumalı)
   └─ 5A  engel_kacin_sol → sag → ileri
   │
FAZ 6  En karmaşık modüller
   ├─ 6A  Tünel modu (lidar duvar takibi)
   └─ 6B  Park       (8 adımlı, geri vites)
   │
FAZ 7  Tam görev entegrasyonu (uçtan uca pist turu)
```

**Neden bu sıra?** Önce "araç ne görüyor"u garantiliyoruz (FAZ 1). Sonra en güvenli tepki
olan **durmayı** (FAZ 2) test ediyoruz — yanlış giderse araç sadece durur, kaza olmaz.
Ardından sabit kırışlı manevralar (FAZ 3), sonra sensör geri beslemeli durak (FAZ 4),
güvenlik kritik engel kaçınma (FAZ 5), en sonda geri vitesli/duvar takipli en zor modüller
(FAZ 6) ve hepsinin birlikte koştuğu görev (FAZ 7).

---

## FAZ 1 — Algı Doğrulama (Hareketsiz)

> **Kural:** Bu faz bitmeden hiçbir tabela/engel manevrası test edilmez. Burada araç **durur**,
> sadece sensörlerin doğru veri verdiğini ve `control_node`'un doğru state'e geçtiğini doğrularız.

### 1A — Lidar Engel Tespiti

**Çalıştır:** `lidar_node` + `control_node` (motor gücü kapalı veya tekerlek havada).

**Test:**
```bash
ros2 topic echo /lidar/obstacle       # beklenen: 0 / 1 / 2
ros2 topic echo /lidar/distances      # [ön, sol, sağ] mm
```
1. Önüne **hiçbir şey yokken** → `0` gelmeli (`>500 mm`).
2. ~40 cm öne sabit kutu koy → `1` (durağan, 300-500 mm).
3. ~20 cm öne koy veya elini hızlı geçir → `2` (hareketli/kritik, `<300 mm` veya hareket).
4. `/lidar/distances` değerlerini şeritle ölçtüğün gerçek mesafelerle karşılaştır (±%10).

**Başarı kriteri:** Üç durum da net ayrışıyor, mesafeler gerçeğe uygun, debounce sayesinde
değer titremiyor (`control_node` 3 kez üst üste aynı değeri görünce log basıyor).

**Sık hata:** `sklearn` yoksa DBSCAN kapanır → log'da uyarı çıkar (`pip install scikit-learn`).
Sol/sağ karışırsa `lidar_node._yayinla` içindeki açı yaylarını kontrol et.

### 1B — YOLO Tabela Tanıma

**Çalıştır:** `camera_node` + `object_detection_node`.

**Test:**
```bash
ros2 topic echo /detection/objects    # sınıf adı (durak/dur/girilmez/sag/park_yasakiki...)
ros2 topic echo /detection/distance   # cm
```
1. Her tabelayı tek tek kameraya göster. Sınıf adı **doğru** mu? (model `model/best.pt`,
   eşik `conf=0.5`).
2. **5-frame onay kuralını gör:** `control_node` aynı tabelayı **5 ardışık frame** görmeden
   manevrayı başlatmaz (`tabela_gecmisi`). Terminalde `"<tabela> komutu başlatılıyor
   (5 kez algılandı)"` logunu bekle.
3. Mesafeyi gerçek mesafeyle karşılaştır (özellikle durak için kritik — `durakPixel` buradan
   hesaplanıyor).
4. **Yanlış pozitif testi:** Boş sahneye/insana tut → sürekli tabela basmamalı.

**Başarı kriteri:** Her sınıf ≥%50 güvenle, doğru mesafeyle, kararlı (5-frame onayı geçecek
kadar) tanınıyor; boşta yanlış tetik yok.

**Sık hata:** Düşük ışık/uzak mesafede güven düşer → tabelayı daha yakın test et; gerekiyorsa
`conf` eşiğini saha ışığına göre ayarla. `numpy<2` şartı zorunlu (YOLO/torch uyumu).

---

## FAZ 2 — Durduran Davranışlar (En Düşük Risk)

### 2A — Acil Fren: Hareketli Engel → DUR

**Kod:** `lane_following` içinde `engel_durumu == 2` → `send_control_command(0, ileri_geri=0)`
→ araç **anında durur**, başka state'e geçmez, engel kalkınca devam eder.

**Neden ilk hareketli test bu?** Bu senin **acil güvenlik frenin.** Her şeyden önce güvenmen
gereken davranış. Yanlış giderse araç sadece durur — en güvenli hata.

**Test (L2, düşük hız):**
1. Araç şerit takibinde düşük hızla giderken önüne **aniden** engel çıkar (<30 cm).
2. Beklenen: `<1 sn` içinde `ileri_geri=0`, araç durur, `/algorithm/current` hâlâ
   `lane_following` (state değişmez).
3. Engeli çek → araç kaldığı yerden devam etsin. Terminal: `Hareketli engel - DUR!` ve
   ardından `Hareketli engel bitti (Nx döngü)`.

**Başarı kriteri:** Tepki gecikmesi <1 sn, engel kalkınca otomatik devam, false-stop yok.

### 2B — DUR Tabelası → 8 Saniye Dur

**Kod:** `yeni_tab == "dur"` → `dur_bekle` state'i → `send_control_command(0, 0)` →
`state_counter >= 80` (**80 × 0.1 = 8 sn**) → `lane_following`'e döner.

**Test (L2):**
1. DUR tabelasını pist kenarına koy, araç şerit takibinde yaklaşsın.
2. Beklenen sıra (terminalden izle):
   - `DUR tabelası - 8 saniye duruyorum`
   - `State: lane_following -> dur_bekle`
   - Araç tam durur, 8 sn sayar (kronometre tut).
   - `State: dur_bekle -> lane_following` → devam eder.
3. Süreyi kronometreyle ölç: ~8 sn olmalı.

**Başarı kriteri:** Tabelayı görünce duruyor, **8 sn** bekliyor, sonra şeride dönüp devam
ediyor. `tabela_gecmisi` temizlendiği için aynı tabela tekrar tetiklemiyor.

**Sık hata:** Tabelayı çok geç/erken görürse durma noktası kayar → FAZ 1B'deki mesafe
kalibrasyonu önemli. Durduktan sonra dönmüyorsa `state_counter` artmıyordur (loop tıkanmış).

---

## FAZ 3 — Sabit Açılı Basit Manevralar

> Bu manevralar **açık çevrim**: lidar/şerit geri beslemesi olmadan, sabit açı ve sabit süre
> ile kırarlar. O yüzden L2'de **geometriyi kalibre etmek** şart — `state_counter` eşiğini
> sahada ölçerek ayarlayacaksın.

### 3A — Sağ Dön (sag_don → sag_serit)

**Kod:**
- `sag_don`: `send_control_command(20, ...)` → `state_counter >= 50` (**5 sn**, sağa kır)
- `sag_serit`: `_corrected_angle()` ile şeride otur → `state_counter >= 40` (**4 sn**) →
  `lane_following`

**Test (L2, düşük hız):**
1. SAĞ tabelasını sağa dönüşlü bir kavşağa koy.
2. İzle: `SAĞ tabelası - Sağa dönüyorum` → `sag_don` → `sag_serit` → `lane_following`.
3. **Kalibrasyon:** Araç çok az/çok fazla dönüyorsa `sag_don` süresini (`>= 50`) veya açıyı
   (`20`) ayarla. Çok hızlıysa `base_speed`'i düşür — yüksek hızda 5 sn'de daha çok dönerek
   taşar.

**Başarı kriteri:** Kavşaktan temiz dönüp **kendi şeridine** oturuyor, sonra normal şerit
takibine geçiyor.

### 3B — Girilmez → Sola Dön (girilmez_sol → girilmez_serit)

**Kod:**
- `girilmez_sol`: `send_control_command(-20, ...)` → `state_counter >= 50` (**5 sn**)
- `girilmez_serit`: `_corrected_angle()` → `state_counter >= 40` (**4 sn**) → `lane_following`

**Test:** 3A ile **aynen simetrik** (sol yön). `GİRİLMEZ - Sola dönüyorum` logunu izle.
Geometriyi ayrı kalibre et (sol-sağ mekanik asimetri olabilir).

**Başarı kriteri:** Girilmez tabelasında sola dönüp şeride oturuyor.

> **Hocanın notu:** 3A ve 3B "aynı kod, ters işaret" gibi görünür ama gerçek araçta direksiyon
> mekaniği sol/sağ simetrik olmayabilir. İkisini **ayrı ayrı** kalibre et, birinin değerini
> diğerine kopyalama.

---

## FAZ 4 — Mesafeye Dayalı Çok Adımlı Manevra: Durak

**Kod (5 adım):**
1. `durak_yaklas`: şerit takibine devam ederken durağa yaklaş; `durakPixel >= 1200` olunca
   (mesafe küçüldükçe `durakPixel = 1000/mesafe` büyür) → `durak_sag`
2. `durak_sag`: `+20` ile sağa → `>= 44` (**4.4 sn**) → `durak_serit`
3. `durak_serit`: `_corrected_angle()` ile hizalan → `>= 40` (**4 sn**) → `durak_dur`
4. `durak_dur`: tam dur → `>= 300` (**30 sn**) → `durak_sol`
5. `durak_sol`: `-23` ile sola çıkış → `>= 46` (**4.6 sn**) → `lane_following`

**Neden FAZ 4?** İlk kez **sensör geri beslemeli tetik** (mesafe/`durakPixel`) kullanan
manevra. FAZ 1B'deki mesafe kalibrasyonu burada doğrudan karşılığını buluyor.

**Test (L2 → L3):**
1. Önce `durakPixel`'i izle: `ros2 topic echo` yerine terminal logu `Durak bekleniyor: <px>`.
   Durağa yaklaşırken **1200'e ulaşıyor mu?** Ulaşmıyorsa eşiği veya mesafe kalibrasyonunu
   ayarla.
2. Tam diziyi koştur, her geçişi `/algorithm/current`'tan doğrula.
3. **30 sn bekleme** kritik (Teknofest durak kuralı) — kronometreyle doğrula.
4. Çıkışta şeride temiz dönüyor mu?

**Başarı kriteri:** Durağa yanaşma → 30 sn bekleme → şeride güvenli dönüş, tüm dizi kesintisiz.

**Sık hata:** `durakPixel` 1200'e hiç ulaşmazsa araç durağı geçer (mesafe kalibrasyonu kötü).
`durak_sag`/`durak_sol` açıları durağın geometrisine göre ayarlanmalı (her pistte farklı).

---

## FAZ 5 — Engel Kaçınma Manevrası (Durağan Engel)

**Kod (3 adım, lidar korumalı):** `lane_following` içinde `engel_durumu == 1` → `engel_kacin_sol`
1. `engel_kacin_sol`: `sol_mesafe < 100 mm` ise dur+geç, değilse `-30` ile sola → `>= 30`
   (**3 sn**) → `engel_kacin_sag`
2. `engel_kacin_sag`: `sag_mesafe < 100 mm` koruması, `+30` ile sağa → `>= 30` (**3 sn**) →
   `engel_kacin_ileri`
3. `engel_kacin_ileri`: `on_mesafe < 200 mm` koruması, `+25` ile ileri → `>= 67`
   (**6.7 sn**) → `lane_following`

**Neden FAZ 5 (durak'tan sonra)?** Güvenlik kritik ve **çok adımlı + lidar geri beslemeli**.
Acil freni (2A) zaten doğruladık; bu, durağan engelin **etrafından dolaşma** manevrası — daha
karmaşık çünkü 3 fazlı yörünge + duvar çarpma koruması var.

**Test (L2, çok dikkatli, geniş alan):**
1. Şeride durağan bir kutu koy (~40 cm öne çıkacak şekilde, `engel_durumu==1` üretsin).
2. İzle: `Sabit engel - kaçınma başlıyor` → `engel_kacin_sol` → `sag` → `ileri` →
   `lane_following`.
3. **Duvar koruması testi:** Manevra sırasında sol/sağ duvar 100 mm'den yakınsa o faz erken
   bitmeli — dar koridorda dene, `/lidar/distances`'tan doğrula.
4. Süre kalibrasyonu: engelin boyutuna göre `>= 30 / 30 / 67` eşiklerini ayarla.

**Başarı kriteri:** Engelin etrafından çarpmadan dolaşıp şeride dönüyor; duvar yakınken
koruma devreye giriyor.

**Sık hata:** Açık çevrim süreleri (3/3/6.7 sn) hıza çok bağlı — `base_speed` değişince
geometri bozulur. Bu manevrayı her hız değişiminde yeniden kalibre et.

---

## FAZ 6 — En Karmaşık Modüller

### 6A — Tünel Modu (Lidar Duvar Takibi)

**Kod:** `lane_following` içinde `in_tunnel == True` → şerit yerine lidar:
`correction = -tunnel_offset * 0.03`, `±20` ile sınırlı, `ileri_geri=40` (sabit yavaş hız).
`tunnel_offset = sol - sag` (mm); pozitifse sağa, negatifse sola düzeltir.

**Neden burada?** Şerit takibinden **tamamen farklı bir kontrol kaynağına** (lidar) geçiş var.
Ayrı bir kapalı çevrim — tek başına olgunlaşması gerekir.

**Test (L1 → L2):**
1. `in_tunnel` doğru tetikleniyor mu? İki duvar arasına gir, `ros2 topic echo /lidar/in_tunnel`.
2. `tunnel_offset` işareti doğru mu? Aracı sola yanaştır → offset negatif → düzeltme sağa
   olmalı (ortala). (Kodda işaret bir kez düzeltilmiş — `sol - sag` — bunu sahada doğrula.)
3. Tünel boyunca ortada kalıyor mu? `0.03` kazancını ayarla: salınırsa düşür, duvara
   yanaşırsa artır.

**Başarı kriteri:** Tünel girişinde mod değişiyor, araç ortada ilerliyor, çıkışta şerit
takibine dönüyor.

### 6B — Park (8 Adımlı, Geri Vitesli)

**Kod:** `park_yasakiki` tabelası → `park_ileri_hizala` → `park_saga_gir` → `park_dur1` →
`park_geri_al` (**`vites=1` geri**) → `park_dur2` → `park_cikis_sol` → `park_cikis_ileri` →
`lane_following`. `park_geri_al` ve `park_saga_gir` lidar ile sol mesafe koruması (<150 mm)
kullanır.

**Neden EN SON?** Tek **geri vites** kullanan manevra, **8 adım**, lidar korumalı, hem ileri
hem geri geometri. En çok şey ters gidebilecek senaryo → en olgun aşamada test edilir.

**Test (L1 → L2, en yavaş hız, bol alan):**
1. Önce **kuru çalıştırma (L1):** tekerlek havada, her state geçişini terminalden izle
   (`PARK: park_ileri_hizala`, `park_saga_gir`, ... her biri loglu). Sıra doğru mu?
2. `vites=1`'in gerçekten geri hareket verdiğini doğrula (teensy/firmware vites mantığı).
3. L2'de boş park cebinde **adım adım**: her state arası dur, geometriyi gözle, eşikleri
   (`>= 30/20/15/20/50/25/30`) park cebine göre kalibre et.
4. Lidar koruması: `park_geri_al` sırasında sol duvar <150 mm olunca `park_dur2`'ye atlamalı.

**Başarı kriteri:** Cebe düzgün giriyor, geri alıyor, çıkıp şeride dönüyor — çarpma yok.

**Sık hata:** Geri vites firmware'de yanlış yorumlanırsa araç ileri gider → **mutlaka L1'de**
vites davranışını doğrula. Açık çevrim süreleri park cebi boyutuna çok hassas.

---

## FAZ 7 — Tam Görev Entegrasyonu

**Amaç:** Tüm modülleri birlikte, gerçek pistte, `base_speed=119` ile koştur.

**Çalıştır:** `ros2 launch otonom_arac otonom_arac_launch.py` (tüm node'lar).

**Test senaryosu:**
1. Şerit takibi + sırayla pist üstündeki tüm tabela/engel/tünel/park görevleri.
2. **State sıçraması var mı?** İki görev üst üste gelince (örn. tabela + engel) öncelik doğru
   mu? Kodda `engel_durumu==2` (DUR) her şeyin önünde; sonra `==1` (kaçınma); sonra tabelalar.
3. Her görevden sonra **`lane_following`'e temiz dönüş** — entegrasyonun en kritik testi.
4. Tam tur süresi, kaç müdahale (kill-switch) gerekti — yaz, her turda azalmalı.

**Başarı kriteri:** Tam pist turu **sıfır manuel müdahaleyle**, tüm görevler doğru sırada.

---

## Test Kayıt Şablonu (Her Test İçin Doldur)

> `ŞeritTakibi.md §9` zorunlu süreciyle uyumlu — kanıtsız "çalışıyor" yok.

```
Tarih/Saat:
Faz / Algoritma:
Katman (L1/L2/L3):
base_speed:
Değiştirilen parametre (tek değişken):   <ad> : <eski> -> <yeni>
Beklenen davranış:
Gözlenen davranış:
Kanıt (topic echo / terminal log satırı):
Sonuç (✓ / ✗):
Sonraki adım:
```

---

## Hızlı Karar Tablosu — "Şimdi Neyi Test Edeyim?"

| Durum | Sıradaki test |
|-------|---------------|
| Şerit takibi kararlı | FAZ 1 — algı doğrulama (lidar + YOLO) |
| Algı doğru, hareket yok | FAZ 2 — DUR davranışları (en güvenli) |
| Durma çalışıyor | FAZ 3 — sağ dön / girilmez |
| Sabit manevralar tamam | FAZ 4 — durak (mesafe tetikli) |
| Durak tamam | FAZ 5 — engel kaçınma (lidar korumalı) |
| Engel kaçınma tamam | FAZ 6 — tünel, sonra park (en zor) |
| Tüm modüller tek tek tamam | FAZ 7 — tam görev turu |

---

*Bu plan koddaki gerçek state/topic/parametre ve 10 Hz `control_loop` zamanlamalarına göre
hazırlanmıştır. Saha ölçümleriyle eşik değerleri (`state_counter`, mesafe, açı) güncellendikçe
bu dosyayı da güncelle.*
