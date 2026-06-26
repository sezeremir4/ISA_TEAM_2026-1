<!-- ============================================================= -->
<!--  ISA TEAM 2026 · OTONOM ARAÇ · ROS2 ANA KOD                   -->
<!-- ============================================================= -->

<div align="center">

# 🚗 ISA_TEAM_2026 — Otonom Araç Platformu

### ROS 2 tabanlı, gerçek araç üzerinde çalışan otonom sürüş sistemi
**Teknofest Robotaksi / Otonom Araç yarışması için geliştirildi**

ZED 2 kamera · 2D LiDAR · çift Arduino + Teensy · YOLO tabela tanıma · BEV şerit takibi

<br/>

![ROS2](https://img.shields.io/badge/ROS2-Humble-blueviolet?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-BEV%20Pipeline-5C3EE8?logo=opencv&logoColor=white)
![YOLO](https://img.shields.io/badge/YOLO-Ultralytics-00FFFF?logo=yolo&logoColor=black)
![Docker](https://img.shields.io/badge/Docker-Supported-2496ED?logo=docker&logoColor=white)
![Platform](https://img.shields.io/badge/Platform-Linux%20(Jetson%2FPC)-orange?logo=linux&logoColor=white)

</div>

---

## 📌 Bu Proje Nedir?

`ISA_TEAM_2026`, gerçek bir otonom araç için geliştirilmiş **uçtan uca sürüş yazılımıdır**.
Kameradan ve LiDAR'dan gelen veriyi işler, şeritte kalır, trafik tabelalarını tanır, engelden
kaçınır, durak / park / tünel gibi görevleri yürütür ve tüm bunları **Teensy + Arduino** gömülü
katmanına gerçek direksiyon/gaz komutu olarak gönderir.

Sistem **modüler ROS 2 node'larından** oluşur: her node tek bir işe odaklanır, birbirleriyle
yalnızca ROS topic'leri üzerinden konuşur. Bu sayede her modül **tek tek test edilip** sahada
canlı parametre ayarıyla (`ros2 param set`) ince ayar yapılabilir.

> 🧭 **Saha test planları:** Şerit takibi ince ayarı için [`ŞeritTakibi.md`](ŞeritTakibi.md),
> tüm algoritmaların test sırası için [`AlgoritmaTestSirasi.md`](AlgoritmaTestSirasi.md).

---

## ✨ Öne Çıkan Yetenekler

| | Yetenek | Açıklama |
|---|---|---|
| 🛣️ | **BEV Şerit Takibi** | ZED kamerası → kuş bakışı (Bird's-Eye-View) dönüşüm → sliding-window + 2. derece polyfit ile şerit eğrisi; açı/offset/heading üretir |
| 🎯 | **Tabela Tanıma** | YOLO (Ultralytics) ile dur, durak, girilmez, sağ, park yasağı tabelaları + mesafe tahmini |
| 🛑 | **Engel Algılama** | 2D LiDAR + DBSCAN kümeleme; durağan/hareketli engel ayrımı ve ön/sol/sağ mesafe |
| 🧠 | **Karar Mekanizması** | 10 Hz sonlu durum makinesi (state machine): şerit, engel kaçınma, tabela manevraları, tünel, park |
| 🎚️ | **Gelişmiş Direksiyon Kontrolü** | P + D (türev) + heading sönümleme, ölü bölge, rate-limit, canlı ayarlanabilir kazançlar |
| 🔌 | **Gömülü Haberleşme** | Teensy'ye 50 Hz seri komut + **failsafe** (ROS susarsa araç güvenli durur) |
| 🎮 | **Manuel / Otonom Geçiş** | RC kumanda (joystick) ile anında manuel moda geçiş — kill-switch güvenliği |
| 🖥️ | **GUI** | PyQt tabanlı canlı izleme arayüzü (kamera, BEV, state, sensör durumu) |

---

## 🧩 Sistem Mimarisi

Veri, üç katmandan akar: **Algı (Perception) → Karar (Control) → Hareket (Actuation)**.

```mermaid
flowchart LR
    subgraph SENSORS["🛰️ SENSÖRLER"]
        CAM["📷 camera_node<br/><i>ZED 2 + BEV warp</i>"]
        LIDAR["🛑 lidar_node<br/><i>DBSCAN</i>"]
        ENC["🧾 encoder_node<br/><i>Arduino · mesafe/hız</i>"]
        JOY["🎮 joystick_node<br/><i>RC kumanda</i>"]
    end

    subgraph PERCEPTION["🧠 ALGI"]
        LANE["🛣️ lane_detection_node"]
        OBJ["🎯 object_detection_node<br/><i>YOLO</i>"]
    end

    subgraph DECISION["🎛️ KARAR"]
        CTRL["⚙️ control_node<br/><i>State Machine + IMU</i>"]
    end

    subgraph ACT["🔌 HAREKET"]
        TEENSY["🚀 teensy_node<br/><i>50Hz seri + failsafe</i>"]
        HW["🏎️ Araç<br/>direksiyon · gaz · vites"]
    end

    CAM -->|/zed/bev_raw| LANE
    CAM -->|/zed/image_raw| OBJ
    LANE -->|/lane/angle · offset · heading| CTRL
    OBJ -->|/detection/objects · distance| CTRL
    LIDAR -->|/lidar/obstacle · distances · tunnel| CTRL
    ENC -->|/encoder/distance · speed| CTRL
    JOY -->|/joystick/*| TEENSY
    CTRL -->|/control/sag_sol · ileri_geri · vites| TEENSY
    TEENSY -->|CH1,CH3,CH7,CH10,PC_ACI| HW

    CAM -.->|/zed/preview| GUI["🖥️ gui_node"]
    CTRL -.->|/algorithm/current| GUI
```

---

## 🔧 Donanım Mimarisi

Sistem **üç gömülü kart** + **bir LiDAR** + **bir ZED 2 kamera** üzerine kuruludur. Kartlar
sabit `udev` sembolik linkleriyle adreslenir (port adı değişse de bağlantı bozulmaz):

```
              ┌────────────────────────── PC / Jetson (ROS 2) ──────────────────────────┐
              │                                                                          │
  📷 ZED 2 ───┤ camera_node ──► /zed/bev_raw, /zed/image_raw                             │
              │                                                                          │
  🛑 LiDAR ───┤ lidar_node  ──► /lidar/obstacle, /lidar/distances, /lidar/tunnel_offset  │
              │                                                                          │
  🔌 Arduino ─┤ encoder_node   (/dev/ttyUSB0 @115200)  ──► encoder mesafe + hız          │
  🔌 Arduino ─┤ control_node   (/dev/ttyUSB11 @9600)   ──► IMU açısı okuma               │
  🎮 Kumanda ─┤ joystick_node  (/dev/teensy_kumanda)   ──► manuel sürüş komutları        │
              │                                                                          │
              │ control_node ──► /control/* ──► teensy_node ──► 🚀 Teensy ──► ARAÇ        │
              └──────────────────────────────────────────────(/dev/teensy_ana @115200)──┘
```

### Teensy Haberleşme Protokolü (kritik)

Teensy'ye **50 Hz** ile, virgülle ayrılmış 5 kanallı CSV paketi gider:

```
CH1, CH3, CH7, CH10, PC_ACI\n
```

| Mod | CH1 (direksiyon) | CH3 (gaz) | CH7 (vites) | CH10 (otonom) | PC_ACI |
|-----|------------------|-----------|-------------|---------------|--------|
| **Manuel** | `0–255` (127=nötr) | gaz | vites | `0` | `0` |
| **Otonom** | `127` (kullanılmaz) | gaz | vites | `1` | `-32..+32` (direksiyon açısı) |

> 🛡️ **Failsafe:** ROS tarafından **500 ms** komut gelmezse `teensy_node` otomatik olarak
> `127,0,0,0,0\n` (nötr direksiyon, gaz=0, manuel) gönderir → araç güvenli şekilde durur.

---

## 🗺️ ROS 2 Topic Haritası

<details open>
<summary><b>🛰️ Sensörler (publish)</b></summary>

| Topic | Tip | Kaynak | Açıklama |
|-------|-----|--------|----------|
| `/zed/image_raw` | `Image` | `camera_node` | Ham kamera görüntüsü (önizleme + tabela) |
| `/zed/bev_raw` | `Image` | `camera_node` | Önceden warp edilmiş kuş bakışı (320×240) |
| `/zed/preview` | `Image` | `camera_node` | GUI önizleme |
| `/lidar/scan` | `LaserScan` | `lidar_node` | Ham LiDAR taraması |
| `/lidar/obstacle` | `Int32` | `lidar_node` | `0`=yok · `1`=durağan · `2`=hareketli/kritik |
| `/lidar/distances` | `Float32MultiArray` | `lidar_node` | `[ön, sol, sağ]` mesafe (mm) |
| `/lidar/in_tunnel` | `Bool` | `lidar_node` | Tünel modu tetiği |
| `/lidar/tunnel_offset` | `Float32` | `lidar_node` | Tünelde sol-sağ duvar farkı (mm) |
| `/encoder/distance` | `Int32` | `encoder_node` | Kat edilen mesafe (mm) |
| `/encoder/speed` | `Float32` | `encoder_node` | Anlık hız |
| `/imu/angle` | `Float32` | `control_node` | Arduino IMU açısı |

</details>

<details open>
<summary><b>🧠 Algı (publish)</b></summary>

| Topic | Tip | Kaynak | Açıklama |
|-------|-----|--------|----------|
| `/lane/angle` | `Float32` | `lane_detection_node` | Şerit açısı (direksiyon girdisi) |
| `/lane/offset` | `Float32` | `lane_detection_node` | Şerit merkezinden yanal sapma |
| `/lane/heading` | `Float32` | `lane_detection_node` | Şerit yön açısı (overshoot sönümleme) |
| `/lane/bev_image` | `Image` | `lane_detection_node` | İşlenmiş BEV görüntüsü (debug) |
| `/detection/objects` | `String` | `object_detection_node` | Tanınan tabela sınıfı |
| `/detection/distance` | `Float32` | `object_detection_node` | Tabela mesafesi (cm) |

</details>

<details>
<summary><b>🎛️ Kontrol & 🎮 Manuel (publish)</b></summary>

| Topic | Tip | Kaynak |
|-------|-----|--------|
| `/control/sag_sol` | `Int32` | `control_node` |
| `/control/ileri_geri` | `Int32` | `control_node` |
| `/control/vites` | `Int32` | `control_node` |
| `/algorithm/current` | `String` | `control_node` (aktif state — GUI için) |
| `/joystick/sag_sol` · `/ileri_geri` · `/vites` | `Int32` | `joystick_node` |
| `/joystick/manual_mode` | `Bool` | `joystick_node` |

</details>

---

## ⚙️ Karar Mekanizması (control_node State Machine)

`control_node` her **0.1 saniyede** (10 Hz) bir adım atar — **hiçbir state `sleep` kullanmaz**,
bu yüzden sistem her an tepki verebilir. Süreler `state_counter` ile sayılır
(`state_counter >= N` ⇒ **N × 0.1 saniye**).

```mermaid
stateDiagram-v2
    [*] --> lane_following
    lane_following --> DUR: engel==2 (hareketli)
    DUR --> lane_following: engel kalktı
    lane_following --> engel_kacin: engel==1 (durağan)
    engel_kacin --> lane_following: sol→sağ→ileri

    lane_following --> dur_bekle: 🛑 DUR tabelası
    lane_following --> durak: 🚏 durak tabelası
    lane_following --> girilmez: ⛔ girilmez tabelası
    lane_following --> sag_don: ➡️ sağ tabelası
    lane_following --> park: 🅿️ park yasağı tabelası
    lane_following --> tunnel: 🚇 LiDAR tünel algıladı

    dur_bekle --> lane_following
    durak --> lane_following
    girilmez --> lane_following
    sag_don --> lane_following
    park --> lane_following
    tunnel --> lane_following
```

**Öncelik sırası (en kritikten en az kritiğe):**
`hareketli engel (DUR)` → `durağan engel (kaçınma)` → `tabela manevraları` → `tünel` → `şerit takibi`

**Tabela onayı:** Bir tabela komutu, ancak aynı sınıf **5 ardışık karede** görülürse tetiklenir
(anlık yanlış pozitifleri eler).

### 🎚️ Direksiyon Kontrol Hattı (`_corrected_angle`)

Şerit açısı, doğrudan direksiyona verilmez — şu zincirden geçer:

```
yön düzeltme (sign) → merkez bias nötrle → ölü bölge → P kazanç
   → heading sönümleme → D (türev) sönümleme → mekanik bias → rate-limit → ±32 clamp
```

Tüm katsayılar **rebuild gerektirmeden** canlı ayarlanır:

```bash
ros2 param set /control_node steer_gain 0.60     # oransal kazanç
ros2 param set /control_node steer_kd 0.20       # türev (overshoot önler)
ros2 param set /control_node steer_max 15        # şerit takibinde maks kırış
ros2 param set /control_node base_speed 119      # sürüş hızı
```

> Şerit takibi ince ayar gerekçeleri ve saha gözlemleri için ➡️ [`ŞeritTakibi.md`](ŞeritTakibi.md).

---

## 📂 Proje Yapısı

```
ISA_TEAM_2026/
├── README.md                    ← bu dosya
├── ŞeritTakibi.md               ← şerit takibi ince ayar günlüğü & gerekçeler
├── AlgoritmaTestSirasi.md       ← algoritmaların saha test sırası (7 faz)
├── CLAUDE_WORKPLAN.md           ← kod inceleme / mimari notları
├── Dockerfile · docker-compose.yml
└── ros2_ws/
    └── src/otonom_arac/
        ├── otonom_arac/nodes/
        │   ├── sensors/      camera_node · lidar_node · encoder_node · joystick_node
        │   ├── perception/   lane_detection_node · object_detection_node
        │   ├── control/      control_node · teensy_node
        │   └── gui/          gui_node
        ├── otonom_arac/perf/ metrics.py   (FPS / callback ölçüm)
        ├── launch/           otonom_arac_launch.py
        ├── test/             flake8 · pep257 · copyright
        ├── setup.py · package.xml
        └── model/best.pt     (YOLO tabela modeli)
```

### Node'lara Hızlı Bakış

| Node | Görev | Önemli Detay |
|------|-------|--------------|
| `camera_node` | ZED 2 görüntüsü + BEV warp | `/zed/bev_raw` önceden warp edilir → şerit node'u hızlanır |
| `lidar_node` | Engel + tünel algılama | DBSCAN (`eps=200, min_samples=4`), 10 Hz |
| `encoder_node` | Mesafe + hız | Arduino'ya `"1000"` komutu, 115200 baud |
| `joystick_node` | Manuel sürüş | RC kumandadan seri okuma → `/joystick/*` |
| `lane_detection_node` | Şerit açı/offset/heading | BEV sliding-window + polyfit(2) + EMA filtre |
| `object_detection_node` | Tabela tanıma | YOLO `best.pt`, `conf=0.5`, `imgsz=640` |
| `control_node` | Karar + IMU okuma | 10 Hz state machine, canlı ayarlı direksiyon |
| `teensy_node` | Gömülü komut gönderme | 50 Hz CSV + 500 ms failsafe |
| `gui_node` | İzleme arayüzü | PyQt — kamera/BEV/state canlı |

---

## 🚀 Kurulum & Çalıştırma

### Gereksinimler
- **ROS 2 Humble**
- **Python 3.10+**
- ZED SDK (`pyzed`), OpenCV, `numpy<2`
- `ultralytics` (YOLO), `torch`/`torchvision`, `pyserial`
- `scikit-learn` (LiDAR DBSCAN için)

### 🐳 Docker ile (önerilen)

```bash
docker compose build
docker compose run --rm ros2

# konteyner içinde:
source /opt/ros/humble/setup.bash
cd /workspace/ros2_ws
colcon build
source install/setup.bash
```

> `docker-compose.yml` Teensy portunu (`/dev/ttyACM0`) ve `network_mode: host` ayarını içerir.
> Donanım portların farklıysa güncelle.

### 🖥️ Yerel Kurulum

```bash
pip install "numpy<2" pyserial ultralytics torch torchvision scikit-learn

cd ros2_ws
colcon build
source install/setup.bash
```

### ▶️ Çalıştırma

```bash
source ros2_ws/install/setup.bash

# Tüm sistem (tek komut):
ros2 launch otonom_arac otonom_arac_launch.py

# Veya tek tek node (test/geliştirme için):
ros2 run otonom_arac camera_node
ros2 run otonom_arac lidar_node
ros2 run otonom_arac lane_detection_node
ros2 run otonom_arac object_detection_node
ros2 run otonom_arac control_node
ros2 run otonom_arac teensy_node
ros2 run otonom_arac gui_node
```

**Port override örneği:**
```bash
ros2 run otonom_arac encoder_node --ros-args -p port:=/dev/ttyUSB1 -p baudrate:=115200
ros2 run otonom_arac teensy_node  --ros-args -p teensy_port:=/dev/teensy_ana -p teensy_baudrate:=115200
```

---

## 🧪 Test & İzleme

```bash
# Hangi state'teyiz?
ros2 topic echo /algorithm/current

# Araca giden komut
ros2 topic echo /control/sag_sol
ros2 topic echo /control/ileri_geri

# Algı girdileri
ros2 topic echo /lane/angle
ros2 topic echo /detection/objects
ros2 topic echo /lidar/obstacle      # 0=yok 1=durağan 2=hareketli

# Kod kalitesi testleri
cd ros2_ws && colcon test && colcon test-result --verbose
```

> 📋 **Sistematik saha testi:** Hangi algoritmayı hangi sırayla, nasıl test edeceğin
> [`AlgoritmaTestSirasi.md`](AlgoritmaTestSirasi.md) dosyasında 7 faz halinde anlatılır
> (algı doğrulama → durma → manevralar → engel kaçınma → park/tünel → tam görev).

---

## 🧯 Sorun Giderme

<details>
<summary><b>Port bulunamadı (<code>/dev/teensy_ana</code>, <code>/dev/ttyUSB0</code>...)</b></summary>

```bash
ls /dev/ttyACM* /dev/ttyUSB* /dev/teensy_* 2>/dev/null
sudo chmod 666 /dev/ttyACM0     # yetki sorunu varsa
```
`udev` sembolik linkleri (`teensy_ana`, `teensy_kumanda`, `encoder_arduino`) tanımlı değilse
node parametreleriyle gerçek portu ver.
</details>

<details>
<summary><b>Araç tepki vermiyor / aniden duruyor</b></summary>

`teensy_node` 500 ms ROS komutu gelmezse **failsafe** gönderir. `control_node` veya üst akış
node'larının çalıştığını ve `/control/*` topic'lerinin yayınlandığını doğrula.
</details>

<details>
<summary><b>YOLO / numpy hatası</b></summary>

`numpy<2` zorunlu: `pip install "numpy<2"`. Docker yolu daha stabildir (CPU torch + ultralytics
hazır gelir).
</details>

<details>
<summary><b>LiDAR engel algılamıyor</b></summary>

`scikit-learn` kurulu olmalı (DBSCAN). Yoksa log'da uyarı çıkar: `pip install scikit-learn`.
</details>

<details>
<summary><b>Direksiyon ters çekiyor</b></summary>

`ros2 param set /control_node steer_sign -1.0` ile yönü ters çevir. Detay: <code>ŞeritTakibi.md</code>.
</details>

---

## 🤝 Katkı & Lisans

- Geliştirme: node'ları modüler tut, her değişikliği `ros2 topic echo` kanıtıyla doğrula
  (bkz. `ŞeritTakibi.md §9` — projenin zorunlu doğrulama süreci).
- Lisans: `package.xml` içinde henüz tanımlı değil (**TODO**).

---

<div align="center">

**ISA TEAM 2026** · Otonom Araç Ekibi
🏁 Teknofest yolunda · ROS 2 ile gerçek araç üzerinde

</div>
