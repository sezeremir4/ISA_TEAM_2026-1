#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from std_msgs.msg import Float32, Float32MultiArray, String, Int32, Bool
from sensor_msgs.msg import LaserScan
import time

try:
    import serial
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False

class ControlNode(Node):
    def __init__(self):
        super().__init__('control_node')

        self.declare_parameter('arduino_port', '/dev/ttyUSB11')
        self.declare_parameter('arduino_baudrate', 9600)
        # Temel sürüş hızı: sahada --ros-args -p base_speed:=110 ile değiştirilebilir.
        # NOT: Bu değer CH3 alanı olarak Teensy'ye gider; fakat firmware otonom modda
        # (Ardadeneme3.ino) otonom() çağrısına hız geçirmediği için gerçek otonom hız
        # otonom.h'deki varsayılan (hiz=110) ile belirlenir. Tutarlılık için eşit tutuldu.
        self.declare_parameter('base_speed', 110)
        # ── DİREKSİYON AYAR PARAMETRELERİ (otonom şerit takibi) ──
        # Hepsi canlı ayarlanabilir: ros2 param set /control_node <param> <değer>
        # steer_sign:        Direksiyon ters bağlıysa -1 yap (araç şeritten kaçıyorsa).
        # steer_center_bias: Düz şeritte okunan sabit açıyı nötrler.
        # steer_deadzone:    Bu açının (derece) altını 0 say — sürekli ufak çekmeyi durdurur.
        # steer_gain:        Direksiyon kazancı; sert kırarsa düşür, yetersizse artır.
        # steer_rate:        Komut başına maks değişim (derece) — ani sıçrama/salınımı engeller.
        # steer_mech_bias:   Mekanik sürtünmeyi aşmak için deadzone çıkışına eklenen sabit.
        self.declare_parameter('steer_sign', 1.0)
        # center_bias: araba ortadayken ölçülen açıyı nötrle.
        # Ölçüm (2026-06-23, kamera yeniden ayar sonrası, şerit ortası, duraklı): ≈ +1.9°
        self.declare_parameter('steer_center_bias', 0.6)
        # deadzone=1.0: 2.5'ten düşürüldü — küçük açı düzeltmeleri artık filtreden geçiyor.
        # Matematiksel gerekçe: int(deadzone × gain) >= firmware DUMEN_DEADZONE(2) olmalı.
        # 1.0 × 1.50 = 1.5 → boundary'de 1; angle=2.8°'de int(0.9×1.5)=1 → firmware eşiğini
        # 2026-06-28: 2.5 → 1.0. gain=0.6 + deadzone=2.5 kombinasyonu firmware ±2 deadzone ile
        #   çakışıyordu: yazılım 0 ya da ±1 gönderiyordu, teker fiziksel olarak hiç oynamıyordu.
        self.declare_parameter('steer_deadzone', 1.0)
        # gain=1.50: 0.60'tan artırıldı — firmware deadzone (±2°) üzerinde etkili komut üretir.
        # Boundary: int(1.0×1.50)=1; angle=2.8°'de: (2.8-1.9)×1.5=1.35→1 (sınırda);
        # angle=4°'de: (4-1.9)×1.5=3.15→3 → firmware artık tepki veriyor.
        # steer_max=15 koruması sayesinde tam kırma riski yok.
        # 2026-06-28: 0.60 → 1.50. Küçük sapmaları teker hissedin beri anlamsız oluyordu.
        self.declare_parameter('steer_gain', 1.50)
        self.declare_parameter('steer_rate', 5.0)
        # mech_bias=0: sıçrama yok, saf proportional kontrol
        self.declare_parameter('steer_mech_bias', 0.0)
        # steer_kd: TÜREV (sönümleme) kazancı — AŞIM (overshoot) önler.
        # Araç şeride yaklaşırken hata hızla azalır; bu terim direksiyonu erken geri
        # çeker, böylece teker "tam kırıp şeridi geçme" davranışı yumuşar.
        # 0.0 = kapalı (saf P, eski davranış). Sahada: ros2 param set /control_node
        #   steer_kd 0.15  → aşım sürerse 0.25-0.4'e çıkar; titrerse düşür.
        self.declare_parameter('steer_kd', 0.20)
        # steer_max: ŞERİT TAKİBİNDE tekerin kırabileceği MUTLAK üst sınır (derece).
        # "Sol şeridi görünce tam sağa kırıp sağ şeridi kaçırma" sorununu kökten keser:
        # kazanç ne olursa olsun lane-following kırışı bu değeri AŞAMAZ → hep hafif kalır.
        # 32 = sınırsız (Teensy PC_ACI tavanı). Sahada: ros2 param set /control_node
        #   steer_max 15  → teker en fazla ~15° kırar, sonra ortalar.
        # NOT: kavşak/tabela dönüşleri (sag_don, girilmez_sol vb.) bu sınırdan etkilenmez,
        #      onlar ayrı state'lerde sabit değerle sürülür.
        # 2026-06-28: 32.0 → 15.0. Düz yolda ani "tam sol" kırış + teker mekanik
        #   limitten çıkma sorunu için lane-following tavanı düşürüldü (tam kilidin ~%30'u).
        self.declare_parameter('steer_max', 15.0)
        # steer_kh: YÖN (heading) sönümleme kazancı — ADIM 3.
        # Araba merkeze doğru dönerken heading pozitif → komuttan çıkarılınca
        # aşımı önceden keser (phase-lead). 0.0 = kapalı. Sahada: 0.15 ile başla.
        # ros2 param set /control_node steer_kh 0.15
        self.declare_parameter('steer_kh', 0.0)
        self.steer_sign        = float(self.get_parameter('steer_sign').value)
        self.steer_center_bias = float(self.get_parameter('steer_center_bias').value)
        self.steer_deadzone    = float(self.get_parameter('steer_deadzone').value)
        self.steer_gain        = float(self.get_parameter('steer_gain').value)
        self.steer_rate        = float(self.get_parameter('steer_rate').value)
        self.steer_mech_bias   = float(self.get_parameter('steer_mech_bias').value)
        self.steer_kd          = float(self.get_parameter('steer_kd').value)
        self.steer_max         = float(self.get_parameter('steer_max').value)
        self.steer_kh          = float(self.get_parameter('steer_kh').value)
        self._last_steer       = 0.0   # rate-limit için son gönderilen direksiyon
        self._last_err         = 0.0   # türev için son hata (bias düzeltilmiş, kazanç öncesi)
        self._last_err_time    = None  # türev için son zaman damgası
        # Parametreler canlı değişince (ros2 param set) anında uygula
        self.add_on_set_parameters_callback(self._on_param_change)

        arduino_port = self.get_parameter('arduino_port').value
        arduino_baudrate = self.get_parameter('arduino_baudrate').value
        self.base_speed = int(self.get_parameter('base_speed').value)

        self.lane_angle_sub = self.create_subscription(
            Float32, '/lane/angle', self.lane_angle_callback, 10)
        self.lane_offset_sub = self.create_subscription(
            Float32, '/lane/offset', self.lane_offset_callback, 10)
        # ADIM 3: yön (heading) sinyali — salınım sönümleme için
        self.lane_heading_sub = self.create_subscription(
            Float32, '/lane/heading', self.lane_heading_callback, 10)
        self.detection_sub = self.create_subscription(
            String, '/detection/objects', self.detection_callback, 10)
        self.detection_distance_sub = self.create_subscription(
            Float32, '/detection/distance', self.detection_distance_callback, 10)
        self.lidar_scan_sub = self.create_subscription(
            LaserScan, '/lidar/scan', self.lidar_callback, 10)
        # lidar_node'dan gelen hazır engel durumu (0/1/2)
        self.lidar_obstacle_sub = self.create_subscription(
            Int32, '/lidar/obstacle', self.lidar_obstacle_callback, 10)
        self.lidar_distances_sub = self.create_subscription(
            Float32MultiArray, '/lidar/distances', self.lidar_distances_callback, 10)
        self.tunnel_offset_sub = self.create_subscription(
            Float32, '/lidar/tunnel_offset', self.tunnel_offset_callback, 10)
        self.in_tunnel_sub = self.create_subscription(
            Bool, '/lidar/in_tunnel', self.in_tunnel_callback, 10)

        self.sag_sol_pub = self.create_publisher(Int32, '/control/sag_sol', 10)
        self.ileri_geri_pub = self.create_publisher(Int32, '/control/ileri_geri', 10)
        self.vites_pub = self.create_publisher(Int32, '/control/vites', 10)
        # GUI için mevcut state adını yayınla
        self.algorithm_pub = self.create_publisher(String, '/algorithm/current', 10)

        self.imu_pub = self.create_publisher(Float32, '/imu/angle', 10)
        self.imu_angle = 0.0

        self.current_angle = None
        self.current_offset = None
        self.current_heading = None   # ADIM 3: /lane/heading
        self.current_tabela = None
        self.tabela_distance = 0.0
        self.engel_durumu = 0
        self._obstacle_topic_aktif = False  # /lidar/obstacle geldi mi?

        self.tabela_gecmisi = []
        self.yeni_tab = None
        self.durakPixel = 0

        self.lidar_sol_mesafe = 9999.0
        self.lidar_sag_mesafe = 9999.0
        self.lidar_on_mesafe = 9999.0  # FIX BUG-2
        self.tunnel_offset = 0.0
        self.in_tunnel = False

        self.solRedCount = 0
        self.sagRedCount = 0

        self.state = 'lane_following'
        self.state_counter = 0

        self._hareketli_engel_count = 0
        self._logged_hareketli_engel = False
        self._last_logged_durak_pixel = -1
        self._durak_log_count = 0

        # TERMINAL: veri zaman takibi (timeout tespiti için)
        self._imu_last_time      = 0.0
        self._lane_last_time     = 0.0
        self._detection_last_time= 0.0
        self._lidar_last_time    = 0.0
        self._state_start_time   = time.time()

        self.arduino = None
        if SERIAL_AVAILABLE:
            try:
                self.arduino = serial.Serial(arduino_port, arduino_baudrate, timeout=0.01)
                self.get_logger().info(f'Arduino bağlandı: {arduino_port} @ {arduino_baudrate}')
            except Exception as e:
                self.get_logger().warn(f'Arduino bağlantı hatası ({arduino_port}): {e}')
                self.get_logger().warn('Control node Arduino olmadan devam ediyor')
        else:
            self.get_logger().error('pyserial bulunamadı, arduino bağlantısı kurulamıyor')

        self.control_timer = self.create_timer(0.1, self.control_loop)
        # LOG DÜZENLEME: 1s ve 5s periyodik timer kaldırıldı

        # IMU timer kendi thread'inde çalışır — serial readline() control_loop'u bloklamamaz
        self._imu_cb_group = MutuallyExclusiveCallbackGroup()
        self.imu_timer = self.create_timer(0.02, self.imu_okuma,
                                           callback_group=self._imu_cb_group)

        self.get_logger().info('Control node başlatıldı')
        # LOG DÜZENLEME: startup bağlantı durumu
        if self.arduino:
            print(f'[CONTROL] Arduino: BAĞLI {arduino_port}', flush=True)
        else:
            print(f'[CONTROL] Arduino: BAĞLANAMADI {arduino_port}', flush=True)
        print(f'[CONTROL] Direksiyon ayarı: sign={self.steer_sign} '
              f'bias={self.steer_center_bias} deadzone={self.steer_deadzone} '
              f'gain={self.steer_gain} rate={self.steer_rate}', flush=True)
        # IMU 10s log için takip
        self._imu_aktif_logged = False
        self._imu_last_log_time = 0.0
        self._imu_kesilen_logged = False
        # Engel değişim takibi
        self._engel_prev = 0
        # Debounce: 3 kez üst üste aynı değer gelince log bas
        self._engel_candidate = 0
        self._engel_candidate_count = 0

    def imu_okuma(self):
        """Arduino'dan IMU açısını oku ve /imu/angle topic'ine yayınla"""
        if self.arduino is None:
            return
        try:
            # Maksimum 5 satır oku — sonsuz döngü riski önlenir
            for _ in range(5):
                if self.arduino.in_waiting == 0:
                    break
                line = self.arduino.readline().decode(errors='ignore').strip()
                if line:
                    try:
                        self.imu_angle = float(line)
                        # TERMINAL: IMU zaman güncelle
                        self._imu_last_time = time.time()
                        # LOG DÜZENLEME: ilk kez ve her 10s'de bir IMU aktif logu
                        _now = time.time()
                        if not self._imu_aktif_logged or (_now - self._imu_last_log_time) >= 10.0:
                            print(f'[CONTROL] IMU aktif: {self.imu_angle:.1f}°', flush=True)
                            self._imu_aktif_logged = True
                            self._imu_last_log_time = _now
                            self._imu_kesilen_logged = False
                        imu_msg = Float32()
                        imu_msg.data = self.imu_angle
                        self.imu_pub.publish(imu_msg)
                    except ValueError:
                        pass
        except Exception as e:
            self.get_logger().warning(f'IMU okuma hatası: {e}')
        # LOG DÜZENLEME: IMU 5s kesilirse uyar
        _now2 = time.time()
        if self._imu_aktif_logged and self._imu_last_time > 0 and \
                (_now2 - self._imu_last_time) > 5.0 and not self._imu_kesilen_logged:
            print('[CONTROL] ⚠ IMU VERİSİ KESİLDİ', flush=True)
            self._imu_kesilen_logged = True

    def lane_angle_callback(self, msg):
        self.current_angle = float(msg.data)
        # TERMINAL: lane zaman güncelle
        self._lane_last_time = time.time()

    def lane_offset_callback(self, msg):
        self.current_offset = msg.data

    def lane_heading_callback(self, msg):
        self.current_heading = float(msg.data)

    def detection_callback(self, msg):
        self.current_tabela = msg.data if msg.data != "None" else None
        # TERMINAL: detection zaman güncelle
        self._detection_last_time = time.time()
        if self.current_tabela is not None:
            self.tabela_gecmisi.append(self.current_tabela)
            if len(self.tabela_gecmisi) > 5:
                self.tabela_gecmisi.pop(0)
        if (len(self.tabela_gecmisi) == 5 and
            all(x is not None and x == self.tabela_gecmisi[0] for x in self.tabela_gecmisi)):
            if self.yeni_tab != self.tabela_gecmisi[0]:
                self.yeni_tab = self.tabela_gecmisi[0]
                self.get_logger().info(f'{self.yeni_tab} komutu başlatılıyor (5 kez algılandı)')

    def detection_distance_callback(self, msg):
        self.tabela_distance = msg.data
        if self.current_tabela == "durak":
            self.durakPixel = int(1000.0 / max(self.tabela_distance, 0.5))

    def lidar_distances_callback(self, msg):
        if len(msg.data) >= 4:
            self.lidar_on_mesafe  = msg.data[0]  # FIX BUG-2
            self.lidar_sol_mesafe = msg.data[1]
            self.lidar_sag_mesafe = msg.data[2]

    def tunnel_offset_callback(self, msg):
        self.tunnel_offset = msg.data

    def in_tunnel_callback(self, msg):
        self.in_tunnel = msg.data

    def lidar_obstacle_callback(self, msg):
        """lidar_node'dan gelen hazir engel durumu: 0=yok, 1=durugan, 2=hareketli/kritik"""
        self._obstacle_topic_aktif = True
        yeni = msg.data
        # DEBOUNCE: aynı değer 3 kez üst üste gelirse log bas (titreşen LiDAR koruması)
        if yeni == self._engel_candidate:
            self._engel_candidate_count += 1
        else:
            self._engel_candidate = yeni
            self._engel_candidate_count = 1
        if self._engel_candidate_count == 3 and yeni != self._engel_prev:
            engel_map = {0: 'yok', 1: 'durağan', 2: 'hareketli'}
            if yeni == 0:
                print('[CONTROL] ✓ Engel kalkı', flush=True)
            else:
                print(f'[CONTROL] ⚠ ENGEL: {engel_map.get(yeni, str(yeni))}', flush=True)
            self._engel_prev = yeni
        self.engel_durumu = yeni
        # TERMINAL: lidar zaman güncelle
        self._lidar_last_time = time.time()

    def lidar_callback(self, msg):
        """Yedek: lidar_node /lidar/obstacle yayinlamazsa ham scan'den hesapla."""
        if self._obstacle_topic_aktif:
            return  # lidar_node zaten DBSCAN sonucunu gönderiyor, ham hesaba gerek yok
        ranges = msg.ranges
        if len(ranges) == 0:
            return
        front_indices = list(range(len(ranges) // 2 - 15, len(ranges) // 2 + 15))
        front_ranges = [ranges[i] for i in front_indices if 0 <= i < len(ranges)]
        min_distance = min([r for r in front_ranges if r > 0.0], default=10.0)
        if min_distance < 0.3:
            self.engel_durumu = 2
        elif min_distance < 0.5:
            self.engel_durumu = 1
        else:
            self.engel_durumu = 0

    def send_control_command(self, sag_sol, ileri_geri=50, vites=0):
        sag_sol_msg = Int32()
        sag_sol_msg.data = int(sag_sol)
        self.sag_sol_pub.publish(sag_sol_msg)

        ileri_geri_msg = Int32()
        ileri_geri_msg.data = int(ileri_geri)
        self.ileri_geri_pub.publish(ileri_geri_msg)

        vites_msg = Int32()
        vites_msg.data = int(vites)
        self.vites_pub.publish(vites_msg)

        # NOT: Teensy'ye doğrudan serial yazma KALDIRILDI.
        # Komutlar ROS topic'leri üzerinden teensy_node'a iletilir,
        # teensy_node doğru "CH1,CH3,CH7,CH10,PC_ACI\n" formatında gönderir.
        # self.arduino (ttyUSB11) yalnızca IMU okumak için kullanılır (imu_okuma).

    def _on_param_change(self, params):
        """ros2 param set ile canlı ayar — rebuild gerekmeden sahada tuning."""
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'steer_sign':        self.steer_sign = float(p.value)
            elif p.name == 'steer_center_bias': self.steer_center_bias = float(p.value)
            elif p.name == 'steer_deadzone':  self.steer_deadzone = float(p.value)
            elif p.name == 'steer_gain':      self.steer_gain = float(p.value)
            elif p.name == 'steer_rate':      self.steer_rate = float(p.value)
            elif p.name == 'steer_mech_bias': self.steer_mech_bias = float(p.value)
            elif p.name == 'steer_kd':        self.steer_kd = float(p.value)
            elif p.name == 'steer_max':       self.steer_max = float(p.value)
            elif p.name == 'steer_kh':        self.steer_kh = float(p.value)
            elif p.name == 'base_speed':      self.base_speed = int(p.value)
        print(f'[CONTROL] Direksiyon ayarı güncellendi: sign={self.steer_sign} '
              f'bias={self.steer_center_bias} deadzone={self.steer_deadzone} '
              f'gain={self.steer_gain} rate={self.steer_rate} mech={self.steer_mech_bias} '
              f'kd={self.steer_kd} max={self.steer_max} kh={self.steer_kh}', flush=True)
        return SetParametersResult(successful=True)

    def _corrected_angle(self):
        """Şerit açısını direksiyon komutuna çevirir. None dönebilir.
        Sıra: yön(sign) → merkez bias nötrle → ölü bölge → P kazanç + D sönümleme
              → mekanik bias → rate-limit → -32..+32 clamp.
        Tüm katsayılar canlı ayarlanabilir (ros2 param set /control_node ...).

        AŞIM (overshoot) NOTU: kontrol yalnızca aracın o anki şeride uzaklığına (hata)
        tepki verir; öngörüsü yoktur. steer_kd türev terimi, hata hızla azalırken
        direksiyonu erken geri çekerek "tam kırıp şeridi geçme" davranışını yumuşatır.
        """
        if self.current_angle is None:
            return None
        # 1) Yön düzeltme (direksiyon ters bağlıysa steer_sign=-1)
        angle = self.current_angle * self.steer_sign
        # 2) Merkez sapması: düz şeritte okunan sabit açıyı nötrle
        angle -= self.steer_center_bias
        # 3) Ölü bölge: küçük açıyı yok say — sürekli ufak çekme/salınım durur
        if abs(angle) < self.steer_deadzone:
            self._last_steer = 0.0
            self._last_err = 0.0
            self._last_err_time = None   # deadzone'dan çıkışta türev sıçramasını önle
            return 0
        # err = bias düzeltilmiş ham hata (derece, kazanç öncesi) — P ve D için ortak girdi
        err = angle
        # 4) P (oransal) kazanç
        out = err * self.steer_gain
        # 4c) ADIM 3 — Heading sönümleme: araba merkeze dönerken heading pozitif oluyor;
        # bu terimi çıkarmak komutu erken düşürüp aşımı (overshoot) önler.
        # steer_kh=0 ise (varsayılan) etki yok; ros2 param set ile canlı açılır.
        if self.steer_kh != 0.0 and self.current_heading is not None:
            out -= self.steer_kh * self.current_heading
        # 4b) D (türev) sönümleme: hata değişim hızına göre erken fren → aşımı azaltır
        now = time.time()
        if self.steer_kd != 0.0 and self._last_err_time is not None:
            dt = now - self._last_err_time
            if dt > 1e-3:
                d_err = (err - self._last_err) / dt   # derece/sn
                out += self.steer_kd * d_err
        self._last_err = err
        self._last_err_time = now
        # 5) Mekanik sürtünme biası — deadzone'dan çıkınca yeterli tork için
        if out < 0:
            out -= self.steer_mech_bias
        elif out > 0:
            out += self.steer_mech_bias
        # 6) Rate-limit: komut başına maks değişim — ani sıçrama/salınımı engeller
        lo = self._last_steer - self.steer_rate
        hi = self._last_steer + self.steer_rate
        out = max(lo, min(hi, out))
        # 7) Üst sınır: steer_max (şerit takibinde "tam kırma" yasağı) + Teensy PC_ACI tavanı
        limit = min(32.0, self.steer_max)
        out = max(-limit, min(limit, out))
        self._last_steer = out
        return int(out)

    def gecis(self, yeni_state):
        """State gecisi - sayaci sifirla ve GUI'ye yayinla"""
        self.get_logger().info(f'State: {self.state} -> {yeni_state}')
        self.state = yeni_state
        self.state_counter = 0
        # TERMINAL: state süresi takibi
        self._state_start_time = time.time()
        alg_msg = String()
        alg_msg.data = yeni_state
        self.algorithm_pub.publish(alg_msg)

    def control_loop(self):
        """Her 0.1 saniyede bir çalışır - sadece 1 adım yapar, ASLA uyumaz"""

        self.state_counter += 1

        # Güvenlik: 1 saniyedir lane/angle gelmiyorsa açıyı sıfırla
        if self._lane_last_time > 0 and (time.time() - self._lane_last_time) > 1.0:
            if self.current_angle is not None:
                print('[CONTROL] ⚠ Lane angle zaman aşımı — açı sıfırlandı', flush=True)
            self.current_angle = None
            # D-term zaman damgasını sıfırla: veri döndüğünde stale dt ile spike önlenir
            self._last_err_time = None

        if self.state == 'lane_following':
            if self.engel_durumu == 2:
                # Log azaltma: İlk kez logla, bitince kaç kez tekrar ettiğini göster
                if not self._logged_hareketli_engel:
                    self.get_logger().info('Hareketli engel - DUR!')
                    self._logged_hareketli_engel = True
                self._hareketli_engel_count += 1
                self.send_control_command(0, ileri_geri=0, vites=0)
                return
            else:
                # Engel kalktı, kaç kez tekrar ettiğini logla
                if hasattr(self, '_logged_hareketli_engel') and self._logged_hareketli_engel:
                    if self._hareketli_engel_count > 1:
                        self.get_logger().info(f'Hareketli engel bitti ({self._hareketli_engel_count}x döngü)')
                    self._logged_hareketli_engel = False
                    self._hareketli_engel_count = 0
            if self.engel_durumu == 1:
                self.get_logger().info('Sabit engel - kaçınma başlıyor')
                self.gecis('engel_kacin_sol')
                return
            # FIX BUG-1: tabela/tünel/açı mantığı buraya taşındı (ikinci lane_following bloğu kaldırıldı)
            if self.yeni_tab == "durak":
                self.gecis('durak_yaklas')
            elif self.yeni_tab == "dur":
                self.get_logger().info('DUR tabelası - 8 saniye duruyorum')
                self.gecis('dur_bekle')
            elif self.yeni_tab == "girilmez" :
                self.get_logger().info('GİRİLMEZ - Sola dönüyorum')
                self.gecis('girilmez_sol')
            elif self.yeni_tab == "sag":
                self.get_logger().info('SAĞ tabelası - Sağa dönüyorum')
                self.gecis('sag_don')
            elif self.yeni_tab == "park_yasakiki":
                self.get_logger().info('PARK görevi başlıyor')
                self.gecis('park_ileri_hizala')
            else:
                if self.in_tunnel:
                    # Tünel modu: LiDAR ile duvar takibi
                    correction = -self.tunnel_offset * 0.03
                    correction = max(-20, min(20, int(correction)))
                    self.send_control_command(correction, ileri_geri=40, vites=0)
                    self.get_logger().debug(f'Tünel modu: offset={self.tunnel_offset:.0f}mm, düzeltme={correction}')
                elif self.current_angle is not None:
                    self.send_control_command(self._corrected_angle(), ileri_geri=self.base_speed, vites=0)
                else:
                    # Şerit verisi yok: stale komutu sıfırla, araç düz gitsin
                    self.send_control_command(0, ileri_geri=self.base_speed, vites=0)
                    self.get_logger().debug('Aci verisi yok — sag_sol=0 gonderildi')
            return  # FIX BUG-1: explicit return, elif chain'e düşmemek için


        if self.state == 'engel_kacin_sol':
            if self.lidar_sol_mesafe < 100:  # FIX BUG-2: sol duvar koruması
                self.send_control_command(0, 0, 0)
                self.gecis('engel_kacin_sag')
            else:
                self.send_control_command(-30, ileri_geri=50, vites=0)
                if self.state_counter >= 30:
                    self.gecis('engel_kacin_sag')

        elif self.state == 'engel_kacin_sag':
            if self.lidar_sag_mesafe < 100:  # FIX BUG-2: sağ duvar koruması
                self.send_control_command(0, 0, 0)
                self.gecis('engel_kacin_ileri')
            else:
                self.send_control_command(30, ileri_geri=50, vites=0)
                if self.state_counter >= 30:
                    self.gecis('engel_kacin_ileri')

        elif self.state == 'engel_kacin_ileri':
            if self.lidar_on_mesafe < 200:  # FIX BUG-2: ön engel koruması
                self.send_control_command(0, 0, 0)
                self.engel_durumu = 0
                self.yeni_tab = None
                self.tabela_gecmisi.clear()
                self.gecis('lane_following')
            else:
                self.send_control_command(25, ileri_geri=50, vites=0)
                if self.state_counter >= 67:
                    self.engel_durumu = 0
                    self.yeni_tab = None
                    self.tabela_gecmisi.clear()
                    self.gecis('lane_following')

        elif self.state == 'durak_yaklas':
            if self.durakPixel >= 1200:
                # Durak bekleme bitti, özet log
                if hasattr(self, '_durak_log_count') and self._durak_log_count > 0:
                    self.get_logger().info(f'Durak yaklaşma tamamlandı ({self._durak_log_count} güncelleme)')
                    self._durak_log_count = 0
                self.gecis('durak_sag')
            else:
                if self.current_angle is not None:
                    self.send_control_command(self._corrected_angle(), ileri_geri=self.base_speed, vites=0)
                # Log azaltma: Sadece önemli değişimlerde log, sonunda özet
                if abs(self.durakPixel - self._last_logged_durak_pixel) > 100:  # 100 piksel fark varsa log
                    self.get_logger().info(f'Durak bekleniyor: {self.durakPixel}')
                    self._last_logged_durak_pixel = self.durakPixel
                    self._durak_log_count += 1

        elif self.state == 'durak_sag':
            self.send_control_command(20, ileri_geri=50, vites=0)
            if self.state_counter >= 44:  
                self.gecis('durak_serit')

        elif self.state == 'durak_serit':
            if self.current_angle is not None:
                self.send_control_command(self._corrected_angle(), ileri_geri=self.base_speed, vites=0)
            if self.state_counter >= 40:   
                self.gecis('durak_dur')

        elif self.state == 'durak_dur':
            self.send_control_command(0, ileri_geri=0, vites=0)
            if self.state_counter >= 300:   
                self.gecis('durak_sol')

        elif self.state == 'durak_sol':
            self.send_control_command(-23, ileri_geri=50, vites=0)
            if self.state_counter >= 46:   
                self.yeni_tab = None
                self.tabela_gecmisi.clear()
                self.gecis('lane_following')

        elif self.state == 'dur_bekle':
            self.send_control_command(0, ileri_geri=0, vites=0)
            if self.state_counter >= 80:   
                self.yeni_tab = None
                self.tabela_gecmisi.clear()
                self.gecis('lane_following')

        elif self.state == 'girilmez_sol':
            self.send_control_command(-20, ileri_geri=50, vites=0)
            if self.state_counter >= 50:   
                self.gecis('girilmez_serit')

        elif self.state == 'girilmez_serit':
            if self.current_angle is not None:
                self.send_control_command(self._corrected_angle(), ileri_geri=self.base_speed, vites=0)
            if self.state_counter >= 40:   
                self.yeni_tab = None
                self.tabela_gecmisi.clear()
                self.gecis('lane_following')

        elif self.state == 'sag_don':
            self.send_control_command(20, ileri_geri=50, vites=0)
            if self.state_counter >= 50:   
                self.gecis('sag_serit')

        elif self.state == 'sag_serit':
            if self.current_angle is not None:
                self.send_control_command(self._corrected_angle(), ileri_geri=self.base_speed, vites=0)
            if self.state_counter >= 40:   
                self.yeni_tab = None
                self.tabela_gecmisi.clear()
                self.gecis('lane_following')

        elif self.state == 'park_ileri_hizala':
            self.get_logger().info('PARK: park_ileri_hizala') if self.state_counter == 1 else None
            self.send_control_command(0, ileri_geri=30, vites=0)
            if self.state_counter >= 30:
                self.gecis('park_saga_gir')

        elif self.state == 'park_saga_gir':
            self.get_logger().info('PARK: park_saga_gir') if self.state_counter == 1 else None
            self.send_control_command(25, ileri_geri=30, vites=0)
            if self.state_counter >= 20:
                self.gecis('park_dur1')

        elif self.state == 'park_dur1':
            self.get_logger().info('PARK: park_dur1') if self.state_counter == 1 else None
            self.send_control_command(0, ileri_geri=0, vites=0)
            if self.state_counter >= 15:
                self.gecis('park_geri_al')

        elif self.state == 'park_geri_al':
            self.get_logger().info('PARK: park_geri_al') if self.state_counter == 1 else None
            if self.lidar_sol_mesafe < 150:
                self.get_logger().info('PARK: park_geri_al → engel koruması (sol < 150mm)')
                self.gecis('park_dur2')
            else:
                self.send_control_command(-15, ileri_geri=0, vites=1)
                if self.state_counter >= 20:
                    self.gecis('park_dur2')

        elif self.state == 'park_dur2':
            self.get_logger().info('PARK: park_dur2') if self.state_counter == 1 else None
            self.send_control_command(0, ileri_geri=0, vites=0)
            if self.state_counter >= 50:
                self.gecis('park_cikis_sol')

        elif self.state == 'park_cikis_sol':
            self.get_logger().info('PARK: park_cikis_sol') if self.state_counter == 1 else None
            self.send_control_command(-20, ileri_geri=40, vites=0)
            if self.state_counter >= 25:
                self.gecis('park_cikis_ileri')

        elif self.state == 'park_cikis_ileri':
            self.get_logger().info('PARK: park_cikis_ileri') if self.state_counter == 1 else None
            if self.current_angle is not None:
                self.send_control_command(self._corrected_angle(), ileri_geri=self.base_speed, vites=0)
            if self.state_counter >= 30:
                self.yeni_tab = None
                self.tabela_gecmisi.clear()
                self.gecis('lane_following')

        elif self.state == 'park_bekle':
            if self.current_tabela == "sol_yasak" or self.state_counter >= 100:
                self.yeni_tab = None
                self.tabela_gecmisi.clear()
                self.gecis('lane_following')
            else:
                self.send_control_command(0, ileri_geri=0, vites=0)


    def destroy_node(self):
        if self.arduino:
            self.arduino.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass

if __name__ == '__main__':
    main()