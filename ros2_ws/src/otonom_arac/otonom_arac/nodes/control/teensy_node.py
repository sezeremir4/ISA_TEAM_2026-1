#!/usr/bin/env python3
import time
import threading
try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Int32, Bool
    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False

try:
    import serial
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False

# Haberleşme Protokolü (Serial, 9600 baud):
#   PC → Teensy: "CH1,CH3,CH7,CH10,PC_ACI\n"
#   Manuel mod : CH1=sag_sol(0-255,127=nötr), CH3=ileri_geri, CH7=vites, CH10=0, PC_ACI=0
#   Otonom mod : CH1=127(nötr,kullanılmıyor), CH3=ileri_geri, CH7=vites, CH10=1, PC_ACI=sag_sol(-32..+32)
#
# FIX BUG-01/02: Haberleşme kesintisinde Teensy'nin serial_modul timeout'u devreye girer (200ms).
#   Ancak ROS2 tarafında da güvenlik katmanı var: 500ms boyunca control_node'dan mesaj
#   gelmezse güvenli stop komutu gönderilir.

COMM_TIMEOUT_MS = 500   # ROS mesaj zaman aşımı (ms)
SEND_RATE_HZ    = 50    # Gönderim hızı

# Failsafe paket: CH1=127(nötr), CH3=0(dur), CH7=0, CH10=0(manuel), PC_ACI=0
FAILSAFE_COMMAND = "127,0,0,0,0\n"

if ROS2_AVAILABLE:
    class TeensyNode(Node):
        def __init__(self):
            super().__init__('teensy_node')

            self.declare_parameter('teensy_port',     '/dev/teensy_ana')
            self.declare_parameter('teensy_baudrate', 9600)
            teensy_port     = self.get_parameter('teensy_port').value
            teensy_baudrate = self.get_parameter('teensy_baudrate').value

            try:
                # write_timeout=0.2: Kapanışta (Ctrl+C) Teensy buffer'ı dolu olsa bile
                # write() sonsuza kadar bloklamasın — aksi halde destroy_node 5sn takılıp
                # launch'ın SIGTERM ile zorla öldürmesine yol açıyordu.
                self.teensy = serial.Serial(teensy_port, teensy_baudrate,
                                            timeout=0.015, write_timeout=0.2)
                self.get_logger().info(f'Teensy bağlandı: {teensy_port} @ {teensy_baudrate}')
                print(f'[TEENSY] Bağlandı: {teensy_port} @ {teensy_baudrate} baud | {SEND_RATE_HZ}Hz',
                      flush=True)
            except Exception as e:
                self.get_logger().error(f'Teensy bağlanamadı: {e}')
                print(f'[TEENSY] ✗ Bağlantı kurulamadı: {teensy_port} — {e}', flush=True)
                raise

            # --- Durum değişkenleri ---
            # Manuel mod
            self.joystick_ileri_geri = 0
            self.joystick_sag_sol    = 127   # Nötr (0-255)
            self.joystick_vites      = 0

            # Otonom mod
            self.control_ileri_geri = 50
            self.control_sag_sol    = 0      # Derece (-32..+32)
            self.control_vites      = 0

            self.manual_mode = True
            self.pc_aci      = 0
            self._last_command       = ''
            self._same_command_count = 0

            # --- Zaman aşımı takibi ---
            # Son ROS mesajı ne zaman geldi?
            self._last_msg_time = time.time()
            self._comm_lost     = False

            # --- Subscriber'lar ---
            self.joystick_ileri_geri_sub = self.create_subscription(
                Int32, '/joystick/ileri_geri', self.joystick_ileri_geri_callback, 10)
            self.joystick_sag_sol_sub = self.create_subscription(
                Int32, '/joystick/sag_sol', self.joystick_sag_sol_callback, 10)
            self.joystick_vites_sub = self.create_subscription(
                Int32, '/joystick/vites', self.joystick_vites_callback, 10)
            self.manual_mode_sub = self.create_subscription(
                Bool, '/joystick/manual_mode', self.manual_mode_callback, 10)

            self.control_ileri_geri_sub = self.create_subscription(
                Int32, '/control/ileri_geri', self.control_ileri_geri_callback, 10)
            self.control_sag_sol_sub = self.create_subscription(
                Int32, '/control/sag_sol', self.control_sag_sol_callback, 10)
            self.control_vites_sub = self.create_subscription(
                Int32, '/control/vites', self.control_vites_callback, 10)

            # --- Timer ---
            self.timer    = self.create_timer(1.0 / SEND_RATE_HZ, self.send_to_teensy)
            self._cmd_count = 0

            # --- Sürekli drain thread ---
            # ANA Teensy çıktısını (0,10 vb.) sürekli boşaltır; yoksa PC receive buffer
            # dolup USB flow control devreye girer → Teensy loop yavaşlar → dataAl() çağrılmaz
            # → Teensy receive buffer dolar → write timeout.
            self._running = True
            self._drain_thread = threading.Thread(target=self._drain_reader, daemon=True)
            self._drain_thread.start()

            self.get_logger().info(f'Teensy node başlatıldı - {SEND_RATE_HZ}Hz')

        # --- Joystick callback'leri ---
        def _touch_msg_time(self):
            """Her gelen ROS mesajında timeout sayacını sıfırla."""
            self._last_msg_time = time.time()
            self._comm_lost     = False

        def joystick_ileri_geri_callback(self, msg):
            self._touch_msg_time()
            self.joystick_ileri_geri = msg.data

        def joystick_sag_sol_callback(self, msg):
            self._touch_msg_time()
            # FIX BUG-01: Joystick mesajları 0-255 aralığında gelmeli (127=nötr).
            # Gelen değer 0-255 dışındaysa nötre zorla (sola dönme önlenir).
            val = int(msg.data)
            self.joystick_sag_sol = max(0, min(255, val)) if 0 <= val <= 255 else 127

        def joystick_vites_callback(self, msg):
            self._touch_msg_time()
            self.joystick_vites = msg.data

        def manual_mode_callback(self, msg):
            self._touch_msg_time()
            old_mode   = self.manual_mode
            self.manual_mode = msg.data
            if old_mode != self.manual_mode:
                mode_str = 'MANUEL' if self.manual_mode else 'OTONOM'
                self.get_logger().info(f'Mod değişti: {mode_str}')

        # --- Control (otonom) callback'leri ---
        def control_ileri_geri_callback(self, msg):
            self._touch_msg_time()
            self.control_ileri_geri = msg.data

        def control_sag_sol_callback(self, msg):
            self._touch_msg_time()
            # FIX PROTOKOL: Otonom modda sag_sol -32..+32 derece cinsinden gelir.
            # Bu değer PC_ACI alanına yazılacak (Teensy'nin otonom() fonksiyonu bunu okur).
            self.control_sag_sol = int(msg.data)

        def control_vites_callback(self, msg):
            self._touch_msg_time()
            self.control_vites = msg.data

        def _drain_reader(self):
            """PC receive buffer'ını sürekli boşalt (~500Hz). Daemon thread."""
            while self._running:
                try:
                    if self.teensy and self.teensy.is_open:
                        n = self.teensy.in_waiting
                        if n > 0:
                            self.teensy.read(n)
                except Exception:
                    pass
                time.sleep(0.002)

        # --- Ana gönderim döngüsü ---
        def send_to_teensy(self):
            if not self.teensy:
                return

            # --- ROS mesaj zaman aşımı kontrolü ---
            elapsed_ms = (time.time() - self._last_msg_time) * 1000
            if elapsed_ms > COMM_TIMEOUT_MS:
                if not self._comm_lost:
                    self._comm_lost = True
                    self.get_logger().warn(
                        f'[TEENSY] ROS mesajı {elapsed_ms:.0f}ms dir gelmiyor — '
                        f'failsafe komutu gönderiliyor')
                    print(f'[TEENSY] ⚠ ROS TIMEOUT {elapsed_ms:.0f}ms → failsafe', flush=True)
                self._send_raw(FAILSAFE_COMMAND)
                return

            # --- Normal gönderim ---
            if self.manual_mode:
                # Manuel mod: CH1=sag_sol(0-255), CH10=0, PC_ACI=0
                ch1      = self.joystick_sag_sol    # 0-255, 127=nötr
                ileri    = self.joystick_ileri_geri
                vites    = self.joystick_vites
                ch10     = 0
                pc_aci_f = 0
            else:
                # FIX PROTOKOL: Otonom modda sag_sol (derece) → PC_ACI alanına gönderilir.
                # CH1=127 (nötr, otonom modda Teensy tarafından kullanılmaz).
                ch1      = 127
                ileri    = self.control_ileri_geri
                vites    = self.control_vites
                ch10     = 1
                # pc_aci: -32..+32 aralığını zorla
                pc_aci_f = max(-32, min(32, self.control_sag_sol))

            command = f"{ch1},{ileri},{vites},{ch10},{pc_aci_f}\n"
            self._send_raw(command)

            # Periyodik terminal çıktısı (~0.5s — her 25 çevrimde bir)
            self._cmd_count += 1
            if self._cmd_count >= (SEND_RATE_HZ // 2):
                mod_str = 'MANUEL' if self.manual_mode else 'OTONOM'
                print(
                    f'[TEENSY] mod={mod_str} | CH1(direksiyon)={ch1} | '
                    f'CH3(hız)={ileri} | CH7(vites)={vites} | '
                    f'CH10(otonom)={ch10} | PC_ACI(hedef_aci)={pc_aci_f}',
                    flush=True)
                self._cmd_count = 0

        def _send_raw(self, command: str):
            """Verilen komutu Teensy'ye gönder. Loglama değişince bildir."""
            try:
                # Önceki çevrimden kalan takılı veriyi temizle — Teensy loop'u yavaş
                # çalışırken USB OUT endpoint NAK yapar ve kernel buffer birikerek
                # write_timeout'u tetikler. Temizleyip taze komut göndermek daha güvenli.
                self.teensy.reset_output_buffer()
                self.teensy.write(command.encode())
                stripped = command.strip()
                if stripped != self._last_command:
                    self.get_logger().info(f'Teensy → {stripped}')
                    self._last_command       = stripped
                    self._same_command_count = 1
                else:
                    self._same_command_count += 1
            except serial.SerialTimeoutException:
                # Teensy serial buffer dolu — stale veriyi temizle, spam'i bastır
                try:
                    self.teensy.reset_output_buffer()
                except Exception:
                    pass
                now = time.time()
                if not hasattr(self, '_last_timeout_log') or (now - self._last_timeout_log) > 10.0:
                    self._last_timeout_log = now
                    self.get_logger().warn(
                        'Teensy yazma timeout — serial buffer dolu. '
                        'Teensy firmware serial okumuyor olabilir.')
                    print('[TEENSY] ⚠ Write timeout — Teensy serial okumuyor!', flush=True)
            except Exception as e:
                self.get_logger().error(f'Teensy yazma hatası: {e}')
                print(f'[TEENSY] ✗ YAZMA HATASI: {e}', flush=True)

        def destroy_node(self):
            """Node kapanırken Teensy'ye güvenli dur komutu gönder, sonra bağlantıyı kapat."""
            self._running = False
            if self.teensy and self.teensy.is_open:
                try:
                    for _ in range(3):
                        self.teensy.write(FAILSAFE_COMMAND.encode())
                        time.sleep(0.02)
                    print('[TEENSY] Güvenli dur komutu gönderildi.', flush=True)
                except Exception:
                    pass
                try:
                    # Bekleyen veriyi temizle — aksi halde close() OS flush'ı bekleyip 5s bloklar
                    self.teensy.reset_output_buffer()
                    self.teensy.reset_input_buffer()
                except Exception:
                    pass
                self.teensy.close()
                self.get_logger().info('Teensy bağlantısı kapatıldı')
            super().destroy_node()


def main(args=None):
    if not ROS2_AVAILABLE:
        print('[ERROR] rclpy bulunamadı, teensy_node başlatılamıyor.')
        return
    rclpy.init(args=args)
    node = TeensyNode()
    try:
        rclpy.spin(node)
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
