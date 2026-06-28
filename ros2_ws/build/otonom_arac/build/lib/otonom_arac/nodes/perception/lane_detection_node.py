"""
Geliştirilmiş Şerit Algılama – BEV Tabanlı
===========================================
1. Orijinal frame → Kuş Bakışı (Perspective Transform)
2. Beyaz piksel maskesi (HLS + Canny)
3. Histogram + Kayan Pencere → Polinom Fit
4. Overlay → ters transform → orijinal perspektif
5. Kayma ve açı hesabı

Kullanım:
  python3 lane_detection.py --test /path/to/video.mp4 --output out.mp4
"""

import math, sys
import cv2
import numpy as np
import threading
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

_IMAGE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1
)



#Todo: Kameranın normal görünütüsünü kuş bakışı görünümüne çevirir
class PerspectiveTransformer:
    """
    KALİBRASYON (1280x720):
      alt-sol  = sol şerit alt ucu    (yakın)
      ust-sol  = sol şerit üst ucu    (uzak)
      ust-sag  = sağ şerit üst ucu   (uzak)
      alt-sag  = sağ şerit alt ucu   (yakın)
    """
    #Todo: Kamera görüntüsü üzerinde bir yamuk çizer
    # Kalibrasyon değerleri 1280×720 için yapılmıştı.
    # Yayınlanan frame 640×360 olduğundan tüm noktalar 0.5× ölçeklendi.
    # Orijinal (1280×720): [250,510], [490,295], [790,295], [1050,510]
    DEFAULT_SRC_1280x720 = np.float32([
        [250,  510],
        [490,  295],
        [790,  295],
        [1050, 510],
    ])
    # 640×360 için varsayılan (camera_node 640×360 publish ediyor)
    DEFAULT_SRC = np.float32([
        [125,  255],   # alt-sol  (250×0.5,  510×0.5)
        [245,  148],   # ust-sol  (490×0.5,  295×0.5)
        [395,  148],   # ust-sag  (790×0.5,  295×0.5)
        [525,  255],   # alt-sag  (1050×0.5, 510×0.5)
    ])

    def __init__(self, src=None, bev_w=640, bev_h=480, margin=100, frame_w=640, frame_h=360):
        self.bev_w  = bev_w #Todo: Kuş bakışı görüntüsünün genişliği
        self.bev_h  = bev_h #Todo: Kuş bakışı görüntünün yüksekliği
        self.margin = margin  # BEV kenar boşluğu — fallback formülünde kullanılır
        if src is not None:
            self.src = np.float32(src)
        else:
            # frame boyutu 1280×720'den farklıysa src noktalarını otomatik ölçekle
            sx = frame_w / 1280.0
            sy = frame_h / 720.0
            self.src = (self.DEFAULT_SRC_1280x720 * np.float32([sx, sy])).astype(np.float32)
        #Todo: Kuş bakışı görüntünün dikdörtgen köşeleri
        self.dst    = np.float32([
            [margin,       bev_h],
            [margin,       0    ],
            [bev_w-margin, 0    ],
            [bev_w-margin, bev_h],
        ])
        self._build()

    
    def _build(self):
        self.M    = cv2.getPerspectiveTransform(self.src, self.dst)
        self.Minv = cv2.getPerspectiveTransform(self.dst, self.src)

    def warp(self, frame):
        # INTER_LINEAR: BEV uzak alanda ~6× yatay esnetme oluyor; NEAREST blok/aliasing
        # üretip ince şerit çizgisini bozuyordu. LINEAR ile şerit kenarı daha düzgün,
        # Canny + eşikleme daha temiz çalışır. (detection'a giren görüntü buradan geçer)
        return cv2.warpPerspective(frame, self.M, (self.bev_w, self.bev_h),
                                   flags=cv2.INTER_LINEAR)

    def unwarp(self, bev, out_w, out_h):
        return cv2.warpPerspective(bev, self.Minv, (out_w, out_h),
                                   flags=cv2.INTER_NEAREST)

    def bev_to_orig(self, pts):
        return cv2.perspectiveTransform(
            pts.reshape(-1,1,2).astype(np.float32), self.Minv
        ).reshape(-1,2).astype(np.int32)

    def draw_roi(self, frame, color=(0,165,255)):
        pts = self.src.reshape(-1,1,2).astype(np.int32)
        cv2.polylines(frame, [pts], True, color, 2)
        for p in self.src:
            cv2.circle(frame, tuple(p.astype(int)), 6, color, -1)


# Todo:  BEYAZ ŞERİT TESPİTİ

#Todo: Sadece beyaz şeritleri bulur
class WhiteLaneDetector:
    # Mevcut init imzası korunuyor — brightness parametresi default olarak kalıyor
    def __init__(self, brightness=165, cl=50, ch=150):
        self.bt, self.cl, self.ch = brightness, cl, ch
        self._adaptive = True   # otomatik eşikleme aktif
        self._bt_smooth = float(brightness)  # smoothed brightness threshold
        self._alpha = 0.25  # düzleştirme katsayısı — 0.15'ten artırıldı (gölge geçişi daha hızlı)

    def detect(self, bev):
        hls = cv2.cvtColor(bev, cv2.COLOR_BGR2HLS)
        l = hls[:, :, 1]

        if self._adaptive:
            # Görüntünün ortalama parlaklığına göre eşiği otomatik ayarla
            mean_val = float(cv2.mean(l)[0])
            # Hedef eşik: ortalamanın %10 üstü, minimum 120 maksimum 220 arasında
            target = float(np.clip(mean_val * 1.10, 120, 220))
            # Exponential smoothing: ani değişimlerde eşik sıçramasını önler
            self._bt_smooth = self._alpha * target + (1 - self._alpha) * self._bt_smooth
            bt = int(self._bt_smooth)
        else:
            bt = self.bt  # adaptive kapalıysa sabit değer kullan

        _, white = cv2.threshold(l, bt, 255, cv2.THRESH_BINARY)
        edges = cv2.Canny(cv2.GaussianBlur(l, (3, 3), 0), self.cl, self.ch)
        return cv2.bitwise_or(white, edges)


# Todo: KAYAN PENCERE + POLİNOM
#Todo: Sağ şerit mi sol şerit mi onu algılar

class SlidingWindowFitter:
    # FAZ 2: max_miss = ardışık kaç kare şerit bulunamazsa polinom serbest bırakılır
    #        (None yapılır). Kısa boşlukları (kesik çizgi/gölge) köprüler, gerçekten
    #        kaybolan şeridi bırakır → donmuş polinomla sürüklenme (sapma) önlenir.
    #        width_min/max = sol-sağ şerit mesafesi mantık testi (BEV altı, ~440px nominal).
    def __init__(self, n=9, margin=80, min_pix=40, alpha=0.15,
                 max_miss=6, width_min=200, width_max=620, poly_min=150):
        self.n, self.margin, self.min_pix, self.alpha = n, margin, min_pix, alpha
        self.max_miss = max_miss
        self.width_min, self.width_max = width_min, width_max
        self.poly_min = poly_min   # polyfit için min piksel (BEV çözünürlüğüyle ölçeklenir)
        self.lf_prev = self.rf_prev = None
        # FAZ 2: ardışık kayıp sayaçları + son geçerli şerit genişliği
        self._lf_miss = 0
        self._rf_miss = 0
        self._last_lane_width = None

    def _peaks(self, binary):
        h   = binary.shape[0]
        hst = np.sum(binary[h//2:,:], axis=0)#Todo: Görüntünün sadece alt yarısını al
        mid = len(hst)//2
        return int(np.argmax(hst[:mid])), int(np.argmax(hst[mid:])+mid)

    def fit(self, binary):
        h, w  = binary.shape
        wh    = h // self.n
        nz    = binary.nonzero()
        ny,nx = np.array(nz[0]), np.array(nz[1])
        lc,rc = self._peaks(binary)
        li,ri = [],[]

        for win in range(self.n):
            y0,y1 = h-(win+1)*wh, h-win*wh
            gl = ((ny>=y0)&(ny<y1)&(nx>=lc-self.margin)&(nx<lc+self.margin)).nonzero()[0]
            gr = ((ny>=y0)&(ny<y1)&(nx>=rc-self.margin)&(nx<rc+self.margin)).nonzero()[0]
            li.append(gl); ri.append(gr)
            if len(gl)>self.min_pix: lc=int(np.mean(nx[gl]))
            if len(gr)>self.min_pix: rc=int(np.mean(nx[gr]))

        li,ri = np.concatenate(li), np.concatenate(ri)
        # NOT (FPS): debug görselleştirme (dbg = dstack×255 + 18 rectangle + fancy-index)
        # KALDIRILDI — sw_dbg hiçbir yerde kullanılmıyordu (her karede ~921KB + işlem boşa).

        #Todo: Kıvrımlı şeritleri takip edebiliyoruz
        # FAZ 2: önce SADECE bu karenin ham fitini al (smoothing aşağıda yapılır)
        lf_new = self._poly_raw(ny[li], nx[li])
        rf_new = self._poly_raw(ny[ri], nx[ri])

        # FAZ 2-B: şerit-genişliği / çapraz mantık testi (ikisi de yeni bulunduysa)
        if lf_new is not None and rf_new is not None:
            yb    = h - 1
            width = float(np.polyval(rf_new, yb) - np.polyval(lf_new, yb))
            if self.width_min <= width <= self.width_max:
                self._last_lane_width = width   # son geçerli genişliği kaydet
            else:
                lf_new = rf_new = None          # çapraz/dar/aşırı geniş → güvenilmez, reddet

        # FAZ 2-A: bul / köprüle / serbest bırak (SOL)
        if lf_new is not None:
            self.lf_prev = (self.alpha*lf_new + (1-self.alpha)*self.lf_prev
                            if self.lf_prev is not None else lf_new)
            self._lf_miss = 0
        else:
            self._lf_miss += 1
            if self._lf_miss > self.max_miss:
                self.lf_prev = None             # gerçekten kayboldu → bayat polinomu bırak

        # FAZ 2-A: bul / köprüle / serbest bırak (SAĞ)
        if rf_new is not None:
            self.rf_prev = (self.alpha*rf_new + (1-self.alpha)*self.rf_prev
                            if self.rf_prev is not None else rf_new)
            self._rf_miss = 0
        else:
            self._rf_miss += 1
            if self._rf_miss > self.max_miss:
                self.rf_prev = None

        return self.lf_prev, self.rf_prev, None
        #Todo: 150 den az veri varsa şerit bulunamadı diyoruz
    def _poly_raw(self, ys, xs):
        # FAZ 2: SADECE ham 2. derece fit (smoothing/serbest bırakma fit() içinde)
        if len(xs)<self.poly_min: return None
        return np.polyfit(ys, xs, 2)


# Todo: ANA ALGILAMA SINIFI

class LaneDetection:
    # FPS: bev_h, BEV (kuş bakışı) DETECTION çözünürlüğüdür — referans 480.
    # Düşürülünce warp + HLS + Canny + sliding-window TÜMÜ daha az pikselde çalışır
    # (piksel sayısıyla orantılı hızlanma). FAZ 1 BOZULMAZ: girdi hâlâ 640×360 (detay),
    # warp ondan örnekler — sadece çıktı tuvali küçülür. Açı atan(raw_k/bh) oran-değişmez
    # olduğu için DİREKSİYON KORUNUR. Tüm piksel sabitleri s = bev_h/480 ile ölçeklenir.
    def __init__(self, fw=640, fh=360, bev_h=360):
        self.fw, self.fh = fw, fh
        s = bev_h / 480.0                       # referans 640×480'e göre ölçek
        bev_w  = int(round(640 * s))
        margin = int(round(100 * s))            # BEV kenar boşluğu
        # frame_w/frame_h ile src noktaları otomatik ölçeklenir (girdi 640×360 sabit)
        self.tf  = PerspectiveTransformer(bev_w=bev_w, bev_h=int(bev_h), margin=margin,
                                          frame_w=fw, frame_h=fh)
        self.wd  = WhiteLaneDetector()
        # Sliding-window piksel sabitleri de ölçeklenir (yoksa düşük çözünürlükte şerit bulunamaz)
        self.swf = SlidingWindowFitter(
            margin   = max(20, int(round(80  * s))),
            min_pix  = max(10, int(round(40  * s))),
            width_min= max(60, int(round(200 * s))),
            width_max= int(round(720 * s)),
            poly_min = max(50, int(round(150 * s))),
            alpha    = 0.30,
        )
        self._sk = self._sa = 0.0
        # ADIM 1: şerit merkez çizgisinin YÖN (heading) açısı — EMA ile düzleştirilmiş.
        # raw_a (kayma türevi) ile karıştırma: _sh gerçek yön, salınımı söndürmek için.
        self._sh = 0.0
        # α=0.25: açı EMA filtresi — önceki 0.50 çok hızlıydı, kare başına %50 ağırlık
        # verince BEV gürültüsü filtrelenemeden geçiyordu. 0.25 ile salınım bastırılır,
        # tepki süresi (1/α frame) ≈ 4 kare (14fps'de ~280ms) — direksiyon için yeterli.
        self._a  = 0.25
        self._pos_thresh = 30 * s               # MERKEZ/SOL/SAĞ eşiği (px) de ölçeklenir
        self.lane_position = 0

    def process(self, frame, w, h):
        self.fw, self.fh = w, h
        bev    = self.tf.warp(frame)# Todo :Kamera görüntüsünü kuş bakışına çevir
        binary = self.wd.detect(bev)# Todo: Kuş bakışından beyaz şeritleri bulur
        lf,rf,sw_dbg = self.swf.fit(binary)

        bev_vis = self._draw_bev(bev, lf, rf)

        self._metrics(lf, rf)

        # NOT (FPS): result/_draw_orig/_hud/draw_roi KALDIRILDI. /lane/debug_image hiç
        # publish edilmiyordu (ölü iş): her karede frame.copy + 480-iterasyonluk çizim
        # döngüsü + warpPerspective + perspectiveTransform boşa harcanıyordu. Yalnızca
        # /lane/bev_image (bev_vis) ve /lane/angle, /lane/offset kullanılıyor.
        return None, bev_vis, binary

    def process_bev(self, bev):
        """Kamera node'dan pre-warped BEV alındığında warp adımını atla.
        camera_node 640×360 → _bev_M → 320×240 BEV üretir (FAZ1 kalitesi korunur).
        Bu metod doğrudan WhiteDetector + SlidingWindow çalıştırır.
        """
        bh, bw = bev.shape[:2]
        # BEV boyutu değişirse tf parametrelerini güncelle (_metrics için)
        if bh != self.tf.bev_h or bw != self.tf.bev_w:
            self.tf.bev_h = bh
            self.tf.bev_w = bw
        binary  = self.wd.detect(bev)
        lf, rf, _ = self.swf.fit(binary)
        bev_vis = self._draw_bev(bev, lf, rf)
        self._metrics(lf, rf)
        return None, bev_vis, binary

    def _draw_bev(self, bev, lf, rf):
        # FPS: görselleştirmeyi GUI çözünürlüğünde (320×240) yap — detection tam 640×480'de
        # kaldı (FAZ 1 netliği korunur). fillPoly/addWeighted/polylines artık 4× ucuz.
        # Açı/offset _metrics'ten (tam çözünürlük lf/rf) geliyor → bu sadece görsel.
        bh, bw = bev.shape[:2]
        sw, sh = 320, 240
        vis = cv2.resize(bev, (sw, sh), interpolation=cv2.INTER_NEAREST)
        if lf is None or rf is None:
            return vis
        sx, sy = sw / bw, sh / bh
        py   = np.linspace(0, bh-1, sh)
        lx   = np.clip(np.polyval(lf, py), 0, bw-1) * sx
        rx   = np.clip(np.polyval(rf, py), 0, bw-1) * sx
        mx   = (lx + rx) / 2.0
        pys  = py * sy
        ptsl = np.column_stack([lx, pys]).astype(np.int32)
        ptsr = np.column_stack([rx, pys]).astype(np.int32)
        ptsm = np.column_stack([mx, pys]).astype(np.int32)

        fill = vis.copy()
        cv2.fillPoly(fill, [np.vstack([ptsl, ptsr[::-1]])], (0,180,0))
        vis = cv2.addWeighted(vis, 0.45, fill, 0.55, 0)
        cv2.polylines(vis, [ptsl], False, (0,0,255),   3)
        cv2.polylines(vis, [ptsr], False, (0,255,255), 3)
        cv2.polylines(vis, [ptsm], False, (0,255,0),   2)
        return vis

    def _draw_orig(self, result, lf, rf, w, h):
        if lf is None or rf is None: return result
        bh,bw = self.tf.bev_h, self.tf.bev_w
        py    = np.linspace(0, bh-1, bh)
        lx    = np.clip(np.polyval(lf,py), 0, bw-1)
        rx    = np.clip(np.polyval(rf,py), 0, bw-1)

        ov = np.zeros((bh,bw,3), dtype=np.uint8)
        ptsl = np.column_stack([lx,py]).astype(np.int32)
        ptsr = np.column_stack([rx,py]).astype(np.int32)
        cv2.fillPoly(ov, [np.vstack([ptsl,ptsr[::-1]])], (0,220,0))
        for i in range(1,len(py)):
            cv2.line(ov,(int(lx[i-1]),int(py[i-1])),(int(lx[i]),int(py[i])),(0,0,255),10)
            cv2.line(ov,(int(rx[i-1]),int(py[i-1])),(int(rx[i]),int(py[i])),(0,255,255),10)

        orig_ov = self.tf.unwarp(ov, w, h)
        result  = cv2.addWeighted(result, 1.0, orig_ov, 0.40, 0)

        lp = self.tf.bev_to_orig(ptsl)
        rp = self.tf.bev_to_orig(ptsr)
        cv2.polylines(result,[lp],False,(0,0,255),3)
        cv2.polylines(result,[rp],False,(0,255,255),3)
        return result

    def _metrics(self, lf, rf):
        bh,bw = self.tf.bev_h, self.tf.bev_w
        y = bh-1
        if lf is not None and rf is not None:
            lx = np.polyval(lf,y); rx = np.polyval(rf,y)
            raw_k = (lx+rx)/2 - bw/2
        elif lf is not None:
            # FAZ 2-C: Yalnızca sol şerit → merkez = sol_x + (gerçek şerit genişliği)/2
            # Bilinen son geçerli genişlik varsa onu kullan; yoksa nominal (bw-2*margin).
            half  = (self.swf._last_lane_width or (bw - 2*self.tf.margin)) / 2.0
            raw_k = (np.polyval(lf, y) + half) - bw/2
        elif rf is not None:
            # FAZ 2-C: Yalnızca sağ şerit → merkez = sağ_x - (gerçek şerit genişliği)/2
            half  = (self.swf._last_lane_width or (bw - 2*self.tf.margin)) / 2.0
            raw_k = (np.polyval(rf, y) - half) - bw/2
        else:
            raw_k = 0.0
        raw_a = math.atan(raw_k/bh)*180/math.pi if bh else 0.0

        # ── ADIM 1: GERÇEK YÖN (heading) ──
        # Şerit merkez çizgisinin yön açısı: yakın (alt) ve ileri (üst) iki nokta
        # arası vektörün dikeyden sapması. raw_a SADECE kaymadan türetilmiş sahte
        # açıdır; bu ise aracın şeride paralel mi çapraz mı gittiğini söyler.
        #   dx>0 (ileri gidince merkez sağa kayıyor) → +heading → şerit sağa dönüyor.
        # Tek şeritte o şeridin kendi eğimi merkez eğimine eşittir (paralel kabulü).
        y_near = bh - 1
        y_far  = bh * 0.4              # ileri bakış noktası (BEV'in üst tarafı = uzak)
        def _midx(yy):
            if lf is not None and rf is not None:
                return (np.polyval(lf, yy) + np.polyval(rf, yy)) / 2.0
            elif lf is not None:
                return np.polyval(lf, yy)
            elif rf is not None:
                return np.polyval(rf, yy)
            return None
        mx_near = _midx(y_near)
        mx_far  = _midx(y_far)
        if mx_near is not None and mx_far is not None:
            dx = float(mx_far - mx_near)
            dy = float(y_near - y_far)        # > 0 (yukarı = ileri)
            raw_h = math.atan2(dx, dy)*180/math.pi if dy > 1e-6 else self._sh
        else:
            raw_h = self._sh                  # şerit yok → son heading'i koru

        self._sk = self._a*raw_k + (1-self._a)*self._sk
        self._sa = self._a*raw_a + (1-self._a)*self._sa
        self._sh = self._a*raw_h + (1-self._a)*self._sh
        self.lane_position = 0 if abs(self._sk)<self._pos_thresh else (-1 if self._sk<0 else 1)

    def _hud(self, frame, w, h):
        lbl   = {-1:"SOL",0:"MERKEZ",1:"SAG"}.get(self.lane_position,"?")
        col   = {-1:(0,80,255),0:(0,255,0),1:(0,200,255)}.get(self.lane_position,(255,255,255))
        cv2.putText(frame,f"Kayma : {self._sk:+.1f} px",(40,50), cv2.FONT_HERSHEY_SIMPLEX,0.95,(255,255,255),2)
        cv2.putText(frame,f"Aci   : {self._sa:+.1f} der",(40,90), cv2.FONT_HERSHEY_SIMPLEX,0.95,(255,255,255),2)
        cv2.putText(frame,f"Konum : {lbl}",              (40,130),cv2.FONT_HERSHEY_SIMPLEX,0.95,col,2)
        cx = w//2
        cv2.line(frame,(cx,h-60),(cx,h-10),(180,180,180),1)
        ax = max(cx-200,min(cx+200, cx+int(self._sk*w/440)))
        cv2.arrowedLine(frame,(cx,h-35),(ax,h-35),(0,200,255),3,tipLength=0.25)

    @property
    def smooth_kayma(self): return self._sk
    @property
    def smooth_aci(self):   return self._sa
    @property
    def smooth_heading(self): return self._sh   # ADIM 1: gerçek yön açısı


# Todo: ROS2 NODE  (rclpy mevcut ise)

def _ros_node_class():
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import Image
        from std_msgs.msg import Float32
        import numpy as np

        def _imgmsg_to_numpy(msg):
            return np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1).copy()

        def _numpy_to_imgmsg(cv_image, encoding='rgb8', stamp=None, frame_id=''):
            msg = Image()
            msg.height, msg.width = cv_image.shape[:2]
            msg.encoding = encoding
            msg.is_bigendian = False
            msg.step = cv_image.shape[1] * cv_image.shape[2]
            msg.data = cv_image.tobytes()
            if stamp is not None:
                msg.header.stamp = stamp
            msg.header.frame_id = frame_id
            return msg

        class LaneDetectionNode(Node):
            def __init__(self):
                super().__init__('lane_detection_node')
                # /zed/bev_raw: camera_node'un 640×360 → BEV warp → 320×240 RGB (230KB).
                # RealSense gibi DDS-güvenli boyut → 30fps garantisi.
                # FAZ1 korunur: warp ZED'in tam çözünürlüğünden yapılıyor (camera_node).
                # Bu node warp yapmaz, process_bev() ile doğrudan sliding window çalışır.
                self.sub     = self.create_subscription(Image,'/zed/bev_raw',self.cb,_IMAGE_QOS)
                self.p_angle = self.create_publisher(Float32,'/lane/angle',10)
                self.p_off   = self.create_publisher(Float32,'/lane/offset',10)
                # ADIM 1: gerçek yön (heading) açısı — kontrol ADIM 3'te kullanacak.
                self.p_head  = self.create_publisher(Float32,'/lane/heading',10)
                self.p_debug = self.create_publisher(Image,'/lane/debug_image',10)
                self.p_bev   = self.create_publisher(Image,'/lane/bev_image',_IMAGE_QOS)
                # BEV detection çözünürlüğü (FPS knobu): düşür → daha hızlı işleme.
                # Referans 480. 360 ≈ 1.8× hızlı, 240 ≈ 4× hızlı. Açı/direksiyon korunur
                # (oran-değişmez); çok düşürülürse şerit tespiti zayıflayabilir.
                # Sahada: ros2 run otonom_arac lane_detection_node --ros-args -p bev_height:=240
                self.declare_parameter('bev_height', 240)
                _bev_h = int(self.get_parameter('bev_height').value)
                self.det     = LaneDetection(fw=320, fh=180, bev_h=_bev_h)
                print(f'[LANE] BEV detection çözünürlüğü: {self.det.tf.bev_w}×{self.det.tf.bev_h}', flush=True)
                # Persistent worker thread — her frame'de yeni thread açmak yerine tek
                # thread sürekli çalışır, event ile uyandırılır. Thread startup gecikmesi
                # (~50-100ms/frame) ortadan kalkar: 3 FPS → 10+ FPS beklenen iyileşme.
                self._running = True
                self._frame_lock = threading.Lock()
                self._frame_pending = None
                self._frame_event = threading.Event()
                self._worker = threading.Thread(target=self._worker_loop, daemon=True)
                self._worker.start()
                # BEV publish pre-alloc buffer — _draw_bev 320×240 çıkarıyor, sabit
                self._bev_buf = bytearray(320 * 240 * 3)
                self._bev_np_view = np.frombuffer(self._bev_buf, dtype=np.uint8)
                self._bev_msg = Image()
                self._bev_msg.encoding = 'rgb8'
                self._bev_msg.height = 240
                self._bev_msg.width = 320
                self._bev_msg.step = 320 * 3
                self._bev_msg.is_bigendian = False
                self.get_logger().info('Serit algilama (BEV) basladi')
                self.get_logger().info(f'SRC (640x360): {self.det.tf.src.tolist()}')
                # TERMINAL: başlangıç logu + takip değişkenleri
                print('[LANE] Başlatıldı | /zed/bev_raw (320×240 pre-warped BEV) subscribe edildi', flush=True)
                import time as _time
                self._lane_fps_count = 0
                self._lane_last_status = _time.time()
                self._lane_last_frame  = 0.0
                self._lane_no_serit_logged = False
                # FAZ 2: per-şerit kaybolma/geri gelme geçiş takibi
                self._lf_was_active = False
                self._rf_was_active = False
                # Güvenlik kontrolü: src noktaları frame sınırları içinde mi?
                src = self.det.tf.src
                # BEV pre-warped geliyor: src kontrolü artık BEV boyutuna göre
                if src[:, 0].max() > 320 or src[:, 1].max() > 240:
                    self.get_logger().warn(
                        f'[BEV] src noktaları /zed/bev_raw için referans niteliğinde: '
                        f'max_x={src[:,0].max():.0f}, max_y={src[:,1].max():.0f}')

            def cb(self, msg):
                # En son frame'i sakla, worker'ı uyandır (eski bekleyen frame üzerine yazılır)
                with self._frame_lock:
                    self._frame_pending = msg
                self._frame_event.set()

            def _worker_loop(self):
                while self._running:
                    triggered = self._frame_event.wait(timeout=0.5)
                    self._frame_event.clear()
                    if not triggered or not self._running:
                        continue
                    with self._frame_lock:
                        msg = self._frame_pending
                        self._frame_pending = None
                    if msg is not None:
                        self._process(msg)

            def _process(self, msg):
                import time as _time
                try:
                    fr  = _imgmsg_to_numpy(msg)
                    # /zed/bev_raw: camera_node'dan pre-warped BEV (320×240 RGB) geliyor.
                    # Warp yok — doğrudan process_bev() ile WhiteDetector+SlidingWindow.
                    bev_bgr = cv2.cvtColor(fr, cv2.COLOR_RGB2BGR)
                    h, w = bev_bgr.shape[:2]
                    if w != 320 or h != 240:
                        bev_bgr = cv2.resize(bev_bgr, (320, 240), interpolation=cv2.INTER_LINEAR)
                    res, bev, _ = self.det.process_bev(bev_bgr)
                    # TERMINAL: frame zamanı güncelle + fps say
                    _now = _time.time()
                    self._lane_last_frame = _now
                    self._lane_fps_count += 1
                    # Şerit bulunamazsa uyar
                    _lf = self.det.swf.lf_prev
                    _rf = self.det.swf.rf_prev
                    # FAZ 2: per-şerit kaybolma (release) / geri gelme geçiş logu
                    _lf_active = _lf is not None
                    _rf_active = _rf is not None
                    if self._lf_was_active and not _lf_active:
                        print('[LANE] ⚠ SOL şerit kayboldu (release) — tek şerit moduna geçildi', flush=True)
                    elif (not self._lf_was_active) and _lf_active:
                        print('[LANE] ✓ SOL şerit geri geldi', flush=True)
                    if self._rf_was_active and not _rf_active:
                        print('[LANE] ⚠ SAĞ şerit kayboldu (release) — tek şerit moduna geçildi', flush=True)
                    elif (not self._rf_was_active) and _rf_active:
                        print('[LANE] ✓ SAĞ şerit geri geldi', flush=True)
                    self._lf_was_active = _lf_active
                    self._rf_was_active = _rf_active
                    if _lf is None and _rf is None:
                        if not self._lane_no_serit_logged:
                            print('[LANE] ⚠ Şerit tespit edilemiyor — düz gidiliyor', flush=True)
                            self._lane_no_serit_logged = True
                    else:
                        self._lane_no_serit_logged = False
                    # TERMINAL: 5 saniyede bir özet (FPS dahil — teşhis için)
                    if _now - self._lane_last_status >= 5.0:
                        _elapsed = _now - self._lane_last_status
                        _fps = self._lane_fps_count / _elapsed if _elapsed > 0 else 0.0
                        print(
                            f'[LANE] \u2713 İşleme FPS={_fps:.1f} | açı={self.det.smooth_aci:.1f}° | '
                            f'heading={self.det.smooth_heading:.1f}° | '
                            f'offset={self.det.smooth_kayma:.1f} | '
                            f'eşik={self.det.wd._bt_smooth:.0f}',
                            flush=True)
                        self._lane_fps_count = 0
                        self._lane_last_status = _now
                        # Görüntü timeout kontrolü
                        if self._lane_last_frame > 0 and (_now - self._lane_last_frame) > 3.0:
                            print(f'[LANE] ⚠ Kamera görüntüsü gelmiyor! ({_now-self._lane_last_frame:.0f}s süredir)', flush=True)

                    # BEV publish: pre-alloc buffer ile tobytes() yok
                    bev_rgb = cv2.cvtColor(bev, cv2.COLOR_BGR2RGB)
                    # bev zaten _draw_bev'den 320×240 çıkıyor — redundant resize kaldırıldı
                    needed = bev_rgb.nbytes
                    if len(self._bev_buf) != needed:
                        self._bev_buf = bytearray(needed)
                        self._bev_np_view = np.frombuffer(self._bev_buf, dtype=np.uint8)
                        self._bev_msg.height = bev_rgb.shape[0]
                        self._bev_msg.width = bev_rgb.shape[1]
                        self._bev_msg.step = bev_rgb.shape[1] * bev_rgb.shape[2]
                    np.copyto(self._bev_np_view, bev_rgb.ravel())
                    self._bev_msg.data = self._bev_buf
                    self._bev_msg.header.stamp = msg.header.stamp
                    self._bev_msg.header.frame_id = msg.header.frame_id
                    self.p_bev.publish(self._bev_msg)

                    a = Float32()
                    a.data = float(self.det.smooth_aci)
                    self.p_angle.publish(a)
                    o = Float32()
                    o.data = float(self.det.smooth_kayma)
                    self.p_off.publish(o)
                    # ADIM 1: gerçek yön açısını yayınla (kontrol ADIM 3'te kullanacak)
                    hd = Float32()
                    hd.data = float(self.det.smooth_heading)
                    self.p_head.publish(hd)
                except Exception as e:
                    self.get_logger().error(str(e))

            def destroy_node(self):
                self._running = False
                self._frame_event.set()
                self._worker.join(timeout=2.0)
                super().destroy_node()

        return LaneDetectionNode
    except ImportError:
        return None


def main(args=None):
    import rclpy
    NodeCls = _ros_node_class()
    if NodeCls is None:
        print("[ERROR] LaneDetectionNode başlatılamadı.")
        return
    rclpy.init(args=args)
    node = NodeCls()
    try:    rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()

