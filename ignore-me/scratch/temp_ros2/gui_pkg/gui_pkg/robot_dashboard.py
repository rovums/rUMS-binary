"""
========================================================================
ABU HERO 2026 - ROBOT UNIFIED DASHBOARD
========================================================================
Cara Penggunaan:
1. Pastikan Lidar C1 & STM32 sudah dicolok ke port USB Jetson.
2. Jalankan script ini: /bin/python test_lidar/robot_dashboard.py
3. Buka browser: http://localhost:5001

Catatan Orientasi:
- Lidar dipasang TERBALIK dan di BELAKANG robot.
- INVERT_LIDAR = True -> data sudut dicerminkan.
- Robot akan MUNDUR untuk mendekati dinding (karena Lidar di belakang).
========================================================================
"""
import time
import math
import threading
import asyncio
import webbrowser
import os
import socket
import json
import re
import serial
import serial.tools.list_ports
from flask import Flask, render_template_string
from flask_socketio import SocketIO

import sys
import os
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BASE_DIR = os.path.dirname(SCRIPT_DIR)
sys.path.append(os.path.join(BASE_DIR, "test_dynamixel_ax18a"))
from test_dynamixel_ax18a import DynamixelAX

# ========================================================================
# KONFIGURASI
# ========================================================================
INVERT_LIDAR       = True    # Lidar terbalik
LIDAR_ANGLE_OFFSET = 0.0     # Kembalikan ke 0 agar dinding tampil di depan (atas) UI
LIDAR_BAUD         = 460800
STM32_BAUD         = 115200

TARGET_DISTANCE_M  = 0.50    # Target jarak ke dinding (meter)
YAW_TOLERANCE_DEG  = 2.0     # Toleransi yaw agar dianggap sejajar
CENTER_TOLERANCE_MM= 30.0    # Toleransi centering (mm)

# Kecepatan merayap - nilai cm kecil per iterasi
CREEP_YAW_SPD = 0.15
CREEP_DIST_SPD = 0.20     # Geser per langkah (cm)
CONTROL_HZ         = 10      # Loop kontrol dinaikkan ke 10 Hz agar lebih responsif ngeremnya
# ---- OPTIMASI PERFORMA (anti-lag) ----
POINT_SUBSAMPLE    = 3       # Kirim 1 dari setiap N titik ke browser
WALL_DETECT_EVERY  = 1       # DIOPTIMASI: Hitung detect_walls setiap scan (sebelumnya 3) agar sangat responsif (10Hz murni)
EMIT_MIN_INTERVAL  = 0.10    # Minimum jeda antar emit ke browser (detik) = maks 10 Hz

# VISION CONFIGURATION (LOCAL YOLO / TENSORRT)
# ========================================================================
# Model akan dimuat dari robocon2026_github1/spearhead/weights/best.engine atau best.pt
# ========================================================================
VISION_TARGET_TOLERANCE_PX = 35  # Toleransi dinaikkan agar tidak bablas (26px sebenarnya sudah pas di tengah box)
VISION_MAX_VY_SPEED = 0.25       # Kecepatan maksimal geser kamera

# ========================================================================
# KALMAN FILTER
# ========================================================================
class KalmanFilter1D:
    def __init__(self, q=0.01, r=0.1):
        self.q = q; self.r = r
        self.x = 0.0; self.p = 1.0
        self.initialized = False

    def update(self, m):
        if not self.initialized:
            self.x = m; self.p = 1.0; self.initialized = True; return self.x
        p_pred = self.p + self.q
        k = p_pred / (p_pred + self.r)
        self.x += k * (m - self.x)
        self.p = (1.0 - k) * p_pred
        return self.x
    def reset(self):
        self.initialized = False
kf_distance   = KalmanFilter1D(q=0.05, r=0.08)  # DIOPTIMASI: q dinaikkan agar lebih responsif terhadap perubahan jarak
kf_yaw        = KalmanFilter1D(q=0.1,  r=0.8)   # DIOPTIMASI: q dinaikkan agar lebih reaktif terhadap perubahan sudut
kf_centering  = KalmanFilter1D(q=1.0,   r=5.0)  # r dikecilkan drastis agar tidak ada delay/lag bacaan Lidar
missed_frames = 0

# ========================================================================
# STATE GLOBAL
# ========================================================================
robot_state = {
    "lidar_ok":    False,
    "stm32_ok":    False,
    "auto_running":False,
    "auto_status": "STANDBY",
    "wall_dist":   None,
    "wall_yaw":    None,
    "wall_center": None,
    "wall_length": None,
    "walls":       [],
    "points":      [],
    "imu_yaw":     0.0,
    "imu_pitch":   0.0,
    "imu_roll":    0.0,
    "enc_x":       0.0,
    "enc_y":       0.0,
    "enc_fl":      0,
    "enc_fr":      0,
    "enc_bl":      0,
    "enc_br":      0,
    "vision_active": False,
    "ready_to_drop": False,
    "vision_target_x": None,
    "vision_frame_center": None,
    "vision_error_px": None,
    "last_known_direction": None, # Memori untuk Blind Shift
    # Proximity Weapon State
    "prox_left":   1,
    "prox_right":  1,
    "prox_sensor_active": False,
    "prox_center_wait": False,
    "prox_capit_wait":  False,
    "prox_drop_wait":   False,  # True saat nunggu perintah web setelah auto-detect gagal di P7
    "prox_running": False,
    "prox_do_capit":  False,
    "prox_do_next":   False,
    "prox_do_lanjut": False,
    "prox_do_retry":  False,  # Sinyal: operator minta retry capit dari P7w
    "weapon_target":  None,
    "weapon_retreat_dist": None,
}

ser_stm32 = None
lidar_obj = None
dxl_ax18a = None
lidar_port = None
stm32_port = None
u2d2_port = None

# ========================================================================
# PORT AUTO-DETECT
# ========================================================================
def detect_ports():
    global lidar_port, stm32_port, u2d2_port, dxl_ax18a
    import os

    # Prioritas 1: pakai alias udev permanen (/dev/lidar & /dev/stm32)
    if os.path.exists('/dev/lidar'):
        lidar_port = '/dev/lidar'
        print(f"[AUTO-DETECT] Lidar  -> {lidar_port} (via udev alias)")
    else:
        # Fallback: cari berdasarkan chip CP210x
        ports = serial.tools.list_ports.comports()
        lidar_candidates = [p.device for p in ports
                            if 'CP210' in (p.description or '') or 'Silicon Labs' in (p.description or '')]
        lidar_port = lidar_candidates[0] if lidar_candidates else None
        print(f"[AUTO-DETECT] Lidar  -> {lidar_port} (via chip scan)")

    if os.path.exists('/dev/stm32'):
        stm32_port = '/dev/stm32'
        print(f"[AUTO-DETECT] STM32  -> {stm32_port} (via udev alias)")
    else:
        # Fallback: cari berdasarkan chip CH340
        ports = serial.tools.list_ports.comports()
        stm32_candidates = [p.device for p in ports
                            if 'CH340' in (p.description or '') or 'USB2.0-Serial' in (p.description or '')]
        stm32_port = stm32_candidates[0] if stm32_candidates else '/dev/ttyUSB0'
        print(f"[AUTO-DETECT] STM32  -> {stm32_port} (via chip scan)")

    # Fallback untuk U2D2: Ambil port USB yang tersisa selain Lidar dan STM32
    ports = serial.tools.list_ports.comports()
    u2d2_candidates = [p.device for p in ports if 'USB' in p.device and p.device not in [lidar_port, stm32_port]]
    global dxl_ax18a
    if u2d2_candidates:
        u2d2_port = u2d2_candidates[0]
        print(f"[AUTO-DETECT] U2D2   -> {u2d2_port} (Port USB tersisa)")
        try:
            dxl_ax18a = DynamixelAX(u2d2_port, baudrate=1000000)
            if dxl_ax18a.ping(4):
                dxl_ax18a.set_torque(4, True)
                print("[U2D2] ✅ Berhasil mendeteksi & mengaktifkan torsi Servo AX-18A ID 4!")
            else:
                print("[U2D2] ❌ Ping ke Servo ID 4 gagal!")
        except Exception as e:
            print(f"[U2D2] ❌ Gagal inisialisasi U2D2: {e}")
    else:
        print("[AUTO-DETECT] U2D2   -> Tidak ditemukan port tersisa! Pastikan kabel U2D2 dicolok.")

# ========================================================================
# WALL DETECTION (sama seperti test_lidar_wall.py)
# ========================================================================
def detect_walls(points):
    global missed_frames
    if not points: return []
    cartesian = []
    for p in points:
        ang  = p['angle']
        dist = p['distance']
        if 60 < dist < 8000:
            # OPTIMASI PERFORMA: Hanya proses 180 derajat di depan (Kiri ke Kanan)
            # Mengurangi beban CPU Jetson hingga 50%
            if ang >= 270 or ang <= 90:
                # Angle is already corrected in lidar_thread before this function is called
                rad = math.radians(ang - 90)
                x = dist * math.cos(rad)
                y = dist * math.sin(rad)
                cartesian.append({'angle': ang, 'distance': dist, 'x': x, 'y': y})

    cartesian.sort(key=lambda p: p['angle'])
    if not cartesian: return []

    clusters = []
    cur = [cartesian[0]]
    for p in cartesian[1:]:
        prev = cur[-1]
        d = math.hypot(p['x'] - prev['x'], p['y'] - prev['y'])
        if d < 100.0:  # Toleransi gap diperketat jadi 10cm agar tidak nyambung sembarangan
            cur.append(p)
        else:
            if len(cur) >= 8: clusters.append(cur)
            cur = [p]
    if len(cur) >= 8: clusters.append(cur)

    if len(clusters) > 1:
        fc, lc = clusters[0], clusters[-1]
        if math.hypot(fc[0]['x'] - lc[-1]['x'], fc[0]['y'] - lc[-1]['y']) < 100.0:
            clusters[0] = lc + fc
            clusters.pop()

    def process_cluster(c):
        n = len(c)
        if n < 8: return []
        mx = sum(p['x'] for p in c) / n
        my = sum(p['y'] for p in c) / n
        sxx = sum((p['x']-mx)**2 for p in c)
        syy = sum((p['y']-my)**2 for p in c)
        sxy = sum((p['x']-mx)*(p['y']-my) for p in c)
        phi = 0.5 * math.atan2(2.0*sxy, sxx - syy)
        sp, cp = math.sin(phi), math.cos(phi)
        res = sxx*sp**2 - 2*sxy*sp*cp + syy*cp**2
        std = math.sqrt(res/n) if n > 0 else 999.0
        
        if std < 20.0: # Toleransi kelurusan SANGAT KETAT (2cm) agar tidak miring
            return [(c, mx, my, phi, std, cp, sp)]
        else:
            mid = n // 2
            return process_cluster(c[:mid]) + process_cluster(c[mid:])

    walls = []
    for cluster in clusters:
        valid_segments = process_cluster(cluster)
        for seg in valid_segments:
            c, mx, my, phi, std, cp, sp = seg
            proj  = [p['x']*cp + p['y']*sp for p in c]
            pmin, pmax = min(proj), max(proj)
            length = (pmax - pmin) / 1000.0
            if length > 0.20:
                mp = mx*cp + my*sp
                x1 = mx + (pmin - mp)*cp; y1 = my + (pmin - mp)*sp
                x2 = mx + (pmax - mp)*cp; y2 = my + (pmax - mp)*sp
                d_perp = abs(mx*sp - my*cp) / 1000.0
                cdist = math.hypot(mx, my)
                if cdist > 0:
                    ang_r = math.atan2(mx, -my)
                    ang_d = math.degrees(ang_r) % 360
                    # Hanya target dinding yang ada di DEPAN robot (+/- 45 derajat)
                    is_front = (ang_d >= 315 or ang_d <= 45)
                    if is_front:
                        ye = phi
                        if ye >  math.pi/2: ye -= math.pi
                        if ye < -math.pi/2: ye += math.pi
                        
                        # Pastikan tembok menghadap ke robot (bukan tembok samping yang memanjang ke depan)
                        if abs(math.degrees(ye)) < 45.0:
                            walls.append({
                                'distance':            d_perp,
                                'length':              length,
                                'endpoints':           [(x1,y1),(x2,y2)],
                                'points_count':        len(c),
                                'is_closest':          False,
                                'yaw_error_deg':       math.degrees(ye),
                                'centering_error_mm':  mx
                            })

    if walls:
        # Pilih dinding utama berdasarkan yang paling panjang (bukan paling dekat)
        # agar tidak salah fokus ke tiang/halangan
        closest = max(walls, key=lambda w: w['length'])
        closest['is_closest'] = True
        missed_frames = 0
        closest['distance']           = kf_distance.update(closest['distance'])
        closest['yaw_error_deg']      = kf_yaw.update(closest['yaw_error_deg'])
        closest['centering_error_mm'] = kf_centering.update(closest['centering_error_mm'])
    else:
        missed_frames += 1
        if missed_frames > 5:
            kf_distance.reset(); kf_yaw.reset(); kf_centering.reset()
    return walls

# ========================================================================
# FLASK + SOCKETIO SETUP
# ========================================================================
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
app = Flask(__name__, template_folder=BASE_DIR)
socketio = SocketIO(app, cors_allowed_origins="*", async_mode='threading')

thread_lock = threading.Lock()
lidar_thread = None
stm32_thread = None
control_thread = None
udp_thread = None
is_scanning = False


# THREAD: LIDAR READER
# ========================================================================
def lidar_background_thread():
    global is_scanning, lidar_obj

    async def run_lidar():
        global is_scanning, lidar_obj
        from rplidarc1 import RPLidar as RPLidarC1

        while is_scanning:
            scan_task = None
            lidar_obj = None
            try:
                lidar_obj = RPLidarC1(lidar_port, baudrate=LIDAR_BAUD)
                print(f"[LIDAR] Terhubung di {lidar_port}")
                robot_state["lidar_ok"] = True
                
                # Beri jeda sebentar agar motor Lidar dan Serial stabil
                await asyncio.sleep(1.0)

                scan_coro = lidar_obj.simple_scan(make_return_dict=False)
                scan_task = asyncio.create_task(scan_coro)

                points = []
                last_angle = 0
                scan_count = 0
                last_emit_time = 0.0
                timeout_count = 0
                while is_scanning:
                    try:
                        # Timeout dinaikkan ke 1.0 detik agar deteksi kabel kendur / motor macet
                        item  = await asyncio.wait_for(lidar_obj.output_queue.get(), timeout=1.0)
                        angle = item['a_deg']
                        dist  = item['d_mm']
                        if angle < last_angle - 180:
                            if points:
                                scan_count += 1
                                # Hitung dinding hanya setiap WALL_DETECT_EVERY scan
                                if scan_count % WALL_DETECT_EVERY == 0:
                                    walls = detect_walls(points)
                                    robot_state["walls"] = walls
                                    closest = next((w for w in walls if w.get('is_closest')), None)
                                    if closest:
                                        robot_state["wall_dist"]   = closest['distance']
                                        robot_state["wall_yaw"]    = closest['yaw_error_deg']
                                        robot_state["wall_center"] = closest['centering_error_mm']
                                        robot_state["wall_length"] = closest['length']
                                    else:
                                        robot_state["wall_dist"] = None
                                else:
                                    walls = robot_state.get("walls", [])

                                # Throttle emit: kirim ke browser maks 10Hz
                                now = time.time()
                                if now - last_emit_time >= EMIT_MIN_INTERVAL:
                                    # Subsample titik agar payload kecil
                                    thin_pts = points[::POINT_SUBSAMPLE]
                                    socketio.emit('lidar_data', {'points': thin_pts, 'walls': walls})
                                    last_emit_time = now

                                robot_state["points"] = points
                                points = []
                        last_angle = angle
                        if dist is not None and 0 < dist < 8000:
                            adj_angle = 360.0 - angle if INVERT_LIDAR else angle
                            adj_angle = (adj_angle + LIDAR_ANGLE_OFFSET) % 360.0
                            points.append({'angle': adj_angle, 'distance': dist})
                        timeout_count = 0  # Reset on successful read
                    except asyncio.TimeoutError:
                        if scan_task.done():
                            print(f"[LIDAR] Error FATAL: scan_task mati! Exception: {scan_task.exception()}")
                            break
                        timeout_count += 1
                        if timeout_count > 5:
                            print("[LIDAR] Timeout membaca data (Motor macet / kabel kendur). Reconnecting...")
                            break  # Keluar dari inner-loop untuk trigger reconnect
                        else:
                            continue
                    except Exception as e:
                        print(f"[LIDAR] Error: {e}")
                        break
            except Exception as e:
                print(f"[LIDAR] Koneksi gagal: {e}. Mencoba ulang dalam 2 detik...")
                robot_state["lidar_ok"] = False
                await asyncio.sleep(2.0)
            finally:
                if lidar_obj:
                    lidar_obj.stop_event.set()
                    if scan_task:
                        try: await asyncio.wait_for(scan_task, timeout=1.0)
                        except: pass
                    lidar_obj.shutdown()
                robot_state["lidar_ok"] = False

    # asyncio.run(run_lidar()) # Dimatikan sementara karena sudah diganti ToF

# ========================================================================
# THREAD: STM32 READER
# ========================================================================
def stm32_reader_thread():
    global ser_stm32

    # Format dari .ino: "[LIVE] X:12.34 | Y:56.78 | Yaw:90.1"
    # Regex fleksibel: cocok baik "X: 1.23" maupun "X:1.23"
    pat_x     = re.compile(r'\bX:([-\d.]+)')
    pat_y     = re.compile(r'\bY:([-\d.]+)')
    pat_yaw   = re.compile(r'\bYaw:([-\d.]+)')
    pat_pitch = re.compile(r'\bPitch:([-\d.]+)')
    pat_roll  = re.compile(r'\bRoll:([-\d.]+)')
    pat_fl    = re.compile(r'\bFL:([-\d]+)')
    pat_fr    = re.compile(r'\bFR:([-\d]+)')
    pat_bl    = re.compile(r'\bBL:([-\d]+)')
    pat_br    = re.compile(r'\bBR:([-\d]+)')
    pat_prl   = re.compile(r'\bPRL:([01])')   # Sensor Proximity Kiri
    pat_prr   = re.compile(r'\bPRR:([01])')   # Sensor Proximity Kanan
    pat_t1    = re.compile(r'\bT1:([-\d.]+)') # ToF Belakang Kanan
    pat_t2    = re.compile(r'\bT2:([-\d.]+)') # ToF Belakang Kiri
    pat_t3    = re.compile(r'\bT3:([-\d.]+)') # ToF Kanan

    while True:
        try:
            ser_stm32 = serial.Serial(stm32_port, STM32_BAUD, timeout=0.1)
            print(f"[STM32] Terhubung di {stm32_port}")
            robot_state["stm32_ok"] = True
            
            last_emit_time_stm32 = 0.0  # Waktu simpanan untuk throttle emit
            while True:
                if ser_stm32 and ser_stm32.in_waiting > 0:
                    line = ser_stm32.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        # Selalu print raw telemetry dari STM32 agar user bisa memantau
                        print(f"[STM32 RAW] {repr(line)}")

                        def g(pat):
                            m = pat.search(line)
                            return float(m.group(1)) if m else None
                        def gi(pat):
                            m = pat.search(line)
                            return int(m.group(1)) if m else None

                        for key, patt, fn in [
                            ("enc_x",    pat_x,     g),
                            ("enc_y",    pat_y,     g),
                            ("imu_yaw",  pat_yaw,   g),
                            ("imu_pitch",pat_pitch,  g),
                            ("imu_roll", pat_roll,   g),
                            ("enc_fl",   pat_fl,    gi),
                            ("enc_fr",   pat_fr,    gi),
                            ("enc_bl",   pat_bl,    gi),
                            ("enc_br",   pat_br,    gi),
                            ("tof_1",    pat_t1,    g),
                            ("tof_2",    pat_t2,    g),
                            ("tof_3",    pat_t3,    g),
                        ]:
                            v = fn(patt)
                            if v is not None:
                                robot_state[key] = v

                        # Parse proximity sensor
                        m_prl = pat_prl.search(line)
                        m_prr = pat_prr.search(line)
                        if m_prl: robot_state["prox_left"]  = int(m_prl.group(1))
                        if m_prr: robot_state["prox_right"] = int(m_prr.group(1))

                        # Batasi pengiriman WebSockets dari STM32 maksimal 10Hz
                        now = time.time()
                        if now - last_emit_time_stm32 >= EMIT_MIN_INTERVAL:
                            socketio.emit('robot_data', {
                                "x":         robot_state["enc_x"],
                                "y":         robot_state["enc_y"],
                                "yaw":       robot_state["imu_yaw"],
                                "enc_fl":    robot_state["enc_fl"],
                                "enc_fr":    robot_state["enc_fr"],
                                "enc_bl":    robot_state["enc_bl"],
                                "enc_br":    robot_state["enc_br"],
                                "imu_pitch": robot_state["imu_pitch"],
                                "imu_roll":  robot_state["imu_roll"],
                                "prl":       robot_state["prox_left"],
                                "prr":       robot_state["prox_right"],
                                "tof_1":     robot_state.get("tof_1"),
                                "tof_2":     robot_state.get("tof_2"),
                                "tof_3":     robot_state.get("tof_3"),
                            })
                            last_emit_time_stm32 = now
                time.sleep(0.01)
                
        except serial.SerialException as e:
            print(f"[STM32] Koneksi terputus: {e}. Mencoba reconnect dalam 2 detik...")
            robot_state["stm32_ok"] = False
            if ser_stm32:
                try: ser_stm32.close()
                except: pass
            time.sleep(2)
        except Exception as e:
            print(f"[STM32] Error tidak terduga: {e}")
            time.sleep(2)

# ========================================================================
# THREAD: UDP RECEIVER (Menerima data dari detect.py)
# ========================================================================
def udp_receiver_thread():
    UDP_IP = "127.0.0.1"
    UDP_PORT = 5005
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, 'SO_REUSEPORT'):
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    sock.bind((UDP_IP, UDP_PORT))
    print(f"[UDP] Listening on port {UDP_PORT} for Vision Data...")
    while True:
        try:
            data, addr = sock.recvfrom(1024)
            payload = json.loads(data.decode('utf-8'))
            # print(f"[UDP DEBUG] Menerima data: {payload}") # Komen agar terminal tidak spam
            
            with thread_lock:
                robot_state["vision_active"] = True
            
            # Perintah khusus dari script lain (misal ArUco)
            if payload.get("cmd") == "lepas_capit_aruco":
                # --- SAFETY LOCK (Hanya jalan setelah Fase selesai) ---
                if not robot_state.get("ready_to_drop", False):
                    print(f"[UDP] Abaikan sinyal ArUco! Robot belum masuk Mode Pelepasan (Masih Fase {robot_state.get('auto_phase')})")
                    continue
                
                # Agar tidak dispam berkali-kali, langsung kunci lagi gemboknya
                robot_state["ready_to_drop"] = False
                
                print("[UDP] Menerima perintah Lepas Capit dari ArUco (ID 17/48)!")
                print("[AUTO] 1. Melepas Capit (Relay)...")
                send_cmd("grip_toggle") # Lepas capit
                
                time.sleep(0.5) # Jeda 0.5 detik agar capit benar-benar terbuka dulu
                
                print("[AUTO] 2. Menggerakkan Servo ke 260 derajat...")
                if dxl_ax18a:
                    try:
                        dxl_ax18a.set_torque(4, True)
                        dxl_ax18a.set_goal_position(4, int(260 * 3.41), speed=150)
                    except Exception as e:
                        print(f"[UDP] Error Servo Aruco: {e}")
                continue
            
            if payload.get("target_found"):
                err_x = payload.get("error_x")
                err_y = payload.get("error_y")
                locked_id = payload.get("locked_id", "Unknown")
                robot_state["vision_error_px"] = err_x
                robot_state["vision_error_y_px"] = err_y
                robot_state["vision_locked_id"] = locked_id
                
                # Perekaman Memori (Posisi di layar kamera)
                if err_x < -20:
                    robot_state["last_known_direction"] = "CAMERA_LEFT"
                elif err_x > 20:
                    robot_state["last_known_direction"] = "CAMERA_RIGHT"
                else:
                    robot_state["last_known_direction"] = "CENTER"
            else:
                robot_state["vision_error_px"] = None
                robot_state["vision_error_y_px"] = None
        except Exception as e:
            pass

# ========================================================================
# KIRIM PERINTAH KE STM32
# ========================================================================
def send_cmd(cmd: str):
    if ser_stm32 and ser_stm32.is_open:
        ser_stm32.write((cmd + '\n').encode('utf-8'))
        print(f"[CMD] -> {cmd}")
        time.sleep(0.1)

# ========================================================================
# THREAD: AUTO-CONTROL LOOP
# ========================================================================
def auto_control_thread():
    robot_state["auto_running"] = True
    robot_state["auto_phase"]   = 1  # Fase 1: Center & Mundur 50cm
    robot_state["auto_status"]  = "RUNNING"
    robot_state["ready_to_drop"] = False  # GEMBOK ARUCO DIKUNCI
    socketio.emit('auto_status', {"status": "RUNNING", "msg": "Memulai Fase 1: Mundur Lidar 50cm..."})
    print("[AUTO] Dimulai Fase 1 (Center & Mundur Lidar 50cm).")

    interval = 1.0 / CONTROL_HZ

    try:
        while robot_state["auto_running"]:
            phase = robot_state.get("auto_phase")
            dist   = robot_state.get("wall_dist")
            yaw_e  = robot_state.get("wall_yaw")
            cent_e = robot_state.get("wall_center")
            err_px = robot_state.get("vision_error_px")
            err_y_px = robot_state.get("vision_error_y_px")

            # ==========================================
            # FASE 100: ENTRY ZONE 1 (Hanya ToF Kanan 11cm)
            # ==========================================
            if phase == 100:
                t3 = robot_state.get("tof_3") # Kanan
                
                # Cek ketersediaan sensor
                if t3 is None or t3 > 150:
                    send_cmd("stop")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": "Entry Zone 1: Menunggu Sensor ToF Kanan..."})
                    time.sleep(interval)
                    continue

                vx = 0.0  # Maju/mundur tidak digunakan di sini
                vy = 0.0

                # 1. Kanan ToF (Target 11cm) -> sumbu Y joystick (vy)
                err_y = t3 - 11.0
                if err_y > 1.0: # Terlalu jauh dari kanan (geser kanan)
                    vy = 0.15 if err_y > 15.0 else 0.08
                elif err_y < -1.0: # Terlalu dekat ke kanan (geser kiri)
                    vy = -0.15 if err_y < -15.0 else -0.08

                # 2. Pure Odometry / IMU untuk menjaga agar tidak miring saat geser
                yaw = robot_state.get("imu_yaw", 0.0)
                vw = 0.0
                if abs(yaw) > 1.0:
                    vw = -yaw * 0.05
                    vw = max(-0.15, min(0.15, vw))

                # Cek jika sudah di posisi
                if abs(t3 - 11.0) <= 1.0:
                    send_cmd("stop")
                    print("[AUTO] Entry Zone 1 Selesai! Posisi Kanan Pas.")
                    robot_state["auto_phase"] = 0
                    socketio.emit('auto_status', {"status": "DONE", "msg": "✅ Entry Zone 1 Selesai!"})
                    continue
                else:
                    cmd = f"joy {vx:.2f} {vy:.2f} {vw:.2f} 0"
                    send_cmd(cmd)
                    socketio.emit('auto_status', {
                        "status": "RUNNING", 
                        "msg": f"Entry Zone 1 (Kanan:{t3:.1f}cm)"
                    })
                    time.sleep(interval)
                    continue

            # ==========================================
            # FASE 1: PERSIAPAN (Mundur lurus hingga ToF Blk-Kiri 26cm)
            # ==========================================
            elif phase == 1:
                t2 = robot_state.get("tof_2") # Blk-Kiri
                yaw = robot_state.get("imu_yaw", 0.0)

                if t2 is None or t2 > 300:
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": "Mencari dinding (Menunggu ToF Blk-Kiri)..."})
                    send_cmd("stop")
                    time.sleep(interval)
                    continue

                vx = 0.0
                vy = 0.0
                vw = 0.0

                # 1. Jarak ke tembok belakang menggunakan ToF Blk-Kiri (Target 26cm)
                err_x = t2 - 26.0
                if err_x > 2.0: # Terlalu jauh dari belakang (harus mundur)
                    vx = -0.35 if err_x > 15.0 else -0.15
                elif err_x < -2.0: # Terlalu dekat ke belakang (harus maju)
                    vx = 0.25 if err_x < -15.0 else 0.15

                # 2. Pure Odometry / IMU untuk meluruskan robot (Yaw = 0)
                if abs(yaw) > 1.0:
                    vw = -yaw * 0.05
                    vw = max(-0.15, min(0.15, vw))

                # Cek jika sudah di posisi
                if abs(err_x) <= 2.0 and abs(yaw) <= 1.5:
                    send_cmd("stop")
                    print("[AUTO] Fase 1 Selesai! Posisi 26cm & Lurus. Lanjut Fase 2.")
                    robot_state["auto_phase"] = 2
                    robot_state["vision_active"] = True
                    continue
                else:
                    cmd = f"joy {vx:.2f} {vy:.2f} {vw:.2f} 0"
                    send_cmd(cmd)
                    socketio.emit('auto_status', {
                        "status": "RUNNING", 
                        "msg": f"Mundur Lurus (ToF Blk-Kiri:{t2:.1f}cm, Yaw:{yaw:.1f}°)"
                    })
                    time.sleep(interval)
                    continue

            # ==========================================
            # FASE 2: VISION CENTER X (Jaga jarak 50cm)
            # ==========================================
            elif phase == 2:
                if err_px is None:
                    send_cmd("stop")
                    time.sleep(interval)
                    continue

                vx_corr = 0.0
                if dist is not None:
                    dist_err2 = dist - TARGET_DISTANCE_M
                    if abs(dist_err2) > 0.01: # 0.01
                        vx_corr = dist_err2 * 0.08
                        vx_corr = -vx_corr
                        vx_corr = max(-0.25, min(0.25, vx_corr))

                if abs(err_px) <= VISION_TARGET_TOLERANCE_PX:
                    if abs(vx_corr) < 0.05:
                        print("[AUTO] Fase 2 Selesai! Lanjut Fase 3 (Arm 56).")
                        send_cmd("stop")
                        robot_state["auto_phase"] = 3
                        continue
                    else:
                        send_cmd(f"joy {vx_corr:.2f} 0.0 0.0 0")
                        socketio.emit('auto_status', {"status": "RUNNING", "msg": "Koreksi Jarak Akhir Fase 2..."})
                else:
                    vy_vision = -err_px * 0.005
                    min_power = 0.17 if abs(err_px) < 60 else 0.20
                    if vy_vision > 0.01 and vy_vision < min_power:
                        vy_vision = min_power
                    elif vy_vision < -0.01 and vy_vision > -min_power:
                        vy_vision = -min_power
                    vy_vision = max(-VISION_MAX_VY_SPEED, min(VISION_MAX_VY_SPEED, vy_vision))
                    send_cmd(f"joy {vx_corr:.2f} {vy_vision:.2f} 0.0 0")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": f"Fase 2: Centering X ({err_px:.0f} px)"})
                
                time.sleep(interval)
                continue

            # ==========================================
            # FASE 3: ARM 51 (AMBIL) via U2D2
            # ==========================================
            elif phase == 3:
                socketio.emit('auto_status', {"status": "RUNNING", "msg": "Fase 3: Turunkan Lengan (Arm 51)..."})
                print("[AUTO] Fase 3: Mengirim perintah ke AX-18A derajat 53 via U2D2.")
                if dxl_ax18a:
                    try:
                        dxl_ax18a.set_torque(4, True)
                        dxl_ax18a.set_goal_position(4, int(53 * 3.41), speed=150)
                    except Exception as e:
                        print(f"[AUTO] ⚠️ Error Servo Fase 3: {e}")
                time.sleep(1.0) # Tunggu servo bergerak
                robot_state["auto_phase"] = 4
                print("[AUTO] Fase 3 Selesai! Lanjut Fase 4 (Vision Center XY).")
                continue

            # ==========================================
            # FASE 4: VISION CENTER XY MERAYAP DEKAT (Lidar Mati)
            # ==========================================
            elif phase == 4:
                # DETEKSI HILANG SESAAT (Kamera Autofocus blur) - pakai "last command memory"
                if err_px is None or err_y_px is None:
                    p4_miss = robot_state.get("p4_no_detect_count", 0) + 1
                    robot_state["p4_no_detect_count"] = p4_miss
                    if p4_miss <= 5:  # Toleransi 5 frame (~0.5 detik)
                        last_cmd = robot_state.get("p4_last_cmd", "stop")
                        send_cmd(last_cmd)
                        socketio.emit('auto_status', {"status": "RUNNING", "msg": f"Fase 4: Target hilang sesaat (AF?), hold {p4_miss}/5..."})
                    else:
                        send_cmd("stop")
                        socketio.emit('auto_status', {"status": "RUNNING", "msg": "Fase 4: Target hilang, menunggu..."})
                    time.sleep(interval)
                    continue

                # Reset counter ketika deteksi kembali
                robot_state["p4_no_detect_count"] = 0

                # LOGIKA D-PAD (Merayap pelan konstan, tidak pakai P-Gain)
                vx_vision = 0.0
                vy_vision = 0.0
                
                # 1. Kalau X melenceng, prioritaskan geser Kiri/Kanan pelan
                if err_px > 45:
                    vy_vision = -0.20  # Geser Kanan pelan
                elif err_px < -45:
                    vy_vision = 0.20   # Geser Kiri pelan
                
                # 2. Kalau X aman, fokus merayap Maju/Mundur (Kamera belakang -> Y negatif = jauh -> harus mundur)
                elif err_y_px < -25:
                    vx_vision = -0.21  # Mundur konstan
                elif err_y_px > 25:
                    vx_vision = 0.18   # Maju konstan

                # JIKA SUDAH PAS
                if abs(err_px) <= 45 and abs(err_y_px) <= 25:
                    send_cmd("stop")
                    print("[AUTO] Fase 4 Selesai! Target XY Pas.")
                    robot_state["auto_phase"] = 5
                    continue
                else:
                    # Matikan (Wz) pada joy, kita mengandalkan IMU Lock internal STM32
                    cmd = f"joy {vx_vision:.2f} {vy_vision:.2f} 0.0 0"
                    robot_state["p4_last_cmd"] = cmd  # Simpan perintah terakhir
                    send_cmd(cmd)
                    socketio.emit('auto_status', {
                        "status": "RUNNING", 
                        "msg": f"Fase 4: Merayap Kamera (X:{err_px} Y:{err_y_px})"
                    })
                
                time.sleep(interval)
                continue

            # ==========================================
            # FASE 5: TOF ALIGNMENT (Mundur & Luruskan Pantat)
            # ==========================================
            elif phase == 5:
                t1 = robot_state.get("tof_1") # Blk-Kanan
                t2 = robot_state.get("tof_2") # Blk-Kiri
                
                # Jika data belum masuk atau error (2000cm), mundur perlahan buta
                if t1 is None or t2 is None or t1 > 100 or t2 > 100:
                    send_cmd("joy -0.15 0.0 0.0 0")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": "Fase 5: Blind Backup (Menunggu ToF...)"})
                    time.sleep(interval)
                    continue
                
                diff = t1 - t2
                avg_dist = (t1 + t2) / 2.0
                
                vx = 0.0
                vy = 0.0
                wz = 0.0
                
                # Luruskan orientasi pantat robot ke dinding silo
                if diff > 1.0:
                    wz = -0.15  # Kanan lebih jauh -> Putar Kanan (CW)
                elif diff < -1.0:
                    wz = 0.15   # Kiri lebih jauh -> Putar Kiri (CCW)
                
                # Dekati silo sampai jarak 3.5 cm
                if avg_dist > 4.0:
                    vx = -0.15
                elif avg_dist < 3.2:
                    vx = 0.15
                    
                # Jika sudah lurus (selisih < 1cm) dan jarak pas (3.2 - 4.0 cm)
                if abs(diff) <= 1.0 and 3.2 <= avg_dist <= 4.0:
                    send_cmd("stop")
                    print("[AUTO] Fase 5 Selesai! Posisi capit sudah sangat pas.")
                    robot_state["auto_phase"] = 6
                    continue
                else:
                    cmd = f"joy {vx:.2f} {vy:.2f} {wz:.2f} 0"
                    send_cmd(cmd)
                    socketio.emit('auto_status', {
                        "status": "RUNNING", 
                        "msg": f"Fase 5: ToF Align (Jarak:{avg_dist:.1f}cm Selisih:{diff:.1f}cm)"
                    })
                    time.sleep(interval)
                    continue

            # ==========================================
            # FASE 6: CAPIT (grip_toggle)
            # ==========================================
            elif phase == 6:
                socketio.emit('auto_status', {"status": "RUNNING", "msg": "Fase 6: Menjepit Target!"})
                print("[AUTO] Fase 6: Menjepit.")
                send_cmd("grip_toggle")
                time.sleep(0.5) # Tunggu pneumatic bereaksi
                robot_state["auto_phase"] = 7
                continue

            # ==========================================
            # FASE 7: CABUT (Arm 20) via U2D2 DENGAN GETAR
            # ==========================================
            elif phase == 7:
                socketio.emit('auto_status', {"status": "RUNNING", "msg": "Fase 7: Mencabut sambil GETAR..."})
                print("[AUTO] Fase 7: Cabut AX-18A derajat 20 via U2D2 + Getar Maju-Mundur.")
                if dxl_ax18a:
                    try:
                        dxl_ax18a.set_torque(4, True)
                        dxl_ax18a.set_goal_position(4, int(20 * 3.41), speed=250)
                    except Exception as e:
                        print(f"[AUTO] ⚠️ Error Servo Fase 7: {e}")
                
                # EFEK GETAR KIRI-KANAN
                for _ in range(3):
                    send_cmd("joy 0.0 0.2 0.0 0")
                    time.sleep(0.1)
                    send_cmd("joy 0.0 -0.2 0.0 0")
                    time.sleep(0.1)
                send_cmd("stop")
                
                socketio.emit('auto_status', {"status": "RUNNING", "msg": "Fase 7: Menahan cabutan..."})
                time.sleep(1.0)
                robot_state["auto_phase"] = 8
                continue

            # ==========================================
            # FASE 8: MENJAUH MAJU SAMPAI TOF 30cm
            # ==========================================
            elif phase == 8:
                t1 = robot_state.get("tof_1", 2000)
                t2 = robot_state.get("tof_2", 2000)
                avg_dist = (t1 + t2) / 2.0

                if avg_dist < 30.0:
                    v_maju = 0.30 if avg_dist < 20.0 else 0.20
                    send_cmd(f"joy {v_maju:.2f} 0.0 0.0 0")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": f"Fase 8: Menjauh ({avg_dist:.1f}cm < 30cm)"})
                else:
                    send_cmd("stop")
                    print("[AUTO] Fase 8 Selesai! Sudah menjauh 30cm.")
                    robot_state["auto_phase"] = 9
                
                time.sleep(interval)
                continue

            # ==========================================
            # FASE 9: NORMAL (Arm 153) via U2D2
            # ==========================================
            elif phase == 9:
                socketio.emit('auto_status', {"status": "RUNNING", "msg": "Fase 9: Posisi Normal (Arm 153)..."})
                print("[AUTO] Fase 9: Normal AX-18A derajat 153 via U2D2.")
                if dxl_ax18a:
                    try:
                        dxl_ax18a.set_torque(4, True)
                        dxl_ax18a.set_goal_position(4, int(153 * 3.41), speed=150)
                    except Exception as e:
                        print(f"[AUTO] ⚠️ Error Servo Fase 8: {e}")
                time.sleep(1.0)
                robot_state["auto_phase"] = 10
                continue

            # ==========================================
            # FASE 10: MENDEKAT MUNDUR DROP-OFF (ToF 7cm)
            # ==========================================
            elif phase == 10:
                t1 = robot_state.get("tof_1")
                t2 = robot_state.get("tof_2")

                if t1 is None or t2 is None or t1 > 100 or t2 > 100:
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": "Fase 10: Blind Drop Approach..."})
                    send_cmd("joy -0.14 0.0 0.0 0")
                    time.sleep(interval)
                    continue

                avg_dist = (t1 + t2) / 2.0
                diff = t1 - t2

                # Auto-Align sekalian mundur
                wz = 0.0
                if diff > 1.0:
                    wz = -0.15
                elif diff < -1.0:
                    wz = 0.15

                if avg_dist > 7.0:
                    v_mundur = -0.20 if avg_dist > 15.0 else -0.15
                    send_cmd(f"joy {v_mundur:.2f} 0.0 {wz:.2f} 0")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": f"Fase 10: ToF Drop-off ({avg_dist:.1f}cm)"})
                else:
                    send_cmd("stop")
                    time.sleep(0.15)
                    print("[AUTO] FASE 10 SELESAI! SEMUA SEKUEN BERHASIL!")
                    robot_state["auto_status"] = "DONE"
                    robot_state["vision_active"] = False
                    robot_state["ready_to_drop"] = True
                    socketio.emit('drop_ready', {"ready": True})
                    socketio.emit('auto_status', {"status": "DONE", "msg": "✅ FULL SEQUENCE COMPLETED! Tekan tombol Lepas Capit."})
                    break
                
                time.sleep(interval)
                continue
            # elif phase == 10:
            #     if dist < 0.8:
            #         v_mundur = 0.25
                
            #     else:
            #         send_cmd("stop")
            #         print("[AUTO] Fase 8: Normal AX-18A derajat 153 via U2D2.")
            #         send_cmd(f"joy {v_mundur:.2f} 0.0 0.0 0")
            #         socketio.emit('auto_status', {"status": "RUNNING", "msg": f"Fase 10: Maju ({dist*100:.1f}cm > 2m)"})
            #         break

            #     time.sleep(interval)
            #     continue
                


    except Exception as e:
        print(f"[AUTO] Error: {e}")
        send_cmd("stop")
    finally:
        robot_state["auto_running"] = False
        if robot_state["auto_status"] != "DONE":
            robot_state["auto_status"] = "STOPPED"
            socketio.emit('auto_status', {"status": "STOPPED", "msg": "Dihentikan / Error (Cek Log)."})

# ========================================================================
# THREAD: PROXIMITY WEAPON AUTO CONTROL (ENTRY ZONE STATE MACHINE)
# ========================================================================
# Target Jarak ToF
EZ_T3_TARGET        = 11  # ToF Kanan target (cm)
EZ_T2_MUNDUR_TARGET = 26.0   # ToF Blk-Kiri mundur awal (cm)
EZ_T2_APPROACH      = 13.0   # ToF Blk-Kiri approach capit (cm)
EZ_T2_MAJU_OK       = 38.0   # ToF Blk-Kiri maju setelah berhasil (cm)
EZ_T2_MAJU_FAIL     = 26.0   # ToF Blk-Kiri maju setelah gagal (cm)
# Toleransi
EZ_T3_TOL           = 1.0    # Toleransi kanan (cm)
EZ_T2_TOL           = 1.5    # Toleransi blk-kiri (cm)
EZ_YAW_TOL          = 1    # Toleransi yaw IMU (derajat)
# Kecepatan
EZ_GESER_SPD        = 0.20   # Geser kiri cari proximity (Dinaikkan biar motor gak stall/nyerong)
EZ_GESER_SLOW       = 0.16   # Geser pelan saat satu sensor deteksi / merayap cari tiang (0.11 biar roda nggak stall tapi tetap pelan)
EZ_MUNDUR_SPD       = 0.28   # Mundur normal P2 (Diturunkan dari 0.38 agar tidak terlalu nyentak)
EZ_MUNDUR_SLOW      = 0.18   # Mundur pelan P2 dekat target (Biar presisi pas ngerem ke 26cm)
EZ_MUNDUR_APPROACH  = 0.18   # Mundur pelan khusus P4 (Mendekati halangan/capit ke 10cm)
EZ_MAJU_SPD         = 0.25   # Maju normal
EZ_MAJU_SLOW        = 0.18   # Maju pelan dekat target
EZ_MAJU_APPROACH    = 0.15   # Maju pelan khusus P4
EZ_YAW_CORR_SPD     = 0.10   # Koreksi yaw (wz)
EZ_VY_CORR_SPD      = 0.08   # Koreksi lateral (vy) saat maju/mundur
EZ_CENTER_CONFIRM   = 1      # Jika 1 kali langsung center, tidak usah dikoreksi lagi
PROX_INTERVAL       = 0.1    # 10 Hz

# Setting Kecepatan Servo AX-18A (Max 1023)
# Hati-hati: Makin cepat makin gampang panas (overheat di 70°C)
EZ_SERVO_SPEED      = 400    # Kecepatan normal (naik/turun biasa)
EZ_SERVO_FAST       = 250    # Kecepatan ngebut (untuk hentakan cabut weapon)

def proximity_control_thread():
    global robot_state
    robot_state["prox_running"]      = True
    robot_state["prox_do_capit"]     = False
    robot_state["prox_do_next"]      = False
    robot_state["prox_do_lanjut"]    = False
    robot_state["prox_do_retry"]     = False
    robot_state["prox_center_wait"]  = False
    robot_state["prox_capit_wait"]   = False
    robot_state["prox_drop_wait"]    = False
    robot_state["prox_sensor_active"]= False
    robot_state["ready_to_drop"]     = False
    robot_state["ez_weapon_ok"]      = False
    robot_state["ez_weapon_capit"]   = False
    robot_state["ez_weapon_next"]    = False
    socketio.emit('prox_sensor_state', {"active": False})
    prox_phase = "P1"
    ez_initial_yaw = None  # Simpan yaw awal untuk koreksi orientasi
    socketio.emit('auto_status', {"status": "RUNNING", "msg": "Proximity Weapon: Mulai..."})
    print("[PROX] Thread dimulai.")
    try:
        while robot_state["prox_running"]:
            # Cek sinyal Entry Zone dari tombol web
            if robot_state.get("prox_do_entry_zone"):
                robot_state["prox_do_entry_zone"] = False
                prox_phase = "P_ENTRY"
                robot_state["p_entry_locked_y"] = robot_state.get("enc_y", 0.0)
                robot_state["p_entry_locked_yaw"] = robot_state.get("imu_yaw", 0.0)

            prl  = robot_state["prox_left"]
            prr  = robot_state["prox_right"]

            # ==============================================================
            # P_ENTRY: ENTRY ZONE 1 — Hanya geser sampai ToF Kanan = 11cm
            # ==============================================================
            if prox_phase == "P_ENTRY":
                t3 = robot_state.get("tof_3")  # Kanan

                if t3 is None or t3 > 150:
                    send_cmd("stop")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": "Entry Zone 1: Menunggu Sensor ToF Kanan..."})
                    time.sleep(PROX_INTERVAL)
                    continue

                err_y = t3 - EZ_T3_TARGET
                if abs(err_y) <= EZ_T3_TOL:
                    send_cmd("stop")
                    print(f"[ENTRY] Entry Zone 1 Selesai! Kanan={t3:.1f}cm")
                    robot_state["prox_running"] = False
                    socketio.emit('auto_status', {"status": "DONE", "msg": f"✅ Entry Zone 1 Selesai! (Kanan: {t3:.1f}cm)"})
                    continue

                # Geser ke kanan (vy positif) jika terlalu jauh, ke kiri jika terlalu dekat
                if err_y > 0:
                    vy = 0.20 if err_y > 10.0 else 0.15
                else:
                    vy = -0.20 if err_y < -10.0 else -0.15

                # ODOMETRY LOCK: Koreksi maju/mundur (vx) pakai encoder Y agar tidak melayang (drift)
                locked_y = robot_state.get("p_entry_locked_y", 0.0)
                current_y = robot_state.get("enc_y", 0.0)
                y_err = locked_y - current_y 
                vx = y_err * 0.0001  # Kp untuk odometry Y
                vx = max(-0.15, min(0.15, vx))

                # ODOMETRY LOCK: Koreksi kemiringan (wz) pakai IMU Yaw agar tidak miring (skew)
                locked_yaw = robot_state.get("p_entry_locked_yaw", 0.0)
                current_yaw = robot_state.get("imu_yaw", 0.0)
                yaw_err = current_yaw - locked_yaw
                while yaw_err > 180: yaw_err -= 360
                while yaw_err < -180: yaw_err += 360
                
                wz = 0.0
                if abs(yaw_err) > 1.0:
                    wz = -yaw_err * 0.05
                    wz = max(-0.15, min(0.15, wz))

                send_cmd(f"joy {vx:.2f} {vy:.2f} {wz:.2f} 0")
                socketio.emit('auto_status', {"status": "RUNNING", "msg": f"Entry Zone 1: Geser (Kanan:{t3:.1f}cm → {EZ_T3_TARGET}cm)"})
                time.sleep(PROX_INTERVAL)
                continue

            # ==============================================================
            # P1: ARM NAIK KE 51° (POSISI AMBIL)
            # ==============================================================
            elif prox_phase == "P1":
                send_cmd("enc_off")  # MATIKAN FITUR LOCK ENCODER FIRMWARE! Biar gak di-override maju/mundur.
                socketio.emit('auto_status', {"status": "RUNNING", "msg": "P1: Naikkan Lengan (Arm 51°)..."})
                if dxl_ax18a:
                    try:
                        dxl_ax18a.set_torque(4, True)
                        dxl_ax18a.set_goal_position(4, int(51 * 3.41), speed=450)
                    except Exception as e:
                        print(f"[PROX-P1] Error servo: {e}")
                
                # Tunggu sejenak agar servo selesai naik dan robot stabil sebelum ngebut mundur
                time.sleep(0.8)

                # Arm sudah di posisi kerja → aktifkan sensor proximity
                robot_state["prox_sensor_active"] = True
                socketio.emit('prox_sensor_state', {"active": True})
                # Simpan yaw awal untuk koreksi orientasi di fase-fase berikutnya
                ez_initial_yaw = robot_state.get("imu_yaw", 0.0)
                ez_initial_y = robot_state.get("enc_y", 0.0)
                ez_initial_x = robot_state.get("enc_x", 0.0)
                robot_state["p2_tof_active"] = False  # Reset flag ToF untuk P2
                print(f"[PROX-P1] Arm naik — sensor proximity AKTIF. Yaw awal: {ez_initial_yaw:.1f}°")
                prox_phase = "P2"
                continue

            # ==============================================================
            # P2: MUNDUR SAMPAI TOF BLK-KIRI = 46cm (jaga T3 kanan = 11cm)
            # ==============================================================
            elif prox_phase == "P2":
                t2 = robot_state.get("tof_2")  # Blk-Kiri
                t3 = robot_state.get("tof_3")  # Kanan
                current_yaw = robot_state.get("imu_yaw", 0.0)

                # Cek range normal setelah aktif (jaga-jaga kalau lost track)
                if t2 is None or t2 > 85:
                    send_cmd("joy -0.20 0.0 0.0 0")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": f"P2: ToF Lost track (>85cm), maju/mundur cari pantulan..."})
                    time.sleep(PROX_INTERVAL)
                    continue

                # Hitung error
                err_mundur = t2 - EZ_T2_MUNDUR_TARGET

                # ODOMETRY LOCK: Koreksi geser (vy) pakai encoder X agar tidak melayang (drift) ke kiri/kanan saat maju/mundur
                locked_x = ez_initial_x if ez_initial_yaw is not None else 0.0
                current_x = robot_state.get("enc_x", 0.0)
                x_err = locked_x - current_x
                vy = x_err * 0.0001  # Kp untuk odometry X
                vy = max(-0.15, min(0.15, vy))

                # Koreksi yaw (wz) jaga orientasi sejajar
                wz = 0.0
                if ez_initial_yaw is not None:
                    yaw_err = current_yaw - ez_initial_yaw
                    while yaw_err > 180: yaw_err -= 360
                    while yaw_err < -180: yaw_err += 360
                    if abs(yaw_err) > 0.5:
                        wz = -yaw_err * 0.03
                        wz = max(-0.15, min(0.15, wz))

                # Cek target
                if abs(err_mundur) <= EZ_T2_TOL:
                    send_cmd("stop")
                    print(f"[PROX-P2] Mundur selesai! Blk-Kiri={t2:.1f}cm")
                    
                    # Jarak geser buta (odometry) spesifik per weapon dari titik awal Start
                    # Anda bisa mengubah angka-angka ini jika kurang pas di lapangan
                    SHIFT_DISTANCES = {
                        2: 0.08, # Geser 8cm ke Weapon 2
                        3: 0.28, # Geser 28cm ke Weapon 3
                        4: 0.48, # Geser 48cm ke Weapon 4
                        5: 0.68, # Geser 68cm ke Weapon 5
                        6: 0.88  # Geser 88cm ke Weapon 6
                    }
                    weapon_target = robot_state.get("weapon_target", 2)
                    target_geser_m = SHIFT_DISTANCES.get(weapon_target, 0.0)
                    
                    robot_state["p3_locked_y"] = robot_state.get("enc_y", 0.0)
                    
                    if target_geser_m > 0:
                        prox_phase = "P2_SHIFT_SILO"
                        robot_state["p2_shift_start_x"] = robot_state.get("enc_x", 0.0)
                        robot_state["p2_shift_target_m"] = target_geser_m
                        print(f"[PROX-P2] Lanjut P2_SHIFT_SILO geser {target_geser_m}m")
                    else:
                        prox_phase = "P3"
                        robot_state["p3_center_count"] = 0
                    continue

                # Mundur (vx negatif) atau maju koreksi
                if err_mundur > 0:
                    vx = -EZ_MUNDUR_SPD if err_mundur > 20.0 else -EZ_MUNDUR_SLOW
                else:
                    vx = EZ_MAJU_SLOW

                kan_str = f"{t3:.1f}" if t3 else "?"
                send_cmd(f"joy {vx:.2f} {vy:.2f} {wz:.2f} 0")
                socketio.emit('auto_status', {"status": "RUNNING",
                    "msg": f"P2: Mundur (Blk:{t2:.1f}→{EZ_T2_MUNDUR_TARGET}cm Kan:{kan_str}cm)"})
                time.sleep(PROX_INTERVAL)
                continue

            # ==============================================================
            # P2_SHIFT_SILO: GESER BUTA KE KOORDINAT WEAPON TARGET
            # ==============================================================
            elif prox_phase == "P2_SHIFT_SILO":
                target_geser_m = robot_state.get("p2_shift_target_m", 0.0)
                start_x = robot_state.get("p2_shift_start_x", 0.0)
                current_x = robot_state.get("enc_x", 0.0)
                
                # Jarak yang sudah ditempuh (konversi pulsa ke meter)
                # 1 Pulsa = 0.006292 cm = 0.00006292 meter
                dist_moved = abs(current_x - start_x) * 0.00006292
                
                if dist_moved >= target_geser_m:
                    send_cmd("stop")
                    print(f"[PROX-P2_SHIFT] Selesai geser buta {dist_moved:.2f}m")
                    prox_phase = "P3"
                    robot_state["p3_center_count"] = 0
                    robot_state["p3_locked_y"] = robot_state.get("enc_y", 0.0)
                    continue
                
                # Kecepatan geser kiri
                vy = -EZ_GESER_SPD
                
                # Pertahankan yaw pakai IMU
                wz = 0.0
                current_yaw = robot_state.get("imu_yaw", 0.0)
                if ez_initial_yaw is not None:
                    yaw_err = current_yaw - ez_initial_yaw
                    while yaw_err > 180: yaw_err -= 360
                    while yaw_err < -180: yaw_err += 360
                    if abs(yaw_err) > 0.5:
                        wz = -yaw_err * 0.03
                        wz = max(-0.15, min(0.15, wz))
                        
                # Lock Y pakai odometry agar tidak melayang maju mundur
                locked_y = robot_state.get("p3_locked_y", 0.0)
                current_y = robot_state.get("enc_y", 0.0)
                y_err = locked_y - current_y
                vx = y_err * 0.0001
                vx = max(-0.15, min(0.15, vx))
                
                send_cmd(f"joy {vx:.2f} {vy:.2f} {wz:.2f} 0")
                socketio.emit('auto_status', {"status": "RUNNING", "msg": f"P2_SHIFT: Geser ke Silo ({(dist_moved*100):.0f}/{(target_geser_m*100):.0f}cm)..."})
                time.sleep(PROX_INTERVAL)
                continue

            # ==============================================================
            # P3: GESER KIRI CARI PROXIMITY CENTER (ToF+IMU koreksi sejajar)
            # ==============================================================
            elif prox_phase == "P3":
                t1 = robot_state.get("tof_1")  # Blk-Kanan
                t2 = robot_state.get("tof_2")  # Blk-Kiri
                current_yaw = robot_state.get("imu_yaw", 0.0)

                # Gunakan murni IMU untuk menjaga orientasi
                wz = 0.0
                if ez_initial_yaw is not None:
                    yaw_err = current_yaw - ez_initial_yaw
                    while yaw_err > 180: yaw_err -= 360
                    while yaw_err < -180: yaw_err += 360
                    if abs(yaw_err) > 0.5:
                        wz = -yaw_err * 0.03
                        wz = max(-0.15, min(0.15, wz))

                # ODOMETRY LOCK: Di P3 kita geser kiri (vy). Agar tidak melayang (drift) maju/mundur,
                # kita kunci vx menggunakan Encoder Y (odometry murni, tanpa ToF!)
                locked_y = robot_state.get("p3_locked_y", 0.0)
                current_y = robot_state.get("enc_y", 0.0)
                y_err = locked_y - current_y
                vx = y_err * 0.0001  # Kp untuk koreksi drift
                vx = max(-0.15, min(0.15, vx))

                # Logika geser berdasarkan proximity
                if prl == 0 and prr == 0:
                    # KEDUANYA DETEKSI → CENTER!
                    robot_state["p3_center_count"] = robot_state.get("p3_center_count", 0) + 1
                    send_cmd("stop")
                else:
                    robot_state["p3_center_count"] = 0

                    if prl == 0 and prr != 0:
                        # Kiri deteksi duluan → lanjut merayap kiri pelan
                        send_cmd(f"joy {vx:.2f} -{EZ_GESER_SLOW:.2f} {wz:.2f} 0")
                        socketio.emit('auto_status', {"status": "RUNNING", "msg": "P3: ⚠ Kiri deteksi — merayap kiri..."})
                    elif prr == 0 and prl != 0:
                        # Kanan deteksi → kebablasan → koreksi kanan
                        send_cmd(f"joy {vx:.2f} {EZ_GESER_SLOW:.2f} {wz:.2f} 0")
                        socketio.emit('auto_status', {"status": "RUNNING", "msg": "P3: ⚠ Kebablasan — koreksi kanan..."})
                    else:
                        t1_str = f"{t1:.0f}" if t1 else "?"
                        t2_str = f"{t2:.0f}" if t2 else "?"
                        # Karena sering kebablasan ke kiri di P2, kita merayap pelan ke KANAN (positif)
                        send_cmd(f"joy {vx:.2f} {EZ_GESER_SLOW:.2f} {wz:.2f} 0")
                        socketio.emit('auto_status', {"status": "RUNNING", "msg": f"P3: Geser KANAN merayap T1:{t1_str} T2:{t2_str}cm"})

                # CENTER TERDETEKSI → Langsung ke P4 tanpa konfirmasi!
                center_count = robot_state.get("p3_center_count", 0)
                if center_count >= EZ_CENTER_CONFIRM:
                    robot_state["p3_center_count"] = 0
                    send_cmd("stop")
                    # Lock posisi X untuk P4 agar tidak geser saat mundur approach
                    robot_state["p4_locked_x"] = robot_state.get("enc_x", 0.0)
                    socketio.emit('auto_status', {"status": "RUNNING",
                        "msg": "✅ CENTER! Auto lanjut P4 (Approach Capit)..."})
                    socketio.emit('proximity_center', {"ready": True})
                    prox_phase = "P4"
                    continue

                time.sleep(PROX_INTERVAL)
                continue

            # ==============================================================
            # P3w: MENUNGGU PERINTAH CAPIT ATAU NEXT
            # ==============================================================
            elif prox_phase == "P3w":
                # Kunci murni di P3w: Sekali center, langsung diam. Walaupun karena momentum
                # sensor terlepas sedikit, JANGAN kembali ke P3 untuk mengoreksi!
                send_cmd("stop")
                
                # Update UI jika lepas (hanya visual, state tetap P3w)
                if prl != 0 or prr != 0:
                    socketio.emit('proximity_center', {"ready": False})
                else:
                    socketio.emit('proximity_center', {"ready": True})
                if robot_state["prox_do_capit"]:
                    robot_state["prox_do_capit"] = False
                    robot_state["prox_center_wait"] = False
                    # Lock posisi X untuk P4 agar saat mundur approach tidak geser kiri/kanan
                    robot_state["p4_locked_x"] = robot_state.get("enc_x", 0.0)
                    prox_phase = "P4"
                    continue
                if robot_state["prox_do_next"]:
                    robot_state["prox_do_next"] = False
                    robot_state["prox_center_wait"] = False
                    socketio.emit('proximity_center', {"ready": False})
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": "⏭ Geser ke silo berikutnya..."})
                    robot_state["p3_center_count"] = 0
                    prox_phase = "P3"
                    continue
                time.sleep(PROX_INTERVAL)
                continue

            # ==============================================================
            # P4: MUNDUR APPROACH KE 26cm (mendekati weapon)
            # ==============================================================
            elif prox_phase == "P4":
                t1 = robot_state.get("tof_1")  # Blk-Kanan
                t2 = robot_state.get("tof_2")
                t3 = robot_state.get("tof_3")
                current_yaw = robot_state.get("imu_yaw", 0.0)

                if t2 is None or t2 > 150:
                    send_cmd("joy -0.10 0.0 0.0 0")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": "P4: Blind approach (Menunggu ToF...)"})
                    time.sleep(PROX_INTERVAL)
                    continue

                err_approach = t2 - EZ_T2_APPROACH

                # ODOMETRY LOCK: Koreksi geser (vy) pakai encoder X agar tidak melayang ke kiri/kanan
                locked_x = robot_state.get("p4_locked_x", 0.0)
                current_x = robot_state.get("enc_x", 0.0)
                x_err = locked_x - current_x
                vy = x_err * 0.0001
                vy = max(-0.15, min(0.15, vy))

                # Gunakan murni IMU untuk menjaga orientasi tetap lurus
                wz = 0.0
                if ez_initial_yaw is not None:
                    yaw_err = current_yaw - ez_initial_yaw
                    while yaw_err > 180: yaw_err -= 360
                    while yaw_err < -180: yaw_err += 360
                    if abs(yaw_err) > 0.5:
                        wz = -yaw_err * 0.03
                        wz = max(-0.15, min(0.15, wz))

                if abs(err_approach) <= EZ_T2_TOL:
                    send_cmd("stop")
                    print(f"[PROX-P4] Approach selesai! Blk-Kiri={t2:.1f}cm")
                    prox_phase = "P5"
                    continue

                if err_approach > 0:
                    vx = -EZ_MUNDUR_APPROACH
                else:
                    vx = EZ_MAJU_APPROACH

                send_cmd(f"joy {vx:.2f} {vy:.2f} {wz:.2f} 0")
                socketio.emit('auto_status', {"status": "RUNNING",
                    "msg": f"P4: Approach (Blk:{t2:.1f}→{EZ_T2_APPROACH}cm)"})
                time.sleep(PROX_INTERVAL)
                continue

            # ==============================================================
            # P5: CAPIT (grip_toggle)
            # ==============================================================
            elif prox_phase == "P5":
                socketio.emit('auto_status', {"status": "RUNNING", "msg": "P5: Capit! Menjepit weapon..."})
                print("[PROX-P5] Capit!")
                send_cmd("grip_toggle")
                time.sleep(0.6)
                prox_phase = "P6"
                continue

            # ==============================================================
            # P6: CABUT (ARM 20°) + GOYANG KIRI-KANAN
            # ==============================================================
            elif prox_phase == "P6":
                socketio.emit('auto_status', {"status": "RUNNING", "msg": "P6: Cabut (Arm 20°) + Goyang..."})
                print("[PROX-P6] Cabut + Goyang")
                if dxl_ax18a:
                    try:
                        dxl_ax18a.set_torque(4, True)
                        dxl_ax18a.set_goal_position(4, int(20 * 3.41), speed=EZ_SERVO_FAST)
                    except Exception as e:
                        print(f"[PROX-P6] Error servo: {e}")

                # Goyang kiri-kanan cepat
                for _ in range(2):
                    send_cmd("joy 0.0 0.20 0.0 0")
                    time.sleep(0.08)
                    send_cmd("joy 0.0 -0.20 0.0 0")
                    time.sleep(0.08)
                send_cmd("stop")
                time.sleep(0.8)  # Tunggu arm settle
                prox_phase = "P7_CHECK"
                continue

            # ==============================================================
            # P7_CHECK: CEK PROXIMITY SETELAH CABUT
            # ==============================================================
            elif prox_phase == "P7_CHECK":
                chk_prl = robot_state["prox_left"]
                chk_prr = robot_state["prox_right"]

                if chk_prl == 0 and chk_prr == 0:
                    # CENTER → BERHASIL! Weapon masih tercengkram
                    print(f"[PROX-P7] BERHASIL — proximity CENTER (PRL={chk_prl}, PRR={chk_prr})")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": "✅ P7: Weapon tercengkram! Maju ke 57cm..."})
                    robot_state["p8_locked_x"] = robot_state.get("enc_x", 0.0)
                    robot_state["p8_start_y"] = robot_state.get("enc_y", 0.0)
                    prox_phase = "P8_OK"
                    continue
                else:
                    # TIDAK CENTER → gagal atau perlu evaluasi
                    print(f"[PROX-P7] TIDAK CENTER — PRL={chk_prl}, PRR={chk_prr}")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": "⚠️ P7: Tidak center! Maju ke 26cm..."})
                    robot_state["p8_locked_x"] = robot_state.get("enc_x", 0.0)
                    robot_state["p8_start_y"] = robot_state.get("enc_y", 0.0)
                    prox_phase = "P8_FAIL"
                    continue

            # ==============================================================
            # P8_OK: MAJU SAMPAI T2 = 57cm, LALU ARM 153° (SUKSES)
            # ==============================================================
            elif prox_phase == "P8_OK":
                start_y = robot_state.get("p8_start_y", 0.0)
                current_y = robot_state.get("enc_y", 0.0)
                current_yaw = robot_state.get("imu_yaw", 0.0)

                # Maju sejauh 43cm (0.43m) dari titik cabut
                dist_moved_y = abs(current_y - start_y) * 0.00006292
                err_dist = 0.43 - dist_moved_y

                if err_dist <= 0.01:
                    send_cmd("stop")
                    print(f"[PROX-P8_OK] Maju selesai! (Odometry: {dist_moved_y:.2f}m) → Arm 153°")
                    prox_phase = "P9_OK"
                    continue

                vx = EZ_MAJU_SPD if err_dist > 0.10 else EZ_MAJU_SLOW

                # Koreksi yaw
                wz = 0.0
                if ez_initial_yaw is not None:
                    yaw_err = current_yaw - ez_initial_yaw
                    while yaw_err > 180: yaw_err -= 360
                    while yaw_err < -180: yaw_err += 360
                    if abs(yaw_err) > 0.5:
                        wz = -yaw_err * 0.03
                        wz = max(-0.15, min(0.15, wz))

                # ODOMETRY LOCK: Koreksi geser (vy) pakai encoder X
                locked_x = robot_state.get("p8_locked_x", 0.0)
                current_x = robot_state.get("enc_x", 0.0)
                x_err = locked_x - current_x
                vy = x_err * 0.0001
                vy = max(-0.15, min(0.15, vy))

                send_cmd(f"joy {vx:.2f} {vy:.2f} {wz:.2f} 0")
                socketio.emit('auto_status', {"status": "RUNNING",
                    "msg": f"P8_OK: Maju ({dist_moved_y*100:.0f}/43cm)"})
                time.sleep(PROX_INTERVAL)
                continue

            # ==============================================================
            # P8_FAIL: MAJU SAMPAI T2 = 26cm, LALU ARM 51° (EVALUASI)
            # ==============================================================
            elif prox_phase == "P8_FAIL":
                start_y = robot_state.get("p8_start_y", 0.0)
                current_y = robot_state.get("enc_y", 0.0)
                current_yaw = robot_state.get("imu_yaw", 0.0)

                # Maju sejauh 12cm (0.12m) dari titik cabut
                dist_moved_y = abs(current_y - start_y) * 0.00006292
                err_dist = 0.12 - dist_moved_y

                if err_dist <= 0.01:
                    send_cmd("stop")
                    print(f"[PROX-P8_FAIL] Maju selesai! (Odometry: {dist_moved_y:.2f}m) → Arm 51° → Tunggu Web")
                    prox_phase = "P9_FAIL"
                    continue

                vx = EZ_MAJU_SPD if err_dist > 0.10 else EZ_MAJU_SLOW

                # Koreksi yaw
                wz = 0.0
                if ez_initial_yaw is not None:
                    yaw_err = current_yaw - ez_initial_yaw
                    while yaw_err > 180: yaw_err -= 360
                    while yaw_err < -180: yaw_err += 360
                    if abs(yaw_err) > 0.5:
                        wz = -yaw_err * 0.03
                        wz = max(-0.15, min(0.15, wz))

                # ODOMETRY LOCK: Koreksi geser (vy) pakai encoder X
                locked_x = robot_state.get("p8_locked_x", 0.0)
                current_x = robot_state.get("enc_x", 0.0)
                x_err = locked_x - current_x
                vy = x_err * 0.0001
                vy = max(-0.15, min(0.15, vy))

                send_cmd(f"joy {vx:.2f} {vy:.2f} {wz:.2f} 0")
                socketio.emit('auto_status', {"status": "RUNNING",
                    "msg": f"P8_FAIL: Maju ({dist_moved_y*100:.0f}/12cm)"})
                time.sleep(PROX_INTERVAL)
                continue

            # ==============================================================
            # P9_OK: ARM 153° (NORMAL) → LANJUT MUNDUR
            # ==============================================================
            elif prox_phase == "P9_OK":
                robot_state["prox_sensor_active"] = False
                socketio.emit('prox_sensor_state', {"active": False})
                socketio.emit('auto_status', {"status": "RUNNING", "msg": "P9: Posisi Normal (Arm 153°)..."})
                print("[PROX-P9_OK] Arm ke 153°")
                if dxl_ax18a:
                    try:
                        dxl_ax18a.set_torque(4, True)
                        dxl_ax18a.set_goal_position(4, int(153 * 3.41), speed=150)
                    except Exception as e:
                        print(f"[PROX-P9_OK] Error servo: {e}")
                time.sleep(1.0)
                prox_phase = "P10_RETREAT"
                continue

            # ==============================================================
            # P9_FAIL: ARM 51° → TUNGGU PERINTAH WEB
            # ==============================================================
            elif prox_phase == "P9_FAIL":
                socketio.emit('auto_status', {"status": "RUNNING", "msg": "P9_FAIL: Turunkan Arm ke 51°..."})
                if dxl_ax18a:
                    try:
                        dxl_ax18a.set_torque(4, True)
                        dxl_ax18a.set_goal_position(4, int(51 * 3.41), speed=150)
                    except Exception as e:
                        print(f"[PROX-P9_FAIL] Error servo: {e}")
                time.sleep(1.2)

                # Notify browser — tunggu perintah
                robot_state["prox_drop_wait"] = True
                robot_state["prox_center_wait"] = False
                socketio.emit('ez_weapon_wait', {
                    "msg": "⚠️ Weapon tidak center setelah cabut!\nTekan: CAPIT ULANG atau LANJUT (geser cari lagi)"
                })
                socketio.emit('auto_status', {"status": "WAIT_CMD",
                    "msg": "⚠️ Weapon gagal center! Arm 51° — Tunggu perintah..."})
                prox_phase = "P9_FAIL_WAIT"
                continue

            # ==============================================================
            # P9_FAIL_WAIT: MENUNGGU KEPUTUSAN OPERATOR
            # ==============================================================
            elif prox_phase == "P9_FAIL_WAIT":
                # Opsi 1: CAPIT ULANG → mundur ke 26cm, center, capit lagi
                if robot_state["ez_weapon_capit"]:
                    robot_state["ez_weapon_capit"] = False
                    robot_state["prox_drop_wait"] = False
                    socketio.emit('ez_weapon_wait', {"msg": None})
                    socketio.emit('auto_status', {"status": "RUNNING",
                        "msg": "Capit Ulang — mundur ke 26cm..."})
                    prox_phase = "P4"  # Kembali ke mundur approach
                    continue

                # Opsi 2: LANJUT / NEXT → lepas capit, arm 51°, geser kiri cari lagi
                if robot_state["ez_weapon_next"]:
                    robot_state["ez_weapon_next"] = False
                    robot_state["prox_drop_wait"] = False
                    socketio.emit('ez_weapon_wait', {"msg": None})

                    # Lepas capit
                    send_cmd("grip_toggle")
                    time.sleep(0.5)

                    # Arm sudah di 51° (dari P9_FAIL)
                    socketio.emit('auto_status', {"status": "RUNNING",
                        "msg": "Next — geser kiri cari weapon baru..."})
                    robot_state["p3_center_count"] = 0
                    prox_phase = "P3"  # Kembali ke geser kiri cari proximity
                    continue

                time.sleep(PROX_INTERVAL)
                continue

            # ==============================================================
            # P10_RETREAT: MUNDUR KE JARAK WEAPON UNTUK LEPAS CAPIT
            # ==============================================================
            elif prox_phase == "P10_RETREAT":
                t2 = robot_state.get("tof_2")
                current_yaw = robot_state.get("imu_yaw", 0.0)
                
                target_dist = robot_state.get("weapon_retreat_dist", 15.0)
                
                if t2 is None or t2 > 150:
                    send_cmd("joy 0.15 0.0 0.0 0")
                    socketio.emit('auto_status', {"status": "RUNNING", "msg": f"P10: Mundur ke target {target_dist}cm..."})
                    time.sleep(PROX_INTERVAL)
                    continue

                err_mundur = t2 - target_dist
                
                # Koreksi yaw
                wz = 0.0
                if ez_initial_yaw is not None:
                    yaw_err = current_yaw - ez_initial_yaw
                    while yaw_err > 180: yaw_err -= 360
                    while yaw_err < -180: yaw_err += 360
                    if abs(yaw_err) > 0.5:
                        wz = -yaw_err * 0.03
                        wz = max(-0.15, min(0.15, wz))

                if abs(err_mundur) <= EZ_T2_TOL:
                    send_cmd("stop")
                    print(f"[PROX-P10] Mundur selesai! Blk-Kiri={t2:.1f}cm (Target: {target_dist}cm)")
                    
                    robot_state["ready_to_drop"] = True
                    socketio.emit('drop_ready', {"ready": True})
                    socketio.emit('auto_status', {"status": "DONE", "msg": f"✅ Mundur selesai ({t2:.1f}cm). Tekan LEPAS CAPIT."})
                    break

                if err_mundur > 0:
                    vx = -0.20
                else:
                    vx = EZ_MAJU_SLOW

                # ODOMETRY LOCK: Koreksi geser (vy) pakai encoder X
                locked_x = robot_state.get("p8_locked_x", 0.0)
                current_x = robot_state.get("enc_x", 0.0)
                x_err = locked_x - current_x
                vy = x_err * 0.0001
                vy = max(-0.15, min(0.15, vy))

                send_cmd(f"joy {vx:.2f} {vy:.2f} {wz:.2f} 0")
                socketio.emit('auto_status', {"status": "RUNNING",
                    "msg": f"P10: Mundur Retreat (Blk:{t2:.1f}→{target_dist}cm)"})
                time.sleep(PROX_INTERVAL)
                continue

    except Exception as e:
        print(f"[PROX] Error: {e}")
        import traceback
        traceback.print_exc()
        send_cmd("stop")
    finally:
        robot_state["prox_running"]      = False
        robot_state["prox_center_wait"]  = False
        robot_state["prox_capit_wait"]   = False
        robot_state["prox_drop_wait"]    = False
        robot_state["prox_sensor_active"]= False
        socketio.emit('prox_sensor_state', {"active": False})
        socketio.emit('ez_weapon_wait',    {"msg": None})

# ── Proximity Socket Events ────────────────────────────────────────────────
@socketio.on('prox_cmd_start')
def on_prox_start(data=None):
    global prox_thread
    
    weapon_target = 2
    if data and "weapon" in data:
        try:
            weapon_target = int(data["weapon"])
        except ValueError:
            weapon_target = 2
            
    # --- Pengaturan Jarak Mundur (Retreat) sesuai Jenis Weapon ---
    RETREAT_FIST  = 14.0  # Untuk Weapon 2 dan 5
    RETREAT_PALM  = 10.2  # Untuk Weapon 3 dan 4
    RETREAT_SPEAR = 28.0  # Untuk Weapon 6

    robot_state["weapon_target"] = weapon_target
    if weapon_target in [2, 5]:
        robot_state["weapon_retreat_dist"] = RETREAT_FIST
    elif weapon_target in [3, 4]:
        robot_state["weapon_retreat_dist"] = RETREAT_PALM
    elif weapon_target == 6:
        robot_state["weapon_retreat_dist"] = RETREAT_SPEAR
    else:
        robot_state["weapon_retreat_dist"] = RETREAT_FIST

    if not robot_state["prox_running"]:
        prox_thread = threading.Thread(target=proximity_control_thread, daemon=True)
        prox_thread.start()
        print(f"[PROX] Thread dimulai. Target Weapon: {weapon_target} (Retreat: {robot_state['weapon_retreat_dist']}cm)")
        socketio.emit('auto_status', {"status": "RUNNING", "msg": f"Proximity mulai. Target: W{weapon_target} (Retreat {robot_state['weapon_retreat_dist']}cm)"})
        send_cmd("enc_off")
        print("[WS] Proximity thread dimulai.")
    else:
        socketio.emit('auto_status', {"status": "RUNNING", "msg": "Proximity sudah berjalan."})

@socketio.on('prox_cmd_entry_zone1')
def on_prox_entry_zone1():
    print("[WS] Menerima perintah ENTRY ZONE 1")
    send_cmd("enable")
    time.sleep(0.1)
    
    robot_state["prox_do_entry_zone"] = True
    
    global prox_thread
    if not robot_state.get("prox_running"):
        prox_thread = threading.Thread(target=proximity_control_thread, daemon=True)
        prox_thread.start()
        print("[WS] Proximity thread dimulai utk Entry Zone.")
    else:
        socketio.emit('auto_status', {"status": "RUNNING", "msg": "Menuju Entry Zone 1..."})

@socketio.on('prox_cmd_stop')
def on_prox_stop():
    robot_state["prox_running"] = False
    send_cmd("stop")
    socketio.emit('auto_status', {"status": "STOPPED", "msg": "🛑 Proximity dihentikan paksa."})
    socketio.emit('proximity_center', {"ready": False})
    print("[WS] Proximity dihentikan user.")

@socketio.on('prox_cmd_capit')
def on_prox_capit():
    if robot_state["prox_center_wait"]:
        robot_state["prox_do_capit"] = True
        print("[WS] Sinyal CAPIT diterima.")
    else:
        socketio.emit('auto_status', {"status": "WARNING", "msg": "⚠️ Robot belum CENTER, tidak bisa capit!"})

@socketio.on('prox_cmd_retry')
def on_prox_retry():
    """Coba lagi capit dari P7w (setelah auto-deteksi gagal di 20°)"""
    if robot_state["prox_drop_wait"]:
        robot_state["prox_do_retry"] = True
        print("[WS] Sinyal COBA LAGI CAPIT diterima.")
    else:
        socketio.emit('auto_status', {"status": "WARNING", "msg": "⚠️ Tidak dalam kondisi recovery."})

@socketio.on('prox_cmd_next_silo')
def on_prox_next():
    """Dipanggil dari P4w (skip silo) atau P7w (setelah gagal, lanjut silo lain)"""
    if robot_state["prox_center_wait"]:
        robot_state["prox_do_next"] = True
        print("[WS] Sinyal NEXT SILO dari P4w diterima.")
    elif robot_state["prox_drop_wait"]:
        robot_state["prox_do_next"] = True
        print("[WS] Sinyal NEXT SILO dari P7w diterima.")
    else:
        socketio.emit('auto_status', {"status": "WARNING", "msg": "⚠️ Tidak dalam kondisi yang tepat."})

@socketio.on('ez_cmd_weapon_capit')
def on_ez_weapon_capit():
    """Weapon gagal → Capit Ulang (mundur 26cm, re-center, capit lagi)"""
    if robot_state["prox_drop_wait"]:
        robot_state["ez_weapon_capit"] = True
        print("[WS] Sinyal CAPIT ULANG diterima.")
    else:
        socketio.emit('auto_status', {"status": "WARNING", "msg": "⚠️ Tidak dalam kondisi weapon wait."})

@socketio.on('ez_cmd_weapon_next')
def on_ez_weapon_next():
    """Weapon gagal → Next (lepas capit, geser kiri cari weapon baru)"""
    if robot_state["prox_drop_wait"]:
        robot_state["ez_weapon_next"] = True
        print("[WS] Sinyal NEXT WEAPON diterima.")
    else:
        socketio.emit('auto_status', {"status": "WARNING", "msg": "⚠️ Tidak dalam kondisi weapon wait."})

@socketio.on('btn_command')
def on_btn_command(data):
    cmd = data.get('cmd')
    if cmd == 'start_auto':
        if not robot_state["auto_running"]:
            global auto_thread
            auto_thread = socketio.start_background_task(auto_control_thread)
    elif cmd == 'stop_auto':
        robot_state["auto_running"] = False
        robot_state["auto_status"] = "IDLE"
        socketio.emit('auto_status', {"status": "IDLE", "msg": "Berhenti."})
        print("[WS] Auto-control dihentikan user.")
    elif cmd == 'reset':
        send_cmd("reset")
        robot_state["auto_running"] = False
        robot_state["auto_status"] = "IDLE"
        socketio.emit('auto_status', {"status": "IDLE", "msg": "Sistem STM32 di-reset (Encoder = 0)."})
        print("[WS] Reset STM32 dipanggil.")

# ========================================================================
# FLASK ROUTES & SOCKETIO EVENTS
# ========================================================================
@app.route('/')
def index_redirect():
    """Root: redirect ke halaman mode selection"""
    from flask import redirect
    return redirect('/select')

@app.route('/select')
def mode_select():
    html_path = os.path.join(BASE_DIR, 'mode_select.html')
    with open(html_path, 'r', encoding='utf-8') as f:
        return f.read()

@app.route('/camera')
def camera_dashboard():
    """Camera Weapon Mode — dashboard lama"""
    html_path = os.path.join(BASE_DIR, 'dashboard.html')
    with open(html_path, 'r', encoding='utf-8') as f:
        return f.read()

@app.route('/proximity')
def proximity_dashboard():
    """Proximity Weapon Mode — dashboard baru"""
    html_path = os.path.join(BASE_DIR, 'dashboard_proximity.html')
    with open(html_path, 'r', encoding='utf-8') as f:
        return f.read()

@socketio.on('connect')
def on_connect():
    global lidar_thread, stm32_thread, is_scanning
    print("[WS] Client terhubung.")
    with thread_lock:
        # Selalu coba restart jika thread mati
        if lidar_thread is None or not lidar_thread.is_alive():
            is_scanning = True
            lidar_thread = socketio.start_background_task(lidar_background_thread)
            print("[WS] Lidar thread dimulai.")
        if stm32_thread is None or not stm32_thread.is_alive():
            stm32_thread = socketio.start_background_task(stm32_reader_thread)
            print("[WS] STM32 thread dimulai.")
    socketio.emit('connection_info', {
        "lidar_port": lidar_port,
        "stm32_port": stm32_port,
        "u2d2_port": u2d2_port
    })

@socketio.on('cmd_reset')
def on_reset():
    print("[EVENT] Reset STM32 diterima.")
    send_cmd("enable") # Aktifkan motor kembali (kunci handbrake)
    send_cmd("reset")
    socketio.emit('auto_status', {"status": "STANDBY", "msg": "✅ Reset terkirim & Motor diaktifkan."})

@socketio.on('cmd_handbrake')
def on_handbrake():
    print("[EVENT] Lepas Handbrake diterima.")
    send_cmd("estop") # Matikan EN motor agar bisa digeser manual
    socketio.emit('auto_status', {"status": "IDLE", "msg": "🔓 Handbrake Dilepas (Bisa digeser manual)."})

def reconnect_u2d2():
    global u2d2_port, dxl_ax18a
    ports = serial.tools.list_ports.comports()
    u2d2_candidates = [p.device for p in ports if 'USB' in p.device and p.device not in [lidar_port, stm32_port]]
    if u2d2_candidates:
        u2d2_port = u2d2_candidates[0]
        try:
            dxl_ax18a = DynamixelAX(u2d2_port, baudrate=1000000)
            if dxl_ax18a.ping(4):
                dxl_ax18a.set_torque(4, True)
                print("[RECONNECT] ✅ Berhasil mendeteksi ulang Servo AX-18A!")
                return True
        except Exception as e:
            print(f"[RECONNECT] Gagal koneksi U2D2: {e}")
            dxl_ax18a = None
    return False

@socketio.on('cmd_servo_relax')
def on_servo_relax():
    global dxl_ax18a
    print("[EVENT] Lepas Servo diterima.")
    
    # Coba reconnect jika U2D2 sempat terputus
    if dxl_ax18a is None:
        if reconnect_u2d2():
            socketio.emit('auto_status', {"status": "INFO", "msg": "🔄 U2D2 berhasil disambungkan ulang!"})
            
    if dxl_ax18a:
        try:
            dxl_ax18a.set_torque(4, False)
            socketio.emit('auto_status', {"status": "IDLE", "msg": "🔌 Torsi Servo AX-18A Dilepas (Bisa digeser tangan)."})
        except Exception as e:
            print(f"[ERROR] U2D2 terputus / error: {e}")
            socketio.emit('auto_status', {"status": "ERROR", "msg": "❌ Kabel Servo/U2D2 terputus!"})
            dxl_ax18a = None  # Reset object agar bisa dideteksi ulang nanti
    else:
        socketio.emit('auto_status', {"status": "ERROR", "msg": "❌ U2D2 belum terhubung / Tolong cabut-colok USB!"})

@socketio.on('cmd_start')
def on_start():
    global control_thread
    if robot_state["auto_running"]:
        socketio.emit('auto_status', {"status": "RUNNING", "msg": "Auto sudah berjalan."})
        return
    control_thread = threading.Thread(target=auto_control_thread, daemon=True)
    control_thread.start()

@socketio.on('cmd_stop')
def on_stop():
    robot_state["auto_running"] = False
    send_cmd("stop")
    socketio.emit('auto_status', {"status": "STOPPED", "msg": "🛑 Dihentikan paksa."})

@socketio.on('cmd_lepas_capit')
def on_lepas_capit():
    global dxl_ax18a
    """Tombol web: Lepas Capit + gerak servo ke 260° (menggantikan trigger ArUco)."""
    if not robot_state.get("ready_to_drop", False):
        phase = robot_state.get("auto_phase")
        socketio.emit('auto_status', {
            "status": "WARNING",
            "msg": f"⚠️ Belum bisa! Robot masih di Fase {phase}. Selesaikan dulu."
        })
        print(f"[WEB] Tombol Lepas Capit ditekan tapi robot belum siap (Fase {phase})")
        return

    # Kunci gembok agar tidak bisa dipencet berkali-kali
    robot_state["ready_to_drop"] = False
    socketio.emit('drop_ready', {"ready": False})  # Update tombol di web jadi disable

    print("[WEB] Tombol Lepas Capit ditekan!")
    print("[AUTO] 1. Melepas Capit (Relay)...")
    send_cmd("grip_toggle")

    time.sleep(0.5)

    print("[AUTO] 2. Menggerakkan Servo ke 260 derajat...")
    if dxl_ax18a is None:
        reconnect_u2d2()
        
    if dxl_ax18a:
        try:
            dxl_ax18a.set_torque(4, True)
            dxl_ax18a.set_goal_position(4, int(260 * 3.41), speed=250)
        except Exception as e:
            print(f"[WEB] Error Servo Lepas Capit: {e}")
            dxl_ax18a = None

    socketio.emit('auto_status', {"status": "DONE", "msg": "✅ Capit dilepas & Servo ke 260°!"})

@socketio.on('disconnect')
def on_disconnect():
    print("[WS] Client terputus.")

# ========================================================================
# MAIN
# ========================================================================
def main():
    detect_ports()
    
    # START UDP RECEIVER THREAD SEJAK AWAL
    udp_thread = threading.Thread(target=udp_receiver_thread, daemon=True)
    udp_thread.start()
    
    port = 5001
    url  = f"http://localhost:{port}"
    print("=" * 55)
    print("  🤖 ABU HERO 2026 - ROBOT DASHBOARD")
    print(f"  Buka browser: {url}")
    print("=" * 55)
    # Buka browser otomatis setelah 1.5 detik
    threading.Timer(1.5, lambda: webbrowser.open(url)).start()
    socketio.run(app, host='0.0.0.0', port=port, allow_unsafe_werkzeug=True)

if __name__ == '__main__':
    main()
