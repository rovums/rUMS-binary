import time
import math
import threading
import asyncio
import serial
import serial.tools.list_ports
import warnings
warnings.filterwarnings("ignore")

# ========================================================================
# 1D KALMAN FILTER FOR SIGNAL STABILIZATION
# ========================================================================
class KalmanFilter1D:
    def __init__(self, q=0.01, r=0.1):
        self.q = q
        self.r = r
        self.x = 0.0
        self.p = 1.0
        self.initialized = False

    def update(self, measurement):
        if not self.initialized:
            self.x = measurement
            self.p = 1.0
            self.initialized = True
            return self.x
        p_pred = self.p + self.q
        k = p_pred / (p_pred + self.r)
        self.x = self.x + k * (measurement - self.x)
        self.p = (1.0 - k) * p_pred
        return self.x
        
    def reset(self):
        self.initialized = False

kf_distance = KalmanFilter1D(q=0.005, r=0.08)
kf_yaw = KalmanFilter1D(q=0.05, r=0.8)
kf_centering = KalmanFilter1D(q=1.0, r=30.0)
missed_frames = 0

def detect_lidar_port():
    import sys
    ports = serial.tools.list_ports.comports()
    for p in ports:
        if "CP210" in p.description or "Silicon Labs" in p.description:
            return p.device
    if sys.platform.startswith('win32'):
        return 'COM22'
    else:
        return '/dev/ttyUSB0'

def detect_arduino_port():
    import sys
    ports = serial.tools.list_ports.comports()
    for p in ports:
        if "CH340" in p.description or "Arduino" in p.description or "STM32" in p.description:
            return p.device
    # Fallback
    if sys.platform.startswith('win32'):
        return 'COM3' # Change this if needed
    else:
        return '/dev/ttyACM0'

def detect_walls(points):
    """
    Mendeteksi dinding di arah 180 derajat (karena Lidar dipasang terbalik, depan Lidar = belakang robot.
    Jadi depan robot = 180 derajat Lidar).
    """
    if not points:
        return []

    cartesian_points = []
    for p in points:
        ang = p['angle']
        dist = p['distance']
        if 100 < dist < 8000:
            rad = math.radians(ang - 90)
            x = dist * math.cos(rad)
            y = dist * math.sin(rad)
            cartesian_points.append({
                'angle': ang,
                'distance': dist,
                'x': x,
                'y': y
            })

    cartesian_points.sort(key=lambda p: p['angle'])
    if not cartesian_points:
        return []

    clusters = []
    current_cluster = [cartesian_points[0]]
    
    for p in cartesian_points[1:]:
        prev = current_cluster[-1]
        dist = math.hypot(p['x'] - prev['x'], p['y'] - prev['y'])
        if dist < 150.0:
            current_cluster.append(p)
        else:
            if len(current_cluster) >= 15:
                clusters.append(current_cluster)
            current_cluster = [p]
            
    if len(current_cluster) >= 15:
        clusters.append(current_cluster)

    if len(clusters) > 1:
        first_c = clusters[0]
        last_c = clusters[-1]
        dist = math.hypot(first_c[0]['x'] - last_c[-1]['x'], first_c[0]['y'] - last_c[-1]['y'])
        if dist < 150.0:
            merged = last_c + first_c
            clusters[0] = merged
            clusters.pop()

    detected_walls = []

    for cluster in clusters:
        n = len(cluster)
        sum_x = sum(p['x'] for p in cluster)
        sum_y = sum(p['y'] for p in cluster)
        mean_x = sum_x / n
        mean_y = sum_y / n

        s_xx = sum((p['x'] - mean_x) ** 2 for p in cluster)
        s_yy = sum((p['y'] - mean_y) ** 2 for p in cluster)
        s_xy = sum((p['x'] - mean_x) * (p['y'] - mean_y) for p in cluster)

        phi = 0.5 * math.atan2(2.0 * s_xy, s_xx - s_yy)

        sin_phi = math.sin(phi)
        cos_phi = math.cos(phi)
        residual_sum = s_xx * (sin_phi ** 2) - 2.0 * s_xy * sin_phi * cos_phi + s_yy * (cos_phi ** 2)
        std_dev = math.sqrt(residual_sum / n) if n > 0 else 999.0

        if std_dev < 30.0:
            projections = [p['x'] * cos_phi + p['y'] * sin_phi for p in cluster]
            p_min = min(projections)
            p_max = max(projections)
            length = (p_max - p_min) / 1000.0

            if length > 0.20:
                mean_p = mean_x * cos_phi + mean_y * sin_phi
                
                # Jarak tegak lurus
                d_perp = abs(mean_x * sin_phi - mean_y * cos_phi) / 1000.0

                centroid_dist = math.hypot(mean_x, mean_y)
                if centroid_dist > 0:
                    angle_rad = math.atan2(mean_x, -mean_y)
                    angle_deg = math.degrees(angle_rad) % 360

                    # Area Depan Lidar (Lidar 0 derajat, yang mana menghadap ke belakang robot)
                    # Kita cek rentang sudut 315 hingga 45 derajat
                    is_front_lidar = (angle_deg >= 315 or angle_deg <= 45)

                    if is_front_lidar:
                        yaw_error = phi
                        if yaw_error > math.pi / 2:
                            yaw_error -= math.pi
                        elif yaw_error < -math.pi / 2:
                            yaw_error += math.pi
                        yaw_error_deg = math.degrees(yaw_error)

                        centering_error_mm = mean_x

                        detected_walls.append({
                            'distance': d_perp,       # meter
                            'length': length,         # meter
                            'points_count': n,
                            'is_closest': False,
                            'yaw_error_deg': yaw_error_deg,
                            'centering_error_mm': centering_error_mm
                        })

    global missed_frames

    if detected_walls:
        closest = min(detected_walls, key=lambda w: w['distance'])
        closest['is_closest'] = True

        missed_frames = 0
        closest['distance'] = kf_distance.update(closest['distance'])
        closest['yaw_error_deg'] = kf_yaw.update(closest['yaw_error_deg'])
        closest['centering_error_mm'] = kf_centering.update(closest['centering_error_mm'])
    else:
        missed_frames += 1
        if missed_frames > 5:
            kf_distance.reset()
            kf_yaw.reset()
            kf_centering.reset()

    return detected_walls

class RobotPlanner:
    def __init__(self):
        self.state = "IDLE"
        self.arduino = None
        self.lidar_port = detect_lidar_port()
        self.arduino_port = detect_arduino_port()
        
        self.current_wall = None
        self.is_running = True
        
        try:
            print(f"[!] Menghubungkan ke Arduino di {self.arduino_port}...")
            self.arduino = serial.Serial(self.arduino_port, 115200, timeout=1)
            time.sleep(2)
            print("[+] Arduino Terhubung!")
        except Exception as e:
            print(f"[-] Gagal menghubungkan Arduino: {e}")
            print("(!) Melanjutkan mode simulasi (tanpa pergerakan nyata)")
            self.arduino = None

    def send_command(self, vx, vy, vz):
        """ Mengirim command kecepatan ke Arduino (vx=maju, vy=geser, vz=rotasi) """
        if self.arduino:
            # Format: "v,<vx>,<vy>,<vz>\n"
            cmd = f"v,{vx:.2f},{vy:.2f},{vz:.2f}\n"
            self.arduino.write(cmd.encode())
        else:
            # print(f"[SIMULASI] v,{vx:.2f},{vy:.2f},{vz:.2f}")
            pass

    def stop_robot(self):
        if self.arduino:
            self.arduino.write(b"stop\n")

    def run_lidar(self):
        print(f"[!] Menghubungkan ke RPLidar C1 di {self.lidar_port}...")
        
        async def scan():
            try:
                from rplidarc1 import RPLidar as RPLidarC1
                lidar = RPLidarC1(self.lidar_port, baudrate=460800)
                scan_coro = lidar.simple_scan(make_return_dict=False)
                scan_task = asyncio.create_task(scan_coro)
                
                points = []
                last_angle = 0
                
                print("[+] Lidar Scanning Dimulai.")
                while self.is_running:
                    try:
                        item = await asyncio.wait_for(lidar.output_queue.get(), timeout=0.2)
                        angle = item['a_deg']
                        distance = item['d_mm']
                        
                        if angle < last_angle - 180:
                            if points:
                                walls = detect_walls(points)
                                if walls:
                                    self.current_wall = min(walls, key=lambda w: w['distance'])
                                else:
                                    self.current_wall = None
                                points = []
                        last_angle = angle
                        
                        if distance is not None and 0 < distance < 8000:
                            points.append({'angle': angle, 'distance': distance})
                    except asyncio.TimeoutError:
                        continue
            except Exception as e:
                print(f"[-] Lidar Error: {e}")
                
        asyncio.run(scan())

    def run_planner(self):
        print(">>> PLANNER READY. Ketik 'start' untuk memulai misi. Ketik 'quit' untuk keluar.")
        while self.is_running:
            if self.state == "IDLE":
                cmd = input("Command> ").strip().lower()
                if cmd == "start":
                    self.state = "APPROACHING"
                    print(">>> STATE: APPROACHING (Mencenterkan dan Mendekat 50cm)")
                elif cmd == "quit" or cmd == "exit":
                    self.is_running = False
                    self.stop_robot()
                    break

            elif self.state == "APPROACHING":
                if not self.current_wall:
                    self.send_command(0.0, 0.0)
                    time.sleep(0.1)
                    continue

                dist = self.current_wall['distance']
                center_err = self.current_wall['centering_error_mm']
                
                print(f"[APPROACHING] Jarak: {dist:.3f}m | Center Err: {center_err:.1f}mm")

                dist_err = dist - 0.50
                yaw_err = self.current_wall['yaw_error_deg']
                
                # Toleransi: Jarak melenceng maks 2 cm, Center melenceng maks 2 cm, Sudut melenceng maks 3 derajat
                if abs(dist_err) <= 0.02 and abs(center_err) <= 20.0 and abs(yaw_err) <= 3.0:
                    print(f">>> TARGET TERCAPAI! Jarak: 50cm | Center Pas | Sejajar Pas.")
                    self.send_command(0.0, 0.0, 0.0)
                    time.sleep(0.5) # Jeda sejenak agar motor benar-benar berhenti
                    
                    print(">>> Memulai Geser Kiri 10cm (Odometer & IMU)")
                    if self.arduino:
                        self.arduino.write(b"geser_kiri 10\n")
                    
                    self.state = "SHIFT_WAIT"
                    self.shift_start_time = time.time()
                else:
                    # P-Controller untuk Jarak (vx)
                    vx = -dist_err * 0.8
                    vx = max(-0.30, min(0.30, vx))  # Batasi kecepatan maks 30%
                    
                    # P-Controller untuk Centering (vy)
                    vy = center_err * 0.001
                    vy = max(-0.20, min(0.20, vy))  # Batasi kecepatan geser maks 20%
                    
                    # P-Controller untuk Sejajar/Heading (vz)
                    # Memutar robot sedikit agar kemiringannya sejajar sempurna dengan dinding
                    vz = -yaw_err * 0.015
                    vz = max(-0.15, min(0.15, vz))  # Batasi kecepatan putar maks 15%

                    self.send_command(vx, vy, vz)

            elif self.state == "SHIFT_WAIT":
                # Tunggu Arduino mengeksekusi pindahGeser(-10.0)
                # pindahGeser bersifat blocking di Arduino, kita tunggu sekitar 3 detik
                if time.time() - self.shift_start_time > 3.0:
                    print(">>> Misi Geser Selesai. Kembali ke IDLE.")
                    self.state = "IDLE"

            time.sleep(0.1)

if __name__ == "__main__":
    planner = RobotPlanner()
    
    # Jalankan Lidar di thread terpisah
    lidar_thread = threading.Thread(target=planner.run_lidar, daemon=True)
    lidar_thread.start()
    
    # Beri waktu Lidar inisialisasi
    time.sleep(2)
    
    try:
        planner.run_planner()
    except KeyboardInterrupt:
        print("\nKeluar...")
        planner.is_running = False
        planner.stop_robot()
