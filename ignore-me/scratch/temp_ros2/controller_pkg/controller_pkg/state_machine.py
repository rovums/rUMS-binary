# state_machine.py
# Logika murni Finite State Machine tanpa keterikatan ROS2

import time

class R2StateMachine:
    # States
    STATE_SETUP = "PHASE_0_SETUP"
    STATE_PHASE_1 = "PHASE_1_SPEARHEAD"
    STATE_PHASE_2 = "PHASE_2_FOREST"
    STATE_PHASE_3 = "PHASE_3_ARENA"
    STATE_EMERGENCY = "PHASE_EMERGENCY"
    STATE_COMPLETED = "MISSION_COMPLETED"

    # Dummy koordinat pilar Hutan Meihua (dalam cm) -> X, Y
    # Nilai ini harus dikalibrasi di lapangan sesungguhnya
    NODE_COORDS = {
        1: (-50.0, 50.0),   2: (0.0, 50.0),    3: (50.0, 50.0),
        4: (-50.0, 100.0),  5: (0.0, 100.0),   6: (50.0, 100.0),
        7: (-50.0, 150.0),  8: (0.0, 150.0),   9: (50.0, 150.0),
        10: (-50.0, 200.0), 11: (0.0, 200.0),  12: (50.0, 200.0)
    }

    def __init__(self):
        self.current_state = self.STATE_SETUP
        self.is_blue_team = False  # Dinamis, diatur oleh GUI
        self.route_array = []
        self.route_index = 0
        
        # Sensor data cache
        self.odometry = {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'pitch': 0.0}
        self.tof = {'front': 999.0, 'left': 999.0, 'right': 999.0, 'back': 999.0, 'center': 999.0}
        self.proximity = {'left': 0, 'right': 0}
        self.ir_received = False
        self.vision_data = {'target_found': False, 'error_x': 0, 'error_y': 0}
        
        # Action states
        self.current_action = None
        self.action_start_time = 0
        self.target_weapon_num = 0
        self.target_layer = 2  # Default Tic-Tac-Toe ditempatkan di layer 2
        
        # Phase 2 variables
        self.p2_current_node = 0
        self.p2_sub_step = 0
        self.height_map = [400, 200, 400, 200, 400, 600, 400, 600, 400, 200, 400, 200]

    def set_team(self, is_blue: bool):
        self.is_blue_team = is_blue

    def set_route(self, route_json: list):
        self.route_array = route_json
        self.route_index = 0  # Reset index tiap kali dapat rute baru

    def set_target_weapon(self, num: int):
        self.target_weapon_num = num

    def update_vision_data(self, data: dict):
        self.vision_data = data

    def trigger_emergency(self):
        self.current_state = self.STATE_EMERGENCY
        self.current_action = None

    def force_state(self, new_state: str):
        # Digunakan untuk Resume / Loncat Fase dari GUI
        self.current_state = new_state
        self.current_action = None

    def trigger_retry_zone3(self, action_str: str):
        self.current_state = self.STATE_PHASE_3
        self.action_start_time = time.time()
        
        if action_str == "GRAB":
            self.current_action = "Z3_RETRY_GRAB"
        elif action_str.startswith("PLACE_"):
            try:
                col = int(action_str.split("_")[1])
                self.current_action = f"Z3_RETRY_PLACE_COL_{col}"
                # Reset state navigasi retry
                self.odometry_start_x = self.odometry['x']
                self.odometry_start_y = self.odometry['y']
                self.retry_step = 0
            except:
                pass

    def update_sensor_data(self, data: dict):
        if not data: return
        
        dtype = data.get('type')
        if dtype == 'odometry':
            self.odometry['x'] = data['x']
            self.odometry['y'] = data['y']
            self.odometry['yaw'] = data['yaw']
            if 'pitch' in data:
                self.odometry['pitch'] = data['pitch']
        elif dtype == 'tof':
            self.tof['front'] = data['front']
            self.tof['left'] = data['left']
            self.tof['right'] = data['right']
        elif dtype == 'proximity':
            self.proximity['left'] = data['left']
            self.proximity['right'] = data['right']
        elif dtype == 'ir':
            self.ir_received = (data['status'] == 1)

    def process_logic(self) -> str:
        """
        Fungsi ini dipanggil berulang (misal 10Hz).
        Mengembalikan string perintah ke STM32 jika ada aksi yang perlu dijalankan.
        """
        if self.current_state == self.STATE_SETUP:
            # Standby
            return None
            
        elif self.current_state == self.STATE_EMERGENCY:
            return "STOP\n"
            
        elif self.current_state == self.STATE_PHASE_1:
            return self._logic_phase_1()
            
        elif self.current_state == self.STATE_PHASE_2:
            return self._logic_phase_2()
            
        elif self.current_state == self.STATE_PHASE_3:
            return self._logic_phase_3()
            
        return None

    def _logic_phase_1(self):
        # 1. P1_MOVE_ROUGH (Odometry)
        if self.current_action is None:
            self.current_action = "P1_MOVE_ROUGH"
            # TODO: Hitung koordinat X aktual berdasarkan self.target_weapon_num
            # Misal senjata jaraknya 20cm per slot
            target_x = (self.target_weapon_num - 3.5) * 20.0 
            return f"M,0,50,0\n" # Geser lateral sementara sebagai contoh
            
        elif self.current_action == "P1_MOVE_ROUGH":
            # Anggap robot sudah sampai koordinat rough
            # Pindah ke kamera
            self.current_action = "P1_CAMERA_SEEK"
            return "STOP\n"

        # 2. P1_CAMERA_SEEK (Vision error_x)
        elif self.current_action == "P1_CAMERA_SEEK":
            if not self.vision_data.get('target_found'):
                return "M,0,0,0\n" # Diam tunggu deteksi
                
            err_x = self.vision_data.get('error_x', 0)
            if abs(err_x) < 20: # Margin of error 20 pixel
                self.current_action = "P1_TOF_APPROACH"
                return "STOP\n"
            elif err_x > 0:
                return "M,0,20,0\n" # Geser kanan pelan
            else:
                return "M,0,-20,0\n" # Geser kiri pelan
                
        # 3. P1_TOF_APPROACH
        elif self.current_action == "P1_TOF_APPROACH":
            if self.tof['front'] <= 15.0: # Berhenti 15cm dari rak
                self.current_action = "P1_PROXIMITY_CENTERING"
                return "STOP\n"
            return "M,30,0,0\n" # Maju pelan
            
        # 4. P1_PROXIMITY_CENTERING
        elif self.current_action == "P1_PROXIMITY_CENTERING":
            if self.proximity['left'] == 1 and self.proximity['right'] == 1:
                self.current_action = "P1_GRAB_SEQUENCE"
                self.action_start_time = time.time()
                return "STOP\n"
            elif self.proximity['left'] == 1:
                return "M,0,15,0\n" # Kiri nabrak duluan, geser kanan
            elif self.proximity['right'] == 1:
                return "M,0,-15,0\n" # Kanan nabrak duluan, geser kiri
            else:
                return "M,10,0,0\n" # Raba-raba maju sangat pelan jika dua-duanya belum mendeteksi
                
        # 5. P1_GRAB_SEQUENCE
        elif self.current_action == "P1_GRAB_SEQUENCE":
            elapsed = time.time() - self.action_start_time
            if elapsed < 1.0:
                return "M,20,0,0\n" # Maju sodok
            elif elapsed < 2.0:
                return "G,100,90,1\n" # Capit (Pneumatic 1)
            elif elapsed < 3.0:
                return "G,100,0,1\n" # Angkat servo
            elif elapsed < 4.5:
                return "M,-30,0,0\n" # Mundur
            else:
                self.current_action = "P1_WAIT_IR_R1"
                return "STOP\n"
                
        # 6. P1_WAIT_IR_R1
        elif self.current_action == "P1_WAIT_IR_R1":
            # (Robot diputar 180 drajat bisa dilakukan sebelum atau saat state ini)
            # Menunggu R1 memasang dan menembakkan IR
            if self.ir_received:
                self.current_action = "P1_RELEASE"
                self.action_start_time = time.time()
                return "G,100,0,0\n" # Lepas pneumatic
                
        elif self.current_action == "P1_RELEASE":
            if time.time() - self.action_start_time > 1.0:
                self.current_action = "DONE"
                return "G,0,90,0\n" # Kembalikan gripper
                
        return None

    def _logic_phase_2(self):
        # Jika rute habis atau kosong, Fase 2 Selesai, lanjut Fase 3
        if not self.route_array or self.route_index >= len(self.route_array):
            self.current_state = self.STATE_PHASE_3
            self.current_action = None
            return "STOP\n"
            
        current_task = self.route_array[self.route_index]
        elapsed = time.time() - self.action_start_time if self.action_start_time else 0
        
        # 1. TUGAS: PINDAH NODE (Angka Pilar)
        if isinstance(current_task, int):
            # Cek jika node akhir (exit)
            if current_task in [10, 11, 12] and self.p2_current_node == current_task:
                # Transisi exit ke zona 3
                self.route_index += 1
                return "STOP\n"

            if current_task not in self.NODE_COORDS:
                self.route_index += 1
                return None
                
            curr_h = self.height_map[self.p2_current_node - 1] if self.p2_current_node > 0 else 0
            next_h = self.height_map[current_task - 1]
            
            # Sub-State: Initial Evaluasi (0)
            if self.p2_sub_step == 0:
                self.p2_sub_step = 1
                self.action_start_time = time.time()
                
                if self.p2_current_node > 0 and next_h > curr_h:
                    self.current_action = "P2_CLIMB_UP"
                elif self.p2_current_node > 0 and next_h < curr_h:
                    self.current_action = "P2_CLIMB_DOWN"
                else:
                    self.current_action = "P2_MOVE_LATERAL"
                return "STOP\n"
                
            if self.current_action == "P2_CLIMB_UP":
                if elapsed < 2.0:
                    return "tripod_lift -1.0 -1.0 -1.0\n" # Angkat pod
                elif elapsed < 3.0:
                    return "tripod_push 1.0\n" # Maju ke atas balok
                elif elapsed < 5.0:
                    return "zona2_center\n" # Center
                else:
                    self.p2_current_node = current_task
                    self.route_index += 1
                    self.p2_sub_step = 0
                    return "STOP\n"
                    
            elif self.current_action == "P2_CLIMB_DOWN":
                if elapsed < 2.0:
                    return "tripod_lift 1.0 1.0 1.0\n" # Turunkan pod
                elif elapsed < 3.0:
                    return "tripod_push -1.0\n" # Mundur
                elif elapsed < 5.0:
                    return "zona2_center\n"
                else:
                    self.p2_current_node = current_task
                    self.route_index += 1
                    self.p2_sub_step = 0
                    return "STOP\n"
                    
            elif self.current_action == "P2_MOVE_LATERAL":
                base_x, target_y = self.NODE_COORDS[current_task]
                target_x = -base_x if self.is_blue_team else base_x
                curr_x, curr_y = self.odometry['x'], self.odometry['y']
                dx, dy = target_x - curr_x, target_y - curr_y
                if (dx**2 + dy**2)**0.5 < 5.0:
                    self.p2_current_node = current_task
                    self.route_index += 1
                    self.p2_sub_step = 0
                    return "zona2_center\n" # Paskan di tengah
                kp = 1.5
                vx = max(-60.0, min(60.0, dx * kp))
                vy = max(-60.0, min(60.0, dy * kp))
                return f"M,{vx:.1f},{vy:.1f},0.0\n"
            
        # 2. TUGAS: PENGAMBILAN KFS (pickX)
        elif isinstance(current_task, str) and current_task.startswith("pick"):
            if self.current_action != "P2_PICK":
                self.current_action = "P2_PICK"
                self.action_start_time = time.time()
                self.p2_sub_step = 1
                return "kfs_open\n"
                
            if elapsed > 1.5 and self.p2_sub_step == 1:
                self.p2_sub_step = 2
                return "grip_kfs\n" # Slider Extend (relay)
            elif elapsed > 3.0 and self.p2_sub_step == 2:
                self.p2_sub_step = 3
                return "kfs_close\n" # Grip
            elif elapsed > 4.5 and self.p2_sub_step == 3:
                self.p2_sub_step = 4
                return "release_kfs\n" # Retract
            elif elapsed > 6.0:
                self.current_action = None
                self.route_index += 1
                self.p2_sub_step = 0
                return "STOP\n"
                
        # 3. TUGAS: MENUNGGU R1 (waiting)
        elif current_task == "waiting":
            if self.current_action != "P2_WAIT_R1":
                self.current_action = "P2_WAIT_R1"
                self.action_start_time = time.time()
                return "STOP\n"
                
            if elapsed > 5.0:
                self.current_action = None
                self.route_index += 1
                return "STOP\n"
                
        else:
            self.route_index += 1
            
        return None
        
    def _logic_phase_3(self):
        # 1. P3_CLIMB_RAMP
        if self.current_action is None:
            self.current_action = "P3_CLIMB_RAMP"
            return "M,50,0,0\n" # Mulai maju menanjak
            
        elif self.current_action == "P3_CLIMB_RAMP":
            pitch = self.odometry.get('pitch', 0.0)
            if pitch > 10.0:
                return "M,80,0,0\n" # Boost power kalau sedang nanjak
            elif pitch < 5.0 and self.tof['front'] < 30.0:
                # Sudah rata dan sampai di ujung rak Zona 3
                self.current_action = "P3_DECIDE_LAYER"
                return "STOP\n"
            else:
                return "M,50,0,0\n" # Kecepatan normal
                
        # 2. P3_DECIDE_LAYER
        elif self.current_action == "P3_DECIDE_LAYER":
            if self.target_layer == 2:
                self.current_action = "P3_PLACE_LAYER_2"
                self.action_start_time = time.time()
                return "STOP\n"
            else:
                self.current_action = "P3_LIFTING_FOR_LAYER_3"
                return "L,1\n" # Perintah aktuator Self-Lifting Naik
                
        # 3A. P3_PLACE_LAYER_2 (Mandiri)
        elif self.current_action == "P3_PLACE_LAYER_2":
            elapsed = time.time() - self.action_start_time
            if elapsed < 1.5:
                return "G,200,0,1\n" # Slider Extend ke depan rak
            elif elapsed < 2.5:
                return "G,200,90,0\n" # Buka capit (Lepas Box KFS)
            elif elapsed < 4.0:
                return "G,0,90,0\n" # Slider Retract
            else:
                self.current_action = "DONE"
                return "STOP\n"
                
        # 3B. P3_LIFTING_FOR_LAYER_3 (Gendongan R1)
        elif self.current_action == "P3_LIFTING_FOR_LAYER_3":
            # Menunggu posisi pas dari R1, diam di tempat
            if self.ir_received:
                self.current_action = "P3_DROP_LAYER_3"
                self.action_start_time = time.time()
                return "STOP\n"
            return "STOP\n"
            
        elif self.current_action == "P3_DROP_LAYER_3":
            elapsed = time.time() - self.action_start_time
            if elapsed < 1.5:
                return "G,200,0,1\n" # Slider Extend
            elif elapsed < 2.5:
                return "G,200,90,0\n" # Lepas capit
            elif elapsed < 4.0:
                return "G,0,90,0\n" # Retract
            else:
                self.current_action = "DONE"
                return "STOP\n"
                
        # ----------------------------------------------------
        # FITUR RETRY ZONE 3 (Berdasarkan kendali GUI)
        # ----------------------------------------------------
        
        # RETRY 1: Ambil Box yang Jatuh
        elif self.current_action == "Z3_RETRY_GRAB":
            elapsed = time.time() - self.action_start_time
            if elapsed < 1.5:
                return "G,200,90,0\n" # Extend & Buka
            elif elapsed < 2.5:
                return "G,200,90,1\n" # Genggam
            elif elapsed < 3.5:
                return "G,200,0,1\n"  # Angkat
            elif elapsed < 5.0:
                return "G,0,0,1\n"    # Retract bawa box
            else:
                self.current_action = "DONE"
                return "STOP\n"
                
        # RETRY 2: Taruh Rak Berdasarkan Kolom (1/2/3)
        elif str(self.current_action).startswith("Z3_RETRY_PLACE_COL_"):
            col = int(self.current_action.split("_")[-1])
            # Placeholder logika: Maju, Geser Lateral sesuai kolom, Taruh
            
            if not hasattr(self, 'retry_step'):
                self.retry_step = 0
                
            elapsed = time.time() - self.action_start_time
            
            if self.retry_step == 0:
                # Maju 50cm (Dummy)
                if abs(self.odometry['y'] - self.odometry_start_y) < 50.0:
                    return "M,40,0,0\n"
                self.retry_step = 1
                return "STOP\n"
                
            elif self.retry_step == 1:
                # Geser kiri/kanan berdasarkan kolom
                target_x = 0.0
                if col == 1: target_x = -30.0 # Kiri
                if col == 3: target_x = 30.0  # Kanan
                
                dx = target_x - (self.odometry['x'] - self.odometry_start_x)
                if abs(dx) > 2.0:
                    vx = 30.0 if dx > 0 else -30.0
                    return f"M,0,{vx:.1f},0\n"
                
                self.retry_step = 2
                self.action_start_time = time.time()
                return "STOP\n"
                
            elif self.retry_step == 2:
                # Eksekusi peletakan (Drop Sequence)
                if elapsed < 1.5:
                    return "G,200,0,1\n" # Extend
                elif elapsed < 2.5:
                    return "G,200,90,0\n" # Lepas
                elif elapsed < 4.0:
                    return "G,0,90,0\n" # Retract
                else:
                    self.current_action = "DONE"
                    return "STOP\n"
                    
        return None
