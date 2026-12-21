# robot_protocol.py
# Modul Kontrak Protokol Serial antara Jetson (ROS2) dan STM32

class RobotProtocol:
    # ==========================================
    # JETSON -> STM32 (TRANSMIT)
    # ==========================================
    @staticmethod
    def cmd_move(vx: float, vy: float, vw: float) -> str:
        """
        Kirim perintah kecepatan Mecanum.
        Format: M,vx,vy,vw\\n
        """
        return f"M,{vx:.2f},{vy:.2f},{vw:.2f}\n"

    @staticmethod
    def cmd_gripper(ext: int, rot: int, pneu: int) -> str:
        """
        Kirim perintah mekanik gripper.
        ext: posisi slider perpanjangan (misal mm atau step)
        rot: posisi sudut servo capit
        pneu: 0 (lepas), 1 (capit)
        Format: G,ext,rot,pneu\\n
        """
        return f"G,{ext},{rot},{pneu}\n"

    @staticmethod
    def cmd_self_lifting(state: int) -> str:
        """
        Kirim perintah aktuator angkat bodi.
        state: 0 (turun), 1 (naik)
        Format: L,state\\n
        """
        return f"L,{state}\n"

    @staticmethod
    def cmd_stop() -> str:
        """
        Perintah berhenti darurat (berlaku untuk roda dan aktuator).
        Format: STOP\\n
        """
        return "STOP\n"


    # ==========================================
    # STM32 -> JETSON (RECEIVE / PARSER)
    # ==========================================
    @staticmethod
    def parse_rx(msg: str) -> dict:
        """
        Mengurai string mentah dari STM32 menjadi dictionary yang mudah dibaca state machine.
        Format STM32 -> Jetson:
        Odometri: O,x,y,yaw
        ToF: T,front,left,right,back,center
        Proximity: P,left,right
        IR: I,status
        """
        msg = msg.strip()
        if not msg:
            return {}

        parts = msg.split(',')
        if len(parts) == 0:
            return {}

        header = parts[0]
        data = {}

        try:
            if header == 'O' and len(parts) >= 4:
                data['type'] = 'odometry'
                data['x'] = float(parts[1])
                data['y'] = float(parts[2])
                data['yaw'] = float(parts[3])
                
                # Menambahkan support untuk Pitch jika dikirim oleh STM32
                if len(parts) >= 5:
                    data['pitch'] = float(parts[4])
                else:
                    data['pitch'] = 0.0
                
            elif header == 'T' and len(parts) >= 6:
                data['type'] = 'tof'
                data['front'] = float(parts[1])
                data['left'] = float(parts[2])
                data['right'] = float(parts[3])
                data['back'] = float(parts[4])
                data['center'] = float(parts[5])
                
            elif header == 'P' and len(parts) >= 3:
                data['type'] = 'proximity'
                data['left'] = int(parts[1])
                data['right'] = int(parts[2])
                
            elif header == 'I' and len(parts) >= 2:
                data['type'] = 'ir'
                data['status'] = int(parts[1])
        except ValueError:
            # Jika ada error parsing float/int dari stm32 (string korup)
            data['type'] = 'error'

        return data
