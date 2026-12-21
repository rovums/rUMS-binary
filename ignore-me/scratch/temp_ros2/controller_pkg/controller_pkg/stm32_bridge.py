#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial
import threading
import time
import re

class STM32BridgeNode(Node):
    def __init__(self):
        super().__init__('stm32_bridge')

        # Parameters
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('firmware_mode', 'research') # 'research' atau 'core'

        self.port = self.get_parameter('port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.firmware_mode = self.get_parameter('firmware_mode').value

        self.serial_conn = None
        self.serial_thread = None
        self.is_running = True

        # Publisher & Subscriber
        self.pub_rx = self.create_publisher(String, '/stm32/rx', 10)
        self.sub_tx = self.create_subscription(String, '/stm32/tx', self.tx_callback, 10)

        # Regex untuk mengekstrak data dari firmware research
        # Format asli: [LIVE] X:200 (1.50cm) | Y:-50 (-0.4cm) | Yaw:90.0
        self.regex_research = re.compile(r"X:(-?\d+).*?Y:(-?\d+).*?Yaw:(-?[\d\.]+)")

        self.get_logger().info(f"Mencoba membuka port {self.port} (Baud: {self.baudrate})")
        self.get_logger().info(f"Mode Firmware: {self.firmware_mode.upper()}")
        self.connect_serial()

        # Timer untuk reconnect jika terputus
        self.timer = self.create_timer(2.0, self.check_connection)

    def connect_serial(self):
        try:
            if self.serial_conn and self.serial_conn.is_open:
                return True
                
            self.serial_conn = serial.Serial(self.port, self.baudrate, timeout=1.0)
            self.serial_conn.reset_input_buffer()
            self.get_logger().info(f"[OK] Berhasil terhubung ke STM32 di {self.port}")
            
            # Start thread baca serial
            if self.serial_thread is None or not self.serial_thread.is_alive():
                self.serial_thread = threading.Thread(target=self.read_serial_loop, daemon=True)
                self.serial_thread.start()
            return True
            
        except serial.SerialException as e:
            self.get_logger().error(f"[ERROR] Gagal membuka port {self.port}. Pastikan kabel dicolok! ({e})")
            return False

    def check_connection(self):
        if self.serial_conn is None or not self.serial_conn.is_open:
            self.connect_serial()

    def tx_callback(self, msg: String):
        """Menerima perintah dari ROS 2, lalu dikirim via Serial ke STM32"""
        if self.serial_conn is None or not self.serial_conn.is_open:
            return

        cmd = msg.data.strip()
        send_str = ""

        parts = cmd.split(',')
        if len(parts) >= 4 and parts[0] == 'M':
            try:
                vx = float(parts[1])
                vy = float(parts[2])
                vw = float(parts[3])
                send_str = f"joy {vx} {vy} {vw}\n"
            except ValueError:
                pass
        elif cmd == "estop" or cmd == "enable":
            send_str = f"{cmd}\n"
        else:
            if self.firmware_mode == 'core':
                send_str = f"{cmd}\n"
            else:
                # Mode research mengabaikan command G, kfs, dll
                pass

        if send_str:
            try:
                self.serial_conn.write(send_str.encode('utf-8'))
            except serial.SerialException:
                self.get_logger().error("Gagal mengirim data. Koneksi terputus?")
                self.serial_conn.close()

    def read_serial_loop(self):
        """Membaca data dari STM32, lalu dipublish ke ROS 2"""
        while self.is_running and rclpy.ok():
            try:
                if self.serial_conn and self.serial_conn.is_open:
                    if self.serial_conn.in_waiting > 0:
                        line = self.serial_conn.readline().decode('utf-8', errors='ignore').strip()
                        if not line:
                            continue
                        
                        parsed_msg = None
                        
                        if self.firmware_mode == 'research':
                            # Parsing: [LIVE] X:200 (1.50cm) | Y:-50 (-0.4cm) | Yaw:90.0
                            if "[LIVE]" in line:
                                match = self.regex_research.search(line)
                                if match:
                                    encX = match.group(1)
                                    encY = match.group(2)
                                    yaw = match.group(3)
                                    # Format robot_protocol.py: O,x,y,yaw,pitch,tof_fk,tof_kk,tof_ka
                                    parsed_msg = f"O,{encX},{encY},{yaw},0.0,0,0,0"
                        elif self.firmware_mode == 'core':
                            # Di mode core, STM32 akan mengeluarkan awalan O, atau S, 
                            if line.startswith("O,") or line.startswith("S,"):
                                parsed_msg = line

                        if parsed_msg:
                            msg = String()
                            msg.data = parsed_msg
                            self.pub_rx.publish(msg)
                            
            except serial.SerialException:
                self.get_logger().warn("Koneksi USB terputus!")
                self.serial_conn.close()
                time.sleep(1.0)
            except Exception as e:
                self.get_logger().error(f"Serial Read Error: {e}")
                time.sleep(0.5)

    def destroy_node(self):
        self.is_running = False
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
        if self.serial_thread:
            self.serial_thread.join(timeout=1.0)
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = STM32BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
