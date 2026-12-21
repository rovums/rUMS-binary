import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
import serial
import threading
import time
import os
import json

class STM32Bridge(Node):
    def __init__(self):
        super().__init__('stm32_bridge')
        
        # Publishers and Subscribers
        self.pub_rx = self.create_publisher(String, '/robot/stm32_rx', qos_profile_sensor_data)
        self.sub_tx = self.create_subscription(String, '/robot/stm32_tx', self.tx_callback, 10)
        
        self.ser = None
        self.port_name = None
        self.is_connected = False
        
        self.connect_serial()
        
        # Start read thread
        self.read_thread = threading.Thread(target=self.serial_read_loop, daemon=True)
        self.read_thread.start()
        
        self.get_logger().info('STM32 Bridge Node Started.')

    def connect_serial(self):
        config_path = '/home/rr-abu-hero/Desktop/rr-abu-hero-2026/R2/shared/robot_config.json'
        try:
            with open(config_path, 'r') as f:
                config = json.load(f)
                self.port_name = config.get('serial', {}).get('stm32_ttl', '/dev/serial_ch340')
        except Exception as e:
            self.get_logger().error(f'Gagal membaca config: {e}. Fallback ke /dev/serial_ch340')
            self.port_name = '/dev/serial_ch340'

        try:
            self.ser = serial.Serial(self.port_name, 115200, timeout=0.1)
            self.is_connected = True
            self.get_logger().info(f'Connected to STM32 on {self.port_name}')
        except Exception as e:
            self.get_logger().error(f'Failed to connect to {self.port_name}: {e}')
            self.is_connected = False
            if self.ser:
                self.ser.close()
                self.ser = None

    def tx_callback(self, msg):
        if self.is_connected and self.ser:
            try:
                cmd = f"{msg.data}\n".encode('utf-8')
                self.ser.write(cmd)
                self.get_logger().debug(f'TX: {msg.data}')
            except Exception as e:
                self.get_logger().error(f'TX Error (Cable pulled?): {e}')
                self.is_connected = False
                if self.ser:
                    self.ser.close()
                    self.ser = None
                
    def serial_read_loop(self):
        while rclpy.ok():
            if not self.is_connected or self.ser is None:
                time.sleep(2.0)
                self.connect_serial()
                continue
                
            try:
                if self.ser.in_waiting > 0:
                    line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        msg = String()
                        msg.data = line
                        self.pub_rx.publish(msg)
                else:
                    time.sleep(0.01)
            except Exception as e:
                self.get_logger().error(f'RX Error: {e}')
                self.is_connected = False
                if self.ser:
                    self.ser.close()
                self.ser = None

def main(args=None):
    rclpy.init(args=args)
    node = STM32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
