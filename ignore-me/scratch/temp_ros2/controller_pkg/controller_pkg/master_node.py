import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
import json

# Mengimpor dari modul lokal yang baru saja kita buat
from .robot_protocol import RobotProtocol
from .state_machine import R2StateMachine

class MasterBrainNode(Node):
    def __init__(self):
        super().__init__('master_brain_node')
        
        # Instansiasi State Machine
        self.fsm = R2StateMachine()
        
        # Publishers
        self.pub_tx = self.create_publisher(String, '/robot/stm32_tx', 10)
        self.pub_status = self.create_publisher(String, '/controller/status', 10)
        
        # Subscribers
        self.sub_rx = self.create_subscription(String, '/robot/stm32_rx', self.rx_callback, qos_profile_sensor_data)
        self.sub_gui_cmd = self.create_subscription(String, '/gui/mission_cmd', self.gui_cmd_callback, 10)
        self.sub_route = self.create_subscription(String, '/mission/route_plan', self.route_callback, 10)
        self.sub_vision = self.create_subscription(String, '/vision/spearhead_target', self.vision_callback, 10)
        
        # Main Logic Timer (10 Hz = 0.1s)
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        self.get_logger().info("Master Brain Node Started (Standby).")

    def rx_callback(self, msg):
        """Menerima data raw dari stm32_bridge, di-parsing, lalu masuk ke FSM"""
        parsed_data = RobotProtocol.parse_rx(msg.data)
        if parsed_data:
            self.fsm.update_sensor_data(parsed_data)

    def vision_callback(self, msg):
        """Menerima deteksi target dari kamera (YOLO)"""
        try:
            vision_data = json.loads(msg.data)
            self.fsm.update_vision_data(vision_data)
        except json.JSONDecodeError:
            pass

    def route_callback(self, msg):
        """Menerima rute JSON hasil generate GUI"""
        try:
            route_arr = json.loads(msg.data)
            self.fsm.set_route(route_arr)
            self.get_logger().info(f"Rute Misi Terkunci: {len(route_arr)} langkah.")
        except json.JSONDecodeError:
            self.get_logger().error("Gagal mengurai rute JSON!")

    def gui_cmd_callback(self, msg):
        """Menerima sinyal tinggi dari GUI (Start, E-Stop, dll)"""
        cmd = msg.data
        self.get_logger().info(f"GUI CMD: {cmd}")
        
        if cmd == "STOP_ALL":
            self.fsm.trigger_emergency()
        elif cmd.startswith("START_WEAPON_"):
            try:
                target_num = int(cmd.split("_")[-1])
                self.fsm.set_target_weapon(target_num)
                self.fsm.force_state(R2StateMachine.STATE_PHASE_1)
            except ValueError:
                self.get_logger().error(f"Format weapon salah: {cmd}")
        elif cmd == "START_PHASE_2":
            self.fsm.force_state(R2StateMachine.STATE_PHASE_2)
            
        elif cmd.startswith("RETRY_ZONE3_"):
            # Format: RETRY_ZONE3_GRAB atau RETRY_ZONE3_PLACE_1
            self.fsm.trigger_retry_zone3(cmd.replace("RETRY_ZONE3_", ""))
            
        # Untuk sementara (sebelum Node Servo terpisah dibuat), 
        # kita bisa mem-bypass perintah servo relax/lepas capit langsung lewat STM32
        # jika kelak STM32 yang memegang servonya, atau mengabaikannya jika dipegang U2D2 terpisah.
        elif cmd == "LEPAS_CAPIT":
            self.send_to_stm32(RobotProtocol.cmd_gripper(0, 90, 0))
            
    def timer_callback(self):
        """Loop 10Hz untuk mengevaluasi State Machine"""
        action_cmd = self.fsm.process_logic()
        
        # Jika ada perintah dari otak, kirim ke STM32
        if action_cmd:
            self.send_to_stm32(action_cmd)
            
        # Publikasikan status ke GUI
        status_msg = String()
        status_msg.data = f"STATE:{self.fsm.current_state}|ACT:{self.fsm.current_action}"
        self.pub_status.publish(status_msg)

    def send_to_stm32(self, cmd_str: str):
        msg = String()
        msg.data = cmd_str
        self.pub_tx.publish(msg)
        self.get_logger().debug(f"TX->STM32: {cmd_str.strip()}")

def main(args=None):
    rclpy.init(args=args)
    node = MasterBrainNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
