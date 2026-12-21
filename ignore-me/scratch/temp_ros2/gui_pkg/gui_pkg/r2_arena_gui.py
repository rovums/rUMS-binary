"""
========================================================================
ABU HERO 2026 — ROBOT R2 NATIVE ARENA GUI
========================================================================
Cara Penggunaan:
  Di Jetson (layar 7 inch):
    python r2_arena_gui.py

  Di PC Windows (tanpa hardware, untuk testing):
    python r2_arena_gui.py --no-serial

Fitur:
  - Home: Pilih Red/Blue Team
  - Zone 1: Spearhead Rack (Proximity Weapon)
  - Zone 2: Meihua Forest Route Planner + AI
  - Zone 3: Tic-Tac-Toe (Placeholder)
========================================================================
"""
import sys
import os

if 'DISPLAY' not in os.environ:
    print("[Info] Variabel DISPLAY belum diset. Otomatis mengatur DISPLAY=:0 untuk menampilkan GUI di layar.")
    os.environ['DISPLAY'] = ':0'

import time
import json
import math
import threading
import argparse
import socket

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QPushButton, QLabel, QStackedWidget, QFrame,
    QSizePolicy, QMessageBox, QGroupBox, QMenu, QAction
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QThread, QSize
from PyQt5.QtGui import QFont, QColor, QPalette, QPainter, QPen, QBrush, QIcon, QPixmap

# ========================================================================
# PARSE ARGUMENTS
# ========================================================================
parser = argparse.ArgumentParser()
parser.add_argument('--no-serial', action='store_true', help='Run without serial hardware (testing)')
parser.add_argument('--fullscreen', action='store_true', help='Run in fullscreen mode')
args, _ = parser.parse_known_args()

# ========================================================================
# ROS2 PUBSUB CONFIG
# ========================================================================
import re

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
BASE_DIR = os.path.dirname(SCRIPT_DIR)

class RobotState:
    """Global robot state — thread-safe via GIL for simple reads/writes"""
    def __init__(self):
        self.stm32_ok = False
        self.servo_ok = False
        self.imu_yaw = 0.0
        self.imu_pitch = 0.0
        self.imu_roll = 0.0
        self.enc_x = 0.0
        self.enc_y = 0.0
        self.tof_1 = None  # Belakang Kanan
        self.tof_2 = None  # Belakang Kiri
        self.tof_3 = None  # Kanan
        self.prox_left = 1
        self.prox_right = 1
        # Control state
        self.auto_running = False
        self.auto_status = "STANDBY"
        self.auto_phase = ""
        self.prox_running = False

robot_state = RobotState()

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

global_ros_node = None

def send_cmd(cmd: str):
    """Send raw command string to STM32 via ROS 2 Topic (Legacy)"""
    if global_ros_node:
        global_ros_node.send_cmd(cmd)
        print(f"[CMD] -> {cmd}")
    else:
        print(f"[CMD-SIM] -> {cmd}")

def send_route_to_ros(json_str: str):
    """Send mission route array to Controller Node"""
    if global_ros_node:
        global_ros_node.send_route_json(json_str)
        print(f"[ROUTE-PUB] -> {json_str}")
    else:
        print(f"[ROUTE-SIM] -> {json_str}")

def send_gui_cmd_to_ros(cmd_str: str):
    """Send high-level GUI trigger to Controller/Hardware Node"""
    if global_ros_node:
        global_ros_node.send_gui_cmd(cmd_str)
        print(f"[GUI-CMD] -> {cmd_str}")
    else:
        print(f"[GUI-CMD-SIM] -> {cmd_str}")

class ArenaGuiNode(Node):
    def __init__(self, data_updated_signal):
        super().__init__('arena_gui_node')
        self.data_updated = data_updated_signal
        
        # Subscriptions
        self.sub_rx = self.create_subscription(String, '/robot/stm32_rx', self.rx_callback, 10)
        
        # Publishers
        self.pub_tx = self.create_publisher(String, '/robot/stm32_tx', 10)
        self.pub_route = self.create_publisher(String, '/mission/route_plan', 10)
        self.pub_gui_cmd = self.create_publisher(String, '/gui/mission_cmd', 10)
        
        self.pat_x = re.compile(r'\bX:([-\d.]+)')
        self.pat_y = re.compile(r'\bY:([-\d.]+)')
        self.pat_yaw = re.compile(r'\bYaw:([-\d.]+)')
        self.pat_pitch = re.compile(r'\bPitch:([-\d.]+)')
        self.pat_roll = re.compile(r'\bRoll:([-\d.]+)')
        self.pat_prl = re.compile(r'\bPRL:([01])')
        self.pat_prr = re.compile(r'\bPRR:([01])')
        self.pat_t1 = re.compile(r'\bT1:([-\d.]+)')
        self.pat_t2 = re.compile(r'\bT2:([-\d.]+)')
        self.pat_t3 = re.compile(r'\bT3:([-\d.]+)')
        
        robot_state.stm32_ok = True  # Assume true if ROS is running

    def send_cmd(self, cmd_str):
        msg = String()
        msg.data = cmd_str
        self.pub_tx.publish(msg)

    def send_route_json(self, json_str):
        msg = String()
        msg.data = json_str
        self.pub_route.publish(msg)

    def send_gui_cmd(self, cmd_str):
        msg = String()
        msg.data = cmd_str
        self.pub_gui_cmd.publish(msg)

    def rx_callback(self, msg):
        line = msg.data
        if not line: return
        
        def g(pat):
            m = pat.search(line)
            return float(m.group(1)) if m else None

        for key, patt in [
            ("enc_x", self.pat_x), ("enc_y", self.pat_y),
            ("imu_yaw", self.pat_yaw), ("imu_pitch", self.pat_pitch),
            ("imu_roll", self.pat_roll),
            ("tof_1", self.pat_t1), ("tof_2", self.pat_t2), ("tof_3", self.pat_t3),
        ]:
            v = g(patt)
            if v is not None:
                setattr(robot_state, key, v)

        m_prl = self.pat_prl.search(line)
        m_prr = self.pat_prr.search(line)
        if m_prl: robot_state.prox_left = int(m_prl.group(1))
        if m_prr: robot_state.prox_right = int(m_prr.group(1))

        self.data_updated.emit()

class ROS2Thread(QThread):
    """Background thread to spin ROS 2 node"""
    data_updated = pyqtSignal()
    
    def __init__(self):
        super().__init__()
        self._running = True
        
    def run(self):
        global global_ros_node
        rclpy.init(args=None)
        global_ros_node = ArenaGuiNode(self.data_updated)
        try:
            while self._running and rclpy.ok():
                rclpy.spin_once(global_ros_node, timeout_sec=0.1)
        finally:
            if global_ros_node:
                global_ros_node.destroy_node()
            rclpy.shutdown()
            
    def stop(self):
        self._running = False



# ========================================================================
# MEIHUA FOREST LOGIC (Port from index.html JavaScript)
# ========================================================================
ADJACENCY_MAP = {
    1: [2, 4], 2: [1, 3, 5], 3: [2, 6],
    4: [1, 5, 7], 5: [2, 4, 6, 8], 6: [3, 5, 9],
    7: [4, 8, 10], 8: [5, 7, 9, 11], 9: [6, 8, 12],
    10: [7, 11], 11: [8, 10, 12], 12: [9, 11]
}
EXIT_NODES = [10, 11, 12]
ENTRY_NODES = [1, 2, 3]
BOUNDARY_NODES = [1, 2, 3, 4, 6, 7, 9, 10, 11, 12]


def generate_ai_path(kfs_r2_positions, kfs_fake_positions, kfs_r1_positions):
    """
    Dijkstra-based AI route generator.
    Returns a path list like [2, 'pick5', 5, 8, 'waiting', 11, 'pick10']
    """
    has_kfs = set(kfs_r2_positions)
    fake_nodes = set(kfs_fake_positions)
    r1_nodes = set(kfs_r1_positions)

    if len(has_kfs) < 2:
        return None, "Letakkan minimal 2 KFS R2!"

    adj = {
        0: [1, 2, 3],
        1: [0, 2, 4], 2: [0, 1, 3, 5], 3: [0, 2, 6],
        4: [1, 5, 7], 5: [2, 4, 6, 8], 6: [3, 5, 9],
        7: [4, 8, 10], 8: [5, 7, 9, 11], 9: [6, 8, 12],
        10: [7, 11], 11: [8, 10, 12], 12: [9, 11]
    }

    height_map = [400, 200, 400, 200, 400, 600, 400, 600, 400, 200, 400, 200]

    queue = [{"node": 0, "collected": [], "path": [0], "cost": 0, "lastDir": 3}]
    best_path = None
    visited = {}
    iterations = 0

    while queue and iterations < 50000:
        iterations += 1
        queue.sort(key=lambda x: x["cost"])
        curr = queue.pop(0)

        col_str = ','.join(sorted(str(c) for c in curr["collected"]))
        state_key = f"{curr['node']}_{col_str}_{curr['lastDir']}"

        if state_key in visited and visited[state_key] <= curr["cost"]:
            continue
        visited[state_key] = curr["cost"]

        if len(curr["collected"]) == 2 and curr["node"] in EXIT_NODES:
            best_path = curr["path"]
            break

        # ACTION 1: PICK KFS
        pickable = [curr["node"]] + adj.get(curr["node"], [])
        for p in pickable:
            if p in has_kfs and p not in curr["collected"]:
                new_collected = curr["collected"] + [p]
                row = (p - 1) // 3 if p > 0 else 0
                early_pick_penalty = (3 - row) * 0.5
                queue.append({
                    "node": curr["node"],
                    "collected": new_collected,
                    "path": curr["path"] + [f"pick{p}"],
                    "cost": curr["cost"] + 1 + early_pick_penalty,
                    "lastDir": curr["lastDir"]
                })

        # ACTION 2: MOVE
        for neighbor in adj.get(curr["node"], []):
            if neighbor in fake_nodes:
                continue
            if neighbor in has_kfs and neighbor not in curr["collected"]:
                continue

            curr_h = height_map[curr["node"] - 1] if curr["node"] > 0 else 0
            next_h = height_map[neighbor - 1]
            if curr["node"] > 0 and (next_h - curr_h) > 200:
                continue

            direction = neighbor - curr["node"]
            turn_penalty = 0
            if curr["lastDir"] is not None and curr["lastDir"] != direction:
                turn_penalty = 3
            if curr["lastDir"] is not None and direction == -curr["lastDir"]:
                turn_penalty = 500

            r1_penalty = 0
            next_path = list(curr["path"])
            if neighbor in r1_nodes:
                r1_penalty = 4
                next_path.append('waiting')
            next_path.append(neighbor)

            move_cost = 1 + turn_penalty + r1_penalty
            queue.append({
                "node": neighbor,
                "collected": list(curr["collected"]),
                "path": next_path,
                "cost": curr["cost"] + move_cost,
                "lastDir": direction
            })

    if best_path:
        best_path = [s for s in best_path if s != 0]
        return best_path, None
    return None, "AI ERROR: Lapangan terblokir!"


# ========================================================================
# STYLES
# ========================================================================
DARK_BG = "#1a1a2e"
DARK_CARD = "#16213e"
DARK_SURFACE = "#0f3460"
RED_ACCENT = "#e74c3c"
RED_DARK = "#c0392b"
BLUE_ACCENT = "#3498db"
BLUE_DARK = "#2980b9"
GREEN_ACCENT = "#2ecc71"
YELLOW_ACCENT = "#f1c40f"
ORANGE_ACCENT = "#e67e22"
TEXT_WHITE = "#ecf0f1"
TEXT_GRAY = "#95a5a6"

GLOBAL_STYLE = f"""
    QMainWindow, QWidget {{
        background-color: {DARK_BG};
        color: {TEXT_WHITE};
        font-family: 'Segoe UI', 'Roboto', sans-serif;
    }}
    QPushButton {{
        border: 2px solid {DARK_SURFACE};
        border-radius: 8px;
        padding: 8px;
        font-weight: bold;
        font-size: 13px;
        background-color: {DARK_CARD};
        color: {TEXT_WHITE};
    }}
    QPushButton:pressed {{
        background-color: {DARK_SURFACE};
    }}
    QLabel {{
        color: {TEXT_WHITE};
    }}
    QGroupBox {{
        border: 1px solid {DARK_SURFACE};
        border-radius: 6px;
        margin-top: 8px;
        padding-top: 14px;
        font-weight: bold;
        color: {TEXT_GRAY};
    }}
    QGroupBox::title {{
        subcontrol-origin: margin;
        left: 10px;
        padding: 0 5px;
    }}
"""


# ========================================================================
# PAGE: LOCK SCREEN (Slide to Unlock)
# ========================================================================
class LockScreen(QWidget):
    unlocked = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.layout = QVBoxLayout(self)
        self.layout.setContentsMargins(0, 0, 0, 0)
        
        self.bg_label = QLabel(self)
        self.bg_label.setAlignment(Qt.AlignCenter)
        
        # Load the image
        self.img_path = "/home/rr-abu-hero/Desktop/r2_KFU-abuhero26/ROS_BERHASIL/src/gui_pkg/images/lockscreen.jpg"
        
        self.layout.addWidget(self.bg_label)
        
        # Swipe detection variables
        self.start_y = 0
        self.start_x = 0
        self.is_swiping = False
        
    def resizeEvent(self, event):
        super().resizeEvent(event)
        pixmap = QPixmap(self.img_path)
        if not pixmap.isNull():
            # Tampilkan gambar persis seperti ukuran aslinya tanpa zoom
            self.bg_label.setPixmap(pixmap)
        else:
            self.bg_label.setText("ABU HERO LOCK SCREEN")
            self.bg_label.setStyleSheet(f"background-color: {DARK_BG}; color: white;")
            self.bg_label.setFont(QFont("Segoe UI", 20, QFont.Bold))

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.start_y = event.y()
            self.start_x = event.x()
            self.is_swiping = True

    def mouseMoveEvent(self, event):
        pass

    def mouseReleaseEvent(self, event):
        if self.is_swiping:
            self.is_swiping = False
            dy = self.start_y - event.y()
            dx = abs(self.start_x - event.x())
            # Unlock if slided up more than 50 pixels, or slided left/right
            if dy > 50 or dx > 50: 
                self.unlocked.emit()


# ========================================================================
# PAGE: HOME (Team Select)
# ========================================================================
class HomePage(QWidget):
    team_selected = pyqtSignal(str)  # 'red' or 'blue'

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setSpacing(20)

        # Title
        title = QLabel("🤖 ABU HERO 2026")
        title.setFont(QFont("Segoe UI", 28, QFont.Bold))
        title.setAlignment(Qt.AlignCenter)
        title.setStyleSheet(f"color: {YELLOW_ACCENT};")
        layout.addWidget(title)

        subtitle = QLabel("ROBOT R2 — ARENA CONTROLLER")
        subtitle.setFont(QFont("Segoe UI", 14))
        subtitle.setAlignment(Qt.AlignCenter)
        subtitle.setStyleSheet(f"color: {TEXT_GRAY};")
        layout.addWidget(subtitle)

        layout.addStretch()

        # Team buttons
        btn_layout = QVBoxLayout() # Ubah ke Vertikal untuk portrait
        btn_layout.setSpacing(30)

        self.btn_red = QPushButton("🔴\nRED TEAM")
        self.btn_red.setFont(QFont("Segoe UI", 20, QFont.Bold))
        self.btn_red.setMinimumSize(300, 200)
        self.btn_red.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.btn_red.setStyleSheet(f"""
            QPushButton {{
                background-color: {RED_DARK};
                border: 3px solid {RED_ACCENT};
                border-radius: 15px;
                color: white;
                font-size: 22px;
            }}
            QPushButton:pressed {{ background-color: {RED_ACCENT}; }}
        """)
        self.btn_red.clicked.connect(lambda: self.team_selected.emit('red'))

        self.btn_blue = QPushButton("🔵\nBLUE TEAM")
        self.btn_blue.setFont(QFont("Segoe UI", 20, QFont.Bold))
        self.btn_blue.setMinimumSize(300, 200)
        self.btn_blue.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.btn_blue.setStyleSheet(f"""
            QPushButton {{
                background-color: {BLUE_DARK};
                border: 3px solid {BLUE_ACCENT};
                border-radius: 15px;
                color: white;
                font-size: 22px;
            }}
            QPushButton:pressed {{ background-color: {BLUE_ACCENT}; }}
        """)
        self.btn_blue.clicked.connect(lambda: self.team_selected.emit('blue'))

        btn_layout.addWidget(self.btn_red)
        btn_layout.addWidget(self.btn_blue)
        layout.addLayout(btn_layout)

        layout.addStretch()

        # Exit Button
        self.btn_exit = QPushButton("❌ Keluar ke Desktop")
        self.btn_exit.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.btn_exit.setFixedSize(200, 50)
        self.btn_exit.setStyleSheet(f"""
            QPushButton {{
                background-color: {DARK_CARD};
                border: 1px solid {TEXT_GRAY};
                border-radius: 10px;
                color: {TEXT_GRAY};
            }}
            QPushButton:pressed {{ background-color: {RED_DARK}; color: white; }}
        """)
        self.btn_exit.clicked.connect(QApplication.instance().quit)
        
        # Power Button (Windows 11 Style)
        icon_path = os.path.expanduser("~/Desktop/r2_KFU-abuhero26/images/power_icon.svg")
        self.btn_power = QPushButton("")
        self.btn_power.setIcon(QIcon(icon_path))
        self.btn_power.setIconSize(QSize(28, 28))
        self.btn_power.setFixedSize(50, 50)
        self.btn_power.setStyleSheet(f"""
            QPushButton {{
                background-color: transparent;
                border: none;
                border-radius: 25px;
            }}
            QPushButton:hover {{ background-color: #2c3e50; }}
            QPushButton:pressed {{ background-color: {RED_ACCENT}; }}
        """)
        
        # Setup Popup Menu for Power Button
        self.power_menu = QMenu(self)
        self.power_menu.setStyleSheet(f"""
            QMenu {{
                background-color: {DARK_BG};
                color: {TEXT_GRAY};
                border: 1px solid #2c3e50;
                border-radius: 8px;
                padding: 5px;
                font-family: 'Segoe UI';
                font-size: 14px;
            }}
            QMenu::item {{
                padding: 8px 25px 8px 15px;
                border-radius: 4px;
            }}
            QMenu::item:selected {{
                background-color: #2c3e50;
                color: white;
            }}
        """)
        
        action_shutdown = QAction("🛑 Shutdown", self)
        action_shutdown.triggered.connect(lambda: self.confirm_action('shutdown'))
        
        action_restart = QAction("🔄 Restart", self)
        action_restart.triggered.connect(lambda: self.confirm_action('restart'))
        
        self.power_menu.addAction(action_restart)
        self.power_menu.addAction(action_shutdown)
        self.btn_power.setMenu(self.power_menu)

        exit_layout = QHBoxLayout()
        exit_layout.addStretch()
        exit_layout.addWidget(self.btn_exit)
        exit_layout.addWidget(self.btn_power)
        layout.addLayout(exit_layout)
        
        # Status bar
        self.status_label = QLabel("Sensor: Detecting...")
        self.status_label.setAlignment(Qt.AlignCenter)
        self.status_label.setFont(QFont("Consolas", 11))
        self.status_label.setStyleSheet(f"color: {TEXT_GRAY}; padding: 5px;")
        layout.addWidget(self.status_label)

    def confirm_action(self, action_type):
        msg = QMessageBox()
        msg.setWindowTitle("Konfirmasi")
        msg.setIcon(QMessageBox.Warning)
        
        if action_type == 'shutdown':
            msg.setText("Apakah Anda yakin ingin mematikan (Shutdown) Jetson?")
        else:
            msg.setText("Apakah Anda yakin ingin menyalakan ulang (Restart) Jetson?")
            
        btn_yes = msg.addButton("Ya", QMessageBox.AcceptRole)
        btn_no = msg.addButton("Tidak", QMessageBox.RejectRole)
        
        msg.setStyleSheet(f"QMessageBox {{ background-color: {DARK_BG}; color: white; }}")
        msg.exec_()
        
        if msg.clickedButton() == btn_yes:
            if action_type == 'shutdown':
                os.system('systemctl poweroff')
            else:
                os.system('systemctl reboot')

    def update_status(self):
        stm = "✅" if robot_state.stm32_ok else "❌"
        srv = "✅" if robot_state.servo_ok else "❌"
        self.status_label.setText(
            f"STM32: {stm}  |  Servo: {srv}  |  "
            f"IMU Yaw: {robot_state.imu_yaw:.1f}°  |  "
            f"ToF BL: {robot_state.tof_2 or '?'}cm"
        )


# ========================================================================
# PAGE: ZONE SELECT
# ========================================================================
class ZoneSelectPage(QWidget):
    zone_selected = pyqtSignal(int)  # 1, 2, or 3
    go_back = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.team = 'red'
        layout = QVBoxLayout(self)
        layout.setSpacing(15)

        # Header
        header = QHBoxLayout()
        self.team_label = QLabel("🔴 RED TEAM")
        self.team_label.setFont(QFont("Segoe UI", 18, QFont.Bold))
        self.team_label.setStyleSheet(f"color: {RED_ACCENT};")
        header.addWidget(self.team_label)
        header.addStretch()

        btn_back = QPushButton("← Ganti Tim")
        btn_back.setFont(QFont("Segoe UI", 12))
        btn_back.setStyleSheet(f"background-color: {DARK_SURFACE}; padding: 8px 16px;")
        btn_back.clicked.connect(self.go_back.emit)
        header.addWidget(btn_back)
        layout.addLayout(header)

        layout.addStretch()

        # Zone buttons
        zone_layout = QVBoxLayout() # Ubah ke Vertikal
        zone_layout.setSpacing(20)

        zones = [
            (1, "ZONE 1\nSPEARHEAD\nRACK", ORANGE_ACCENT),
            (2, "ZONE 2\nMEIHUA\nFOREST", GREEN_ACCENT),
            (3, "ZONE 3\nTIC-TAC-TOE", BLUE_ACCENT),
        ]

        for zone_id, text, color in zones:
            btn = QPushButton(text)
            btn.setFont(QFont("Segoe UI", 14, QFont.Bold))
            btn.setMinimumSize(250, 180)
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
            btn.setStyleSheet(f"""
                QPushButton {{
                    background-color: {DARK_CARD};
                    border: 3px solid {color};
                    border-radius: 15px;
                    color: {color};
                    font-size: 15px;
                }}
                QPushButton:pressed {{ background-color: {DARK_SURFACE}; }}
            """)
            btn.clicked.connect(lambda checked, z=zone_id: self.zone_selected.emit(z))
            zone_layout.addWidget(btn)

        layout.addLayout(zone_layout)
        layout.addStretch()

        # E-STOP
        self.btn_estop = QPushButton("🛑 E-STOP")
        self.btn_estop.setFont(QFont("Segoe UI", 14, QFont.Bold))
        self.btn_estop.setMinimumHeight(50)
        self.btn_estop.setStyleSheet(f"""
            QPushButton {{
                background-color: {RED_ACCENT};
                border: 3px solid #ff6b6b;
                border-radius: 10px;
                color: white;
                font-size: 16px;
            }}
            QPushButton:pressed {{ background-color: #ff0000; }}
        """)
        self.btn_estop.clicked.connect(lambda: send_cmd("stop"))
        layout.addWidget(self.btn_estop)

        # btn_exit dihapus karena sudah ada back di atas

        # Status
        self.status_label = QLabel("STANDBY")
        self.status_label.setAlignment(Qt.AlignCenter)
        self.status_label.setFont(QFont("Consolas", 11))
        self.status_label.setStyleSheet(f"color: {TEXT_GRAY};")
        layout.addWidget(self.status_label)

    def set_team(self, team):
        self.team = team
        if team == 'red':
            self.team_label.setText("🔴 RED TEAM")
            self.team_label.setStyleSheet(f"color: {RED_ACCENT};")
        else:
            self.team_label.setText("🔵 BLUE TEAM")
            self.team_label.setStyleSheet(f"color: {BLUE_ACCENT};")

    def update_status(self):
        yaw = f"{robot_state.imu_yaw:.1f}°"
        tof = f"{robot_state.tof_2:.0f}cm" if robot_state.tof_2 else "?"
        self.status_label.setText(f"IMU: {yaw} | ToF BL: {tof}")


# ========================================================================
# PAGE: ZONE 2 — MEIHUA FOREST
# ========================================================================
class ForestCell(QPushButton):
    """A single cell in the Meihua Forest grid"""
    def __init__(self, number, height_val, team, parent=None):
        super().__init__(parent)
        self.number = number
        self.height_val = height_val
        self.team = team
        self.kfs_type = None  # None, 'r2', 'r1', 'fake'
        self.is_in_route = False
        self.is_valid_next = False
        self.is_pick_target = False
        self.setMinimumSize(90, 80)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.update_display()

    def set_kfs(self, kfs_type):
        self.kfs_type = kfs_type
        self.update_display()

    def update_display(self):
        num_text = str(self.number)
        self.setIcon(QIcon())
        color = "white"
        if self.kfs_type == 'r2':
            self.setText(f"{num_text}\nR2 KFS")
            bg = "#e74c3c" if self.team == 'red' else "#1e90ff"
            border = "#c0392b" if self.team == 'red' else "#0984e3"
        elif self.kfs_type == 'r1':
            self.setText("")
            logo_path = "/home/rr-abu-hero/Desktop/r2_KFU-abuhero26/ROS_BERHASIL/src/gui_pkg/images/R1_box_kfs.png"
            self.setIcon(QIcon(logo_path))
            self.setIconSize(QSize(60, 60))
            bg = "#ff4757" if self.team == 'red' else "#1e90ff"
            border = "#ff6b81" if self.team == 'red' else "#70a1ff"
        elif self.kfs_type == 'fake':
            self.setText(f"{num_text}\nFAKE")
            bg = "#7f8c8d"
            border = "#95a5a6"
        else:
            self.setText(f"{num_text}\n{self.height_val}H")
            if self.height_val == 200:
                bg = "rgb(41, 82, 16)"
                border = "#1f3d0c"
                color = "white"
            elif self.height_val == 400:
                bg = "rgb(42, 113, 56)"
                border = "#1f5429"
                color = "white"
            elif self.height_val == 600:
                bg = "rgb(152, 166, 80)"
                border = "#737e3d"
                color = "black"
            else:
                bg = "#1e5631"
                border = "#2d8a4e"

        if self.is_pick_target:
            border = YELLOW_ACCENT
            extra = f"border-width: 4px;"
        elif self.is_in_route:
            border = YELLOW_ACCENT
            extra = f"border-width: 3px;"
        elif self.is_valid_next:
            border = "#00ff88"
            extra = f"border-width: 3px;"
        else:
            extra = ""

        self.setStyleSheet(f"""
            QPushButton {{
                background-color: {bg};
                border: 2px solid {border};
                border-radius: 8px;
                color: {color};
                font-size: 12px;
                font-weight: bold;
                {extra}
            }}
            QPushButton:pressed {{ background-color: {DARK_SURFACE}; }}
        """)
class KFSBankButton(QPushButton):
    """A single KFS block in the bank inventory"""
    def __init__(self, kfs_type, team, parent=None):
        super().__init__(parent)
        self.kfs_type = kfs_type
        self.team = team
        self.is_active = False
        self.setFixedSize(70, 70)
        self.setFont(QFont("Segoe UI", 9, QFont.Bold))
        self.update_display()

    def update_display(self):
        color = "white"
        if self.kfs_type == 'r2':
            self.setText("R2\nKFS")
            bg = "#ff4757" if self.team == 'red' else "#1e90ff"
            border = "#c0392b" if self.team == 'red' else "#0984e3"
        elif self.kfs_type == 'r1':
            self.setText("")
            logo_path = "/home/rr-abu-hero/Desktop/r2_KFU-abuhero26/ROS_BERHASIL/src/gui_pkg/images/R1_box_kfs.png"
            self.setIcon(QIcon(logo_path))
            self.setIconSize(QSize(60, 60))
            bg = "#ff4757" if self.team == 'red' else "#1e90ff"
            border = "#ff6b81" if self.team == 'red' else "#70a1ff"
        elif self.kfs_type == 'fake':
            self.setText("FAKE\nKFS")
            bg = "#636e72"
            border = "#2d3436"

        if self.is_active:
            border = "#3498db"
            extra = "border-width: 4px;"
        else:
            extra = ""

        self.setStyleSheet(f"""
            QPushButton {{
                background-color: {bg};
                border: 2px solid {border};
                border-radius: 10px;
                color: {color};
                font-weight: 900;
                {extra}
            }}
            QPushButton:pressed {{ background-color: {DARK_SURFACE}; }}
        """)

class Zone2Page(QWidget):
    """Meihua Forest Route Planner"""
    go_back = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.team = 'red'
        self.route = []
        self.is_draw_mode = False
        self.is_pick_mode = False
        self.cells = {}  # number -> ForestCell
        self.kfs_placements = {}  # number -> kfs_type

        layout = QVBoxLayout(self)
        layout.setSpacing(8)
        layout.setContentsMargins(10, 5, 10, 5)

        # Header
        header = QHBoxLayout()
        self.title_label = QLabel("ZONE 2: MEIHUA FOREST")
        self.title_label.setFont(QFont("Segoe UI", 14, QFont.Bold))
        self.title_label.setStyleSheet(f"color: {GREEN_ACCENT};")
        header.addWidget(self.title_label)
        header.addStretch()

        btn_back = QPushButton("← Back")
        btn_back.setFont(QFont("Segoe UI", 11))
        btn_back.setStyleSheet(f"background-color: {DARK_SURFACE}; padding: 6px 14px;")
        btn_back.clicked.connect(self.go_back.emit)
        header.addWidget(btn_back)
        layout.addLayout(header)

        # Main content: Forest Grid (Top) + Controls (Bottom) untuk portrait
        content = QVBoxLayout()
        content.setSpacing(10)

        # ── TOP: Forest Grid ──
        grid_container = QVBoxLayout()

        # Exit Zone label
        exit_label = QLabel("▲ EXIT ZONE (10, 11, 12)")
        exit_label.setAlignment(Qt.AlignCenter)
        exit_label.setFont(QFont("Segoe UI", 9))
        exit_label.setStyleSheet(f"color: {TEXT_GRAY};")
        grid_container.addWidget(exit_label)

        # 4x3 Grid (row 4 = 10,11,12 at top, row 1 = 1,2,3 at bottom)
        self.grid_layout = QGridLayout()
        self.grid_layout.setSpacing(6)

        self.rebuild_forest_grid()

        grid_container.addLayout(self.grid_layout)

        # Entry Zone label
        entry_label = QLabel("▼ ENTRY ZONE (1, 2, 3)")
        entry_label.setAlignment(Qt.AlignCenter)
        entry_label.setFont(QFont("Segoe UI", 9))
        entry_label.setStyleSheet(f"color: {TEXT_GRAY};")
        grid_container.addWidget(entry_label)

        content.addLayout(grid_container, stretch=6)

        # ── BOTTOM: Controls Panel ──
        controls = QVBoxLayout()
        controls.setSpacing(6)

        # KFS Bank
        kfs_group = QGroupBox("KFS Inventory (Click to select)")
        kfs_layout = QGridLayout()
        kfs_layout.setSpacing(10)

        self.bank_buttons = []
        
        # Row 0: 3 R1s
        for i in range(3):
            btn = KFSBankButton('r1', self.team)
            kfs_layout.addWidget(btn, 0, i, Qt.AlignCenter)
            self.bank_buttons.append(btn)
            
        # Row 1: FAKE, R2, R2
        fake_btn = KFSBankButton('fake', self.team)
        kfs_layout.addWidget(fake_btn, 1, 0, Qt.AlignCenter)
        self.bank_buttons.append(fake_btn)
        
        for i in range(2):
            btn = KFSBankButton('r2', self.team)
            kfs_layout.addWidget(btn, 1, i+1, Qt.AlignCenter)
            self.bank_buttons.append(btn)
            
        # Row 2: empty, R2, R2
        for i in range(2):
            btn = KFSBankButton('r2', self.team)
            kfs_layout.addWidget(btn, 2, i+1, Qt.AlignCenter)
            self.bank_buttons.append(btn)

        for btn in self.bank_buttons:
            btn.clicked.connect(lambda checked, b=btn: self.on_bank_button_clicked(b))

        kfs_group.setLayout(kfs_layout)
        controls.addWidget(kfs_group)

        self.btn_eraser = QPushButton("🧹 Eraser (Clear Cell)")
        self.btn_eraser.setMinimumHeight(36)
        self.btn_eraser.setFont(QFont("Segoe UI", 10, QFont.Bold))
        self.btn_eraser.setStyleSheet(f"background-color: {DARK_SURFACE}; border-radius: 5px; color: white;")
        self.btn_eraser.clicked.connect(lambda: self.set_kfs_brush(None))
        controls.addWidget(self.btn_eraser)

        self.kfs_brush = None
        self.brush_label = QLabel("Brush: None")
        self.brush_label.setFont(QFont("Consolas", 9))
        self.brush_label.setStyleSheet(f"color: {TEXT_GRAY};")
        controls.addWidget(self.brush_label)

        # Mode buttons
        mode_layout = QHBoxLayout()
        self.btn_draw = QPushButton("🛤 Draw")
        self.btn_draw.setFont(QFont("Segoe UI", 11, QFont.Bold))
        self.btn_draw.setMinimumHeight(40)
        self.btn_draw.setCheckable(True)
        self.btn_draw.setStyleSheet(f"""
            QPushButton {{ background-color: {BLUE_DARK}; border-radius: 6px; color: white; }}
            QPushButton:checked {{ background-color: {RED_ACCENT}; }}
            QPushButton:pressed {{ background-color: {DARK_SURFACE}; }}
        """)
        self.btn_draw.clicked.connect(self.toggle_draw_mode)

        self.btn_pick = QPushButton("🖐 Pick")
        self.btn_pick.setFont(QFont("Segoe UI", 11, QFont.Bold))
        self.btn_pick.setMinimumHeight(40)
        self.btn_pick.setCheckable(True)
        self.btn_pick.setStyleSheet(f"""
            QPushButton {{ background-color: {ORANGE_ACCENT}; border-radius: 6px; color: white; }}
            QPushButton:checked {{ background-color: {GREEN_ACCENT}; }}
            QPushButton:pressed {{ background-color: {DARK_SURFACE}; }}
        """)
        self.btn_pick.clicked.connect(self.toggle_pick_mode)

        mode_layout.addWidget(self.btn_draw)
        mode_layout.addWidget(self.btn_pick)
        controls.addLayout(mode_layout)

        # Route display
        self.route_label = QLabel("Route: (empty)")
        self.route_label.setFont(QFont("Consolas", 10))
        self.route_label.setWordWrap(True)
        self.route_label.setMinimumHeight(60)
        self.route_label.setStyleSheet(f"""
            background-color: {DARK_CARD};
            border: 1px solid {DARK_SURFACE};
            border-radius: 5px;
            padding: 6px;
            color: {YELLOW_ACCENT};
        """)
        controls.addWidget(self.route_label)

        # Action buttons (2x2 Grid)
        action_layout = QGridLayout()
        action_layout.setSpacing(6)

        self.btn_ai = QPushButton("🤖 AI Generate")
        self.btn_ai.setFont(QFont("Segoe UI", 11, QFont.Bold))
        self.btn_ai.setMinimumHeight(40)
        self.btn_ai.setStyleSheet(f"""
            QPushButton {{ background-color: {YELLOW_ACCENT}; color: #333; border-radius: 6px; }}
            QPushButton:pressed {{ background-color: {ORANGE_ACCENT}; }}
        """)
        self.btn_ai.clicked.connect(self.generate_ai)
        action_layout.addWidget(self.btn_ai, 0, 0)

        self.btn_reset = QPushButton("🔄 Reset Route")
        self.btn_reset.setFont(QFont("Segoe UI", 10))
        self.btn_reset.setMinimumHeight(40)
        self.btn_reset.setStyleSheet(f"background-color: {DARK_SURFACE}; border-radius: 6px;")
        self.btn_reset.clicked.connect(self.reset_route)
        action_layout.addWidget(self.btn_reset, 0, 1)

        self.btn_send = QPushButton("SAVE ROUTE")
        self.btn_send.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.btn_send.setMinimumHeight(44)
        self.btn_send.setStyleSheet(f"""
            QPushButton {{ background-color: {DARK_SURFACE}; color: {TEXT_WHITE}; border-radius: 8px; border: 1px solid {TEXT_GRAY}; }}
            QPushButton:pressed {{ background-color: {DARK_CARD}; }}
        """)
        self.btn_send.clicked.connect(self.send_route)
        action_layout.addWidget(self.btn_send, 1, 0)

        self.btn_start2 = QPushButton("START PHASE 2")
        self.btn_start2.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.btn_start2.setMinimumHeight(44)
        self.btn_start2.setStyleSheet(f"""
            QPushButton {{ background-color: {GREEN_ACCENT}; color: #333; border-radius: 8px; }}
            QPushButton:pressed {{ background-color: #27ae60; }}
        """)
        self.btn_start2.clicked.connect(self.start_phase_2)
        action_layout.addWidget(self.btn_start2, 1, 1)

        controls.addLayout(action_layout)

        # E-STOP
        self.btn_estop = QPushButton("E-STOP")
        self.btn_estop.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.btn_estop.setMinimumHeight(44)
        self.btn_estop.setStyleSheet(f"""
            QPushButton {{ background-color: {RED_ACCENT}; border: 2px solid #ff6b6b; border-radius: 8px; }}
            QPushButton:pressed {{ background-color: #ff0000; }}
        """)
        self.btn_estop.clicked.connect(lambda: send_cmd("stop"))
        controls.addWidget(self.btn_estop)

        controls.addStretch()
        content.addLayout(controls, stretch=4)
        layout.addLayout(content)

        # Status bar dipindahkan ke atas sedikit karena btn_exit dihapus
        # Status bar
        self.status_label = QLabel("STANDBY")
        self.status_label.setFont(QFont("Consolas", 10))
        self.status_label.setAlignment(Qt.AlignCenter)
        self.status_label.setStyleSheet(f"color: {TEXT_GRAY}; padding: 3px;")
        layout.addWidget(self.status_label)

    def rebuild_forest_grid(self):
        while self.grid_layout.count():
            child = self.grid_layout.takeAt(0)
            if child.widget():
                child.widget().deleteLater()
        self.cells.clear()
        
        height_map = [400, 200, 400, 200, 400, 600, 400, 600, 400, 200, 400, 200]

        for row in range(4):
            for col in range(3):
                if self.team == 'blue':
                    num = (3 - row) * 3 + col + 1
                else:
                    num = (3 - row) * 3 + (2 - col) + 1
                    
                cell = ForestCell(num, height_map[num - 1], self.team)
                cell.clicked.connect(lambda checked, n=num: self.on_cell_clicked(n))
                self.grid_layout.addWidget(cell, row, col)
                self.cells[num] = cell

    def set_team(self, team):
        self.team = team
        color = RED_ACCENT if team == 'red' else BLUE_ACCENT
        team_text = "RED" if team == 'red' else "BLUE"
        self.title_label.setText(f"ZONE 2: MEIHUA FOREST ({team_text})")
        self.title_label.setStyleSheet(f"color: {color};")
        self.rebuild_forest_grid()
        self.reset_route()
        self.kfs_placements.clear()
        
        for btn in self.bank_buttons:
            btn.team = team
            btn.update_display()
            
        self.set_kfs_brush(None)

    def on_bank_button_clicked(self, btn):
        self.set_kfs_brush(btn.kfs_type)

    def update_inventory_display(self):
        placed_counts = {'r2': 0, 'r1': 0, 'fake': 0}
        for ktype in self.kfs_placements.values():
            placed_counts[ktype] += 1
            
        visible_counts = {'r2': 4 - placed_counts['r2'], 
                          'r1': 3 - placed_counts['r1'], 
                          'fake': 1 - placed_counts['fake']}
                          
        current_visible = {'r2': 0, 'r1': 0, 'fake': 0}
        
        if self.kfs_brush and visible_counts[self.kfs_brush] <= 0:
            self.kfs_brush = None
            self.brush_label.setText("Brush: None (exhausted)")
            
        for btn in self.bank_buttons:
            ktype = btn.kfs_type
            if current_visible[ktype] < visible_counts[ktype]:
                btn.setVisible(True)
                btn.is_active = (self.kfs_brush == ktype)
                btn.update_display()
                current_visible[ktype] += 1
            else:
                btn.setVisible(False)

    def set_kfs_brush(self, kfs_type):
        self.kfs_brush = kfs_type
        if kfs_type:
            self.brush_label.setText(f"Brush: {kfs_type.upper()} (tap cell to place)")
        else:
            self.brush_label.setText("Brush: ERASER (tap cell to clear)")
        self.update_inventory_display()

    def toggle_draw_mode(self):
        self.is_draw_mode = self.btn_draw.isChecked()
        if self.is_draw_mode:
            self.btn_draw.setText("❌ Cancel Route")
            self.reset_route()
            self.update_valid_next()
        else:
            self.btn_draw.setText("🛤 Draw")
            self.is_pick_mode = False
            self.btn_pick.setChecked(False)
            self.clear_highlights()

    def toggle_pick_mode(self):
        if not self.is_draw_mode:
            self.btn_pick.setChecked(False)
            return
        self.is_pick_mode = self.btn_pick.isChecked()

    def on_cell_clicked(self, num):
        cell = self.cells[num]

        # If NOT in draw mode → place/remove KFS
        if not self.is_draw_mode:
            old_kfs = self.kfs_placements.get(num)
            
            if self.kfs_brush is not None:
                if old_kfs == self.kfs_brush:
                    return
                    
                # Placement rules validation
                if self.kfs_brush == 'r1' and num not in BOUNDARY_NODES:
                    self.status_label.setText("Error: R1 KFS hanya bisa di pinggir (bukan tiang 5 atau 8)!")
                    self.status_label.setStyleSheet(f"color: {RED_ACCENT}; padding: 3px;")
                    return
                if self.kfs_brush == 'fake' and num in ENTRY_NODES:
                    self.status_label.setText("Error: FAKE KFS tidak bisa di Entry Zone (1, 2, 3)!")
                    self.status_label.setStyleSheet(f"color: {RED_ACCENT}; padding: 3px;")
                    return
                    
                # Check limits before adding
                placed_counts = {'r2': 0, 'r1': 0, 'fake': 0}
                for ktype in self.kfs_placements.values():
                    placed_counts[ktype] += 1
                    
                max_allowed = {'r2': 4, 'r1': 3, 'fake': 1}
                current = placed_counts[self.kfs_brush]
                
                if current >= max_allowed[self.kfs_brush]:
                    self.status_label.setText(f"Error: {self.kfs_brush.upper()} KFS habis!")
                    self.status_label.setStyleSheet(f"color: {RED_ACCENT}; padding: 3px;")
                    return
                    
                cell.set_kfs(self.kfs_brush)
                self.kfs_placements[num] = self.kfs_brush
                self.update_inventory_display()
            else:
                if old_kfs:
                    cell.set_kfs(None)
                    del self.kfs_placements[num]
                self.update_inventory_display()
            return

        # ── DRAW MODE ──

        # Undo pick
        if self.route and self.route[-1] == f"pick{num}":
            self.route.pop()
            self.update_route_display()
            self.update_valid_next()
            return

        # Undo last node
        if self.route and self.route[-1] == num:
            self.route.pop()
            # Also pop pick/waiting before it
            if self.route and self.route[-1] == f"pick{num}":
                self.route.pop()
            if self.route and self.route[-1] == 'waiting':
                self.route.pop()
            self.update_route_display()
            self.update_valid_next()
            return

        # Fake KFS validation
        if self.kfs_placements.get(num) == 'fake':
            return

        # Pick mode
        if self.is_pick_mode:
            if self.kfs_placements.get(num) == 'r2':
                picks = [s for s in self.route if isinstance(s, str) and s.startswith('pick')]
                if len(picks) < 4:
                    self.route.append(f"pick{num}")
                    self.update_route_display()
                    self.update_valid_next()
            return

        # Validate adjacency
        if not self.route:
            if num not in ENTRY_NODES:
                return
        else:
            num_nodes = [s for s in self.route if isinstance(s, int)]
            last_node = num_nodes[-1] if num_nodes else None
            if last_node and num not in ADJACENCY_MAP.get(last_node, []):
                return
            if num in self.route:
                return

        # Auto-detect KFS and add actions
        kfs_here = self.kfs_placements.get(num)
        if kfs_here == 'r1':
            self.route.append('waiting')
        if kfs_here == 'r2':
            picks = [s for s in self.route if isinstance(s, str) and s.startswith('pick')]
            if len(picks) < 4:
                self.route.append(f"pick{num}")

        self.route.append(num)
        self.update_route_display()
        self.update_valid_next()

    def update_route_display(self):
        if self.route:
            parts = [str(s) for s in self.route]
            self.route_label.setText("Route: " + " → ".join(parts))
        else:
            self.route_label.setText("Route: (empty)")

    def update_valid_next(self):
        # Clear all highlights first
        for cell in self.cells.values():
            cell.is_in_route = False
            cell.is_valid_next = False
            cell.is_pick_target = False

        if not self.is_draw_mode:
            for cell in self.cells.values():
                cell.update_display()
            return

        # Mark route nodes
        for step in self.route:
            if isinstance(step, int) and step in self.cells:
                self.cells[step].is_in_route = True
            elif isinstance(step, str) and step.startswith('pick'):
                pick_num = int(step.replace('pick', ''))
                if pick_num in self.cells:
                    self.cells[pick_num].is_pick_target = True

        # Calculate valid next
        if not self.route:
            valid = [n for n in ENTRY_NODES if self.kfs_placements.get(n) != 'fake']
        else:
            num_nodes = [s for s in self.route if isinstance(s, int)]
            if num_nodes:
                last = num_nodes[-1]
                valid = [n for n in ADJACENCY_MAP.get(last, [])
                         if n not in self.route and self.kfs_placements.get(n) != 'fake']
            else:
                valid = []

        for n in valid:
            if n in self.cells:
                self.cells[n].is_valid_next = True

        for cell in self.cells.values():
            cell.update_display()

    def clear_highlights(self):
        for cell in self.cells.values():
            cell.is_in_route = False
            cell.is_valid_next = False
            cell.is_pick_target = False
            cell.update_display()

    def reset_route(self):
        self.route = []
        self.update_route_display()
        self.update_valid_next()

    def generate_ai(self):
        r2_pos = [n for n, t in self.kfs_placements.items() if t == 'r2']
        fake_pos = [n for n, t in self.kfs_placements.items() if t == 'fake']
        r1_pos = [n for n, t in self.kfs_placements.items() if t == 'r1']

        path, error = generate_ai_path(r2_pos, fake_pos, r1_pos)
        if path:
            self.route = path
            self.is_draw_mode = True
            self.btn_draw.setChecked(True)
            self.btn_draw.setText("❌ Cancel Route")
            self.update_route_display()
            self.update_valid_next()
            self.status_label.setText(f"AI: Route found! ({len([s for s in path if isinstance(s, int)])} moves)")
            self.status_label.setStyleSheet(f"color: {GREEN_ACCENT};")
        else:
            self.status_label.setText(f"AI ERROR: {error}")
            self.status_label.setStyleSheet(f"color: {RED_ACCENT};")
            QMessageBox.warning(self, "AI Routing Error", error)

    def send_route(self):
        if not self.route:
            self.status_label.setText("ERROR: No route to send!")
            self.status_label.setStyleSheet(f"color: {RED_ACCENT};")
            return

        num_nodes = [s for s in self.route if isinstance(s, int)]
        if not num_nodes or num_nodes[-1] not in EXIT_NODES:
            self.status_label.setText("ERROR: Route must end at Exit Zone (10/11/12)!")
            self.status_label.setStyleSheet(f"color: {RED_ACCENT};")
            return

        # Send route as JSON array to ROS2 Controller Node
        route_json = json.dumps(self.route)
        send_route_to_ros(route_json)
        self.status_label.setText(f"SENT! Route: {len(self.route)} steps")
        self.status_label.setStyleSheet(f"color: {GREEN_ACCENT};")

    def start_phase_2(self):
        send_gui_cmd_to_ros("START_PHASE_2")
        self.status_label.setText("PHASE 2 STARTED (Command Sent)")
        robot_state.auto_status = "RUNNING"

    def update_status(self):
        if robot_state.stm32_ok:
            yaw = f"Yaw:{robot_state.imu_yaw:.1f}°"
            tof2 = f"ToF BL:{robot_state.tof_2:.0f}" if robot_state.tof_2 else "ToF BL:?"
            tof3 = f"Kn:{robot_state.tof_3:.0f}" if robot_state.tof_3 else "Kn:?"
            self.status_label.setText(f"{yaw} | {tof2}cm | {tof3}cm")
            self.status_label.setStyleSheet(f"color: {TEXT_GRAY};")


# ========================================================================
# PAGE: ZONE 1 — SPEARHEAD RACK (Proximity Weapon)
# ========================================================================
class Zone1Page(QWidget):
    """Spearhead Rack — Proximity Weapon Controller"""
    go_back = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.team = 'red'
        layout = QVBoxLayout(self)
        layout.setSpacing(8)
        layout.setContentsMargins(10, 5, 10, 5)

        # Header
        header = QHBoxLayout()
        self.title_label = QLabel("ZONE 1: SPEARHEAD RACK")
        self.title_label.setFont(QFont("Segoe UI", 14, QFont.Bold))
        self.title_label.setStyleSheet(f"color: {ORANGE_ACCENT};")
        header.addWidget(self.title_label)
        header.addStretch()

        btn_back = QPushButton("← Back")
        btn_back.setFont(QFont("Segoe UI", 11))
        btn_back.setStyleSheet(f"background-color: {DARK_SURFACE}; padding: 6px 14px;")
        btn_back.clicked.connect(self.go_back.emit)
        header.addWidget(btn_back)
        layout.addLayout(header)

        # Main content
        content = QVBoxLayout() # Ubah ke Vertikal untuk portrait
        content.setSpacing(15)

        # ── TOP: Weapon selector + main controls ──
        left = QVBoxLayout()
        left.setSpacing(8)

        # Weapon target selector
        weapon_group = QGroupBox("Target Weapon")
        weapon_layout = QHBoxLayout()
        self.weapon_buttons = {}
        for w in [2, 3, 4, 5, 6]:
            btn = QPushButton(str(w))
            btn.setFont(QFont("Segoe UI", 14, QFont.Bold))
            btn.setMinimumSize(60, 90)
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
            btn.setCheckable(True)
            btn.setStyleSheet(f"""
                QPushButton {{
                    background-color: {DARK_CARD}; border: 2px solid {DARK_SURFACE};
                    border-radius: 8px; color: {TEXT_WHITE};
                }}
                QPushButton:checked {{
                    background-color: {ORANGE_ACCENT}; border-color: {YELLOW_ACCENT};
                    color: #333;
                }}
            """)
            btn.clicked.connect(lambda checked, n=w: self.select_weapon(n))
            weapon_layout.addWidget(btn)
            self.weapon_buttons[w] = btn
        self.weapon_buttons[2].setChecked(True)
        self.selected_weapon = 2
        weapon_group.setLayout(weapon_layout)
        left.addWidget(weapon_group)

        # Main control buttons
        ctrl_layout = QGridLayout()
        ctrl_layout.setSpacing(8)

        self.btn_entry = QPushButton("📍 ENTRY ZONE\n(ToF Kanan)")
        self.btn_entry.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.btn_entry.setMinimumHeight(150)
        self.btn_entry.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.btn_entry.setStyleSheet(f"background-color: {BLUE_DARK}; border-radius: 10px;")
        self.btn_entry.clicked.connect(self.start_entry_zone)
        ctrl_layout.addWidget(self.btn_entry, 0, 0)

        self.btn_start = QPushButton("▶️ START\nWEAPON")
        self.btn_start.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.btn_start.setMinimumHeight(150)
        self.btn_start.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.btn_start.setStyleSheet(f"background-color: {GREEN_ACCENT}; color: #333; border-radius: 10px;")
        self.btn_start.clicked.connect(self.start_weapon)
        ctrl_layout.addWidget(self.btn_start, 0, 1)

        self.btn_stop = QPushButton("🛑 STOP")
        self.btn_stop.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.btn_stop.setMinimumHeight(150)
        self.btn_stop.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.btn_stop.setStyleSheet(f"background-color: {RED_ACCENT}; border-radius: 10px;")
        self.btn_stop.clicked.connect(self.stop_all)
        ctrl_layout.addWidget(self.btn_stop, 0, 2)

        left.addLayout(ctrl_layout)

        # Recovery buttons
        recovery_layout = QHBoxLayout()
        recovery_layout.setSpacing(8)

        self.btn_capit = QPushButton("🔧 CAPIT ULANG")
        self.btn_capit.setFont(QFont("Segoe UI", 11, QFont.Bold))
        self.btn_capit.setMinimumHeight(120)
        self.btn_capit.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.btn_capit.setStyleSheet(f"background-color: {ORANGE_ACCENT}; color: #333; border-radius: 8px;")
        self.btn_capit.clicked.connect(lambda: self.send_prox_signal("capit"))
        self.btn_capit.setEnabled(False)

        self.btn_next = QPushButton("⏭ NEXT SILO")
        self.btn_next.setFont(QFont("Segoe UI", 11, QFont.Bold))
        self.btn_next.setMinimumHeight(120)
        self.btn_next.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.btn_next.setStyleSheet(f"background-color: {BLUE_DARK}; border-radius: 8px;")
        self.btn_next.clicked.connect(lambda: self.send_prox_signal("next"))
        self.btn_next.setEnabled(False)

        self.btn_lepas = QPushButton("🔓 LEPAS CAPIT")
        self.btn_lepas.setFont(QFont("Segoe UI", 11, QFont.Bold))
        self.btn_lepas.setMinimumHeight(120)
        self.btn_lepas.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.btn_lepas.setStyleSheet(f"background-color: #8e44ad; border-radius: 8px;")
        self.btn_lepas.clicked.connect(self.lepas_capit)
        self.btn_lepas.setEnabled(False)

        recovery_layout.addWidget(self.btn_capit)
        recovery_layout.addWidget(self.btn_next)
        recovery_layout.addWidget(self.btn_lepas)
        left.addLayout(recovery_layout)

        # Utility buttons
        util_layout = QHBoxLayout()

        btn_reset = QPushButton("🔄 Reset STM32")
        btn_reset.setFont(QFont("Segoe UI", 10))
        btn_reset.setMinimumHeight(90)
        btn_reset.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        btn_reset.setStyleSheet(f"background-color: {DARK_SURFACE}; border-radius: 6px;")
        btn_reset.clicked.connect(lambda: (send_cmd("enable"), send_cmd("reset")))

        btn_handbrake = QPushButton("🔓 Handbrake")
        btn_handbrake.setFont(QFont("Segoe UI", 10))
        btn_handbrake.setMinimumHeight(90)
        btn_handbrake.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        btn_handbrake.setStyleSheet(f"background-color: {DARK_SURFACE}; border-radius: 6px;")
        btn_handbrake.clicked.connect(lambda: send_cmd("estop"))

        btn_servo_relax = QPushButton("🔌 Servo Relax")
        btn_servo_relax.setFont(QFont("Segoe UI", 10))
        btn_servo_relax.setMinimumHeight(90)
        btn_servo_relax.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        btn_servo_relax.setStyleSheet(f"background-color: {DARK_SURFACE}; border-radius: 6px;")
        btn_servo_relax.clicked.connect(self.servo_relax)

        util_layout.addWidget(btn_reset)
        util_layout.addWidget(btn_handbrake)
        util_layout.addWidget(btn_servo_relax)
        left.addLayout(util_layout)

        # left.addStretch() dihapus agar tidak ada ruang kosong dan tombol bisa memanjang
        content.addLayout(left, stretch=5)

        # ── BOTTOM: Status Panel ──
        right = QVBoxLayout()
        right.setSpacing(8)

        # Proximity indicators
        prox_group = QGroupBox("Proximity Sensor")
        prox_layout = QHBoxLayout()
        self.prox_left_indicator = QLabel("⬜ L")
        self.prox_left_indicator.setFont(QFont("Segoe UI", 18, QFont.Bold))
        self.prox_left_indicator.setAlignment(Qt.AlignCenter)
        self.prox_right_indicator = QLabel("⬜ R")
        self.prox_right_indicator.setFont(QFont("Segoe UI", 18, QFont.Bold))
        self.prox_right_indicator.setAlignment(Qt.AlignCenter)
        prox_layout.addWidget(self.prox_left_indicator)
        prox_layout.addWidget(self.prox_right_indicator)
        prox_group.setLayout(prox_layout)
        right.addWidget(prox_group)

        # Phase display
        self.phase_label = QLabel("Phase: STANDBY")
        self.phase_label.setFont(QFont("Consolas", 12, QFont.Bold))
        self.phase_label.setWordWrap(True)
        self.phase_label.setMinimumHeight(50)
        self.phase_label.setStyleSheet(f"""
            background-color: {DARK_CARD}; border: 1px solid {DARK_SURFACE};
            border-radius: 5px; padding: 8px; color: {YELLOW_ACCENT};
        """)
        right.addWidget(self.phase_label)

        # Sensor data
        sensor_group = QGroupBox("Sensor Data")
        sensor_layout = QVBoxLayout()
        self.sensor_labels = {}
        for key in ["IMU Yaw", "ToF BL-Kiri", "ToF BL-Kanan", "ToF Kanan", "Enc X", "Enc Y"]:
            lbl = QLabel(f"{key}: ?")
            lbl.setFont(QFont("Consolas", 10))
            sensor_layout.addWidget(lbl)
            self.sensor_labels[key] = lbl
        sensor_group.setLayout(sensor_layout)
        right.addWidget(sensor_group)

        right.addStretch()
        content.addLayout(right, stretch=4)
        layout.addLayout(content)

        # btn_exit dihapus karena sudah ada back di atas

        # Status bar
        self.status_label = QLabel("STANDBY")
        self.status_label.setFont(QFont("Consolas", 11, QFont.Bold))
        self.status_label.setAlignment(Qt.AlignCenter)
        self.status_label.setMinimumHeight(30)
        self.status_label.setStyleSheet(f"""
            background-color: {DARK_CARD}; border: 1px solid {DARK_SURFACE};
            border-radius: 5px; padding: 5px; color: {GREEN_ACCENT};
        """)
        layout.addWidget(self.status_label)

    def select_weapon(self, num):
        self.selected_weapon = num
        for w, btn in self.weapon_buttons.items():
            btn.setChecked(w == num)

    def start_entry_zone(self):
        send_gui_cmd_to_ros("START_ENTRY_ZONE")
        self.status_label.setText("ENTRY ZONE: Command Sent to Controller...")
        self.phase_label.setText("Phase: P_ENTRY")
        robot_state.auto_status = "RUNNING"

    def start_weapon(self):
        send_gui_cmd_to_ros(f"START_WEAPON_{self.selected_weapon}")
        self.status_label.setText(f"WEAPON {self.selected_weapon}: Command Sent...")
        self.phase_label.setText("Phase: P1")
        robot_state.auto_status = "RUNNING"

    def stop_all(self):
        send_gui_cmd_to_ros("STOP_ALL")
        send_cmd("stop") # Keep the legacy hardware stop for immediate safety
        robot_state.prox_running = False
        robot_state.auto_status = "STOPPED"
        self.status_label.setText("🛑 STOPPED (Command Sent)")
        self.status_label.setStyleSheet(f"""
            background-color: {DARK_CARD}; border: 1px solid {RED_ACCENT};
            border-radius: 5px; padding: 5px; color: {RED_ACCENT};
        """)
        self.phase_label.setText("Phase: STOPPED")
        self.btn_capit.setEnabled(False)
        self.btn_next.setEnabled(False)
        self.btn_lepas.setEnabled(False)

    def send_prox_signal(self, signal_type):
        send_gui_cmd_to_ros(f"PROX_SIGNAL_{signal_type.upper()}")

    def lepas_capit(self):
        send_gui_cmd_to_ros("LEPAS_CAPIT")
        self.status_label.setText("LEPAS CAPIT! (Command Sent)")

    def servo_relax(self):
        send_gui_cmd_to_ros("SERVO_RELAX")
        self.status_label.setText("Servo Relax! (Command Sent)")

    def update_status(self):
        # Update proximity indicators
        if robot_state.prox_left == 0:
            self.prox_left_indicator.setText("🟢 L")
            self.prox_left_indicator.setStyleSheet(f"color: {GREEN_ACCENT};")
        else:
            self.prox_left_indicator.setText("⬜ L")
            self.prox_left_indicator.setStyleSheet(f"color: {TEXT_GRAY};")

        if robot_state.prox_right == 0:
            self.prox_right_indicator.setText("🟢 R")
            self.prox_right_indicator.setStyleSheet(f"color: {GREEN_ACCENT};")
        else:
            self.prox_right_indicator.setText("⬜ R")
            self.prox_right_indicator.setStyleSheet(f"color: {TEXT_GRAY};")

        # Update sensor data
        self.sensor_labels["IMU Yaw"].setText(f"IMU Yaw: {robot_state.imu_yaw:.1f}°")
        t1 = f"{robot_state.tof_1:.1f}" if robot_state.tof_1 else "?"
        t2 = f"{robot_state.tof_2:.1f}" if robot_state.tof_2 else "?"
        t3 = f"{robot_state.tof_3:.1f}" if robot_state.tof_3 else "?"
        self.sensor_labels["ToF BL-Kiri"].setText(f"ToF BL-Kiri: {t2}cm")
        self.sensor_labels["ToF BL-Kanan"].setText(f"ToF BL-Kanan: {t1}cm")
        self.sensor_labels["ToF Kanan"].setText(f"ToF Kanan: {t3}cm")
        self.sensor_labels["Enc X"].setText(f"Enc X: {robot_state.enc_x:.0f}")
        self.sensor_labels["Enc Y"].setText(f"Enc Y: {robot_state.enc_y:.0f}")


# ========================================================================
# PAGE: ZONE 3 — TIC-TAC-TOE & GENDONGAN
# ========================================================================
class Zone3Page(QWidget):
    go_back = pyqtSignal()

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setSpacing(10)

        # Header
        header = QHBoxLayout()
        self.title_label = QLabel("ZONE 3: TIC-TAC-TOE")
        self.title_label.setFont(QFont("Segoe UI", 16, QFont.Bold))
        self.title_label.setStyleSheet(f"color: {BLUE_ACCENT};")
        header.addWidget(self.title_label)
        header.addStretch()

        btn_back = QPushButton("← Back")
        btn_back.setFont(QFont("Segoe UI", 11))
        btn_back.setStyleSheet(f"background-color: {DARK_SURFACE}; padding: 6px 14px;")
        btn_back.clicked.connect(self.go_back.emit)
        header.addWidget(btn_back)
        layout.addLayout(header)

        # RETRY SETTINGS
        retry_group = QGroupBox("Retry Settings")
        retry_group.setFont(QFont("Segoe UI", 12, QFont.Bold))
        retry_layout = QVBoxLayout()
        
        info_label = QLabel("Robot otomatis masuk Zone 3 setelah Zone 2.\nGunakan tombol di bawah ini JIKA robot gagal dan perlu mengulang (Retry).")
        info_label.setStyleSheet(f"color: {TEXT_GRAY};")
        retry_layout.addWidget(info_label)

        # Retry column selection
        col_layout = QHBoxLayout()
        self.btn_col1 = QPushButton("Col 1 (Kiri)")
        self.btn_col2 = QPushButton("Col 2 (Tengah)")
        self.btn_col3 = QPushButton("Col 3 (Kanan)")
        
        self.retry_col = 2
        for i, btn in enumerate([self.btn_col1, self.btn_col2, self.btn_col3], start=1):
            btn.setCheckable(True)
            btn.setMinimumHeight(40)
            btn.setStyleSheet(f"""
                QPushButton {{ background-color: {DARK_CARD}; border: 1px solid {TEXT_GRAY}; border-radius: 5px; }}
                QPushButton:checked {{ background-color: {BLUE_ACCENT}; color: white; }}
            """)
            btn.clicked.connect(lambda checked, num=i: self.set_retry_col(num))
            col_layout.addWidget(btn)
        
        self.btn_col2.setChecked(True) # Default tengah
        retry_layout.addLayout(col_layout)

        # Action Buttons
        self.btn_retry_grab = QPushButton("RETRY: Ambil Box Jatuh")
        self.btn_retry_grab.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.btn_retry_grab.setMinimumHeight(45)
        self.btn_retry_grab.setStyleSheet(f"background-color: {ORANGE_ACCENT}; color: #333; border-radius: 8px;")
        self.btn_retry_grab.clicked.connect(lambda: send_gui_cmd_to_ros(f"RETRY_ZONE3_GRAB"))
        retry_layout.addWidget(self.btn_retry_grab)

        self.btn_retry_place = QPushButton("RETRY: Taruh Rack")
        self.btn_retry_place.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.btn_retry_place.setMinimumHeight(45)
        self.btn_retry_place.setStyleSheet(f"background-color: {GREEN_ACCENT}; color: #333; border-radius: 8px;")
        self.btn_retry_place.clicked.connect(lambda: send_gui_cmd_to_ros(f"RETRY_ZONE3_PLACE_{self.retry_col}"))
        retry_layout.addWidget(self.btn_retry_place)

        retry_group.setLayout(retry_layout)
        layout.addWidget(retry_group)

        layout.addStretch()

        # E-STOP
        self.btn_estop = QPushButton("STOP")
        self.btn_estop.setFont(QFont("Segoe UI", 12, QFont.Bold))
        self.btn_estop.setMinimumHeight(44)
        self.btn_estop.setStyleSheet(f"""
            QPushButton {{ background-color: {RED_ACCENT}; border: 2px solid #ff6b6b; border-radius: 8px; }}
            QPushButton:pressed {{ background-color: #ff0000; }}
        """)
        self.btn_estop.clicked.connect(lambda: send_cmd("stop"))
        layout.addWidget(self.btn_estop)

    def set_retry_col(self, col):
        self.retry_col = col
        self.btn_col1.setChecked(col == 1)
        self.btn_col2.setChecked(col == 2)
        self.btn_col3.setChecked(col == 3)


# ========================================================================
# MAIN WINDOW
# ========================================================================
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ABU HERO 2026 — R2 Arena Controller")
        self.setMinimumSize(600, 1024)

        if args.fullscreen:
            self.showFullScreen()

        self.team = 'red'

        # Menu bar dihilangkan agar tampilan lebih clean (full screen tanpa File bar)
        # self.create_menu_bar()

        # Central widget with stacked pages
        self.stack = QStackedWidget()
        self.setCentralWidget(self.stack)

        # Create pages
        self.lock_screen = LockScreen()
        self.home_page = HomePage()
        self.zone_select_page = ZoneSelectPage()
        self.zone1_page = Zone1Page()
        self.zone2_page = Zone2Page()
        self.zone3_page = Zone3Page()

        self.stack.addWidget(self.lock_screen)      # 0
        self.stack.addWidget(self.home_page)        # 1
        self.stack.addWidget(self.zone_select_page) # 2
        self.stack.addWidget(self.zone1_page)       # 3
        self.stack.addWidget(self.zone2_page)       # 4
        self.stack.addWidget(self.zone3_page)       # 5

        # Connect signals
        self.lock_screen.unlocked.connect(lambda: self.stack.setCurrentIndex(1))
        self.home_page.team_selected.connect(self.on_team_selected)
        self.zone_select_page.zone_selected.connect(self.on_zone_selected)
        self.zone_select_page.go_back.connect(lambda: self.stack.setCurrentIndex(1))
        self.zone1_page.go_back.connect(lambda: self.stack.setCurrentIndex(2))
        self.zone2_page.go_back.connect(lambda: self.stack.setCurrentIndex(2))
        self.zone3_page.go_back.connect(lambda: self.stack.setCurrentIndex(2))

        # Status update timer (10 Hz)
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_all_status)
        self.timer.start(100)

        # Start ROS 2 thread
        self.serial_thread = None
        if not args.no_serial:
            # detect_ports()  # TODO: Implement or import if needed for servo
            self.serial_thread = ROS2Thread()
            self.serial_thread.data_updated.connect(self.update_all_status)
            self.serial_thread.start()

    def on_team_selected(self, team):
        self.team = team
        self.zone_select_page.set_team(team)
        self.zone2_page.set_team(team)
        self.stack.setCurrentIndex(2)

    def on_zone_selected(self, zone_id):
        if zone_id == 1:
            self.stack.setCurrentIndex(3)
        elif zone_id == 2:
            self.stack.setCurrentIndex(4)
        elif zone_id == 3:
            self.stack.setCurrentIndex(5)

    def create_menu_bar(self):
        """Create menu bar with File > Exit option"""
        menubar = self.menuBar()
        menubar.setStyleSheet(f"""
            QMenuBar {{
                background-color: #1a1a1a;
                color: white;
                border-bottom: 1px solid #2c3e50;
            }}
            QMenuBar::item:selected {{
                background-color: #2c3e50;
            }}
            QMenu {{
                background-color: #1a1a1a;
                color: white;
                border: 1px solid #2c3e50;
            }}
            QMenu::item:selected {{
                background-color: #2c3e50;
            }}
        """)
        
        # File menu
        file_menu = menubar.addMenu("File")
        
        # Exit action
        exit_action = file_menu.addAction("Exit / Keluar")
        exit_action.setShortcut("Escape")
        exit_action.setShortcutVisibleInContextMenu(True)
        exit_action.triggered.connect(self.confirm_exit)
        
        # Alt+F4 shortcut (fallback)
        alt_f4_action = file_menu.addAction("")
        alt_f4_action.setShortcut("Alt+F4")
        alt_f4_action.triggered.connect(self.confirm_exit)

    def confirm_exit(self):
        """Show confirmation dialog before exiting"""
        reply = QMessageBox.question(
            self,
            '⚠️ Keluar Aplikasi?',
            'Apakah Anda yakin ingin menutup ABU HERO ARENA CONTROLLER?\n\nData yang belum disimpan akan hilang.',
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            self.close()
    
        if zone == 1:
            self.stack.setCurrentIndex(3)
        elif zone == 2:
            self.stack.setCurrentIndex(4)

    def update_all_status(self):
        current = self.stack.currentWidget()
        if hasattr(current, 'update_status'):
            current.update_status()

    def closeEvent(self, event):
        if self.serial_thread:
            self.serial_thread.stop()
            self.serial_thread.wait(1000)
        send_cmd("stop")
        event.accept()


# ========================================================================
# MAIN
# ========================================================================
def main():
    app = QApplication(sys.argv)
    app.setStyleSheet(GLOBAL_STYLE)

    window = MainWindow()
    window.show()

    print("=" * 55)
    print("  [ABU HERO 2026] R2 NATIVE ARENA GUI")
    print(f"  Mode: {'NO-SERIAL (Testing)' if args.no_serial else 'LIVE'}")
    print("=" * 55)

    sys.exit(app.exec_())

if __name__ == '__main__':
    main()
