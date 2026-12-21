import sys
import serial
import subprocess
import os
import signal
import serial.tools.list_ports
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QComboBox, QTextEdit, QTabWidget, QGroupBox,
    QGridLayout, QLineEdit, QMessageBox, QFrame, QSizePolicy, QStackedWidget,
    QScrollArea, QSlider
)
from PyQt5.QtCore import QThread, pyqtSignal, Qt, QProcess, QTimer, QUrl
from PyQt5.QtGui import QFont
import webbrowser

# ========================================================================
# CUSTOM CLICKABLE LABEL
# ========================================================================
class ClickableLabel(QLabel):
    """QLabel yang bisa di-klik untuk membuka URL"""
    def __init__(self, text, url, parent=None):
        super().__init__(text, parent)
        self.url = url
        self.setCursor(Qt.PointingHandCursor)
    
    def mousePressEvent(self, event):
        if self.url:
            webbrowser.open(self.url)

# ========================================================================
# SERIAL THREAD (Membaca data secara non-blocking)
# ========================================================================
class SerialReaderThread(QThread):
    data_received = pyqtSignal(str)
    error_occurred = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.ser = None
        self.running = False

    def connect_serial(self, port, baudrate=115200):
        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.1)
            self.running = True
            self.start()
            return True
        except Exception as e:
            self.error_occurred.emit(str(e))
            return False

    def disconnect_serial(self):
        self.running = False
        if self.ser and self.ser.is_open:
            self.ser.close()
            self.ser = None

    def run(self):
        while self.running and self.ser and self.ser.is_open:
            try:
                if self.ser.in_waiting > 0:
                    line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        self.data_received.emit(line)
            except Exception as e:
                self.error_occurred.emit(str(e))
                self.running = False
                break
        
    def send_cmd(self, cmd_str):
        if self.ser and self.ser.is_open:
            try:
                # Tambahkan \n karena Arduino menggunakan readStringUntil('\n')
                self.ser.write((cmd_str + '\n').encode('utf-8'))
                return True
            except Exception as e:
                self.error_occurred.emit(f"Send Error: {str(e)}")
                return False
        return False

# ========================================================================
# MAIN GUI WINDOW
# ========================================================================
class TestGuiWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("R2 Test GUI (Direct Serial)")
        self.setMinimumSize(600, 800)
        self.node_process = None  # QProcess untuk ROS 2 Node AI
        self._active_node_type = None
        
        # Tema Gelap
        self.setStyleSheet("""
            /* Color Palette: Slate Dark Mode */
            QMainWindow { background-color: #0F172A; color: #F8FAFC; }
            QWidget { background-color: #0F172A; color: #F8FAFC; font-family: 'Segoe UI', Arial; font-size: 14pt; }
            
            QGroupBox { 
                background-color: #1E293B; 
                border: 2px solid #334155; 
                border-radius: 8px; 
                margin-top: 20px; 
                font-weight: bold; 
                font-size: 16pt; 
            }
            QGroupBox::title { 
                subcontrol-origin: margin; 
                left: 15px; 
                padding: 0 8px; 
                color: #38BDF8; /* Light Blue Text for Title */
            }
            
            QPushButton { 
                background-color: #334155; 
                color: #F8FAFC;
                border: 2px solid #475569; 
                border-radius: 8px; 
                padding: 15px; 
                font-weight: bold; 
                font-size: 14pt; 
                min-height: 40px; 
            }
            QPushButton:hover { background-color: #475569; border-color: #64748B; }
            QPushButton:pressed { background-color: #0284C7; border-color: #38BDF8; }
            
            QPushButton#btn_stop { background-color: #EF4444; color: white; border: 2px solid #B91C1C; }
            QPushButton#btn_stop:hover { background-color: #DC2626; border-color: #991B1B; }
            QPushButton#btn_stop:pressed { background-color: #991B1B; }
            
            QTextEdit, QLineEdit, QComboBox { 
                background-color: #1E293B; 
                border: 2px solid #334155; 
                border-radius: 6px; 
                padding: 10px; 
                font-size: 14pt; 
                color: #F8FAFC;
            }
            QTextEdit:focus, QLineEdit:focus, QComboBox:focus { border: 2px solid #38BDF8; }
            
            QScrollBar:vertical { width: 45px; background-color: #0F172A; margin: 0px; border-left: 1px solid #1E293B; }
            QScrollBar::handle:vertical { background-color: #475569; border-radius: 10px; min-height: 40px; margin: 4px; }
            QScrollBar::handle:vertical:hover { background-color: #64748B; }
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0px; }
            
            QScrollBar:horizontal { height: 45px; background-color: #0F172A; margin: 0px; border-top: 1px solid #1E293B; }
            QScrollBar::handle:horizontal { background-color: #475569; border-radius: 10px; min-width: 40px; margin: 4px; }
            QScrollBar::handle:horizontal:hover { background-color: #64748B; }
            QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width: 0px; }
            
            QLabel { font-size: 14pt; color: #E2E8F0; }
        """)

        self.serial_thread = SerialReaderThread()
        self.serial_thread.data_received.connect(self.append_log)
        self.serial_thread.error_occurred.connect(self.show_error)

        self.init_ui()
        self.refresh_ports()

    def init_ui(self):
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QVBoxLayout(main_widget)

        # -------------------------------------------------------------
        # TOP BAR: Serial Connection (Portrait Adapted)
        # -------------------------------------------------------------
        top_layout = QVBoxLayout()
        
        row1_layout = QHBoxLayout()
        row1_layout.addWidget(QLabel("COM Port:"))
        
        self.combo_ports = QComboBox()
        self.combo_ports.setMinimumWidth(150)
        self.combo_ports.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        row1_layout.addWidget(self.combo_ports)
        
        self.btn_refresh = QPushButton("Refresh")
        self.btn_refresh.clicked.connect(self.refresh_ports)
        row1_layout.addWidget(self.btn_refresh)
        
        self.btn_connect = QPushButton("Connect")
        self.btn_connect.clicked.connect(self.toggle_connection)
        self.btn_connect.setStyleSheet("background-color: #0284C7;")
        row1_layout.addWidget(self.btn_connect)
        
        row2_layout = QHBoxLayout()
        
        self.btn_toggle_log = QPushButton("Log: OFF")
        self.btn_toggle_log.setCheckable(True)
        self.btn_toggle_log.clicked.connect(self.toggle_log_monitor)
        row2_layout.addWidget(self.btn_toggle_log)
        
        row2_layout.addStretch()
        
        self.btn_back_home = QPushButton("← Home")
        self.btn_back_home.clicked.connect(lambda: self.stack.setCurrentIndex(0))
        self.btn_back_home.setStyleSheet("background-color: #444; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
        self.btn_back_home.hide() # Sembunyikan di home page
        row2_layout.addWidget(self.btn_back_home)

        self.btn_exit = QPushButton("❌ Exit")
        self.btn_exit.clicked.connect(QApplication.instance().quit)
        self.btn_exit.setStyleSheet("background-color: #ef4444; border-radius: 4px; padding: 5px 10px; font-weight: bold; color: white;")
        row2_layout.addWidget(self.btn_exit)

        top_layout.addLayout(row1_layout)
        top_layout.addLayout(row2_layout)

        main_layout.addLayout(top_layout)

        # -------------------------------------------------------------
        # STACKED WIDGET
        # -------------------------------------------------------------
        self.stack = QStackedWidget()
        main_layout.addWidget(self.stack, stretch=2)

        # Page 0: Home
        self.page_home = QWidget()
        self.init_home_page(self.page_home)
        self.stack.addWidget(self.page_home)

        # Page 1: KFS
        self.page_kfs = QWidget()
        self.init_kfs_page(self.page_kfs)
        self.stack.addWidget(self.page_kfs)

        # Page 2: Self-Lifting
        self.page_lift = QWidget()
        self.init_lift_page(self.page_lift)
        self.stack.addWidget(self.page_lift)
        
        self.page_image = QWidget()
        self.init_image_page(self.page_image)
        self.stack.addWidget(self.page_image)
        
        self.stack.currentChanged.connect(self.on_page_change)

        # -------------------------------------------------------------
        # LOG MONITOR (Minimizable)
        # -------------------------------------------------------------
        self.log_group = QGroupBox("Serial Monitor (RX)")
        log_layout = QVBoxLayout(self.log_group)
        self.text_log = QTextEdit()
        self.text_log.setReadOnly(True)
        self.text_log.setFont(QFont("Consolas", 14))
        log_layout.addWidget(self.text_log)
        
        btn_clear = QPushButton("Clear Log")
        btn_clear.clicked.connect(lambda: self.text_log.clear())
        log_layout.addWidget(btn_clear, alignment=Qt.AlignRight)
        
        main_layout.addWidget(self.log_group, stretch=1)
        self.log_group.hide() # Disembunyikan secara default agar ruang tombol lebih luas

    def on_page_change(self, index):
        if index == 0 or index == 3: # Sembunyikan serial monitor di menu Home dan Image Test
            self.log_group.hide()
            if index == 0:
                self.stop_image_node() # Berhentikan kamera bila kembali ke home
        else:
            # Jadikan default off/hiding saat masuk menu Test KFS (1) dan Self Lifting (2)
            self.log_group.hide()
            self.btn_toggle_log.setChecked(False)
            self.btn_toggle_log.setText("Log: OFF")
            self.btn_toggle_log.setStyleSheet("")
        
        if index == 0:
            self.btn_back_home.hide()
        else:
            self.btn_back_home.show()

    def init_home_page(self, page):
        layout = QVBoxLayout(page)
        
        layout.addStretch() # Mendorong elemen ke tengah secara vertikal
        
        lbl = QLabel("PILIH MODE TESTING")
        lbl.setFont(QFont("Arial", 26, QFont.Bold))
        lbl.setAlignment(Qt.AlignCenter)
        layout.addWidget(lbl)
        
        layout.addSpacing(20) # Jarak antara teks judul dan tombol
        
        btn_grid = QGridLayout()
        
        btn_kfs = QPushButton("TEST KFS\n(Slider, Lift, Gripper)")
        btn_kfs.setFont(QFont("Arial", 16, QFont.Bold))
        btn_kfs.setMinimumHeight(200)
        btn_kfs.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        btn_kfs.setStyleSheet("background-color: #0284c7;")
        btn_kfs.clicked.connect(lambda: self.stack.setCurrentIndex(1))
        
        btn_lift = QPushButton("TEST SELF-LIFTING\n(Sensor Fusion)")
        btn_lift.setFont(QFont("Arial", 16, QFont.Bold))
        btn_lift.setMinimumHeight(200)
        btn_lift.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        btn_lift.setStyleSheet("background-color: #059669;")
        btn_lift.clicked.connect(lambda: self.stack.setCurrentIndex(2))
        
        btn_test_image = QPushButton("TES IMAGE\n(Native Kamera)")
        btn_test_image.setFont(QFont("Arial", 16, QFont.Bold))
        btn_test_image.setMinimumHeight(200)
        btn_test_image.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        btn_test_image.setStyleSheet("background-color: #ff00ff; color: white;") # fuchsia
        btn_test_image.clicked.connect(lambda: self.stack.setCurrentIndex(3))
        
        btn_soon2 = QPushButton("Test Sesuatu\n(Soon)")
        btn_soon2.setFont(QFont("Arial", 16, QFont.Bold))
        btn_soon2.setMinimumHeight(200)
        btn_soon2.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        btn_soon2.setStyleSheet("background-color: #B6B6B4; color: white;") # silver
        
        btn_grid.addWidget(btn_kfs, 0, 0)
        btn_grid.addWidget(btn_lift, 0, 1)
        btn_grid.addWidget(btn_test_image, 1, 0)
        btn_grid.addWidget(btn_soon2, 1, 1)
        
        layout.addLayout(btn_grid)
        layout.addStretch()

        # Exit Button dipindah ke top_layout

    def init_kfs_page(self, page):
        layout = QVBoxLayout(page)
        
        # Stylesheet untuk memperbesar ukuran QSlider agar touchscreen-friendly
        self.slider_style = """
            QSlider::groove:horizontal {
                border: 1px solid #777;
                background: #555;
                height: 24px;
                border-radius: 4px;
            }
            QSlider::sub-page:horizontal {
                background: #0284C7;
                border: 1px solid #777;
                height: 24px;
                border-radius: 4px;
            }
            QSlider::add-page:horizontal {
                background: #444;
                border: 1px solid #777;
                height: 24px;
                border-radius: 4px;
            }
            QSlider::handle:horizontal {
                background: #e2e8f0;
                border: 2px solid #94a3b8;
                width: 40px;
                margin-top: -16px;
                margin-bottom: -16px;
                border-radius: 8px;
            }
        """
        
        # Slider Group
        group_slider = QGroupBox("Slider KFS")
        l_slider = QVBoxLayout(group_slider) # Berubah jadi vertikal untuk portrait
        
        self.btn_sl_f = QPushButton("Slider Maju")
        self.btn_sl_f.clicked.connect(lambda: self.set_slider_state('f'))
        l_slider.addWidget(self.btn_sl_f)
        
        self.btn_sl_b = QPushButton("Slider Mundur")
        self.btn_sl_b.clicked.connect(lambda: self.set_slider_state('b'))
        l_slider.addWidget(self.btn_sl_b)
        
        self.btn_sl_s = QPushButton("STOP Slider")
        self.btn_sl_s.setObjectName("btn_stop")
        self.btn_sl_s.clicked.connect(lambda: self.set_slider_state('s'))
        l_slider.addWidget(self.btn_sl_s)
        
        layout.addWidget(group_slider)

        # Lift Group
        group_lift = QGroupBox("Lift Utama KFS")
        l_lift = QVBoxLayout(group_lift) # Berubah ke vertikal
        
        self.btn_lift_u = QPushButton("Lift Naik")
        self.btn_lift_u.clicked.connect(lambda: self.set_lift_state('u'))
        l_lift.addWidget(self.btn_lift_u)
        
        self.btn_lift_d = QPushButton("Lift Turun")
        self.btn_lift_d.clicked.connect(lambda: self.set_lift_state('d'))
        l_lift.addWidget(self.btn_lift_d)
        
        row_lift_stop = QHBoxLayout()
        self.btn_lift_s = QPushButton("STOP Lift")
        self.btn_lift_s.setObjectName("btn_stop")
        self.btn_lift_s.clicked.connect(lambda: self.set_lift_state('s'))
        row_lift_stop.addWidget(self.btn_lift_s)
        
        self.btn_lift_b = QPushButton("Brake Lift (Hold)")
        self.btn_lift_b.setStyleSheet("background-color: #F59E0B;")
        self.btn_lift_b.clicked.connect(lambda: self.set_lift_state('b'))
        row_lift_stop.addWidget(self.btn_lift_b)
        
        l_lift.addLayout(row_lift_stop)
        layout.addWidget(group_lift)

        # Gripper Group
        group_grip = QGroupBox("Mekanisme & Senjata")
        l_grip = QVBoxLayout(group_grip) # Vertikal
        
        row_relay = QHBoxLayout()
        self.btn_weapon = QPushButton("Grip Senjata (Off)")
        self.btn_weapon.setCheckable(True)
        self.btn_weapon.clicked.connect(self.toggle_weapon)
        row_relay.addWidget(self.btn_weapon)
        
        self.btn_kfs_relay = QPushButton("Grip KFS (Off)")
        self.btn_kfs_relay.setCheckable(True)
        self.btn_kfs_relay.clicked.connect(self.toggle_kfs_relay)
        row_relay.addWidget(self.btn_kfs_relay)
        l_grip.addLayout(row_relay)
        
        row_capit = QHBoxLayout()
        btn_open = QPushButton("Buka Capit KFS")
        btn_open.clicked.connect(lambda: self.send_cmd("kfs_open"))
        row_capit.addWidget(btn_open)
        
        btn_close = QPushButton("Tutup Capit KFS")
        btn_close.clicked.connect(lambda: self.send_cmd("kfs_close"))
        row_capit.addWidget(btn_close)
        l_grip.addLayout(row_capit)
        
        row_servo_slider = QHBoxLayout()
        row_servo_slider.addWidget(QLabel("Sudut:"))
        
        self.servo_slider = QSlider(Qt.Horizontal)
        self.servo_slider.setStyleSheet(self.slider_style)
        self.servo_slider.setMinimum(0)
        self.servo_slider.setMaximum(210)
        self.servo_slider.setValue(105)
        
        self.inp_servo = QLineEdit("105")
        self.inp_servo.setMaximumWidth(60)
        
        self.servo_slider.valueChanged.connect(lambda val: self.inp_servo.setText(str(val)))
        self.inp_servo.textChanged.connect(
            lambda text: self.servo_slider.setValue(int(text)) if text.isdigit() else None
        )
        row_servo_slider.addWidget(self.servo_slider)
        row_servo_slider.addWidget(self.inp_servo)
        
        btn_servo = QPushButton("Set Sudut Capit")
        btn_servo.clicked.connect(lambda: self.send_cmd(f"kfs_angle {self.inp_servo.text()}"))
        row_servo_slider.addWidget(btn_servo)
        
        l_grip.addLayout(row_servo_slider)
        
        layout.addWidget(group_grip)

        # Emergency
        layout.addStretch()
        btn_emg = self.create_btn("EMERGENCY STOP", "stop", is_stop=True)
        btn_emg.setMinimumHeight(80)
        btn_emg.setFont(QFont("Arial", 16, QFont.Bold))
        layout.addWidget(btn_emg)

    def init_lift_page(self, page):
        layout = QVBoxLayout(page)

        # Pusher Group
        group_push = QGroupBox("Pendorong Tripod")
        l_push = QVBoxLayout(group_push)
        
        self.btn_push_f = QPushButton("Pendorong Maju")
        self.btn_push_f.clicked.connect(lambda: self.set_push_state('f'))
        l_push.addWidget(self.btn_push_f)
        
        self.btn_push_b = QPushButton("Pendorong Mundur")
        self.btn_push_b.clicked.connect(lambda: self.set_push_state('b'))
        l_push.addWidget(self.btn_push_b)
        
        self.btn_push_s = QPushButton("STOP Pendorong")
        self.btn_push_s.setObjectName("btn_stop")
        self.btn_push_s.clicked.connect(lambda: self.set_push_state('s'))
        l_push.addWidget(self.btn_push_s)
        
        layout.addWidget(group_push)

        # Lift Group
        group_lift = QGroupBox("Motor Pemanjat (Lift)")
        grid_lift = QGridLayout(group_lift)
        
        self.tripod_btns = {}
        # Berubah menjadi 2 kolom x 4 baris untuk portrait
        tripod_cmds = [
            ("FL Naik", "fl_u", 0, 0), ("FL Turun", "fl_d", 0, 1),
            ("FR Naik", "fr_u", 1, 0), ("FR Turun", "fr_d", 1, 1),
            ("RC Naik", "rc_u", 2, 0), ("RC Turun", "rc_d", 2, 1),
            ("SEMUA Naik", "all_u", 3, 0), ("SEMUA Turun", "all_d", 3, 1)
        ]
        
        for name, cmd, row, col in tripod_cmds:
            btn = QPushButton(name)
            btn.clicked.connect(lambda checked=False, c=cmd: self.set_tripod_lift(c))
            self.tripod_btns[cmd] = btn
            grid_lift.addWidget(btn, row, col)
            
        layout.addWidget(group_lift)

        # Emergency
        layout.addStretch()
        self.btn_emg_lift = QPushButton("STOP SEMUA PEMANJAT")
        self.btn_emg_lift.setObjectName("btn_stop")
        self.btn_emg_lift.setMinimumHeight(80)
        self.btn_emg_lift.setFont(QFont("Arial", 16, QFont.Bold))
        self.btn_emg_lift.clicked.connect(self.stop_tripod)
        layout.addWidget(self.btn_emg_lift)

    # ========================================================================
    # PAGE: IMAGE TEST (Native OpenCV window)
    # ========================================================================
    def init_image_page(self, page):
        layout = QVBoxLayout(page)
        
        title = QLabel("TES IMAGE (NATIVE WINDOW)")
        title.setFont(QFont("Segoe UI", 20, QFont.Bold))
        title.setAlignment(Qt.AlignCenter)
        layout.addWidget(title)
        layout.addSpacing(10)
        
        lbl_info = QLabel("Pilih target yang ingin dites. Proses AI (ROS 2) akan berjalan di latar belakang dan memunculkan Native OpenCV Window untuk menampilkan hasil deteksi.\nPastikan tekan 'Stop' sebelum keluar.")
        lbl_info.setFont(QFont("Segoe UI", 12))
        lbl_info.setAlignment(Qt.AlignCenter)
        lbl_info.setWordWrap(True)
        layout.addWidget(lbl_info)
        layout.addSpacing(10)

        # Status label - menampilkan kondisi node saat ini
        self.lbl_node_status = QLabel("⏹ Node: Idle")
        self.lbl_node_status.setFont(QFont("Consolas", 13, QFont.Bold))
        self.lbl_node_status.setAlignment(Qt.AlignCenter)
        self.lbl_node_status.setStyleSheet(
            "background-color: #1E293B; border: 2px solid #334155; border-radius: 8px; "
            "padding: 10px; color: #94A3B8;"
        )
        layout.addWidget(self.lbl_node_status)
        layout.addSpacing(10)

        # Log output singkat dari node
        self.txt_node_log = QTextEdit()
        self.txt_node_log.setReadOnly(True)
        self.txt_node_log.setFont(QFont("Consolas", 10))
        self.txt_node_log.setMaximumHeight(180)
        self.txt_node_log.setPlaceholderText("Output node akan muncul di sini...")
        self.txt_node_log.setStyleSheet(
            "background-color: #0F172A; border: 1px solid #334155; border-radius: 6px; color: #94A3B8;"
        )
        layout.addWidget(self.txt_node_log)
        layout.addSpacing(15)
        
        # KFS Button
        self.btn_img_kfs = QPushButton("Tes Deteksi KFS")
        self.btn_img_kfs.setFont(QFont("Segoe UI", 14, QFont.Bold))
        self.btn_img_kfs.setMinimumHeight(80)
        self.btn_img_kfs.setStyleSheet("background-color: #0284C7; border-radius: 10px;")
        self.btn_img_kfs.clicked.connect(lambda: self.start_image_node("kfs"))
        layout.addWidget(self.btn_img_kfs)
        
        # KFS Source Label (with Roboflow link)
        lbl_kfs_source = ClickableLabel(
            "📊 Sumber data engine: /weights/kfs3/",
            ""  # Kosong karena KFS tidak ada link Roboflow
        )
        lbl_kfs_source.setFont(QFont("Segoe UI", 11))
        lbl_kfs_source.setAlignment(Qt.AlignCenter)
        lbl_kfs_source.setStyleSheet(
            "background-color: rgba(2, 132, 199, 0.2); border: 1px solid #0284C7; border-radius: 6px; "
            "padding: 8px; color: #7DD3FC;"
        )
        layout.addWidget(lbl_kfs_source)
        
        layout.addSpacing(15)
        
        # Spearhead Button
        self.btn_img_spear = QPushButton("Tes Deteksi Spearhead")
        self.btn_img_spear.setFont(QFont("Segoe UI", 14, QFont.Bold))
        self.btn_img_spear.setMinimumHeight(80)
        self.btn_img_spear.setStyleSheet("background-color: #10B981; color: black; border-radius: 10px;")
        self.btn_img_spear.clicked.connect(lambda: self.start_image_node("spearhead"))
        layout.addWidget(self.btn_img_spear)
        
        # Spearhead Source Label (with Roboflow link)
        lbl_spear_source = ClickableLabel(
            "📊 Sumber data engine: /weights/spearhead3/ (Click untuk Roboflow)",
            "https://app.roboflow.com/rakhas-workspace-10jna/_spirihids-3py4f/1"
        )
        lbl_spear_source.setFont(QFont("Segoe UI", 11))
        lbl_spear_source.setAlignment(Qt.AlignCenter)
        lbl_spear_source.setStyleSheet(
            "background-color: rgba(16, 185, 129, 0.2); border: 1px solid #10B981; border-radius: 6px; "
            "padding: 8px; color: #86EFAC;"
        )
        layout.addWidget(lbl_spear_source)

        layout.addSpacing(20)
        
        # Stop Button
        self.btn_img_stop = QPushButton("STOP NODE KAMERA")
        self.btn_img_stop.setFont(QFont("Segoe UI", 14, QFont.Bold))
        self.btn_img_stop.setMinimumHeight(80)
        self.btn_img_stop.setStyleSheet("background-color: #EF4444; border-radius: 10px;")
        self.btn_img_stop.clicked.connect(self.stop_image_node)
        self.btn_img_stop.setEnabled(False)
        layout.addWidget(self.btn_img_stop)
        
        layout.addStretch()

    def _append_node_log(self, text):
        """Menampilkan output dari node ke text area kecil di image page."""
        self.txt_node_log.append(text)
        sb = self.txt_node_log.verticalScrollBar()
        sb.setValue(sb.maximum())

    def start_image_node(self, node_type):
        self.stop_image_node()  # Bunuh proses sebelumnya

        self._active_node_type = node_type
        self.btn_img_kfs.setEnabled(False)
        self.btn_img_spear.setEnabled(False)
        self.btn_img_stop.setEnabled(True)
        self.txt_node_log.clear()
        self._set_node_status("running", f"Menjalankan: image_node {node_type}...")
        self._append_node_log(f"[NODE] Memulai ros2 run image_node {node_type}...")

        ws_setup = "/home/rr-abu-hero/Desktop/r2_KFU-abuhero26/ROS_BERHASIL/install/setup.bash"

        # Gunakan QProcess agar stdout/stderr bisa ditangkap ke GUI
        self.node_process = QProcess(self)
        self.node_process.setProcessChannelMode(QProcess.MergedChannels)
        self.node_process.readyReadStandardOutput.connect(self._on_node_output)
        self.node_process.finished.connect(self._on_node_finished)

        # Gunakan bash -c dengan exec agar environment tereksekusi sempurna (termasuk setup.bash)
        # dan bash me-replace dirinya sendiri dengan proses ros2 agar bisa di-kill dengan bersih.
        cuda_libs = "/usr/local/cuda/lib64:/home/rr-abu-hero/.local/lib/python3.10/site-packages/nvidia/cu12/lib"
        cmd = f"export LD_LIBRARY_PATH={cuda_libs}:$LD_LIBRARY_PATH && source {ws_setup} && export DISPLAY=:0 && export PYTHONUNBUFFERED=1 && exec ros2 run image_node {node_type}"
        self.node_process.start("bash", ["-c", cmd])

        if not self.node_process.waitForStarted(3000):
            self._set_node_status("error", "Gagal memulai proses!")
            self._append_node_log("[ERROR] QProcess gagal start — pastikan ROS 2 terinstall.")
            self.stop_image_node()
        else:
            self._append_node_log(f"[NODE] Proses dimulai (PID: {self.node_process.processId()})")

    def _on_node_output(self):
        """Dipanggil setiap kali ada output baru dari node."""
        data = self.node_process.readAllStandardOutput().data().decode('utf-8', errors='replace')
        for line in data.splitlines():
            line = line.strip()
            if not line:
                continue
            self._append_node_log(line)
            # Deteksi error kamera
            if "Failed to open" in line or "ConnectionError" in line:
                self._set_node_status("error", "❌ Kamera tidak bisa dibuka! Cek koneksi kamera.")
                self._append_node_log(f"[NODE ERROR] {line}")
            elif "[FATAL]" in line:
                self._set_node_status("error", f"❌ {line}")
                self._append_node_log(f"[NODE FATAL] {line}")
            elif "Running on" in line and ("5002" in line or "5004" in line):
                port = "5002" if "5002" in line else "5004"
                self._set_node_status("ok", f"✅ Node berjalan! Flask stream: http://localhost:{port}")
                self._append_node_log(f"[NODE] {line}")
            elif "WARN" not in line:
                self._append_node_log(f"[NODE] {line}")

    def _on_node_finished(self, exit_code, exit_status):
        """Dipanggil ketika proses node selesai/crash."""
        if exit_code != 0:
            self._set_node_status("error", f"❌ Node berhenti (exit code: {exit_code})")
            self._append_node_log(f"[NODE] Proses berakhir dengan exit code {exit_code}")
        else:
            self._set_node_status("idle", "⏹ Node: Selesai")
        # Reset tombol jika proses sudah mati sendiri
        self.node_process = None
        self.btn_img_kfs.setEnabled(True)
        self.btn_img_spear.setEnabled(True)
        self.btn_img_stop.setEnabled(False)

    def _set_node_status(self, state, text):
        """Update label status dengan warna sesuai state: idle / running / ok / error."""
        colors = {
            "idle":    ("#94A3B8", "#1E293B", "#334155"),
            "running": ("#F59E0B", "#1C1208", "#92400E"),
            "ok":      ("#10B981", "#0D1F17", "#065F46"),
            "error":   ("#EF4444", "#1F0D0D", "#7F1D1D"),
        }
        fg, bg, border = colors.get(state, colors["idle"])
        self.lbl_node_status.setText(text)
        self.lbl_node_status.setStyleSheet(
            f"background-color: {bg}; border: 2px solid {border}; border-radius: 8px; "
            f"padding: 10px; color: {fg}; font-weight: bold;"
        )

    def stop_image_node(self):
        if self.node_process is not None:
            self._append_node_log("[NODE] Menutup node kamera...")
            self.node_process.finished.disconnect()  # Jangan trigger _on_node_finished saat manual stop
            self.node_process.terminate()
            if not self.node_process.waitForFinished(2000):
                self.node_process.kill()
            self.node_process = None
            
            # [BUGFIX] ros2 run spawns child python processes that become orphaned when QProcess is killed
            import os
            os.system("pkill -f 'image_node/spearhead' || true")
            os.system("pkill -f 'image_node/kfs' || true")
            
            self._set_node_status("idle", "⏹ Node: Dihentikan")
            self._append_node_log("[NODE] Node kamera telah dimatikan secara total.")

        self.btn_img_kfs.setEnabled(True)
        self.btn_img_spear.setEnabled(True)
        self.btn_img_stop.setEnabled(False)
    def create_btn(self, text, cmd, extra_style="", is_stop=False):
        btn = QPushButton(text)
        if is_stop:
            btn.setObjectName("btn_stop")
        if extra_style:
            btn.setStyleSheet(extra_style)
        btn.clicked.connect(lambda: self.send_cmd(cmd))
        return btn

    def refresh_ports(self):
        self.combo_ports.clear()
        import glob
        
        # Cara 1: Pyserial comports
        ports = [p.device for p in serial.tools.list_ports.comports()]
        
        # Cara 2: Deteksi manual Linux (Jaga-jaga pyserial tidak membaca udev dengan benar)
        manual_ports = glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')
        
        # Gabungkan dan hapus duplikat
        all_ports = list(set(ports + manual_ports))
        all_ports.sort()
        
        for p in all_ports:
            self.combo_ports.addItem(p, p)
            
        if not all_ports:
            self.combo_ports.addItem("No Ports Found")

    def toggle_connection(self):
        if self.serial_thread.running:
            self.serial_thread.disconnect_serial()
            self.btn_connect.setText("Connect")
            self.btn_connect.setStyleSheet("background-color: #0284C7;")
            self.append_log("[SYSTEM] Serial Disconnected.")
        else:
            port = self.combo_ports.currentData()
            if port and port != "No Ports Found":
                if self.serial_thread.connect_serial(port):
                    self.btn_connect.setText("Disconnect")
                    self.btn_connect.setStyleSheet("background-color: #EF4444;")
                    self.append_log(f"[SYSTEM] Connected to {port} @ 115200")
                else:
                    self.append_log("[SYSTEM] Failed to connect.")
            else:
                QMessageBox.warning(self, "Error", "No valid COM port selected.")

    def toggle_log_monitor(self, checked):
        if checked:
            self.log_group.show()
            self.btn_toggle_log.setText("Log: ON")
            self.btn_toggle_log.setStyleSheet("background-color: #10B981;") # Emerald green
        else:
            self.log_group.hide()
            self.btn_toggle_log.setText("Log: OFF")
            self.btn_toggle_log.setStyleSheet("")

    def toggle_weapon(self, checked):
        if checked:
            self.send_cmd("grip_weapon")
            self.btn_weapon.setText("Grip Senjata (On)")
            self.btn_weapon.setStyleSheet("background-color: #10B981;") # Emerald green
        else:
            self.send_cmd("release_weapon")
            self.btn_weapon.setText("Grip Senjata (Off)")
            self.btn_weapon.setStyleSheet("")

    def toggle_kfs_relay(self, checked):
        if checked:
            self.send_cmd("grip_kfs")
            self.btn_kfs_relay.setText("Grip KFS (On)")
            self.btn_kfs_relay.setStyleSheet("background-color: #10B981;") # Emerald green
        else:
            self.send_cmd("release_kfs")
            self.btn_kfs_relay.setText("Grip KFS (Off)")
            self.btn_kfs_relay.setStyleSheet("")

    def set_slider_state(self, state):
        # Reset semua warna tombol slider terlebih dahulu
        self.btn_sl_f.setStyleSheet("")
        self.btn_sl_b.setStyleSheet("")
        self.btn_sl_s.setStyleSheet("")
        
        if state == 'f':
            self.send_cmd("slider 1.0")
            self.btn_sl_f.setStyleSheet("background-color: #10B981;") # Hijau
        elif state == 'b':
            self.send_cmd("slider -1.0")
            self.btn_sl_b.setStyleSheet("background-color: #10B981;") # Hijau
        elif state == 's':
            self.send_cmd("slider 0.0")
            self.btn_sl_s.setStyleSheet("background-color: #EF4444; color: white;") # Merah
            
    def set_lift_state(self, state):
        self.btn_lift_u.setStyleSheet("")
        self.btn_lift_d.setStyleSheet("")
        self.btn_lift_s.setStyleSheet("")
        self.btn_lift_b.setStyleSheet("background-color: #F59E0B;") # Reset to default orange
        
        if state == 'u':
            self.send_cmd("lift 1.0")
            self.btn_lift_u.setStyleSheet("background-color: #10B981;")
        elif state == 'd':
            self.send_cmd("lift -1.0")
            self.btn_lift_d.setStyleSheet("background-color: #10B981;")
        elif state == 's':
            self.send_cmd("lift 0.0")
            self.btn_lift_s.setStyleSheet("background-color: #EF4444; color: white;")
        elif state == 'b':
            self.send_cmd("lift_brake")
            self.btn_lift_b.setStyleSheet("background-color: #D97706;") # Darker orange

    def set_push_state(self, state):
        self.btn_push_f.setStyleSheet("")
        self.btn_push_b.setStyleSheet("")
        self.btn_push_s.setStyleSheet("")
        
        if state == 'f':
            self.send_cmd("tripod_push 1.0")
            self.btn_push_f.setStyleSheet("background-color: #10B981;")
        elif state == 'b':
            self.send_cmd("tripod_push -1.0")
            self.btn_push_b.setStyleSheet("background-color: #10B981;")
        elif state == 's':
            self.send_cmd("tripod_push 0.0")
            self.btn_push_s.setStyleSheet("background-color: #EF4444; color: white;")

    def stop_tripod(self):
        self.send_cmd("tripod_stop")
        for btn in self.tripod_btns.values():
            btn.setStyleSheet("")
        self.btn_push_f.setStyleSheet("")
        self.btn_push_b.setStyleSheet("")
        self.btn_push_s.setStyleSheet("background-color: #EF4444; color: white;")
        self.btn_emg_lift.setStyleSheet("background-color: #EF4444; color: white;")
        
    def set_tripod_lift(self, cmd):
        # Cek apakah tombol ini sedang aktif
        is_active = "10B981" in self.tripod_btns[cmd].styleSheet()
        
        # Reset all lift buttons
        for btn in self.tripod_btns.values():
            btn.setStyleSheet("")
        self.btn_emg_lift.setStyleSheet("")
        
        if is_active:
            # Jika tombol sudah aktif, klik kedua berfungsi untuk STOP
            self.send_cmd("tripod_lift 0.0 0.0 0.0")
        else:
            self.tripod_btns[cmd].setStyleSheet("background-color: #10B981;")
            
            # map cmds to actual commands (tripod_lift <FL> <FR> <RC>)
            if cmd == 'fl_u': self.send_cmd("tripod_lift 1.0 0.0 0.0")
            elif cmd == 'fl_d': self.send_cmd("tripod_lift -1.0 0.0 0.0")
            elif cmd == 'fr_u': self.send_cmd("tripod_lift 0.0 1.0 0.0")
            elif cmd == 'fr_d': self.send_cmd("tripod_lift 0.0 -1.0 0.0")
            elif cmd == 'rc_u': self.send_cmd("tripod_lift 0.0 0.0 1.0")
            elif cmd == 'rc_d': self.send_cmd("tripod_lift 0.0 0.0 -1.0")
            elif cmd == 'all_u': self.send_cmd("tripod_lift 1.0 1.0 1.0")
            elif cmd == 'all_d': self.send_cmd("tripod_lift -1.0 -1.0 -1.0")

    def send_cmd(self, cmd):
        if self.serial_thread.running:
            if self.serial_thread.send_cmd(cmd):
                self.append_log(f"[TX] {cmd}")
        else:
            self.append_log(f"[TX (Offline)] {cmd}")

    def append_log(self, text):
        print(text) # Juga tampilkan di Terminal/CMD
        self.text_log.append(text)
        # Scroll to bottom
        scrollbar = self.text_log.verticalScrollBar()
        scrollbar.setValue(scrollbar.maximum())

    def show_error(self, err_msg):
        self.append_log(f"[ERROR] {err_msg}")
        if self.serial_thread.running:
            self.toggle_connection() # force disconnect

    def closeEvent(self, event):
        self.stop_image_node()  # Hentikan node kamera jika berjalan
        self.serial_thread.disconnect_serial()
        event.accept()

def main(args=None):
    app = QApplication(sys.argv)
    window = TestGuiWindow()
    window.showFullScreen()
    sys.exit(app.exec_())

if __name__ == '__main__':
    main()
