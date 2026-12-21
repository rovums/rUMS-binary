"""
FILE: detectSpearhead.py  (ROS 2 image_node)
DESKRIPSI:
    Program deteksi kepala tombak (Spearhead) untuk Zone 1.
    Mendeteksi 3 gestur: SPEAR (Tombak), FIST (Kepalan), dan PALM (Telapak).
    
    Data deteksi dikirim via UDP ke robot_dashboard (port 5005),
    sama persis dengan standalone detect.py (/test_image_spearhead_01/detect.py).

CARA OPERASI (ROS 2):
    ros2 run image_node spearhead

CARA OPERASI (standalone):
    python detectSpearhead.py

WEB STREAM: http://localhost:5002
"""

import os
from image_node._torch_env import ensure_torch_cuda_libs
ensure_torch_cuda_libs()

import cv2
import torch
import psutil
import time
import threading
import socket
import json
from flask import Flask, Response, render_template_string

import rclpy
from std_msgs.msg import String

# Resolve path relative to this script's directory
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PARENT_DIR = os.path.dirname(SCRIPT_DIR)  # Go up to image_node package root

def get_weights_dir(model_type='spearhead'):
    """Find weights directory for both development and installed modes."""
    # Try relative path first (development mode)
    relative_weights = os.path.join(PARENT_DIR, "weights", model_type)
    if os.path.isdir(relative_weights):
        return relative_weights

    # Try installed package location (ROS 2 installed mode)
    try:
        from ament_index_python.packages import get_package_share_directory
        package_dir = get_package_share_directory('image_node')
        installed_weights = os.path.join(package_dir, "weights", model_type)
        if os.path.isdir(installed_weights):
            return installed_weights
    except:
        pass

    # Fallback to relative
    return relative_weights

WEIGHTS_DIR = get_weights_dir('spearhead3')

# Fallback to PT if ENGINE doesn't exist (e.g. on non-Jetson devices)
ENGINE_PATH = os.path.join(WEIGHTS_DIR, "sp3.engine")
ONNX_PATH   = os.path.join(WEIGHTS_DIR, "sp3.onnx")
PT_PATH     = os.path.join(WEIGHTS_DIR, "sp3.pt")

# Tentukan kamera - coba symlink dulu (sama dengan standalone)
import sys
sys.path.insert(0, os.path.join(os.path.dirname(PARENT_DIR), 'shared'))
# Auto-detect available camera
def detect_available_camera():
    import cv2
    for idx in [0, 1, 2, 3, 4]:
        try:
            cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
            if cap.isOpened():
                ret, _ = cap.read()
                cap.release()
                if ret:
                    print(f"[INFO] Kamera ditemukan di index {idx}")
                    return idx
        except:
            pass
    print("[ERROR] Tidak ada kamera yang terdeteksi di /dev/video0-4!")
    print("[ERROR] Pastikan kamera USB/CSI tercolok dan device /dev/video* tersedia.")
    return None

SOURCE = detect_available_camera()

# [BUGFIX] OpenCV CAP_ANY intercepts index 0 and crashes with obsensor backend on Jetson.
# We monkey-patch cv2.VideoCapture to always force CAP_V4L2 for integer camera indices.
import cv2
_original_VideoCapture = cv2.VideoCapture
def _patched_VideoCapture(source, apiPreference=None):
    if isinstance(source, str) and source.isdigit():
        source = int(source)
    if isinstance(source, int) and apiPreference is None:
        return _original_VideoCapture(source, cv2.CAP_V4L2)
    if apiPreference is not None:
        return _original_VideoCapture(source, apiPreference)
    return _original_VideoCapture(source)
cv2.VideoCapture = _patched_VideoCapture

CONF  = 0.55
IOU   = 0.1
IMGSZ = 640

# Kakak bisa mengatur seberapa turun titik Center kameranya di sini:
CENTER_OFFSET_Y = 165

device = "cpu"

if torch.cuda.is_available():
    device = 0
    print("[INFO] GPU NVIDIA (CUDA) terdeteksi! Mengaktifkan akselerasi perangkat keras.")
    if os.path.exists(ENGINE_PATH):
        print("[INFO] Menggunakan model TensorRT (.engine) untuk performa MAKSIMAL (Jetson).")
        WEIGHTS = ENGINE_PATH
    elif os.path.exists(ONNX_PATH):
        WEIGHTS = ONNX_PATH
    elif os.path.exists(PT_PATH):
        WEIGHTS = PT_PATH
        print("[TIP] Export model ke TensorRT (.engine) untuk FPS yang lebih mulus di Jetson!")
    else:
        print("[WARN] Tidak menemukan file model satupun!")
        WEIGHTS = ""
elif hasattr(torch.backends, "mps") and torch.backends.mps.is_available():
    device = "mps"
    print("[INFO] Apple Silicon (MPS) terdeteksi. Menggunakan GPU.")
    WEIGHTS = PT_PATH
else:
    if os.path.exists(ONNX_PATH):
        WEIGHTS = ONNX_PATH
        try:
            import ultralytics.utils.checks
            orig_check = ultralytics.utils.checks.check_requirements
            def patched_check(*args, **kwargs):
                new_args = []
                for arg in args:
                    if isinstance(arg, str) and "onnxruntime" in arg: continue
                    elif isinstance(arg, (list, tuple)): arg = type(arg)([x for x in arg if "onnxruntime" not in x])
                    new_args.append(arg)
                return orig_check(*new_args, **kwargs)
            ultralytics.utils.checks.check_requirements = patched_check

            import onnxruntime as ort
            available = ort.get_available_providers()
            if "DmlExecutionProvider" in available:
                print("[INFO] GPU AMD Radeon (DirectML) terdeteksi. Mengaktifkan akselerasi GPU.")
                _orig_session = ort.InferenceSession
                ort.InferenceSession = lambda path_or_bytes, *args, **kwargs: _orig_session(
                    path_or_bytes, *args, **{**kwargs, "providers": ["DmlExecutionProvider", "CPUExecutionProvider"]}
                )
            else:
                print("[INFO] ONNX Runtime berjalan di CPU (DirectML tidak tersedia).")
        except ImportError:
            print("[INFO] ONNX Runtime tidak terinstal. Berjalan di CPU.")
    else:
        WEIGHTS = PT_PATH
        physical_cores = psutil.cpu_count(logical=False) or 4
        torch.set_num_threads(physical_cores)
        print(f"[INFO] Berjalan di CPU dengan {physical_cores} thread fisik (optimal).")

app = Flask(__name__)
latest_frame = None
lock = threading.Lock()
model = None

# ================================================================
# SETUP UDP SENDER KE ROBOT DASHBOARD (port 5005)
# Kompatibel 100% dengan standalone detect.py
# ================================================================
UDP_IP   = "127.0.0.1"
UDP_PORT = 5005
udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# ROS2 Publisher Setup (Global)
ros2_node = None
pub_vision = None

def init_ros2():
    global ros2_node, pub_vision
    rclpy.init()
    ros2_node = rclpy.create_node('vision_spearhead_node')
    pub_vision = ros2_node.create_publisher(String, '/vision/spearhead_target', 10)
    
    # Spin ROS2 in background thread so it doesn't block detection
    def spin_thread():
        rclpy.spin(ros2_node)
    threading.Thread(target=spin_thread, daemon=True).start()

def detection_task():
    global latest_frame, model
    results = model.track(
        source=SOURCE,
        conf=CONF,
        iou=IOU,
        imgsz=IMGSZ,
        stream=True,
        device=device,
        persist=True,           # Mengingat ID objek antar frame
        tracker="bytetrack.yaml",
        verbose=False
    )
    prev_time = time.time()
    locked_id = None  # Sistem Rudal: menyimpan ID target yang sedang di-lock

    for result in results:
        curr_time = time.time()
        time_diff = curr_time - prev_time
        fps = 1.0 / time_diff if time_diff > 0 else 0.0
        prev_time = curr_time

        # Paksa ubah nama class (hilang saat compile ke .engine)
        if hasattr(result, 'names') and isinstance(result.names, dict):
            result.names.update({0: 'FIST', 1: 'PALM', 2: 'SPEAR'})

        frame = result.plot()

        # --- VISUALISASI TITIK GRIP & CENTER ---
        h, w = frame.shape[:2]
        frame_cx = w // 2
        frame_cy = (h // 2) + CENTER_OFFSET_Y

        # Gambar crosshair center layar (hijau)
        cv2.line(frame, (frame_cx - 20, frame_cy), (frame_cx + 20, frame_cy), (0, 255, 0), 2)
        cv2.line(frame, (frame_cx, frame_cy - 20), (frame_cx, frame_cy + 20), (0, 255, 0), 2)
        cv2.putText(frame, "CENTER", (frame_cx + 10, frame_cy - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        payload = {"target_found": False}

        if result.boxes and len(result.boxes) > 0:
            best_box = None
            best_idx = -1

            boxes_data = result.boxes.xyxy.cpu().numpy()
            track_ids  = result.boxes.id.int().cpu().tolist() if result.boxes.id is not None else [None] * len(result.boxes)

            # 1. Cek apakah ID yang sedang di-lock masih ada di layar
            found_locked = False
            if locked_id is not None:
                for i in range(len(track_ids)):
                    if track_ids[i] == locked_id:
                        best_box = boxes_data[i]
                        best_idx = i
                        found_locked = True
                        break

            # 2. Jika target lama hilang, cari target baru paling dekat ke Center
            if not found_locked:
                min_dist = float('inf')
                for i in range(len(boxes_data)):
                    b = boxes_data[i]
                    g_x = int((b[0] + b[2]) // 2)
                    g_y = int(b[3])
                    dist = ((g_x - frame_cx) ** 2) + ((g_y - frame_cy) ** 2)
                    if dist < min_dist:
                        min_dist = dist
                        best_box = b
                        best_idx = i
                locked_id = track_ids[best_idx] if best_idx != -1 else None

            if best_box is not None:
                x1, y1, x2, y2 = int(best_box[0]), int(best_box[1]), int(best_box[2]), int(best_box[3])

                # Titik Center Objek
                obj_cx = (x1 + x2) // 2
                obj_cy = (y1 + y2) // 2
                cv2.circle(frame, (obj_cx, obj_cy), 5, (0, 0, 255), -1)
                cv2.putText(frame, "OBJ", (obj_cx + 10, obj_cy), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

                # Titik Grip (bawah bounding box)
                grip_x = obj_cx
                grip_y = y2
                cv2.circle(frame, (grip_x, grip_y), 8, (255, 255, 0), -1)
                cv2.putText(frame, "GRIP", (grip_x + 10, grip_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                cv2.line(frame, (obj_cx, obj_cy), (grip_x, grip_y), (255, 255, 0), 2)

                error_x = grip_x - frame_cx
                error_y = grip_y - frame_cy
                cv2.putText(frame, f"Error X: {error_x} px | Error Y: {error_y} px",
                            (20, h - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                lock_text = f"LOCKED ID: {locked_id}" if locked_id is not None else "LOCKING..."
                cv2.putText(frame, lock_text, (20, h - 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

                box_w    = x2 - x1
                box_h    = y2 - y1
                box_area = box_w * box_h

                cls_id   = int(result.boxes.cls[best_idx].item())
                cls_name = result.names[cls_id] if hasattr(result, 'names') and cls_id in result.names else f"class_{cls_id}"
                print(f"[DATA MENTAH] Tracking ID: {locked_id} | Target: {cls_name} | "
                      f"Center Layar: ({frame_cx},{frame_cy}) | Grip Robot: ({grip_x},{grip_y}) | "
                      f"Error X: {error_x} | Error Y: {error_y}")

                payload = {
                    "target_found": True,
                    "error_x":      int(error_x),
                    "error_y":      int(error_y),
                    "locked_id":    int(locked_id) if locked_id is not None else None,
                    "box_area":     float(box_area)
                }

        # --- KIRIM UDP PAYLOAD & ROS2 TOPIC ---
        try:
            json_str = json.dumps(payload)
            udp_sock.sendto(json_str.encode('utf-8'), (UDP_IP, UDP_PORT))
            
            if pub_vision is not None:
                msg = String()
                msg.data = json_str
                pub_vision.publish(msg)
        except Exception as e:
            print(f"[COMMS ERROR] Gagal mengirim data: {e}")

        cv2.putText(frame, f"FPS: {fps:.1f}", (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2, cv2.LINE_AA)

        with lock:
            latest_frame = frame.copy()

        if os.environ.get("DISPLAY"):
            win_name = "Spearhead Detection — press Q to quit"
            if not getattr(detection_task, 'window_created', False):
                cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(win_name, 580, 435)  # Layar portrait maksimal lebar 600px
                detection_task.window_created = True
            cv2.imshow(win_name, frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                os._exit(0)
                break

    if os.environ.get("DISPLAY"):
        cv2.destroyAllWindows()

def generate_frames():
    while True:
        with lock:
            frame = latest_frame.copy() if latest_frame is not None else None

        if frame is not None:
            ret, buffer = cv2.imencode('.jpg', frame)
            if ret:
                frame_bytes = buffer.tobytes()
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
        time.sleep(0.03)

@app.route('/')
def index():
    html = '''
    <html>
      <head>
        <title>Spearhead Detection Stream</title>
        <style>
          body { background-color: #222; color: white; text-align: center; font-family: sans-serif; }
          img { border: 2px solid #444; border-radius: 8px; margin-top: 20px; max-width: 100%; box-shadow: 0px 0px 10px rgba(0,0,0,0.5); }
          .footer { margin-top: 20px; color: #888; font-size: 12px; }
        </style>
      </head>
      <body>
        <h2>🎯 Spearhead Detection (Robocon 2026)</h2>
        <img src="/video_feed" />
        <div class="footer">Live Web Stream via Flask — UDP -> Dashboard port 5005</div>
      </body>
    </html>
    '''
    return render_template_string(html)

@app.route('/video_feed')
def video_feed():
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

def main():
    """Main entry point for ROS 2 node or standalone execution."""
    global model
    
    # Inisialisasi ROS2 Node sebelum mulai deteksi
    init_ros2()

    # === CEK KAMERA DULU SEBELUM APAPUN ===
    if SOURCE is None:
        print("[FATAL] Tidak ada kamera yang terdeteksi di /dev/video0-4!")
        print("[FATAL] Colokkan kamera USB/CSI lalu coba lagi.")
        print("[FATAL] Pastikan device /dev/video* tersedia (cek: ls /dev/video*).")
        sys.exit(1)

    from ultralytics import YOLO
    model = YOLO(WEIGHTS)

    # Paksa penamaan class karena TensorRT sering kehilangan metadata nama
    if hasattr(model, 'names') and isinstance(model.names, dict):
        model.names.update({0: 'FIST', 1: 'PALM', 2: 'SPEAR'})

    print("\n=======================================================")
    print("🌐 SPEARHEAD DETECTION WEB STREAMING AKTIF")
    print("Silakan buka link berikut di browser Anda:")
    print("👉 http://localhost:5002")
    print("👉 Atau gunakan IP Jetson Orin Anda: http://<IP_JETSON>:5002")
    print("📡 UDP data dikirim ke Dashboard di port 5005")
    print("=======================================================\n")

    # Start Flask web server in a background thread
    t = threading.Thread(
        target=lambda: app.run(host='0.0.0.0', port=5002, debug=False, use_reloader=False, threaded=True),
        daemon=True
    )
    t.start()

    # Jalankan AI Detection di MAIN thread
    # PyTorch CUDA / cuDNN di Jetson sering error jika dijalankan di background thread!
    try:
        detection_task()
    except ConnectionError as e:
        print(f"[FATAL] Gagal membuka kamera: {e}")
        print("[FATAL] Pastikan kamera tercolok dan tidak digunakan proses lain.")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\n[INFO] Deteksi dihentikan oleh pengguna.")
    except Exception as e:
        print(f"[FATAL] Error tidak terduga: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)

if __name__ == '__main__':
    main()
