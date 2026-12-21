"""
KFS (Kick Fast System) Detection Node
Deteksi dan tracking untuk KFS zone
"""

import os
import sys
import threading

# 1. Jetson Orin CUDA Fixes (Wajib ditaruh paling atas)
os.environ["CUDA_MODULE_LOADING"] = "LAZY"
os.environ["CUBLAS_WORKSPACE_CONFIG"] = ":4096:8"

# --- TAMBAHAN UNTUK VSCODE SSH ---
if "DISPLAY" not in os.environ:
    os.environ["DISPLAY"] = ":0"
# ---------------------------------

from image_node._torch_env import ensure_torch_cuda_libs
ensure_torch_cuda_libs()

import cv2
import numpy as np
import torch
torch.backends.cudnn.enabled = False
torch.backends.cudnn.benchmark = False

try:
    import ctypes
    ctypes.CDLL("/home/rr-abu-hero/.local/lib/python3.10/site-packages/nvidia/cu12/lib/libcudss.so.0", mode=ctypes.RTLD_GLOBAL)
except Exception:
    pass

import threading
import time
from flask import Flask, Response, render_template_string
from ultralytics import YOLO

# Resolve path relative to this script's directory
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PARENT_DIR = os.path.dirname(SCRIPT_DIR)  # Go up to image_node package root

def get_weights_dir(model_type='kfs'):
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

WEIGHTS_DIR = get_weights_dir('kfs3')

# Pilih file model secara otomatis
PT_PATH = os.path.join(WEIGHTS_DIR, "best.pt")
ONNX_PATH = os.path.join(WEIGHTS_DIR, "best.onnx")
ENGINE_PATH = os.path.join(WEIGHTS_DIR, "best.engine")

# Choose weights based on availability
if os.path.exists(ENGINE_PATH):
    WEIGHTS = ENGINE_PATH
    print(f"[INFO] Memuat Model TensorRT (FP16) Ultra-Fast dari: {WEIGHTS}")
elif os.path.exists(ONNX_PATH):
    WEIGHTS = ONNX_PATH
    print(f"[INFO] Memuat Model ONNX dari: {WEIGHTS}")
else:
    WEIGHTS = PT_PATH
    print(f"[INFO] Memuat Model PyTorch dari: {WEIGHTS}")

# Dictionary Hasil Extract Otomatis dari Modelmu
CUSTOM_NAMES = {
    0: 'Fist', 1: 'Palm', 2: 'R1', 3: 'Spear', 4: 'fake_1', 5: 'fake_10', 
    6: 'fake_11', 7: 'fake_12', 8: 'fake_13', 9: 'fake_14', 10: 'fake_15', 
    11: 'fake_2', 12: 'fake_3', 13: 'fake_4', 14: 'fake_5', 15: 'fake_6', 
    16: 'fake_7', 17: 'fake_8', 18: 'fake_9', 19: 'real_1', 20: 'real_10', 
    21: 'real_11', 22: 'real_12', 23: 'real_13', 24: 'real_14', 25: 'real_15', 
    26: 'real_2', 27: 'real_3', 28: 'real_4', 29: 'real_5', 30: 'real_6', 
    31: 'real_7', 32: 'real_8', 33: 'real_9'
}

# Auto-detect available camera
def detect_available_camera():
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

CONF    = 0.50
IOU     = 0.40
IMGSZ   = 640

device = "cpu"
if torch.cuda.is_available():
    device = 0
    print("[INFO] GPU NVIDIA (CUDA) terdeteksi untuk KFS!")

app = Flask(__name__)
latest_frame = None
latest_status = "NOT DETECTED"
lock = threading.Lock()
model = None

def make_placeholder(text="Menunggu Kamera..."):
    img = np.zeros((720, 1080, 3), dtype=np.uint8)
    cv2.putText(img, text, (350, 360), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
    _, buf = cv2.imencode(".jpg", img)
    return buf.tobytes()

PLACEHOLDER = make_placeholder()

# Tambahan import camera_utils
sys.path.append(os.path.join(PARENT_DIR, '../../shared'))
try:
    from camera_utils import open_unitech_camera
except ImportError:
    open_unitech_camera = None

def detection_task():
    global latest_frame, latest_status, model
    try:
        if open_unitech_camera is not None:
            cap = open_unitech_camera(SOURCE)
        else:
            cap = cv2.VideoCapture(SOURCE, cv2.CAP_V4L2)
            
        if not cap.isOpened():
            raise ConnectionError(f"Failed to open camera {SOURCE}")

        prev_time = time.time()
        
        while True:
            ret, im = cap.read()
            if not ret:
                time.sleep(0.5)
                continue
                
            results = model.predict(
                source=im,
                imgsz=IMGSZ,
                device='cuda',
                half=False,
                verbose=False
            )
            
            curr_time = time.time()
            time_diff = curr_time - prev_time
            fps = 1.0 / time_diff if time_diff > 0 else 0.0
            prev_time = curr_time

            frame = im.copy()
            detection_type = "NONE"

            if results and results[0].boxes is not None and len(results[0].boxes) > 0:
                for box_data in results[0].boxes.data.tolist():
                    x1, y1, x2, y2, score, class_id = box_data
                    label = CUSTOM_NAMES.get(int(class_id), getattr(results[0].names, "get", lambda x, y: y)(int(class_id), f"class_{int(class_id)}"))

                    if score > 0.35: # Lowered threshold slightly just in case
                        label_lower = label.lower()
                        label_color = (0, 255, 0)
                        detected_color_text = ""
                        
                        if "real" in label_lower or "fake" in label_lower:
                            if "real" in label_lower:
                                detection_type = "KFS_REAL"
                                label_color = (255, 0, 0) # Blue in BGR
                            else:
                                detection_type = "KFS_FAKE"
                                label_color = (0, 0, 255) # Red in BGR
                                
                            try:
                                h_crop, w_crop = int(y2) - int(y1), int(x2) - int(x1)
                                y_start = max(0, int(y1) + h_crop//4)
                                y_end = min(frame.shape[0], int(y2) - h_crop//4)
                                x_start = max(0, int(x1) + w_crop//4)
                                x_end = min(frame.shape[1], int(x2) - w_crop//4)
                                
                                if (y_end > y_start) and (x_end > x_start):
                                    crop_img = frame[y_start:y_end, x_start:x_end]
                                    hsv_crop = cv2.cvtColor(crop_img, cv2.COLOR_BGR2HSV)
                                    
                                    mask_red1 = cv2.inRange(hsv_crop, np.array([0, 100, 100]), np.array([10, 255, 255]))
                                    mask_red2 = cv2.inRange(hsv_crop, np.array([160, 100, 100]), np.array([180, 255, 255]))
                                    mask_red = cv2.bitwise_or(mask_red1, mask_red2)
                                    
                                    mask_blue = cv2.inRange(hsv_crop, np.array([100, 100, 100]), np.array([130, 255, 255]))
                                    
                                    count_red = cv2.countNonZero(mask_red)
                                    count_blue = cv2.countNonZero(mask_blue)
                                    
                                    if count_red > count_blue and count_red > 10:
                                        detected_color_text = " (MERAH)"
                                    elif count_blue > count_red and count_blue > 10:
                                        detected_color_text = " (BIRU)"
                                    else:
                                        detected_color_text = " (TIDAK JELAS)"
                            except Exception:
                                pass
                        elif "r1" in label_lower:
                            # Tampilkan juga box R1 seperti di Robocon Vision agar terlihat jika kedetek
                            detection_type = "R1_ROBOT"
                            label_color = (255, 0, 255) # Purple
                        elif "spear" in label_lower:
                            label_color = (0, 255, 255) # Yellow

                        cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), label_color, 2)
                        text = f"{label}{detected_color_text} {score:.2f}"
                        cv2.putText(frame, text, (int(x1), int(y1) - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, label_color, 2)

            # Draw FPS and Status
            cv2.putText(frame, f"KFS FPS: {fps:.1f}", (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2, cv2.LINE_AA)
            cv2.putText(frame, f"Status: {detection_type}", (20, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)

            ret_enc, buffer = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ret_enc:
                with lock:
                    latest_frame = buffer.tobytes()
                    latest_status = detection_type
            
            if os.environ.get("DISPLAY"):
                win_name = "KFS Detection - press Q to quit"
                if not getattr(detection_task, 'window_created', False):
                    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
                    cv2.resizeWindow(win_name, 580, 435)
                    # Set window to always on top (OpenCV way)
                    try:
                        cv2.setWindowProperty(win_name, cv2.WND_PROP_TOPMOST, 1)
                    except Exception:
                        pass
                    detection_task.window_created = True
                    
                    # Force window always on top via wmctrl (Linux/Ubuntu X11 way)
                    def force_topmost():
                        time.sleep(0.5)
                        os.system(f'wmctrl -r "{win_name}" -b add,above')
                    threading.Thread(target=force_topmost, daemon=True).start()

                cv2.imshow(win_name, frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    cap.release()
                    return

    except Exception as e:
        print(f"[ERROR] Detection error: {e}")
        print("[INFO] Attempting to restart detection...")
        import traceback
        traceback.print_exc()
        time.sleep(2)
        detection_task()  # Retry


def generate_frames():
    while True:
        with lock:
            frame = latest_frame if latest_frame is not None else PLACEHOLDER
        
        yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')
        time.sleep(0.03)

@app.route('/')
def index():
    html = '''
    <html>
      <head>
        <title>KFS Detection Stream</title>
        <style>
          body { background-color: #121212; color: white; text-align: center; font-family: sans-serif; }
          h2 { margin-top: 20px; color: #00d2ff; }
          img { border: 2px solid #00d2ff; border-radius: 8px; margin-top: 20px; max-width: 100%; box-shadow: 0px 0px 10px rgba(0,0,0,0.5); }
          .footer { margin-top: 20px; color: #888; font-size: 12px; }
        </style>
      </head>
      <body>
        <h2>⚽ KFS Detection (Robocon 2026)</h2>
        <img src="/video_feed" />
        <div class="footer">Live Web Stream via Flask</div>
      </body>
    </html>
    '''
    return render_template_string(html)

@app.route('/video_feed')
def video_feed():
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

def main():
    """Main entry point for KFS detection node."""
    global model
    
    # === CEK KAMERA DULU SEBELUM APAPUN ===
    if SOURCE is None:
        print("[FATAL] Tidak ada kamera yang terdeteksi di /dev/video0-4!")
        print("[FATAL] Colokkan kamera USB/CSI lalu coba lagi.")
        print("[FATAL] Pastikan device /dev/video* tersedia (cek: ls /dev/video*).")
        sys.exit(1)

    # Load YOLO model
    model = YOLO(WEIGHTS, task='detect')
    
    print("\n=======================================================")
    print("⚽ KFS DETECTION ACTIVE")
    print("Buka browser: http://localhost:5004")
    print("Atau: http://<IP_JETSON>:5004")
    print("=======================================================\n")
    
    # Start Flask web server in a background thread
    t = threading.Thread(
        target=lambda: app.run(host='0.0.0.0', port=5004, debug=False, use_reloader=False, threaded=True),
        daemon=True
    )
    t.start()

    # Jalankan AI Detection di MAIN thread
    try:
        detection_task()
    except KeyboardInterrupt:
        print("\n[INFO] Deteksi dihentikan oleh pengguna.")
    except Exception as e:
        print(f"[FATAL] Error tidak terduga: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)

if __name__ == '__main__':
    main()