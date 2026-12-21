"""
FILE: detectAruco.py  (ROS 2 image_node)
DESKRIPSI:
    Program deteksi ArUco marker untuk mendeteksi saat Robot 1 selesai
    memasang staff ke spearhead.
    
    Data deteksi dikirim via UDP ke robot_dashboard (port 5006),
    memiliki payload JSON format:
    {"aruco_detected": True, "aruco_id": 12}

CARA OPERASI (ROS 2):
    ros2 run image_node aruco

WEB STREAM: http://localhost:5003
"""

import os
import cv2
import time
import threading
import socket
import json
from flask import Flask, Response, render_template_string

# Tentukan kamera
import sys as _sys
PARENT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_sys.path.insert(0, os.path.join(os.path.dirname(PARENT_DIR), 'shared'))
try:
    import robot_ports
    raw_source = robot_ports.CAMERA_SECONDARY
except ImportError:
    raw_source = '/dev/video2'

SOURCE = raw_source
if isinstance(raw_source, str):
    if os.path.exists(raw_source):
        real_path = os.path.realpath(raw_source)
        if real_path.startswith('/dev/video'):
            try:
                SOURCE = int(real_path.replace('/dev/video', ''))
            except ValueError:
                pass
    else:
        print(f"[WARN] Kamera {raw_source} tidak ditemukan! Menggunakan fallback kamera default (0).")
        SOURCE = 0

# Konfigurasi ArUco Dictionary
ARUCO_DICT = cv2.aruco.DICT_4X4_50
aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
aruco_params = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

app = Flask(__name__)
latest_frame = None
lock = threading.Lock()

# ================================================================
# SETUP UDP SENDER KE ROBOT DASHBOARD (port 5006)
# ================================================================
UDP_IP   = "127.0.0.1"
UDP_PORT = 5006
udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

def detection_task():
    global latest_frame
    cap = cv2.VideoCapture(SOURCE)
    if not cap.isOpened():
        print(f"[ERROR] Gagal membuka kamera source: {SOURCE}")
        return

    # Atur resolusi (opsional)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    prev_time = time.time()

    while True:
        ret, frame = cap.read()
        if not ret:
            print("[WARN] Gagal membaca frame dari kamera. Retrying...")
            time.sleep(0.5)
            continue

        curr_time = time.time()
        time_diff = curr_time - prev_time
        fps = 1.0 / time_diff if time_diff > 0 else 0.0
        prev_time = curr_time

        # Deteksi ArUco
        corners, ids, rejected = detector.detectMarkers(frame)

        payload = {"aruco_detected": False, "aruco_id": None}

        if ids is not None and len(ids) > 0:
            # Gambar kotak ArUco
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            
            # Ambil ID pertama yang terdeteksi
            detected_id = int(ids[0][0])
            payload = {
                "aruco_detected": True,
                "aruco_id": detected_id
            }
            
            cv2.putText(frame, f"ArUco ID: {detected_id} DETECTED!", (20, 80), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            print(f"[ARUCO] Detected ID: {detected_id}")
        else:
            cv2.putText(frame, "Mencari ArUco...", (20, 80), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        # --- KIRIM UDP PAYLOAD KE DASHBOARD ---
        try:
            udp_sock.sendto(json.dumps(payload).encode('utf-8'), (UDP_IP, UDP_PORT))
        except Exception as e:
            print(f"[UDP ERROR] Gagal mengirim: {e}")

        cv2.putText(frame, f"FPS: {fps:.1f}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

        with lock:
            latest_frame = frame.copy()

        if os.environ.get("DISPLAY"):
            cv2.imshow("ArUco Detection — press Q to quit", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break

    cap.release()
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
        <title>ArUco Detection Stream</title>
        <style>
          body { background-color: #222; color: white; text-align: center; font-family: sans-serif; }
          img { border: 2px solid #444; border-radius: 8px; margin-top: 20px; max-width: 100%; box-shadow: 0px 0px 10px rgba(0,0,0,0.5); }
          .footer { margin-top: 20px; color: #888; font-size: 12px; }
        </style>
      </head>
      <body>
        <h2>📷 ArUco Detection (Kamera 2)</h2>
        <img src="/video_feed" />
        <div class="footer">Live Web Stream via Flask — UDP -> Dashboard port 5006</div>
      </body>
    </html>
    '''
    return render_template_string(html)

@app.route('/video_feed')
def video_feed():
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

def main():
    """Main entry point for ROS 2 node or standalone execution."""
    print("\n=======================================================")
    print("🤖 ARUCO DETECTION WEB STREAMING AKTIF")
    print("Silakan buka link berikut di browser Anda:")
    print("👉 http://localhost:5003")
    print("📡 UDP data dikirim ke Dashboard di port 5006")
    print("=======================================================\n")

    # Start Flask web server in a background thread
    t = threading.Thread(
        target=lambda: app.run(host='0.0.0.0', port=5003, debug=False, use_reloader=False, threaded=True),
        daemon=True
    )
    t.start()

    # Jalankan Camera Loop di MAIN thread
    detection_task()

if __name__ == '__main__':
    main()
