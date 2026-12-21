#!/usr/bin/env python3
"""
==============================================================================
ROV Interactive Serial Monitor
==============================================================================
Serial monitor interaktif dengan fitur:
- Kirim teks / perintah manual ke serial (ESP32/Arduino)
- Line editing & command history (Arrow Up/Down) via readline
- Non-destructive display: text yang sedang diketik user tidak tertimpa data masuk
- Filter / throttle telemetry agar terminal tidak spam/scroll cepat
- Auto-reconnect jika kabel USB terlepas/terhubung kembali
- Deteksi otomatis port serial (/dev/ttyUSB*, /dev/ttyACM*)
==============================================================================
"""

import sys
import os
import time
import threading
import argparse
import glob
import readline
import atexit

try:
    import serial
except ImportError:
    print("[ERROR] Modul 'pyserial' belum terinstal. Install dengan: pip install pyserial")
    sys.exit(1)

# ANSI Color Codes
CLR_RESET   = "\033[0m"
CLR_BOLD    = "\033[1m"
CLR_DIM     = "\033[2m"
CLR_RED     = "\033[1;31m"
CLR_GREEN   = "\033[1;32m"
CLR_YELLOW  = "\033[1;33m"
CLR_BLUE    = "\033[1;34m"
CLR_MAGENTA = "\033[1;35m"
CLR_CYAN    = "\033[1;36m"
CLR_GRAY    = "\033[90m"

PROMPT_TEXT = f"{CLR_CYAN}[SERIAL]{CLR_RESET} > "

# Command history file
HIST_FILE = os.path.expanduser("~/.rov_serial_history")
try:
    readline.read_history_file(HIST_FILE)
except (FileNotFoundError, OSError):
    pass
atexit.register(lambda: readline.write_history_file(HIST_FILE) if os.path.exists(os.path.dirname(HIST_FILE) or ".") else None)


def find_serial_port(preferred="/dev/ttyUSB0"):
    """Cari port serial yang tersedia. Utamakan preferred jika ada."""
    if os.path.exists(preferred):
        return preferred
    ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    return ports[0] if ports else None


def print_banner(port, baud, telem_mode):
    print(f"\n{CLR_BOLD}{CLR_CYAN}======================================================================{CLR_RESET}")
    print(f"{CLR_BOLD}   ROV INTERACTIVE SERIAL MONITOR {CLR_RESET}")
    print(f"   Port: {CLR_GREEN}{port}{CLR_RESET} | Baud: {CLR_YELLOW}{baud}{CLR_RESET} | Telem Mode: {CLR_MAGENTA}{telem_mode.upper()}{CLR_RESET}")
    print(f"{CLR_BOLD}{CLR_CYAN}======================================================================{CLR_RESET}")
    print(f" * Ketik teks/perintah lalu tekan {CLR_BOLD}ENTER{CLR_RESET} untuk mengirim ke Serial.")
    print(f" * Gunakan tombol panah {CLR_BOLD}UP / DOWN{CLR_RESET} untuk riwayat perintah sebelumnya.")
    print(f" * Perintah internal monitor:")
    print(f"   {CLR_YELLOW}:help{CLR_RESET}   - Tampilkan bantuan & daftar perintah ROV (ARM, TEST, dll)")
    print(f"   {CLR_YELLOW}:telem{CLR_RESET}  - Ganti mode telemetri (SLOW 1Hz -> FULL 10Hz -> MUTE)")
    print(f"   {CLR_YELLOW}:clear{CLR_RESET}  - Bersihkan layar terminal")
    print(f"   {CLR_YELLOW}:exit{CLR_RESET}   - Keluar dari Serial Monitor (atau tekan Ctrl+C)")
    print(f"{CLR_BOLD}{CLR_CYAN}======================================================================{CLR_RESET}\n")


def print_help():
    print(f"\n{CLR_BOLD}{CLR_CYAN}--- DAFTAR PERINTAH UJI MOTOR & GERAKAN ---{CLR_RESET}")
    print(f"  {CLR_GREEN}TEST_MOTORS{CLR_RESET}               : Uji urutan semua motor (FL -> FR -> BR -> BL)")
    print(f"  {CLR_GREEN}TEST_MOTOR,<FL|FR|BL|BR>{CLR_RESET} : Uji motor tertentu (contoh: TEST_MOTOR,FL)")
    print(f"  {CLR_GREEN}FL / FR / BL / BR{CLR_RESET}         : Pintasan cepat uji motor tertentu")
    print(f"  {CLR_GREEN}MAJU [speed] [ms]{CLR_RESET}         : Uji gerak maju (contoh: MAJU atau MAJU,0.8)")
    print(f"  {CLR_GREEN}MUNDUR [speed] [ms]{CLR_RESET}       : Uji gerak mundur (contoh: MUNDUR)")
    print(f"  {CLR_GREEN}KANAN / KIRI{CLR_RESET}              : Uji rotasi / belok di tempat (1.5 detik)")
    print(f"  {CLR_GREEN}GESER_KANAN / GESER_KIRI{CLR_RESET}  : Uji geser menyamping (strafe mecanum)")
    print(f"  {CLR_GREEN}STOP / BRAKE{CLR_RESET}              : Rem darurat, matikan semua motor")
    print(f"\n{CLR_BOLD}{CLR_CYAN}--- PERINTAH KONTROL UMUM ---{CLR_RESET}")
    print(f"  {CLR_GREEN}ARM{CLR_RESET}                       : Mengaktifkan output motor (Armed)")
    print(f"  {CLR_GREEN}DISARM{CLR_RESET}                    : Menonaktifkan output motor (Safety Disarm)")
    print(f"  {CLR_GREEN}SCAN_I2C{CLR_RESET}                  : Scan device I2C yang terdeteksi pada bus")
    print(f"  {CLR_GREEN}SPEED,<50-255>{CLR_RESET}            : Ubah batas PWM maksimal (contoh: SPEED,180)")
    print(f"  {CLR_GREEN}SPEED_CYCLE{CLR_RESET}               : Ganti preset kecepatan (SLOW, NORMAL, FAST)")
    print(f"  {CLR_GREEN}CALIBRATE_IMU{CLR_RESET}             : Jalankan proses kalibrasi sensor IMU")
    print(f"  {CLR_GREEN}RESET{CLR_RESET}                     : Restart / reboot ESP32")
    print(f"  {CLR_GREEN}<fwd>,<slide>,<rot>,<g>,<t>,<auto>,<arm>{CLR_RESET} : Format streaming CSV")
    print(f"    * Contoh maju: {CLR_YELLOW}0.6,0,0,90,90,0,1{CLR_RESET}")
    print(f"    * Contoh mundur: {CLR_YELLOW}-0.6,0,0,90,90,0,1{CLR_RESET}")
    print(f"    * Contoh geser kanan: {CLR_YELLOW}0,0.6,0,90,90,0,1{CLR_RESET}")
    print(f"\n{CLR_BOLD}{CLR_CYAN}--- PERINTAH INTERNAL MONITOR ---{CLR_RESET}")
    print(f"  {CLR_YELLOW}:telem{CLR_RESET}                    : Ganti filter telemetri (SLOW / FULL / MUTE)")
    print(f"  {CLR_YELLOW}:clear{CLR_RESET}                    : Bersihkan layar terminal")
    print(f"  {CLR_YELLOW}:exit / :q{CLR_RESET}               : Keluar dari serial monitor")
    print(f"{CLR_BOLD}{CLR_CYAN}------------------------------------------{CLR_RESET}\n")


class SerialMonitor:
    def __init__(self, port, baud, telem_mode="slow", eol="\n"):
        self.port = port
        self.baud = baud
        self.telem_mode = telem_mode  # "slow", "full", "mute"
        self.eol = eol
        self.ser = None
        self.running = True
        self.lock = threading.Lock()
        self.last_telem_time = 0
        self.read_thread = None

    def start(self):
        self.read_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.read_thread.start()
        self._interactive_input_loop()

    def _connect(self):
        while self.running:
            target_port = find_serial_port(self.port)
            if not target_port:
                sys.stdout.write(f"\r\033[2K{CLR_YELLOW}[SERIAL] Menunggu port {self.port} terhubung...{CLR_RESET}")
                sys.stdout.flush()
                time.sleep(1.0)
                continue

            try:
                self.ser = serial.Serial(target_port, self.baud, timeout=0.2)
                try:
                    self.ser.reset_input_buffer()
                    self.ser.reset_output_buffer()
                    # Buang partial line pertama akibat connect di tengah-tengah frame
                    self.ser.readline()
                except Exception:
                    pass
                sys.stdout.write(f"\r\033[2K{CLR_GREEN}[SERIAL] Berhasil terhubung ke {target_port} @ {self.baud} baud.{CLR_RESET}\n")
                sys.stdout.flush()
                return True
            except serial.SerialException as se:
                err_msg = str(se)
                if "Permission denied" in err_msg:
                    sys.stdout.write(f"\r\033[2K{CLR_RED}[SERIAL ERROR] Izin ditolak untuk {target_port}. Jalankan: sudo usermod -a -G dialout $USER{CLR_RESET}\n")
                elif "Device or resource busy" in err_msg:
                    sys.stdout.write(f"\r\033[2K{CLR_RED}[SERIAL ERROR] {target_port} sedang sibuk (rov.service atau monitor lain sedang berjalan).{CLR_RESET}\n")
                    sys.stdout.write(f"{CLR_GRAY}Tip: Jalankan 'sudo systemctl stop rov.service' jika ingin menggunakan port ini.{CLR_RESET}\n")
                else:
                    sys.stdout.write(f"\r\033[2K{CLR_YELLOW}[SERIAL] Gagal membuka {target_port}: {err_msg}. Mencoba lagi...{CLR_RESET}\n")
                sys.stdout.flush()
                time.sleep(2.0)
            except Exception as e:
                time.sleep(1.0)
        return False

    def _reader_loop(self):
        while self.running:
            if not self.ser or not self.ser.is_open:
                if not self._connect():
                    break

            try:
                raw_line = self.ser.readline()
                if not raw_line:
                    continue
                line = raw_line.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                self._handle_incoming_line(line)
            except (serial.SerialException, OSError):
                sys.stdout.write(f"\r\033[2K{CLR_RED}[SERIAL] Koneksi terputus! Mencoba menyambung kembali...{CLR_RESET}\n")
                sys.stdout.flush()
                with self.lock:
                    if self.ser:
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                        self.ser = None
                time.sleep(1.0)
            except Exception:
                time.sleep(0.01)

    def _handle_incoming_line(self, line):
        is_telem = line.startswith("TELEM,") or ("IMU:" in line and "CAL:" in line)

        if is_telem:
            if self.telem_mode == "mute":
                return
            elif self.telem_mode == "slow":
                now = time.time()
                if now - self.last_telem_time < 1.0:
                    return
                self.last_telem_time = now

        # Formatting berdasarkan jenis respon
        if is_telem:
            formatted = f"{CLR_DIM}{CLR_CYAN}[TELEM]{CLR_RESET} {CLR_GRAY}{line}{CLR_RESET}"
        elif line.startswith("ACK,"):
            formatted = f"{CLR_BOLD}{CLR_GREEN}[ACK]{CLR_RESET} {CLR_GREEN}{line}{CLR_RESET}"
        elif line.startswith("WARN,"):
            formatted = f"{CLR_BOLD}{CLR_YELLOW}[WARN]{CLR_RESET} {CLR_YELLOW}{line}{CLR_RESET}"
        elif line.startswith("ERR") or "FAIL" in line or "REJECTED" in line:
            formatted = f"{CLR_BOLD}{CLR_RED}[ERR]{CLR_RESET} {CLR_RED}{line}{CLR_RESET}"
        elif line.startswith("IMU_DBG:"):
            formatted = f"{CLR_MAGENTA}[IMU]{CLR_RESET} {line}"
        elif line.startswith("{") and line.endswith("}"):
            # JSON response (seperti I2C scan result)
            formatted = f"{CLR_CYAN}[JSON]{CLR_RESET} {line}"
        else:
            formatted = f"{CLR_BLUE}[ESP]{CLR_RESET} {line}"

        # Non-destructive reprint (jangan hapus teks yang sedang diketik user jika di terminal interaktif)
        if sys.stdout.isatty():
            try:
                buf = readline.get_line_buffer()
                sys.stdout.write(f"\r\033[2K{formatted}\n{PROMPT_TEXT}{buf}")
                sys.stdout.flush()
            except Exception:
                print(formatted)
        else:
            print(formatted)

    def send_command(self, cmd_str):
        with self.lock:
            if not self.ser or not self.ser.is_open:
                print(f"{CLR_RED}[TX ERROR] Port serial belum terhubung.{CLR_RESET}")
                return False

            try:
                payload = (cmd_str + self.eol).encode("utf-8")
                self.ser.write(payload)
                self.ser.flush()
                print(f"{CLR_BOLD}{CLR_GREEN}[TX >>]{CLR_RESET} {CLR_BOLD}{cmd_str}{CLR_RESET}")
                return True
            except Exception as e:
                print(f"{CLR_RED}[TX ERROR] Gagal mengirim: {e}{CLR_RESET}")
                return False

    def _interactive_input_loop(self):
        while self.running:
            try:
                cmd = input(PROMPT_TEXT)
            except EOFError:
                print(f"\n{CLR_YELLOW}[MONITOR] Menutup Serial Monitor...{CLR_RESET}")
                break
            except KeyboardInterrupt:
                if readline.get_line_buffer():
                    sys.stdout.write("\n")
                    continue
                print(f"\n{CLR_YELLOW}[MONITOR] Menutup Serial Monitor (Ctrl+C)...{CLR_RESET}")
                break

            cmd = cmd.strip()
            if not cmd:
                continue

            # Command internal monitor
            lower_cmd = cmd.lower()
            if lower_cmd in (":exit", ":quit", ":q", "/exit", "/quit", "/q"):
                print(f"{CLR_YELLOW}[MONITOR] Keluar.{CLR_RESET}")
                break
            elif lower_cmd in (":clear", "/clear", ":cls", "/cls"):
                os.system("clear" if os.name != "nt" else "cls")
                continue
            elif lower_cmd in (":help", "/help", ":h", "/h", "?"):
                print_help()
                continue
            elif lower_cmd in (":telem", "/telem", ":mute", "/mute", ":t", "/t"):
                if self.telem_mode == "slow":
                    self.telem_mode = "full"
                    print(f"{CLR_YELLOW}[MONITOR] Mode TELEM: FULL (Tampilkan semua 10Hz){CLR_RESET}")
                elif self.telem_mode == "full":
                    self.telem_mode = "mute"
                    print(f"{CLR_YELLOW}[MONITOR] Mode TELEM: MUTED (Disembunyikan, hanya tampil ACK & response){CLR_RESET}")
                else:
                    self.telem_mode = "slow"
                    print(f"{CLR_YELLOW}[MONITOR] Mode TELEM: SLOW (Dibatasi 1 baris/detik){CLR_RESET}")
                continue

            # Kirim teks langsung ke Serial ESP32
            self.send_command(cmd)

        self.running = False
        with self.lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass


def main():
    parser = argparse.ArgumentParser(description="ROV Interactive Serial Monitor with Input Support")
    parser.add_argument("-p", "--port", default="/dev/ttyUSB0", help="Serial port (default: /dev/ttyUSB0)")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("-m", "--mode", choices=["slow", "full", "mute"], default="slow",
                        help="Telemetry display mode (default: slow [1Hz])")
    parser.add_argument("--eol", choices=["LF", "CRLF", "CR"], default="LF",
                        help="End-of-line character sent to board (default: LF)")
    args = parser.parse_args()

    eol_map = {"LF": "\n", "CRLF": "\r\n", "CR": "\r"}
    selected_eol = eol_map[args.eol]

    print_banner(args.port, args.baud, args.mode)

    monitor = SerialMonitor(port=args.port, baud=args.baud, telem_mode=args.mode, eol=selected_eol)
    try:
        monitor.start()
    except KeyboardInterrupt:
        pass
    finally:
        print("\n[MONITOR] Selesai.")


if __name__ == "__main__":
    main()
