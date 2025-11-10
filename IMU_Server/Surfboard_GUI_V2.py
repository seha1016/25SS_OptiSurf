from email import header
import socket
import json
import threading
import tkinter as tk
from tkinter import scrolledtext
import tkinter.messagebox as messagebox
from tkinter import ttk
from tkinter import filedialog
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import numpy as np, json, struct, time
import serial
import math
from datetime import datetime, timezone
import subprocess
import requests
import traceback
import os
from pathlib import Path
from typing import Tuple
from PIL import Image, ImageTk  # Pillow optional
from python_rest_api import start_rest_api_in_thread, set_hooks, is_unity_playing, get_latest_ready_data_for_current_selection

matplotlib.use("TkAgg")

# --------------------------- Globale Variablen ---------------------------
HOST = "0.0.0.0"
PORT = 12345
SERVER_RUNNING = False
SERVER_SOCKET = None
USE_ARDUINO = False  # Falls Arduino vorhanden: True setzen
ARDUINO_CONNECTION = False
ARDUINO_ERROR = False
CONNECTION_TYPE = "ethernet"  # "serial" oder "ethernet"
SERIAL_PORT = "COM5"
BAUD_RATE = 115200
IP_ARDUINO = "192.168.0.123"
PORT_ARDUINO = 80
URL_SEND = True
TIMESTAMP = 0
IMU_DATA_FOLDER = "Aktuell kein Ordner ausgewählt..."

# Name der IMU-Sensoren auf dem Handy (diese so bennennen wir in der HyperIMU-App)
ACCELEROMETER = "lsm6dso lsm6dso accelerometer"
GYROSCOPE = "lsm6dso lsm6dso gyroscope"
ORIENTATION_SENSOR = "orientation sensor"

# Standard-Winkellimit
ANGLE_LIMIT_DEG = 13 # in °
ANGLE_LIMIT = np.deg2rad(ANGLE_LIMIT_DEG)

# Datenpuffer für Plots
ROLL_DATA, PITCH_DATA, YAW_DATA = [], [], []  # Daten für den Handy-Plot
ROLL_DATA_VR, PITCH_DATA_VR, YAW_DATA_VR = [], [], []  # Daten für den VR-Plot

# Konstanten für die Berechnung der Motorpositionen
# Geometrische Parameter (in mm)
MpMa   = 570.0   # Höhe des Montagepunkts (z-Basisoffset)
MaA    = 350.0   # Radius der Adapterplatte
MpP    = 650.0   # Radius der Podestbasis
L_init = 533.0   # Anfangslänge der Aktuatoren

# Parameter für den Cubemars-Aktor (Winkelbereich in Grad)
P_MIN_DEG = 0.0 # in °
P_MAX_DEG = 360.0 # in °
V_MIN = -8.0 # in °/s
V_MAX = 8.0 # in °/s
P_ALT = [0.0, 1740761935209] # 2. Wert ist timestamp, diesen NICHT ändern!

# Umrechnung in Radiant
P_MIN = np.deg2rad(P_MIN_DEG)
P_MAX = np.deg2rad(P_MAX_DEG)

# --------------------- Persistente Konfiguration -----------------------
CONFIG_DIR = Path("config")
CONFIG_DIR.mkdir(parents=True, exist_ok=True)

CONFIG_PATH   = CONFIG_DIR / "simulator.json"  # maßgeblich, wird geladen
DEFAULT_PATH  = CONFIG_DIR / "default.json"    # Backup, wird NIE geladen
DEFAULT_CONFIG = {
    "MpMa": 570.0,
    "MaA": 350.0,
    "MpP": 650.0,
    "L_init": 533.0,
    "image_file": "images/geometric_sketch.png"
}

# --------------------------- Config-Handling ---------------------------
def load_config() -> dict:
    """Liest config.json oder legt sie mit Defaults an."""
    cfg = DEFAULT_CONFIG.copy()
    try:
        if CONFIG_PATH.exists():
            with open(CONFIG_PATH, "r", encoding="utf-8") as f:
                on_disk = json.load(f)
            cfg.update({k: on_disk.get(k, v) for k, v in DEFAULT_CONFIG.items()})
        else:
            CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
            with open(CONFIG_PATH, "w", encoding="utf-8") as f:
                json.dump(cfg, f, indent=2)
    except Exception as e:
        print(f"[Config] Warnung, verwende Defaults: {e}")
    return cfg

def save_config(cfg: dict):
    try:
        with open(CONFIG_PATH, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2)
    except Exception as e:
        messagebox.showerror("Fehler", f"Konfiguration konnte nicht gespeichert werden:\n{e}")

def apply_config_to_globals(cfg: dict):
    """Schreibt Konfigwerte in die globalen Variablen, die in der Kinematik verwendet werden."""
    global MpMa, MaA, MpP, L_init
    MpMa  = float(cfg.get("MpMa",  DEFAULT_CONFIG["MpMa"]))
    MaA   = float(cfg.get("MaA",   DEFAULT_CONFIG["MaA"]))
    MpP   = float(cfg.get("MpP",   DEFAULT_CONFIG["MpP"]))
    L_init= float(cfg.get("L_init",DEFAULT_CONFIG["L_init"]))

# --------------------------- Log-Proxy für GUI ---------------------------
class _GuiMultiLogProxy:
    def __init__(self):
        self.vr = None
        self.handy = None
        self._active = None  # "vr" | "handy"

    # Bind-Methoden, in den Page-ctrs aufrufen
    def bind_vr(self, widget):
        self.vr = widget

    def bind_handy(self, widget):
        self.handy = widget

    # --- Aktiven Kanal setzen (wird beim Seitenwechsel gesetzt)
    def set_active(self, mode: str):
        self._active = mode if mode in ("vr", "handy") else None

    # --- Gezielte Inserts (um Modus strikt zu trennen)
    def insert_vr(self, index, text):
        self._safe_write(self.vr, index, text)

    def insert_handy(self, index, text):
        self._safe_write(self.handy, index, text)

    # --- Kontextabhängiger Insert (nutzt aktuellen aktiven Modus)
    def insert(self, index, text):
        if self._active == "vr":
            self._safe_write(self.vr, index, text)
        elif self._active == "handy":
            self._safe_write(self.handy, index, text)
        # Falls kein aktiver Modus gesetzt: nirgendwohin schreiben (stille Trennung)

    # --- Scroll-into-view im aktiven Modus
    def see(self, index):
        if self._active == "vr":
            self._safe_see(self.vr, index)
        elif self._active == "handy":
            self._safe_see(self.handy, index)

    # --- Log löschen (nur aktives)
    def clear_active(self):
        if self._active == "vr":
            self._safe_clear(self.vr)
        elif self._active == "handy":
            self._safe_clear(self.handy)

    # Optional gezielt:
    def clear_vr(self):
        self._safe_clear(self.vr)

    def clear_handy(self):
        self._safe_clear(self.handy)

    # --- interne Helfer (thread-safe via .after)
    def _safe_write(self, widget, index, text):
        if widget is None:
            return
        try:
            widget.after(0, lambda: (widget.insert(index, text), widget.see("end")))
        except Exception:
            try:
                widget.insert(index, text); widget.see("end")
            except Exception:
                pass

    def _safe_see(self, widget, index):
        if widget is None:
            return
        try:
            widget.after(0, lambda: widget.see(index))
        except Exception:
            try:
                widget.see(index)
            except Exception:
                pass

    def _safe_clear(self, widget):
        if widget is None:
            return
        try:
            widget.after(0, lambda: widget.delete("1.0", "end"))
        except Exception:
            try:
                widget.delete("1.0", "end")
            except Exception:
                pass


# Globale Instanz – bleibt für alte Helferfunktionen der bekannte Name
log_output = _GuiMultiLogProxy()

# --------------------------- Helfer & Logik ---------------------------
def convert_timestamp(timestamp):
    if len(str(timestamp)) > 10:
        timestamp = timestamp / 1000
    dt = datetime.fromtimestamp(timestamp, tz=timezone.utc)
    return dt.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]

def complementary_filter(acc_angle, gyro_rate, dt, alpha=0.98):
    return alpha * (acc_angle + gyro_rate * dt) + (1 - alpha) * acc_angle

def process_imu_data(json_data):
    global TIMESTAMP, ACCELEROMETER, GYROSCOPE, ORIENTATION_SENSOR
    try:
        imu_data = json.loads(json_data)

        # Sensorwerte extrahieren
        acceleration = imu_data.get(ACCELEROMETER, [0, 0, 0])
        gyro = imu_data.get(GYROSCOPE, [0, 0, 0])
        orientation = imu_data.get(ORIENTATION_SENSOR, [0, 0, 0])

        TIMESTAMP = imu_data.get("Timestamp", "Keine Zeitangabe")
        if log_output:
            log_output.insert(tk.END, f"Empfangene IMU-Daten um {convert_timestamp(TIMESTAMP)}: \n")
            log_output.insert(tk.END, f"Beschleunigung: {acceleration}\n")
            log_output.insert(tk.END, f"Gyroskop: {gyro}\n")
            log_output.insert(tk.END, f"Orientierung: {orientation}\n")
            log_output.see(tk.END)

        # Reihenfolge an MATLAB anpassen: Roll, Pitch, Yaw
        roll = orientation[1]
        pitch = orientation[2]
        yaw = orientation[0]

        dt = 0.1
        roll_filtered  = complementary_filter(np.deg2rad(roll),  gyro[0], dt)
        pitch_filtered = complementary_filter(np.deg2rad(pitch), gyro[1], dt)
        yaw_filtered   = complementary_filter(np.deg2rad(yaw),   gyro[2], dt, alpha=0.5)

        ANGLE_LIMIT = np.deg2rad(ANGLE_LIMIT_DEG)
        roll_filtered  = np.clip(roll_filtered,  -ANGLE_LIMIT, ANGLE_LIMIT)
        pitch_filtered = np.clip(pitch_filtered, -ANGLE_LIMIT, ANGLE_LIMIT)

        return roll_filtered, pitch_filtered, yaw_filtered

    except json.JSONDecodeError:
        print("❌ Fehler beim Dekodieren der JSON-Daten.")
        if log_output:
            log_output.see(tk.END)
        return None, None, None
    except Exception as e:
        handle_error(e)
        return None, None, None

def float_to_uint(x, x_min, x_max, bits):
    span = x_max - x_min
    if bits == 12:
        return int((x - x_min) * 4095.0 / span)
    elif bits == 16:
        return int((x - x_min) * 65535.0 / span)
    else:
        raise ValueError("Bitauflösung nicht unterstützt")

def matrix_mult_vector(M, v):
    return [
        M[0][0]*v[0] + M[0][1]*v[1] + M[0][2]*v[2],
        M[1][0]*v[0] + M[1][1]*v[1] + M[1][2]*v[2],
        M[2][0]*v[0] + M[2][1]*v[1] + M[2][2]*v[2]
    ]

def calculate_actuator_positions(roll, pitch, yaw):
    global P_ALT, TIMESTAMP
    if roll is None or pitch is None or yaw is None:
        print("⚠️ Fehler bei der Berechnung der Motorpositionen: Keine gültigen Winkelwerte")
        return None, None, None, None, None

    try:
        angle_x = roll
        angle_y = pitch
        angle_z = yaw

        angle_x_trans = angle_x * math.cos(angle_z) - angle_y * math.sin(angle_z)
        angle_y_trans = angle_x * math.sin(angle_z) + angle_y * math.cos(angle_z)

        angle_x_trans = max(min(angle_x_trans, ANGLE_LIMIT), -ANGLE_LIMIT)
        angle_y_trans = max(min(angle_y_trans, ANGLE_LIMIT), -ANGLE_LIMIT)

        R_alpha = [
            [1, 0, 0],
            [0, math.cos(angle_x_trans), -math.sin(angle_x_trans)],
            [0, math.sin(angle_x_trans),  math.cos(angle_x_trans)]
        ]
        R_beta = [
            [ math.cos(angle_y_trans), 0, math.sin(angle_y_trans)],
            [0, 1, 0],
            [-math.sin(angle_y_trans), 0, math.cos(angle_y_trans)]
        ]

        MaA1 = [0, MaA, 0]
        MaA2 = [-0.5 * MaA * math.sqrt(3), -0.5 * MaA, 0]
        MaA3 = [0.5 * MaA * math.sqrt(3), -0.5 * MaA, 0]

        MaA1_y = matrix_mult_vector(R_beta, MaA1)
        MaA2_y = matrix_mult_vector(R_beta, MaA2)
        MaA3_y = matrix_mult_vector(R_beta, MaA3)

        MaA1_x = matrix_mult_vector(R_alpha, MaA1_y)
        MaA2_x = matrix_mult_vector(R_alpha, MaA2_y)
        MaA3_x = matrix_mult_vector(R_alpha, MaA3_y)

        MaA1_O = [MaA1_x[0], MaA1_x[1], MaA1_x[2] + MpMa]
        MaA2_O = [MaA2_x[0], MaA2_x[1], MaA2_x[2] + MpMa]
        MaA3_O = [MaA3_x[0], MaA3_x[1], MaA3_x[2] + MpMa]

        P1A1 = [MaA1_O[0], MaA1_O[1] - MpP, MaA1_O[2]]
        P2A2 = [MaA2_O[0] + 0.5 * MpP * math.sqrt(3), MaA2_O[1] + 0.5 * MpP, MaA2_O[2]]
        P3A3 = [MaA3_O[0] - 0.5 * MpP * math.sqrt(3), MaA3_O[1] + 0.5 * MpP, MaA3_O[2]]

        length1 = math.sqrt(P1A1[0]**2 + P1A1[1]**2 + P1A1[2]**2)
        length2 = math.sqrt(P2A2[0]**2 + P2A2[1]**2 + P2A2[2]**2)
        length3 = math.sqrt(P3A3[0]**2 + P3A3[1]**2 + P3A3[2]**2)

        linak_out_1 = 10 * (length1 - L_init)
        linak_out_2 = 10 * (length2 - L_init)
        linak_out_3 = 10 * (length3 - L_init)

        linak_out_1 = max(min(linak_out_1, 2500), 0)
        linak_out_2 = max(min(linak_out_2, 2500), 0)
        linak_out_3 = max(min(linak_out_3, 2500), 0)

        p_des = angle_z
        p_des_int = float_to_uint(p_des, P_MIN, P_MAX, 16)

        if P_ALT[1] == 1740761935209:
            v_des = 0.0
        elif P_ALT[1] == TIMESTAMP:
            v_des = 0.0
        else:
            v_des = (np.rad2deg(p_des) - np.rad2deg(P_ALT[0])) / ((TIMESTAMP - P_ALT[1]) / 1000)
            v_des = max(min(v_des, V_MAX), V_MIN)

        v_des_int = float_to_uint(v_des, V_MIN, V_MAX, 12)

        P_ALT[0] = p_des
        P_ALT[1] = TIMESTAMP

        update_gui(roll, pitch, yaw, linak_out_1, linak_out_2, linak_out_3, np.rad2deg(p_des), v_des)

        if USE_ARDUINO:
            send_to_arduino([int(linak_out_1), int(linak_out_2), int(linak_out_3), int(p_des_int), int(v_des_int)])

        return linak_out_1, linak_out_2, linak_out_3, p_des_int, v_des_int
    except Exception as e:
        handle_error(e)
        return None, None, None, None, None

def send_data_via_url(values):
    url = f"http://{IP_ARDUINO}/update?data=" + ",".join(map(str, values))
    try:
        response = requests.get(url, timeout=5)
        print("📡 Antwort vom Arduino:", response.text)
    except requests.RequestException as e:
        print("⚠️ Fehler beim Senden der Daten:", e)

def send_to_arduino(motors):
    if USE_ARDUINO:
        try:
            data_string = f"a,{motors[0]},{motors[1]},{motors[2]},{motors[3]},{motors[4]},z\n"
            if CONNECTION_TYPE == "serial":
                arduino.write(data_string.encode())
            elif CONNECTION_TYPE == "ethernet":
                if URL_SEND:
                    send_data_via_url([0] + motors + [0])
                else:
                    arduino.sendall(data_string.encode())
            print(f"📡 Gesendet an Arduino: {data_string}")
            if log_output:
                log_output.see(tk.END)
        except Exception as e:
            print("⚠️ Fehler beim Senden der Daten an den Arduino")
            if log_output:
                log_output.see(tk.END)
            handle_error(e)

def get_local_ip():
    return socket.gethostbyname(socket.gethostname())

def drive_to_zero():
    if USE_ARDUINO and not SERVER_RUNNING:
        # Calculation for Cubemars
        p_des_zero = 0
        p_des_zero_int = float_to_uint(p_des_zero, P_MIN, P_MAX, 16)
        v_des_zero = 8
        v_des_zero_int = float_to_uint(v_des_zero, V_MIN, V_MAX, 12)
        send_to_arduino([0, 0, 0, int(p_des_zero_int), int(v_des_zero_int)])
        log_output.insert(tk.END, "⏳ Warte 10 Sekunden...\n")
        root.after(10000, lambda: log_output.insert(tk.END, "✅ 10 Sekunden gewartet.\n"))
        log_output.insert(tk.END, "✅ Grundposition angefahren.\n")
    else:
        if not USE_ARDUINO:
            messagebox.showinfo("Warnung", "Keine Verbindung zum Arduino. Grundposition kann nicht angefahren werden.")
        if SERVER_RUNNING:
            messagebox.showinfo("Warnung", "Server läuft. Bevor die Grundposition angefahren werden kann, muss der Server gestoppt werden.")
    if log_output:
        log_output.see(tk.END)

def ping_arduino():
    response = subprocess.run(
        ["ping", "-n", "1", IP_ARDUINO],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        creationflags=subprocess.CREATE_NO_WINDOW
    )
    print(f"🔗 Ping-Test zum Arduino: {response.returncode}")
    return response.returncode == 0

def start_server():
    global SERVER_SOCKET, SERVER_RUNNING, USE_ARDUINO, ARDUINO_ERROR, ARDUINO_CONNECTION
    try:
        if SERVER_RUNNING:
            messagebox.showwarning("Warnung", f"Der Server läuft bereits auf {get_local_ip()}:{PORT}.")
            return

        if not USE_ARDUINO:
            if not messagebox.askokcancel("Warnung", "Noch keine Verbindung zum Arduino. Möchten Sie trotzdem fortfahren?"):
                return
        elif CONNECTION_TYPE == "ethernet":
            if not ping_arduino():
                USE_ARDUINO = False
                ARDUINO_ERROR = True
                if not messagebox.askokcancel("Warnung", "Ping-Test zum Arduino fehlgeschlagen. Möchten Sie trotzdem fortfahren?"):
                    return
                else:
                    if log_output:
                        log_output.insert_handy(tk.END, "⚠️ Ping-Test zum Arduino fehlgeschlagen. Fortfahren ohne Arduino-Verbindung.\n")
                        log_output.see(tk.END)
            else:
                USE_ARDUINO = True
                ARDUINO_ERROR = False
                messagebox.showinfo("Info", "Ping-Test zum Arduino erfolgreich. Server wird gestartet.")

        SERVER_RUNNING = True

        SERVER_SOCKET = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        SERVER_SOCKET.bind((HOST, PORT))
        SERVER_SOCKET.listen()

        if log_output:
            log_output.insert_handy(tk.END, f"✅ Server gestartet auf {get_local_ip()}:{PORT}\n")
            log_output.see(tk.END)

        def listen_for_clients():
            while SERVER_RUNNING:
                try:
                    client_socket, client_address = SERVER_SOCKET.accept()
                    if log_output:
                        log_output.insert_handy(tk.END, f"✅ Verbunden mit {client_address}\n")
                        log_output.see(tk.END)
                    thread = threading.Thread(target=handle_client, args=(client_socket,))
                    thread.start()
                except OSError:
                    break

        def handle_client(client_socket):
            with client_socket:
                while SERVER_RUNNING:
                    try:
                        json_data = client_socket.recv(1024).decode("utf-8")
                        if not json_data:
                            break
                        roll_f, pitch_f, yaw_f = process_imu_data(json_data)
                        calculate_actuator_positions(roll_f, pitch_f, yaw_f)

                        if USE_ARDUINO and ARDUINO_ERROR:
                            if log_output:
                                log_output.insert_handy(tk.END, "⚠️ Fehler bei der Verbindung zum Arduino. Bitte erneut verbinden.\n")
                                log_output.see(tk.END)
                            ARDUINO_CONNECTION = False
                            break
                    except ConnectionResetError:
                        break

            if log_output:
                log_output.insert_handy(tk.END, "🔌 Verbindung zum Client getrennt.\n")
                log_output.see(tk.END)

        thread = threading.Thread(target=listen_for_clients, daemon=True)
        thread.start()
    except Exception as e:
        handle_error(e)

def stop_server():
    global SERVER_SOCKET, SERVER_RUNNING
    SERVER_RUNNING = False
    if SERVER_SOCKET:
        SERVER_SOCKET.close()
        SERVER_SOCKET = None
    if log_output:
        log_output.insert_handy(tk.END, "🚫 Server gestoppt.\n")
        log_output.see(tk.END)

def update_gui(roll, pitch, yaw, linak_out_1, linak_out_2, linak_out_3, p_des, v_des):
    global TIMESTAMP
    if imu_text:
        imu_text.set(
            f"Aktuelle IMU-Werte:\n"
            f"Roll: {np.rad2deg(roll):.2f}°\n"
            f"Pitch: {np.rad2deg(pitch):.2f}°\n"
            f"Yaw: {np.rad2deg(yaw):.2f}°\n"
            f"\n"
            f"Stellwerte:\n"
            f"1. LINAK: {linak_out_1:.2f} mm\n"
            f"2. LINAK: {linak_out_2:.2f} mm\n"
            f"3. LINAK: {linak_out_3:.2f} mm\n"
            f"Cubemars Winkel: {p_des:.2f}°\n"
            f"Cubemars Geschwindigkeit: {v_des:.3f}°/s\n"
        )

    if len(ROLL_DATA) > 100:
        ROLL_DATA.pop(0); PITCH_DATA.pop(0); YAW_DATA.pop(0)
    ROLL_DATA.append(np.rad2deg(roll))
    PITCH_DATA.append(np.rad2deg(pitch))
    YAW_DATA.append(np.rad2deg(yaw))

def update_plot(i):
    ax.clear()
    ax.plot(ROLL_DATA,  label="Roll",  color="r")
    ax.plot(PITCH_DATA, label="Pitch", color="g")
    ax.plot(YAW_DATA,   label="Yaw",   color="b")
    ax.set_ylim([-360, 360])
    ax.set_title("IMU Orientation")
    ax.set_xlabel("Time")
    ax.set_ylabel("Angle (°)")
    ax.legend()

def update_gui_vr(roll, pitch, yaw, lin1, lin2, lin3, p_des, v_des):
    """VR-Label aktualisieren (nur VR, Handy-UI bleibt unberührt)."""
    if imu_text_vr:
        imu_text_vr.set(
            f"Aktuelle IMU-Werte:\n"
            f"Roll: {np.rad2deg(roll):.2f}°\n"
            f"Pitch: {np.rad2deg(pitch):.2f}°\n"
            f"Yaw: {np.rad2deg(yaw):.2f}°\n"
            f"\n"
            f"Stellwerte:\n"
            f"1. LINAK: {lin1:.2f} mm\n"
            f"2. LINAK: {lin2:.2f} mm\n"
            f"3. LINAK: {lin3:.2f} mm\n"
            f"Cubemars Winkel: {p_des:.2f}°\n"
            f"Cubemars Geschwindigkeit: {v_des:.3f}°/s\n"
        )

def update_plot_vr(i=None):
    """VR-Plot updaten (eigene Datenpuffer)."""
    if ax_vr is None:
        return
    ax_vr.clear()
    ax_vr.plot(ROLL_DATA_VR,  label="Roll")
    ax_vr.plot(PITCH_DATA_VR, label="Pitch")
    ax_vr.plot(YAW_DATA_VR,   label="Yaw")
    ax_vr.set_ylim([-360, 360])
    ax_vr.set_title("IMU Orientation (VR)")
    ax_vr.set_xlabel("Time")
    ax_vr.set_ylabel("Angle (°)")
    ax_vr.legend()

def update_port():
    global PORT
    try:
        new_port = int(port_entry.get())
        PORT = new_port
        if log_output:
            log_output.insert(tk.END, f"🔄 Port auf {PORT} geändert.\n")
            log_output.see(tk.END)
    except ValueError:
        if log_output:
            log_output.insert(tk.END, "⚠️ Ungültiger Port. Bitte eine Zahl eingeben.\n")
            log_output.see(tk.END)

def update_angle_limit():
    global ANGLE_LIMIT_DEG, ANGLE_LIMIT
    try:
        # Videoplayback aktiv? -> Änderungen am Winkellimit sind gesperrt
        if is_unity_playing():
            if log_output:
                log_output.insert(tk.END, "⛔ Winkellimit kann während der Videowiedergabe nicht geändert werden.\n")
                log_output.see(tk.END)
            # Eingabefeld auf aktuellen Wert zurücksetzen
            if angle_limit_entry:
                angle_limit_entry.delete(0, tk.END)
                angle_limit_entry.insert(0, str(ANGLE_LIMIT_DEG))
            return

        # neuen Wert übernehmen
        new_limit = float(angle_limit_entry.get())
        ANGLE_LIMIT_DEG = new_limit
        ANGLE_LIMIT = math.radians(ANGLE_LIMIT_DEG)  # sofort für VR-/Handy-Pfad wirksam

        if log_output:
            log_output.insert(tk.END, f"🔄 Winkellimit auf {ANGLE_LIMIT_DEG:.1f}° geändert (wirksam für VR & Handy).\n")
            log_output.see(tk.END)

    except ValueError:
        if log_output:
            log_output.insert(tk.END, "⚠️ Ungültiges Winkellimit. Bitte eine Zahl eingeben.\n")
            log_output.see(tk.END)

def clear_log():
    # löscht nur das aktive Modus-Log
    if log_output:
        log_output.clear_active()

def close_application():
    if messagebox.askokcancel("Programm beenden", "Möchten Sie das Programm wirklich beenden?"):
        stop_server()
        root.quit()
        root.destroy()

def connect_to_arduino():
    global arduino, USE_ARDUINO, CONNECTION_TYPE, ARDUINO_CONNECTION, ARDUINO_ERROR
    CONNECTION_TYPE = connection_type_var.get()
    try:
        if CONNECTION_TYPE == "serial":
            try:
                arduino = serial.Serial(serial_port_var.get(), int(baud_rate_var.get()))
                print("✅ Verbindung zum Arduino über Serial erfolgreich!")
                if log_output: log_output.insert(tk.END, "✅ Verbindung zum Arduino über Serial erfolgreich!\n")
                USE_ARDUINO = True; ARDUINO_CONNECTION = True; ARDUINO_ERROR = False
            except:
                print("⚠️ Keine Verbindung zum Arduino über Serial!")
                if log_output: log_output.insert(tk.END, "⚠️ Keine Verbindung zum Arduino über Serial! Stelle sicher, dass es angeschlossen ist.\n")
                USE_ARDUINO = False; ARDUINO_CONNECTION = False; ARDUINO_ERROR = True
        elif CONNECTION_TYPE == "ethernet":
            try:
                arduino = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                arduino.settimeout(5)
                arduino.connect((ip_arduino_var.get(), int(port_arduino_var.get())))
                print("✅ Verbindung zum Arduino über Ethernet erfolgreich!")
                if log_output: log_output.insert(tk.END, "✅ Verbindung zum Arduino über Ethernet erfolgreich!\n")
                USE_ARDUINO = True; ARDUINO_CONNECTION = True; ARDUINO_ERROR = False
            except socket.timeout:
                print("⚠️ Ethernet: Zeitlimit überschritten!")
                if log_output: log_output.insert(tk.END, "⚠️ Verbindung zum Arduino über Ethernet fehlgeschlagen: Zeitlimit überschritten!\n")
                USE_ARDUINO = False; ARDUINO_CONNECTION = False; ARDUINO_ERROR = True
            except:
                print("⚠️ Keine Verbindung zum Arduino über Ethernet!")
                if log_output: log_output.insert(tk.END, "⚠️ Keine Verbindung zum Arduino über Ethernet! Stelle sicher, dass es angeschlossen ist.\n")
                USE_ARDUINO = False; ARDUINO_CONNECTION = False; ARDUINO_ERROR = True
        else:
            print("⚠️ Ungültiger Verbindungstyp.")
            if log_output: log_output.insert(tk.END, "⚠️ Ungültiger Verbindungstyp zum Arduino. Bitte 'serial' oder 'ethernet' verwenden.\n")
            USE_ARDUINO = False; ARDUINO_CONNECTION = False; ARDUINO_ERROR = True
        if log_output: log_output.see(tk.END)
    except Exception as e:
        handle_error(e)

def update_connection_settings():
    try:
        global SERIAL_PORT, BAUD_RATE, IP_ARDUINO, PORT_ARDUINO, ARDUINO_CONNECTION
        ARDUINO_CONNECTION = False
        if connection_type_var.get() == "serial":
            SERIAL_PORT = serial_port_var.get()
            BAUD_RATE = int(baud_rate_var.get())
            if log_output:
                log_output.insert(tk.END, f"🔄 Serial-Port auf {SERIAL_PORT} und Baud-Rate auf {BAUD_RATE} geändert.\n")
                log_output.insert(tk.END, "⚠️ Verbindung neu herstellen: 'Mit Arduino verbinden' klicken!\n")
                log_output.see(tk.END)
        elif connection_type_var.get() == "ethernet":
            IP_ARDUINO = ip_arduino_var.get()
            PORT_ARDUINO = int(port_arduino_var.get())
            if log_output:
                log_output.insert(tk.END, f"🔄 IP auf {IP_ARDUINO} und Port auf {PORT_ARDUINO} geändert.\n")
                log_output.insert(tk.END, "⚠️ Verbindung neu herstellen: 'Mit Arduino verbinden' klicken!\n")
                log_output.see(tk.END)
    except Exception as e:
        handle_error(e)

def handle_error(exception):
    error_message = f"Fehler: {str(exception)}"
    error_details = traceback.format_exc()
    if log_output:
        log_output.insert(tk.END, f"⚠️ {error_message}\n{error_details}\n")
        log_output.see(tk.END)
    messagebox.showerror("Fehler", f"{error_message}\n\nDetails:\n{error_details}")

def _clamp_bipolar_rad(x_rad: float, limit_deg: float) -> float:
    """Begrenzt Winkel x (rad) auf ±limit_deg in rad."""
    try:
        lim = math.radians(max(0.0, float(limit_deg)))
    except Exception:
        lim = 0.0
    return float(np.clip(x_rad, -lim, lim))

def list_imu_files():
    try:
        file_listbox.delete(0, tk.END)
        if not os.path.isdir(IMU_DATA_FOLDER):
            return
        for fname in sorted(os.listdir(IMU_DATA_FOLDER)):
            fpath = os.path.join(IMU_DATA_FOLDER, fname)
            if os.path.isfile(fpath) and fname.lower().endswith(".imu.npz"):
                file_listbox.insert(tk.END, fname)
    except Exception as e:
        handle_error(e)

def choose_imu_folder():
    global IMU_DATA_FOLDER
    try:
        folder = filedialog.askdirectory(initialdir=IMU_DATA_FOLDER or os.getcwd(), title="Ordner mit IMU-Daten wählen")
        if folder:
            IMU_DATA_FOLDER = folder
            imu_folder_label.config(text=IMU_DATA_FOLDER)
            list_imu_files()
            if log_output:
                log_output.insert(tk.END, f"🔄 IMU-Ordner geändert: {IMU_DATA_FOLDER}\n")
                log_output.see(tk.END)
    except Exception as e:
        handle_error(e)

def load_raw_imu_bin(path: Path) -> np.ndarray:
    # ESP32: float32 little-endian, 6er-Gruppen: AccelX,Y,Z, GyroX,Y,Z (deg/s)
    data = np.fromfile(path, dtype='<f4')
    if data.size % 6 != 0:
        raise RuntimeError(f"BIN-Länge nicht durch 6 teilbar ({data.size}).")
    return data.reshape((-1, 6)).astype(np.float32, copy=False)

def load_raw_imu_csv(path: Path) -> np.ndarray:
    # Erwartet 6 Spalten in Reihenfolge wie oben; Kopf erlaubt
    try:
        arr = np.loadtxt(path, delimiter=',', dtype=np.float32, skiprows=1)
    except Exception:
        arr = np.loadtxt(path, delimiter=',', dtype=np.float32)
    if arr.ndim == 1:
        arr = arr.reshape(1, -1)
    if arr.shape[1] != 6:
        raise RuntimeError(f"CSV hat {arr.shape[1]} Spalten, erwartet 6.")
    return arr

def crop_by_time(raw6: np.ndarray, rate_hz: float, start_s: float, end_s: float) -> Tuple[np.ndarray, np.ndarray]:
    n = raw6.shape[0]
    t = np.arange(n, dtype=np.float32) / float(rate_hz)
    start_s = max(0.0, float(start_s))
    end_s = float(end_s) if end_s > 0 else t[-1]
    if end_s <= start_s:
        raise RuntimeError("end_s muss > start_s sein.")
    i0 = int(np.floor(start_s * rate_hz))
    i1 = int(np.ceil(end_s * rate_hz))
    i0 = np.clip(i0, 0, n)
    i1 = np.clip(i1, 0, n)
    if i1 <= i0:
        raise RuntimeError("Ausschnitt leer.")
    return raw6[i0:i1], t[i0:i1] - t[i0]  # Zeit ab 0

def compute_pry(raw6: np.ndarray, t: np.ndarray, alpha: float = 0.98, init_yaw_deg: float = 0.0) -> np.ndarray:
    """
    Complementary Filter:
    - Gyro in deg/s, dt in s → Integration in deg
    - Accel → Roll/Pitch aus Gravitation (keine Yaw-Stütze ohne Magnetometer)
    """
    ax, ay, az = raw6[:,0], raw6[:,1], raw6[:,2]
    gx, gy, gz = raw6[:,3], raw6[:,4], raw6[:,5]  # deg/s

    # dt
    dt = np.diff(t, prepend=t[0])
    dt[0] = dt[1] if dt.size > 1 else 1e-3

    # Accel-Estimate (Rad → Deg)
    eps = 1e-6
    roll_acc  = np.degrees(np.arctan2(ay, np.sign(az)*np.maximum(np.abs(az), eps)))
    pitch_acc = np.degrees(np.arctan2(-ax, np.sqrt(ay*ay + az*az) + eps))

    # Integrationsspeicher
    roll  = np.zeros_like(ax, dtype=np.float32)
    pitch = np.zeros_like(ax, dtype=np.float32)
    yaw   = np.zeros_like(ax, dtype=np.float32)
    yaw[0] = float(init_yaw_deg)

    # Initialisierung: ersten Messpunkt an Accel anlehnen
    roll[0]  = roll_acc[0]
    pitch[0] = pitch_acc[0]

    for i in range(1, len(ax)):
        # Pure Gyro-Integration (deg)
        roll_gyro  = roll[i-1]  + gx[i] * dt[i]
        pitch_gyro = pitch[i-1] + gy[i] * dt[i]
        yaw[i]     = yaw[i-1]   + gz[i] * dt[i]  # driftet ohne Magnetometer

        # Complementary: Gyro hochpass / Accel tiefpass
        roll[i]  = alpha*roll_gyro  + (1.0-alpha)*roll_acc[i]
        pitch[i] = alpha*pitch_gyro + (1.0-alpha)*pitch_acc[i]

    return np.stack([roll, pitch, yaw], axis=1).astype(np.float32)

def build_imu_npz(raw6: np.ndarray, t: np.ndarray, pry: np.ndarray, name: str,
                  rate_hz: float, start_s: float, end_s: float, out_path: Path):
    n = raw6.shape[0]
    sample_id = np.arange(n, dtype=np.float32)
    data = np.concatenate([
        sample_id.reshape(-1,1),
        t.reshape(-1,1).astype(np.float32),
        raw6.astype(np.float32),
        pry.astype(np.float32)
    ], axis=1).astype(np.float32, copy=False)  # (N, 11)

    meta = {
        "rate_hz": float(rate_hz),
        "start_s": float(start_s),
        "end_s": float(end_s),
        "name": str(name),
        "created_iso": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "source": "ESP32_BIN|CSV"
    }
    out_path = out_path.with_suffix("")  # falls Nutzer .npz vergisst
    if not out_path.name.endswith(".imu.npz"):
        out_path = out_path.parent / (out_path.name + ".imu.npz")

    np.savez_compressed(out_path, data=data, meta=np.array(json.dumps(meta), dtype=str))
    return out_path

def run_editor_pipeline(input_path: Path, rate_hz: float, start_s: float, end_s: float,
                        clip_name: str, save_folder: Path, init_yaw_deg: float = 0.0):
    # 1) Laden
    if input_path.suffix.lower() == ".bin":
        raw6 = load_raw_imu_bin(input_path)
    elif input_path.suffix.lower() == ".csv":
        raw6 = load_raw_imu_csv(input_path)
    else:
        raise RuntimeError("Nur BIN oder CSV als Rohformat unterstützt.")

    # 2) Zuschneiden
    raw6_c, t = crop_by_time(raw6, rate_hz, start_s, end_s)

    # 3) PRY
    pry = compute_pry(raw6_c, t, alpha=0.98, init_yaw_deg=init_yaw_deg)

    # 4) Speichern
    out_path = save_folder / clip_name
    final_path = build_imu_npz(raw6_c, t, pry, clip_name, rate_hz, start_s, end_s, out_path)
    return final_path

# ===== VR-Cache-Player (global – unabhängig vom Handy-Server) =====
_vr_tick_ms = 16  # ~60 Hz GUI-Tick; Abtastung der Daten richtet sich nach 't'
_vr_play_started_at = None  # monotonic() bei Start des Videos
_vr_warn_arduino_once = False
_vr_cache_info = {"N": 0, "t_last": 0.0}  # Meta fürs schnelle Bounds-Checking

def _vr_cache_player_tick():
    """
    Wird alle _vr_tick_ms ms aufgerufen. Wenn Unity spielt und ein geladener Cache existiert,
    wird anhand der verstrichenen Zeit die passende Sample-Zeile gezogen und an
    calculate_actuator_positions(...) weitergegeben (inkl. GUI-Update).
    """
    global _vr_play_started_at, _vr_warn_arduino_once
    global TIMESTAMP

    try:        
        playing = is_unity_playing()
        if not playing:
            # Zurücksetzen, damit später wieder sauber neu gestattet wird
            _vr_play_started_at = None
            _vr_warn_arduino_once = False
            return  # nichts zu tun

        data = get_latest_ready_data_for_current_selection()
        if data is None or data.ndim != 2 or data.shape[1] != 11:
            # Kein/ungültiger Cache → nichts senden
            return

        # t-Spalte (s), RPY-Spalten (deg)
        t_arr = data[:, 1].astype(np.float32, copy=False)
        pry   = data[:, 8:11].astype(np.float32, copy=False)  # [roll, pitch, yaw] in deg
        N = t_arr.shape[0]
        if N == 0:
            return

        # Playback-Startzeit initialisieren
        if _vr_play_started_at is None:
            _vr_play_started_at = time.monotonic()
            _vr_cache_info["N"] = int(N)
            _vr_cache_info["t_last"] = float(t_arr[-1]) if N > 0 else 0.0

        # Vergangene Zeit seit Start
        dt_play = time.monotonic() - _vr_play_started_at
        # Ziel-Zeit = dt_play (sekunden), clamp bis Cache-Ende
        t_now = min(dt_play, _vr_cache_info["t_last"])

        # Index via Suche (t_arr ist monoton steigend ab 0)
        idx = int(np.searchsorted(t_arr, t_now, side="right") - 1)
        idx = int(np.clip(idx, 0, N - 1))

        # RPY (deg) → (rad)
        r_deg, p_deg, y_deg = pry[idx]
        roll_raw  = np.deg2rad(r_deg)
        pitch_raw = np.deg2rad(p_deg)
        yaw       = np.deg2rad(y_deg)

        # Auf ±angle_limit_deg begrenzen (beidseitig)
        roll  = _clamp_bipolar_rad(roll_raw,  ANGLE_LIMIT_DEG)
        pitch = _clamp_bipolar_rad(pitch_raw, ANGLE_LIMIT_DEG)

        # virtueller Zeitstempel für Dynamik/Vel. (ms seit Start – oder real ms jetzt)
        # 'virtuell': Start auf "jetzt", + t_now*1000
        TIMESTAMP = int(time.time() * 1000)  # epoch-ms
        # Alternativ: konsistente virtuelle Achse:
        # TIMESTAMP = _vr_start_epoch_ms + int(t_now * 1000)

        # Arduino-Status einmalig warnen (nur beim ersten aktiven Tick)
        if not _vr_warn_arduino_once and not ARDUINO_CONNECTION:
            log_output.insert_vr("end", "⚠️ Unity spielt, aber keine Arduino-Verbindung – Ansteuerung wird übersprungen.\n")
            log_output.see("end")
            _vr_warn_arduino_once = True

        # 1) Motor-/Arduino-Berechnung wiederverwenden, aber GUI-Ausgabe unterdrücken
        orig_imu_text = globals().get("imu_text")
        try:
            globals()["imu_text"] = None  # verhindert, dass update_gui() die Handy-UI beschreibt
            lin1, lin2, lin3, p_des_int, v_des_int = calculate_actuator_positions(roll, pitch, yaw)
        finally:
            globals()["imu_text"] = orig_imu_text

        # 2) VR-UI aktualisieren (eigene Label & Plotdaten)
        if lin1 is not None:
            # p_des_int, v_des_int sind int; wenn du Gradwerte fürs Label willst,
            # kannst du p_des/v_des aus calculate_actuator_positions zurückgeben.
            p_des = np.rad2deg(P_ALT[0]) if "P_ALT" in globals() and P_ALT is not None else 0.0
            v_des = v_des_int if isinstance(v_des_int, (int,float)) else 0.0
            update_gui_vr(roll, pitch, yaw, lin1, lin2, lin3, p_des, v_des)

        # VR-Plot-Puffer füllen (deg)
        ROLL_DATA_VR.append(np.rad2deg(roll))
        PITCH_DATA_VR.append(np.rad2deg(pitch))
        YAW_DATA_VR.append(np.rad2deg(yaw))
        # optional: Länge begrenzen
        maxlen = 500
        if len(ROLL_DATA_VR) > maxlen:
            del ROLL_DATA_VR[:-maxlen]
            del PITCH_DATA_VR[:-maxlen]
            del YAW_DATA_VR[:-maxlen]

        # Ende erreicht? – Bei Loop-Video kann Unity erneut /unity/state setzen → wir laufen bis t_last und halten dann an.
        # (Kein Autoloop hier; Loopen steuert Unity via Videoplayer)
    except Exception as e:
        handle_error(e)

def start_vr_cache_player():
    """Startet einen wiederkehrenden Tk-After-Timer (einmal aufrufen nach App-Start)."""
    def _tick():
        _vr_cache_player_tick()
        root.after(_vr_tick_ms, _tick)
    root.after(_vr_tick_ms, _tick)

# --------------------------- GUI-Logging & IMU-Ordner ---------------------------

def _gui_log(msg: str):
    # Alles aus der REST-API (Unity/VR) gehört ins VR-Log.
    log_output.insert_vr("end", msg + "\n")

def _get_imu_folder() -> str | None:
    global IMU_DATA_FOLDER
    return IMU_DATA_FOLDER

def _set_unity_selection(basename: str):
    global unity_selected_label_var
    try:
        # hole dir den Tk root: das Label gehört ja zum gleichen Tk
        root.after(0, lambda: unity_selected_label_var.set(basename))
    except Exception:
        if unity_selected_label_var is not None:
            unity_selected_label_var.set(basename)

# --------------------------- Multipage-Gerüst ---------------------------

class MainMenuPage(tk.Frame):
    def __init__(self, master, go_to):
        super().__init__(master)
        self.configure(padx=40, pady=40)
        tk.Label(self, text="Surfboard-Simulator", font=("Arial", 28, "bold")).pack(pady=20)
        tk.Label(self, text="Hauptmenü", font=("Arial", 18)).pack(pady=5)

        btns = [
            ("Editor",      lambda: go_to("editor")),
            ("Konfiguration", lambda: go_to("config")),
            ("VR-Modus",    lambda: go_to("vr")),
            ("Handy-Modus", lambda: go_to("handy")),
            ("Beenden",    close_application)
        ]
        for text, cmd in btns:
            tk.Button(self, text=text, width=35, height=2, command=cmd).pack(pady=10)

        tk.Label(self, text="© Sommersemester 2025 – Forschung & Lehre", font=("Arial", 10)).pack(side="bottom", pady=10)

class PlaceholderPage(tk.Frame):
    def __init__(self, master, title, go_home):
        super().__init__(master)
        self.configure(padx=20, pady=20)
        tk.Label(self, text=title, font=("Arial", 22, "bold")).pack(pady=10)
        tk.Label(self, text="Diese Ansicht ist noch leer.",
                 font=("Arial", 12)).pack(pady=10)
        ttk.Separator(self, orient="horizontal").pack(fill="x", pady=10)
        tk.Button(self, text="Zurück zum Hauptmenü", command=go_home).pack(pady=10)

# --------------------------- Editor Seite ---------------------------
log_output_editor = None

def _editor_log(msg: str):
    """Nur in den Editor-Log schreiben."""
    global log_output_editor
    if log_output_editor is not None:
        try:
            log_output_editor.after(
                0, lambda: (log_output_editor.insert("end", msg + "\n"),
                            log_output_editor.see("end"))
            )
        except Exception:
            print(msg)
    else:
        print(msg)

class EditorPage(tk.Frame):
    def __init__(self, parent, go_home, **kwargs):
        super().__init__(parent, **kwargs)
        self.go_home = go_home

        # State
        self.input_path: Path | None = None
        self.save_folder: Path | None = None
        self.rate_var  = tk.DoubleVar(value=1000.0)
        self.start_var = tk.DoubleVar(value=0.0)
        self.end_var   = tk.DoubleVar(value=0.0)   # 0 = bis Ende
        self.name_var  = tk.StringVar(value="MyClip")

        # --- Vorschau-Steuerung ---
        self.preview_count_var = tk.IntVar(value=100)   # Dropdown: 10 / 100 / 1000
        self.preview_offset_idx = 0                    # Startindex in der Vorschau (Reset = 0)
        self.preview_clip_range = None                   # None oder (i0, i1) in Roh-Samples
        self.preview_downsample_enabled = False          # Toggle-Zustand (Aus = False)
        self.target_rate_var = tk.DoubleVar(value=60.0)  # Zielfrequenz/FPS für Vorschau & ggf. Export

        # --- Konvertierungs-Vorschau State ---
        self.conv_visible = False              # wird True nach erstem "Konvertieren"
        self.conv_cache = None                 # hält letztes Ergebnis für "Speichern"
        # Struktur conv_cache:
        # { "raw6": np.ndarray(N,6), "t": np.ndarray(N,), "pry": np.ndarray(N,3),
        #   "rate_eff": float, "start_s": float, "end_s": float, "name": str }

        # === Header (wie bei VR/Handy): Titel links, Zurück-Button rechts ===
        header = tk.Frame(self)
        header.pack(fill="x", padx=10, pady=(10,6))
        tk.Label(header, text="Editor", font=("Arial", 16, "bold")).pack(side="left")
        tk.Button(header, text="Zurück zum Hauptmenü", command=self.go_home).pack(side="right")

        # === Hauptbereich: 2 Spalten ===
        body = tk.Frame(self)
        body.pack(fill="both", expand=True, padx=10, pady=10)
        body.columnconfigure(0, weight=1, uniform="cols")
        body.columnconfigure(1, weight=1, uniform="cols")

        # ---------- Linke Spalte ----------
        left = tk.Frame(body)
        left.grid(row=0, column=0, sticky="nsew", padx=(0,8))

        # Rohdatei wählen
        tk.Label(left, text="Rohdatei (BIN/CSV) wählen", font=("Arial", 10, "bold")).pack(anchor="w")
        tk.Button(left, text="Datei wählen…", command=self._pick_input).pack(anchor="w", pady=(2,6))
        self.input_label = tk.Label(left, text="(keine Datei gewählt)", wraplength=420, justify="left")
        self.input_label.pack(anchor="w", pady=(0,8))

        ttk.Separator(left, orient="horizontal").pack(fill="x", pady=6)

        # Editor-Parameter
        tk.Label(left, text="Parameter", font=("Arial", 10, "bold")).pack(anchor="w", pady=(0,4))
        form = tk.Frame(left)
        form.pack(anchor="w")
        tk.Label(form, text="Sampling Rate [Hz]", width=18, anchor="w").grid(row=0, column=0, sticky="w")
        tk.Entry(form, textvariable=self.rate_var, width=10).grid(row=0, column=1, sticky="w", padx=(6,0))
        tk.Label(form, text="Start [s]", width=18, anchor="w").grid(row=1, column=0, sticky="w", pady=(4,0))
        tk.Entry(form, textvariable=self.start_var, width=10).grid(row=1, column=1, sticky="w", padx=(6,0), pady=(4,0))
        tk.Label(form, text="Ende [s] (0 = Ende)", width=18, anchor="w").grid(row=2, column=0, sticky="w", pady=(4,0))
        tk.Entry(form, textvariable=self.end_var, width=10).grid(row=2, column=1, sticky="w", padx=(6,0), pady=(4,0))
        tk.Label(form, text="Name", width=18, anchor="w").grid(row=3, column=0, sticky="w", pady=(4,0))
        tk.Entry(form, textvariable=self.name_var, width=28).grid(row=3, column=1, sticky="w", padx=(6,0), pady=(4,0))
        tk.Label(form, text="Zielfrequenz [Hz]", width=18, anchor="w").grid(row=4, column=0, sticky="w", pady=(4,0))
        tk.Entry(form, textvariable=self.target_rate_var, width=10).grid(row=4, column=1, sticky="w", padx=(6,0), pady=(4,0))
        btns = tk.Frame(left)
        btns.pack(anchor="w", pady=(6,0))
        tk.Button(btns, text="Vorschau zuschneiden", command=self._preview_clip).pack(side="left", padx=(0,6))       
        tk.Button(btns, text="Vorschau zurücksetzen", command=self._preview_reset).pack(side="left")
        # Toggle-Button „Vorschau: auf Zielfrequenz“
        self.btn_ds = tk.Button(btns, text="Vorschau auf Zielfrequenz (Aus)", command=self._toggle_preview_downsample)
        self.btn_ds.pack(side="left", padx=(6,0))

        # Default-Farben merken & initialen Stil setzen
        self._btn_ds_default_bg = self.btn_ds.cget("bg")
        self._btn_ds_default_fg = self.btn_ds.cget("fg")
        self._apply_ds_button_style()

        ttk.Separator(left, orient="horizontal").pack(fill="x", pady=6)

        # Zielordner & Speichern
        tk.Label(left, text="Ziel", font=("Arial", 10, "bold")).pack(anchor="w")
        tk.Button(left, text="Zielordner wählen…", command=self._pick_save_folder).pack(anchor="w", pady=(2,6))
        self.output_label = tk.Label(left, text="(kein Zielordner gewählt)", wraplength=420, justify="left")
        self.output_label.pack(anchor="w", pady=(0,8))
        btn_save_row = tk.Frame(left)
        btn_save_row.pack(anchor="w")
        tk.Button(btn_save_row, text="Konvertieren", command=self._run_convert_only).pack(side="left", padx=(0,6))
        tk.Button(btn_save_row, text="Speichern", command=self._save_converted).pack(side="left")
        ttk.Separator(left, orient="horizontal").pack(fill="x", pady=6)

        # Editor-Log (nur für Editor) – Zeilenindex beachten: jetzt row=3 und row=4
        tk.Label(left, text="Editor-Log", font=("Arial", 10, "bold")).pack(anchor="w", pady=(0,4))
        log_frame = tk.Frame(left)
        log_frame.pack(fill="both", expand=True)
        txt = tk.Text(log_frame, height=10)
        txt.pack(side="left", fill="both", expand=True)
        scr = ttk.Scrollbar(log_frame, orient="vertical", command=txt.yview)
        scr.pack(side="right", fill="y")
        txt.configure(yscrollcommand=scr.set)

        global log_output_editor
        log_output_editor = txt

        # ---------- Rechte Spalte ----------
        right = tk.Frame(body)
        right.grid(row=0, column=1, sticky="nsew", padx=(8,0))
        right.rowconfigure(1, weight=1)  # Tabelle wächst
        right.rowconfigure(3, weight=1)  # Log wächst
        right.columnconfigure(0, weight=1)

        # Dateivorschau (Tabelle)
        top_preview = tk.Frame(right)
        top_preview.grid(row=0, column=0, sticky="ew")
        tk.Label(top_preview, text="Vorschau", font=("Arial", 10, "bold")).pack(anchor="w")

        tk.Label(top_preview, text=" Zeilen: ").pack(side="right")
        opt = ttk.OptionMenu(top_preview, self.preview_count_var, self.preview_count_var.get(), 10, 100, 1000, command=lambda *_: self._refresh_preview())
        opt.pack(side="right")

        preview_frame = tk.Frame(right)
        preview_frame.grid(row=1, column=0, sticky="nsew", pady=(2,4))
        cols = ("#", "AccelX","AccelY","AccelZ","GyroX","GyroY","GyroZ")
        self.preview = ttk.Treeview(preview_frame, columns=cols, show="headings", height=12)
        for c in cols:
            self.preview.heading(c, text=c)
            w = 56 if c == "#" else 80
            self.preview.column(c, width=w, anchor="e")
        yscroll = ttk.Scrollbar(preview_frame, orient="vertical", command=self.preview.yview)
        self.preview.configure(yscroll=yscroll.set)
        self.preview.pack(side="left", fill="both", expand=True)
        yscroll.pack(side="right", fill="y")

        # Einheiten unter der Vorschau
        units_lbl = tk.Label(right, text="Einheiten:  Accel [m/s²]   Gyro [deg/s]", anchor="w", justify="left")
        units_lbl.grid(row=2, column=0, sticky="w", pady=(0,6))

        # Konvertierungs-Vorschau (Tabelle, anfangs versteckt)
        self.conv_container = tk.Frame(right)
        tk.Label(self.conv_container, text="Konvertierung (Roll/Pitch/Yaw)", font=("Arial", 10, "bold")).grid(row=0, column=0, sticky="w")

        conv_frame = tk.Frame(self.conv_container)
        conv_frame.grid(row=1, column=0, sticky="nsew", pady=(2,4))
        conv_cols = ("#", "Roll", "Pitch", "Yaw")
        self.conv_tree = ttk.Treeview(conv_frame, columns=conv_cols, show="headings", height=10)
        for c in conv_cols:
            self.conv_tree.heading(c, text=c)
            w = 56 if c == "#" else 80
            self.conv_tree.column(c, width=w, anchor="e")
        conv_scroll = ttk.Scrollbar(conv_frame, orient="vertical", command=self.conv_tree.yview)
        self.conv_tree.configure(yscroll=conv_scroll.set)
        self.conv_tree.pack(side="left", fill="both", expand=True)
        conv_scroll.pack(side="right", fill="y")

        # Einheiten unter der Konvertierungs-Tabelle
        self.conv_units = tk.Label(self.conv_container, text="Einheiten:  Roll/Pitch/Yaw [deg]", anchor="w", justify="left")
        self.conv_units.grid(row=2, column=0, sticky="w", pady=(0,6))

        # Start: verstecken
        self.conv_container.grid_remove()     

    # ----- Callbacks -----
    def _pick_input(self):
        p = filedialog.askopenfilename(
            title="Rohdatei wählen",
            filetypes=[("Rohdaten","*.bin;*.csv"), ("BIN","*.bin"), ("CSV","*.csv"), ("Alle","*.*")]
        )
        if not p:
            return
        path = Path(p)
        self.input_path = path
        self.input_label.config(text=str(path))
        self.preview_offset_idx = 0
        self._refresh_preview()
        _editor_log(f"📥 Eingabe: {path}")

    def _pick_save_folder(self):
        d = filedialog.askdirectory(title="Zielordner wählen")
        if not d:
            return
        self.save_folder = Path(d)
        self.output_label.config(text=str(self.save_folder))
        _editor_log(f"📁 Zielordner: {self.save_folder}")

    def _run_convert_only(self):
        """Lädt Rohdaten, schneidet/optional resampled und berechnet PRY – zeigt Konvertierungs-Tabelle und cached fürs Speichern."""
        try:
            if not self.input_path:
                raise RuntimeError("Keine Eingabedatei gewählt.")
            rate = float(self.rate_var.get())
            start = float(self.start_var.get())
            end   = float(self.end_var.get())
            name  = self.name_var.get().strip()
            if not name:
                raise RuntimeError("Name darf nicht leer sein.")

            # 1) Roh laden
            raw6 = self._load_raw6(self.input_path)

            # 2) Clip nach time
            raw6_c, t = crop_by_time(raw6, rate, start, end)

            # 3) Optional: auf Zielfrequenz (wie im Export) – unabhängig vom Toggle:
            target = float(self.target_rate_var.get())
            rate_eff = rate
            if target > 0 and target < rate:
                raw6_c = self._resample_linear_uniform(raw6_c, rate, target)
                n = raw6_c.shape[0]
                t = np.arange(n, dtype=np.float32) / float(target)
                rate_eff = target
                _editor_log(f"🔻 Konvertierung: {rate:.1f} Hz → {target:.1f} Hz")

            # 4) PRY berechnen
            pry = compute_pry(raw6_c, t, alpha=0.98, init_yaw_deg=0.0)

            # 5) Cache & UI zeigen
            self.conv_cache = {
                "raw6": raw6_c, "t": t, "pry": pry,
                "rate_eff": rate_eff, "start_s": start, "end_s": end, "name": name
            }
            self.conv_visible = True
            self.conv_container.grid()         # sichtbar machen
            self.preview_offset_idx = 0        # ab Anfang anzeigen
            self._refresh_preview()            # füllt auch Konv.-Tabelle synchron
            _editor_log("✅ Konvertierung abgeschlossen (Vorschau aktualisiert).")
        except Exception as e:
            _editor_log(f"❌ Konvertierung fehlgeschlagen: {e}")
    
    def _save_converted(self):
        """Speichert das zuletzt konvertierte Ergebnis als .imu.npz (Pfad aus linkem Bereich)."""
        try:
            if not self.conv_cache:
                raise RuntimeError("Noch nichts konvertiert. Bitte zuerst 'Konvertieren' klicken.")
            if not self.save_folder:
                raise RuntimeError("Kein Zielordner gewählt.")

            cc = self.conv_cache
            # Achtung: PRY/Zeit/Rate stammen aus Konvertierung (inkl. evtl. Downsampling für Export)
            out = build_imu_npz(
                raw6=cc["raw6"], t=cc["t"], pry=cc["pry"],
                name=cc["name"], rate_hz=cc["rate_eff"],
                start_s=cc["start_s"], end_s=cc["end_s"],
                out_path=(self.save_folder / cc["name"])
            )
            _editor_log(f"💾 Gespeichert: {out}")
        except Exception as e:
            _editor_log(f"❌ Speichern fehlgeschlagen: {e}")    

    # ----- Helpers -----
    def _load_raw6(self, path: Path) -> np.ndarray:
        ext = path.suffix.lower()
        if ext == ".bin":
            return load_raw_imu_bin(path)
        elif ext == ".csv":
            return load_raw_imu_csv(path)
        else:
            raise RuntimeError("Nur BIN/CSV als Rohformat unterstützt.")

    def _fill_preview(self, rows):
        for i in self.preview.get_children():
            self.preview.delete(i)
        for row in rows:
             # Safety: auf 7 Spalten (# + 6 Werte) bringen
            row = row[:7] if len(row) >= 7 else tuple(list(row)+[""]*(7-len(row)))
            self.preview.insert("", "end", values=row)
    
    def _refresh_preview(self):
        """Erzeugt die Vorschau nach aktuellem Zustand:
        - Quelle: komplette Rohdaten
        - optional Clip (i0..i1)
        - optional Downsample auf target_rate
        - zeigt ab preview_offset_idx die ersten N Zeilen (Dropdown) an.
        """
        if not self.input_path:
            self._fill_preview([])
            return
        try:
            rate = float(self.rate_var.get())
            target = float(self.target_rate_var.get())
            Nshow = int(self.preview_count_var.get())

            # 1) Roh laden
            arr = self._load_raw6(self.input_path)

            # 2) Clip anwenden (auf Roh-Samples)
            if self.preview_clip_range is not None:
                i0, i1 = self.preview_clip_range
                i0 = int(np.clip(i0, 0, arr.shape[0]))
                i1 = int(np.clip(i1, i0, arr.shape[0]))
                arr = arr[i0:i1]

            # 3) Downsample, wenn Toggle aktiv
            if self.preview_downsample_enabled and target > 0 and target < rate:
                arr = self._resample_linear_uniform(arr, rate, target)

            # 4) Anzeigen (Offset + Anzahl)
            i0 = int(np.clip(self.preview_offset_idx, 0, max(0, arr.shape[0]-1)))
            sub = arr[i0:i0+Nshow]
            rows = []
            for k, r in enumerate(sub, start=i0):
                rows.append((f"{k:d}",) + tuple(f"{v: .3f}" for v in r.tolist()[:6]))
            self._fill_preview(rows)

            rate_eff = target if (self.preview_downsample_enabled and target > 0 and target < rate) else rate
            self._refresh_conv_preview(arr_for_preview=arr, rate_eff=rate_eff)
        except Exception as e:
            self._fill_preview([])
            _editor_log(f"❌ Vorschau fehlgeschlagen: {e}")

    def _preview_clip(self):
        """Vorschau auf Bereich [Start..Ende] (Roh-Samples) begrenzen; Downsample-Toggle wirkt danach darauf."""
        if not self.input_path:
            return
        try:
            rate = float(self.rate_var.get())
            start = float(self.start_var.get())
            end   = float(self.end_var.get())

            arr = self._load_raw6(self.input_path)
            n = arr.shape[0]
            if end <= 0:
                end = (n-1) / max(rate, 1e-6)

            i0 = int(np.floor(start * rate))
            i1 = int(np.ceil(end * rate))
            i0 = int(np.clip(i0, 0, n))
            i1 = int(np.clip(i1, i0, n))
            if i1 <= i0:
                raise RuntimeError("Clip-Bereich leer.")

            self.preview_clip_range = (i0, i1)
            self.preview_offset_idx = 0  # innerhalb des gecllippten/evtl. resampleten Bereichs von vorne zeigen
            self._refresh_preview()
            _editor_log(f"✂️ Clip-Vorschau: Samples {i0}..{i1-1} (~{(i1-i0)/max(rate,1e-6):.3f}s)")
        except Exception as e:
            _editor_log(f"❌ Clip fehlgeschlagen: {e}")

    def _preview_reset(self):
        """Clip zurücksetzen, Vorschau ab 0 (Rohdaten)."""
        self.preview_clip_range = None
        self.preview_offset_idx = 0
        self._refresh_preview()
        _editor_log("🔄 Vorschau zurückgesetzt (Clip aus, ab 0).")

    def _resample_linear_uniform(self, arr6: np.ndarray, rate_hz: float, target_hz: float) -> np.ndarray:
        """
        Resample auf gleichmäßigem Raster mit target_hz via linearer Interpolation.
        arr6: (..., 6) = [ax, ay, az, gx, gy, gz]
        Gibt ein (M, 6)-Array zurück.
        """
        rate_hz = float(rate_hz)
        target_hz = float(target_hz)
        if target_hz <= 0 or target_hz >= rate_hz:
            # Kein Downsampling nötig (oder upsampling ungewünscht) -> original zurück
            return arr6.copy()

        n = arr6.shape[0]
        if n == 0:
            return arr6

        t_old = np.arange(n, dtype=np.float32) / rate_hz
        t_end = t_old[-1]
        if t_end <= 0:
            return arr6.copy()

        # Ziel-Zeitachse
        dt_new = 1.0 / target_hz
        m = int(np.floor(t_end / dt_new)) + 1
        t_new = (np.arange(m, dtype=np.float32) * dt_new).clip(0.0, t_end)

        out = np.empty((t_new.size, arr6.shape[1]), dtype=np.float32)
        # Spaltenweise lineare Interpolation
        for j in range(arr6.shape[1]):
            out[:, j] = np.interp(t_new, t_old, arr6[:, j]).astype(np.float32)
        return out

    def _preview_to_target_rate(self):
        """Vorschau auf Zielfrequenz bringen (Interpolation) – Eingabefelder bleiben unberührt."""
        if not self.input_path:
            return
        try:
            rate = float(self.rate_var.get())
            target = float(self.target_rate_var.get())
            if target <= 0:
                raise RuntimeError("Zielfrequenz muss > 0 sein.")
            raw6 = self._load_raw6(self.input_path)
            ds = self._resample_linear_uniform(raw6, rate, target)
            # Vorschaufenster füllt die ersten N Zeilen (Offset zurück auf 0)
            self.preview_offset_idx = 0
            n = int(self.preview_count_var.get())
            sub = ds[:n]
            rows = []
            for k, r in enumerate(sub):
                rows.append((f"{k:d}",) + tuple(f"{v: .3f}" for v in r.tolist()[:6]))
            self._fill_preview(rows)
            _editor_log(f"🔻 Vorschau resampled: {rate:.1f} Hz → {target:.1f} Hz (Anzeige: {len(sub)} Zeilen)")
        except Exception as e:
            _editor_log(f"❌ Vorschau-Resampling fehlgeschlagen: {e}")
    
    def _apply_ds_button_style(self):
        """Färbt den Toggle-Button (An = dunkelgrau/weiß, Aus = Standard)."""
        if self.preview_downsample_enabled:
            try:
                self.btn_ds.configure(bg="#555555", fg="white")
            except Exception:
                pass
            self.btn_ds.configure(text="Vorschau auf Zielfrequenz (An)")
        else:
            try:
                self.btn_ds.configure(bg=self._btn_ds_default_bg, fg=self._btn_ds_default_fg)
            except Exception:
                pass
            self.btn_ds.configure(text="Vorschau auf Zielfrequenz (Aus)")

    def _toggle_preview_downsample(self):
        self.preview_downsample_enabled = not self.preview_downsample_enabled
        self._apply_ds_button_style()
        self.preview_offset_idx = 0     # neu berechnen → von vorne anzeigen
        self._refresh_preview()
    
    def _fill_conv_preview(self, rows):
        """Füllt die Konvertierungs-Tabelle (Zeilennr, Roll, Pitch, Yaw)."""
        for i in self.conv_tree.get_children():
            self.conv_tree.delete(i)
        for row in rows:
            # Safety auf 4 Spalten (#,R,P,Y)
            row = row[:4] if len(row) >= 4 else tuple(list(row)+[""]*(4-len(row)))
            self.conv_tree.insert("", "end", values=row)

    def _refresh_conv_preview(self, arr_for_preview: np.ndarray, rate_eff: float):
        """
        Baut die PRY-Anzeige passend zur aktuellen Preview (Clip/DS/Offset/Count).
        - arr_for_preview: aktuelles (M,6) Array nach Clip & optional DS (wie in _refresh_preview berechnet)
        - rate_eff: Hz des arr_for_preview
        """
        if not self.conv_visible:
            return

        try:
            Nshow = int(self.preview_count_var.get())
            i0 = int(np.clip(self.preview_offset_idx, 0, max(0, arr_for_preview.shape[0]-1)))
            sub6 = arr_for_preview[i0:i0+Nshow]

            # Lokale Zeitachse ab 0 für diesen Ausschnitt (wie in der Anzeige)
            t_local = np.arange(sub6.shape[0], dtype=np.float32) / max(rate_eff, 1e-6)

            # PRY berechnen (deg)
            pry = compute_pry(sub6, t_local, alpha=0.98, init_yaw_deg=0.0)
            rows = []
            for k, rpy in enumerate(pry, start=i0):
                # rpy sind bereits in Grad
                rows.append((f"{k:d}", f"{rpy[0]: .3f}", f"{rpy[1]: .3f}", f"{rpy[2]: .3f}"))
            self._fill_conv_preview(rows)
        except Exception as e:
            self._fill_conv_preview([])
            _editor_log(f"❌ Konvertierungs-Vorschau fehlgeschlagen: {e}")

# --------------------------- Konfigurationsseite ---------------------------
class ConfigPage(tk.Frame):
    """
    Links: aktuelle Werte + Eingabefelder für neue Werte + Speichern.
    Rechts: Bild aus /images (per Pillow, optional; sonst Tkinter PhotoImage).
    """
    def __init__(self, master, go_home):
        super().__init__(master)
        self.go_home = go_home
        self.configure(padx=10, pady=10)

        # Header
        header = tk.Frame(self)
        header.pack(fill="x")
        tk.Label(header, text="Konfiguration", font=("Arial", 18, "bold")).pack(side="left")
        tk.Button(header, text="Zurück zum Hauptmenü", command=self.go_home).pack(side="right")

        body = tk.Frame(self)
        body.pack(fill="both", expand=True, pady=10)
        body.columnconfigure(0, weight=1, uniform="cols")
        body.columnconfigure(1, weight=1, uniform="cols")
        body.rowconfigure(0, weight=1)

        # --- Linke Spalte: Formular
        left = tk.Frame(body, borderwidth=2, relief="groove", padx=10, pady=10)
        left.grid(row=0, column=0, sticky="nsew", padx=(0,8))

        # Werte laden
        self.cfg = load_config()

        # Tk-Variablen
        self.var_MpMa  = tk.DoubleVar(value=self.cfg.get("MpMa",  DEFAULT_CONFIG["MpMa"]))
        self.var_MaA   = tk.DoubleVar(value=self.cfg.get("MaA",   DEFAULT_CONFIG["MaA"]))
        self.var_MpP   = tk.DoubleVar(value=self.cfg.get("MpP",   DEFAULT_CONFIG["MpP"]))
        self.var_Linit = tk.DoubleVar(value=self.cfg.get("L_init",DEFAULT_CONFIG["L_init"]))
        self.var_img   = tk.StringVar(value=self.cfg.get("image_file", DEFAULT_CONFIG["image_file"]))

        # Formular: Zeilenweise Alt-/Neu-Wert
        def _row(parent, r, label, cur_val, var):
            tk.Label(parent, text=label, font=("Arial", 11, "bold")).grid(row=r, column=0, sticky="w", pady=4)
            cur = tk.Label(parent, text=f"Aktuell: {cur_val:.3f} mm")
            cur.grid(row=r, column=1, sticky="w")
            ent = tk.Entry(parent, textvariable=var, width=12)
            ent.grid(row=r, column=2, sticky="w", padx=(6,0))

        form = tk.Frame(left)
        form.grid(row=0, column=0, sticky="nw")

        _row(form, 0, "MpMa (Höhe Montagepunkt)", self.var_MpMa.get(), self.var_MpMa)
        _row(form, 1, "MaA (Radius Adapterplatte)", self.var_MaA.get(), self.var_MaA)
        _row(form, 2, "MpP (Radius Podestbasis)", self.var_MpP.get(), self.var_MpP)
        _row(form, 3, "L_init (Aktuatorlänge)", self.var_Linit.get(), self.var_Linit)

        # Bildpfad (optional änderbar)
        tk.Label(form, text="Bilddatei (optional)", font=("Arial", 11, "bold")).grid(row=4, column=0, sticky="w", pady=(12,4))
        tk.Entry(form, textvariable=self.var_img, width=32).grid(row=4, column=1, columnspan=2, sticky="w")

        # Speichern-Button
        def _save():
            try:
                # Werte sammeln
                new_cfg = {
                    "MpMa":   float(self.var_MpMa.get()),
                    "MaA":    float(self.var_MaA.get()),
                    "MpP":    float(self.var_MpP.get()),
                    "L_init": float(self.var_Linit.get()),
                    "image_file": (self.var_img.get().strip() or DEFAULT_CONFIG["image_file"])
                }

                # Sicherheitsabfrage
                proceed = messagebox.askokcancel(
                    "Werte überschreiben?",
                    "Die Konfigurationswerte werden dauerhaft gespeichert.\n"
                    "Fortfahren?"
                )
                if not proceed:
                    return

                # Persistieren
                save_config(new_cfg)

                # Hinweis
                messagebox.showinfo(
                    "Gespeichert", 
                    "Konfiguration in simulator.json gespeichert, aber noch nicht global übernommen.\n"
                    "Hierfür muss das Programm neu gestartet werden."
                )

                # Anzeigen „Aktuell“-Werte aktualisieren (nur Anzeige)
                self.cfg = new_cfg
                for child in form.grid_slaves():
                    child.destroy()
                _row(form, 0, "MpMa (Höhe Montagepunkt)", self.cfg["MpMa"], self.var_MpMa)
                _row(form, 1, "MaA (Radius Adapterplatte)", self.cfg["MaA"], self.var_MaA)
                _row(form, 2, "MpP (Radius Podestbasis)", self.cfg["MpP"], self.var_MpP)
                _row(form, 3, "L_init (Aktuatorlänge)", self.cfg["L_init"], self.var_Linit)
                tk.Label(form, text="Bilddatei (optional)", font=("Arial", 11, "bold")).grid(row=4, column=0, sticky="w", pady=(12,4))
                tk.Entry(form, textvariable=self.var_img, width=32).grid(row=4, column=1, columnspan=2, sticky="w")

                self._load_image()

            except Exception as e:
                handle_error(e)

        tk.Button(left, text="Speichern", command=_save).grid(row=1, column=0, sticky="w", pady=(12,0))

        # --- Rechte Spalte: Bild
        right = tk.Frame(body, borderwidth=2, relief="groove", padx=10, pady=10)
        right.grid(row=0, column=1, sticky="nsew", padx=(8,0))
        right.rowconfigure(1, weight=1)
        right.columnconfigure(0, weight=1)

        tk.Label(right, text="Geometrie", font=("Arial", 14, "bold")).grid(row=0, column=0, sticky="w")
        self.img_label = tk.Label(right)
        self.img_label.grid(row=1, column=0, sticky="nsew", pady=(6,0))

        self._pil_img = None  # Referenzen halten
        self._tk_img = None

        self._load_image()

    def _load_image(self):
        """Versucht Pillow (JPEG/PNG), sonst Tkinter PhotoImage (PNG/GIF)."""
        path = self.var_img.get()
        if not path:
            self.img_label.config(text="(Kein Bild konfiguriert)")
            self._tk_img = None; self._pil_img = None
            return

        try:
            p = Path(path)
            if not p.exists():
                # versuche relativ zu Skript
                p = Path(__file__).parent / path
            img = Image.open(p).convert("RGB")
            # max Breite/Höhe sinnvoll begrenzen
            max_w, max_h = 700, 600
            img.thumbnail((max_w, max_h))
            self._pil_img = img
            self._tk_img = ImageTk.PhotoImage(self._pil_img)
            self.img_label.config(image=self._tk_img, text="")
        except Exception:
            # Fallback: Tkinter PhotoImage (unterstützt meist PNG/GIF)
            try:
                p = path
                if not os.path.exists(p):
                    p = os.path.join(os.path.dirname(__file__), path)
                self._tk_img = tk.PhotoImage(file=p)
                self.img_label.config(image=self._tk_img, text="")
            except Exception as e2:
                self.img_label.config(text=f"(Bild konnte nicht geladen werden:\n{e2})")
                self._tk_img = None; self._pil_img = None


# --------------------------- VR-Modus Seite ---------------------------
log_output_vr = None
imu_text_vr = None
status_led_canvas = None
port_entry = None
angle_limit_entry = None
connection_type_var = None
serial_port_var = None
baud_rate_var = None
ip_arduino_var = None
port_arduino_var = None
fig_vr = None
ax_vr = None
ani_vr = None
ROLL_DATA_VR, PITCH_DATA_VR, YAW_DATA_VR = [], [], []
unity_selected_label_var = None

class VRModePage(tk.Frame):
    def __init__(self, master, go_home):
        super().__init__(master)
        self.configure(padx=5, pady=5)
        global connection_type_var, serial_port_var, baud_rate_var, ip_arduino_var, port_arduino_var
        global log_output, imu_text_vr, status_led_canvas, port_entry, angle_limit_entry
        global fig_vr, ax_vr, ani_vr
        global IMU_DATA_FOLDER, file_listbox, imu_folder_label
        global unity_selected_label_var

        if "IMU_DATA_FOLDER" not in globals():
            IMU_DATA_FOLDER = os.getcwd() 

        # Titel + Home
        header = tk.Frame(self)
        header.grid(row=0, column=0, columnspan=3, sticky="ew", padx=5, pady=5)
        
        title_lbl = tk.Label(header, text="VR-Modus", font=("Arial", 18, "bold"))
        title_lbl.pack(side="left", pady=5)

        home_btn = tk.Button(header, text="Zurück zum Hauptmenü", command=go_home)
        home_btn.pack(side="right", padx=5, pady=5)

        # Layout (3 Spalten)
        self.columnconfigure(0, weight=1)
        self.columnconfigure(1, weight=1)
        self.columnconfigure(2, weight=2)
        self.grid_rowconfigure(1, weight=1)

        control_frame_1 = tk.Frame(self, borderwidth=2, relief="groove")
        control_frame_1.grid(row=1, column=0, sticky="nsew", padx=5, pady=5)

        control_frame_2 = tk.Frame(self, borderwidth=2, relief="groove")
        control_frame_2.grid(row=1, column=1, sticky="nsew", padx=5, pady=5)

        display_frame = tk.Frame(self, borderwidth=2, relief="groove")
        display_frame.grid(row=1, column=2, sticky="nsew", padx=5, pady=5)

        # --- Variablen
        connection_type_var = tk.StringVar(value="ethernet")
        serial_port_var = tk.StringVar(value=SERIAL_PORT)
        baud_rate_var = tk.StringVar(value=str(BAUD_RATE))
        ip_arduino_var = tk.StringVar(value=IP_ARDUINO)
        port_arduino_var = tk.StringVar(value=str(PORT_ARDUINO))

        # --- control_frame_1 (IMU-Daten & Arduino)
        tk.Label(control_frame_1, text="IMU-Daten", font=("Arial", 16)).pack(pady=5)
        imu_folder_label = tk.Label(control_frame_1, text=IMU_DATA_FOLDER, font=("Arial", 10), wraplength=220, justify="left")
        imu_folder_label.pack(pady=2)
        tk.Button(control_frame_1, text="Ordner wählen", command=choose_imu_folder).pack(pady=2)

        listbox_frame = tk.Frame(control_frame_1)
        listbox_frame.pack(fill="both", expand=False, pady=4)
        file_listbox = tk.Listbox(listbox_frame, height=8, width=35, activestyle="none")
        file_listbox.pack(side="left", fill="both", expand=True)
        file_scroll = tk.Scrollbar(listbox_frame, orient="vertical", command=file_listbox.yview)
        file_scroll.pack(side="right", fill="y")
        file_listbox.config(yscrollcommand=file_scroll.set)

        list_imu_files()

        self.unity_sel_var = tk.StringVar(value="(Noch keine Auswahl von Unity)")
        tk.Label(control_frame_1, text="Ausgewählt (Unity):", font=("Arial", 10, "bold")).pack(pady=(6,0))
        self.unity_sel_label = tk.Label(control_frame_1, textvariable=self.unity_sel_var, font=("Arial", 10), wraplength=220, justify="left")
        self.unity_sel_label.pack(pady=(0,6))
        unity_selected_label_var = self.unity_sel_var

        ttk.Separator(control_frame_1, orient="horizontal").pack(fill="x", pady=5)
        tk.Label(control_frame_1, text="Arduino-Verbindung", font=("Arial", 16)).pack(pady=5)
        tk.Label(control_frame_1, text="Verbindungstyp mit dem Arduino (default: ethernet):").pack(pady=2)
        tk.OptionMenu(control_frame_1, connection_type_var, "ethernet", "serial").pack(pady=2)

        serial_frame = tk.Frame(control_frame_1)
        tk.Label(serial_frame, text="Serial Port des Arduinos:").pack(pady=2)
        tk.Entry(serial_frame, textvariable=serial_port_var).pack(pady=2)
        tk.Label(serial_frame, text="Baud Rate des Arduinos:").pack(pady=2)
        tk.Entry(serial_frame, textvariable=baud_rate_var).pack(pady=2)
        serial_frame.pack(pady=2)

        ethernet_frame = tk.Frame(control_frame_1)
        tk.Label(ethernet_frame, text="IP-Adresse des Arduinos:").pack(pady=2)
        tk.Entry(ethernet_frame, textvariable=ip_arduino_var).pack(pady=2)
        tk.Label(ethernet_frame, text="Port des Arduinos:").pack(pady=2)
        tk.Entry(ethernet_frame, textvariable=port_arduino_var).pack(pady=2)
        ethernet_frame.pack(pady=2)

        tk.Button(control_frame_1, text="Verbindungseinstellungen aktualisieren", command=update_connection_settings).pack(pady=2)
        ttk.Separator(control_frame_1, orient="horizontal").pack(fill="x", pady=5)

        tk.Button(control_frame_1, text="Mit Arduino verbinden", command=connect_to_arduino).pack(pady=2)

        tk.Label(control_frame_1, text="Arduino-Verbindungsstatus:").pack(pady=2)
        tk.Label(control_frame_1, text="Grün: Verbunden, Gelb: Noch keine Verbindung, Rot: Fehler").pack(pady=2)
        status_led = tk.Canvas(control_frame_1, width=30, height=30, bg="yellow")
        status_led.pack(pady=2)
        # als global für Status-Update:
        status_led_canvas = status_led

        # --- control_frame_2 (Steuerung)
        tk.Label(control_frame_2, text="Steuerung des Surfboard-Simulators", font=("Arial", 16)).pack(pady=5)
        tk.Label(control_frame_2, text="Grundposition: LINAKs auf 0 mm, Cubemars auf 0°.\nAuf Grundposition nur bei verbundenem Arduino und gestopptem Spiel!").pack(pady=2)
        tk.Button(control_frame_2, text="Grundposition anfahren", command=drive_to_zero).pack(pady=2)

        ttk.Separator(control_frame_2, orient="horizontal").pack(fill="x", pady=5)
        tk.Label(control_frame_2, text="Winkellimit der Kippung (°):").pack(pady=2)
        angle_limit_entry = tk.Entry(control_frame_2)
        angle_limit_entry.insert(0, str(ANGLE_LIMIT_DEG))
        angle_limit_entry.pack(pady=2)
        tk.Button(control_frame_2, text="Winkellimit aktualisieren", command=update_angle_limit).pack(pady=2)

        ttk.Separator(control_frame_2, orient="horizontal").pack(fill="x", pady=5)
        tk.Button(control_frame_2, text="Reset", command=self._vr_reset).pack(pady=2)
        tk.Button(control_frame_2, text="Log leeren", command=clear_log).pack(pady=2)
        tk.Button(control_frame_2, text="Beenden", bg="red", fg="white", command=close_application).pack(pady=2)

        ttk.Separator(control_frame_2, orient="horizontal").pack(fill="x", pady=5)

        # IMU Text
        imu_text_var = tk.StringVar()
        imu_text_var.set(
            f"Aktuelle IMU-Werte:\n"
            f"Roll: {0.0:.2f}°\n"
            f"Pitch: {0.0:.2f}°\n"
            f"Yaw: {0.0:.2f}°\n\n"
            f"Stellwerte:\n"
            f"1. LINAK: {0.0:.2f} mm\n"
            f"2. LINAK: {0.0:.2f} mm\n"
            f"3. LINAK: {0.0:.2f} mm\n"
            f"Cubemars Winkel: {0.0:.2f}°\n"
            f"Cubemars Geschwindigkeit: {0.0:.3f}°/s\n"
        )
        tk.Label(control_frame_2, textvariable=imu_text_var, font=("Arial", 12)).pack(pady=2)

        # global verdrahten
        imu_text_vr = imu_text_var
        
        ttk.Separator(control_frame_2, orient="horizontal").pack(fill="x", pady=5)
        tk.Label(control_frame_2, text="VR-Player Surfboard-Simulator v1.0 ©", font=("Arial", 12)).pack(pady=2)
        tk.Label(control_frame_2, text="Bitte beachten Sie die Sicherheitsvorkehrungen.", font=("Arial", 10)).pack(pady=2)

        # --- display_frame (Log + Plot)
        tk.Label(display_frame, text="Log-Ausgabe", font=("Arial", 16)).pack(pady=5)
        log = scrolledtext.ScrolledText(display_frame, height=10)
        log.pack(fill=tk.BOTH, expand=True, pady=5)
        log.insert(tk.END, "⚠️ Noch keine Verbindung zum Arduino. Bitte verbinden Sie sich über den entsprechenden Button.\n")
        log.see(tk.END)

        # global verdrahten
        log_output.bind_vr(log)

        fig_local, ax_local = plt.subplots(figsize=(7, 4))
        canvas = FigureCanvasTkAgg(fig_local, master=display_frame)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True, pady=5)

        # global für update_plot
        fig = fig_local
        ax  = ax_local        
        fig_vr, ax_vr = fig, ax

        # Animation starten
        ani_vr = FuncAnimation(fig_local, update_plot_vr, interval=500)

    def _vr_reset(self):
        try:
            # 1) Unity-Playback prüfen
            from python_rest_api import is_unity_playing, clear_all_jobs
            if is_unity_playing():
                log_output.insert_vr("end", "⛔ Reset nicht möglich: Unity spielt gerade ab.\n")
                log_output.see("end")
                return

            # 2) Cache leeren
            clear_all_jobs()

            # 3) Auswahltext zurücksetzen
            global unity_selected_label_var
            if unity_selected_label_var is not None:
                # thread-sicher in den Tk-Thread
                try:
                    self.after(0, lambda: unity_selected_label_var.set("(Noch keine Auswahl von Unity)"))
                except Exception:
                    unity_selected_label_var.set("(Noch keine Auswahl von Unity)")

            # 4) Loggen
            log_output.insert_vr("end", "✅ Reset durchgeführt: Cache geleert, Anzeige zurückgesetzt.\n")
            log_output.see("end")

        except Exception as e:
            log_output.insert_vr("end", f"❌ Reset-Fehler: {e}\n")
            log_output.see("end")

# --------------------------- Handy-Modus Seite ---------------------------
log_output_handy = None
imu_text = None
status_led_canvas = None
port_entry = None
angle_limit_entry = None
connection_type_var = None
serial_port_var = None
baud_rate_var = None
ip_arduino_var = None
port_arduino_var = None
fig = None
ax = None
ani = None
ROLL_DATA, PITCH_DATA, YAW_DATA = [], [], []

class HandyModePage(tk.Frame):
    def __init__(self, master, go_home):
        super().__init__(master)
        self.configure(padx=5, pady=5)
        global connection_type_var, serial_port_var, baud_rate_var, ip_arduino_var, port_arduino_var
        global log_output, imu_text, status_led_canvas, port_entry, angle_limit_entry
        global fig, ax, ani

        # Titel + Home
        header = tk.Frame(self)
        header.grid(row=0, column=0, columnspan=3, sticky="ew", padx=5, pady=5)
        
        title_lbl = tk.Label(header, text="Handy-Modus", font=("Arial", 18, "bold"))
        title_lbl.pack(side="left", pady=5)

        home_btn = tk.Button(header, text="Zurück zum Hauptmenü", command=go_home)
        home_btn.pack(side="right", padx=5, pady=5)

        # Layout (3 Spalten)
        self.columnconfigure(0, weight=1)
        self.columnconfigure(1, weight=1)
        self.columnconfigure(2, weight=2)
        self.grid_rowconfigure(1, weight=1)

        control_frame_1 = tk.Frame(self, borderwidth=2, relief="groove")
        control_frame_1.grid(row=1, column=0, sticky="nsew", padx=5, pady=5)

        control_frame_2 = tk.Frame(self, borderwidth=2, relief="groove")
        control_frame_2.grid(row=1, column=1, sticky="nsew", padx=5, pady=5)

        display_frame = tk.Frame(self, borderwidth=2, relief="groove")
        display_frame.grid(row=1, column=2, sticky="nsew", padx=5, pady=5)

        # --- Variablen
        connection_type_var = tk.StringVar(value="ethernet")
        serial_port_var = tk.StringVar(value=SERIAL_PORT)
        baud_rate_var = tk.StringVar(value=str(BAUD_RATE))
        ip_arduino_var = tk.StringVar(value=IP_ARDUINO)
        port_arduino_var = tk.StringVar(value=str(PORT_ARDUINO))

        # --- control_frame_1 (Netzwerk)
        tk.Label(control_frame_1, text="Netzwerkverbindung", font=("Arial", 16)).pack(pady=5)
        tk.Label(control_frame_1, text=f"Server-IP: {get_local_ip()}", font=("Arial", 12)).pack(pady=1)
        ttk.Separator(control_frame_1, orient="horizontal").pack(fill="x", pady=5)

        tk.Label(control_frame_1, text="Server-Port:").pack(pady=2)
        port_entry = tk.Entry(control_frame_1)
        port_entry.insert(0, str(PORT))
        port_entry.pack(pady=2)
        tk.Button(control_frame_1, text="Port aktualisieren", command=update_port).pack(pady=2)

        ttk.Separator(control_frame_1, orient="horizontal").pack(fill="x", pady=5)        
        tk.Label(control_frame_1, text="Arduino-Verbindung", font=("Arial", 16)).pack(pady=5)
        tk.Label(control_frame_1, text="Verbindungstyp mit dem Arduino (default: ethernet):").pack(pady=2)
        tk.OptionMenu(control_frame_1, connection_type_var, "ethernet", "serial").pack(pady=2)

        serial_frame = tk.Frame(control_frame_1)
        tk.Label(serial_frame, text="Serial Port des Arduinos:").pack(pady=2)
        tk.Entry(serial_frame, textvariable=serial_port_var).pack(pady=2)
        tk.Label(serial_frame, text="Baud Rate des Arduinos:").pack(pady=2)
        tk.Entry(serial_frame, textvariable=baud_rate_var).pack(pady=2)
        serial_frame.pack(pady=2)

        ethernet_frame = tk.Frame(control_frame_1)
        tk.Label(ethernet_frame, text="IP-Adresse des Arduinos:").pack(pady=2)
        tk.Entry(ethernet_frame, textvariable=ip_arduino_var).pack(pady=2)
        tk.Label(ethernet_frame, text="Port des Arduinos:").pack(pady=2)
        tk.Entry(ethernet_frame, textvariable=port_arduino_var).pack(pady=2)
        ethernet_frame.pack(pady=2)

        tk.Button(control_frame_1, text="Verbindungseinstellungen aktualisieren", command=update_connection_settings).pack(pady=2)
        ttk.Separator(control_frame_1, orient="horizontal").pack(fill="x", pady=5)

        tk.Button(control_frame_1, text="Mit Arduino verbinden", command=connect_to_arduino).pack(pady=2)

        tk.Label(control_frame_1, text="Arduino-Verbindungsstatus:").pack(pady=2)
        tk.Label(control_frame_1, text="Grün: Verbunden, Gelb: Noch keine Verbindung, Rot: Fehler").pack(pady=2)
        status_led = tk.Canvas(control_frame_1, width=30, height=30, bg="yellow")
        status_led.pack(pady=2)
        # als global für Status-Update:
        status_led_canvas = status_led       

        # --- control_frame_2 (Steuerung)
        tk.Label(control_frame_2, text="Steuerung des Surfboard-Simulators", font=("Arial", 16)).pack(pady=5)
        tk.Label(control_frame_2, text="Grundposition: LINAKs auf 0 mm, Cubemars auf 0°.\nAuf Grundposition nur bei verbundenem Arduino und gestopptem Server!").pack(pady=2)
        tk.Button(control_frame_2, text="Grundposition anfahren", command=drive_to_zero).pack(pady=2)

        ttk.Separator(control_frame_2, orient="horizontal").pack(fill="x", pady=5)
        tk.Label(control_frame_2, text="Winkellimit der Kippung (°):").pack(pady=2)
        angle_limit_entry = tk.Entry(control_frame_2)
        angle_limit_entry.insert(0, str(ANGLE_LIMIT_DEG))
        angle_limit_entry.pack(pady=2)
        tk.Button(control_frame_2, text="Winkellimit aktualisieren", command=update_angle_limit).pack(pady=2)

        ttk.Separator(control_frame_2, orient="horizontal").pack(fill="x", pady=5)
        tk.Button(control_frame_2, text="Server starten", command=start_server).pack(pady=2)
        tk.Button(control_frame_2, text="Server stoppen", command=stop_server).pack(pady=2)
        tk.Button(control_frame_2, text="Log leeren", command=clear_log).pack(pady=2)
        tk.Button(control_frame_2, text="Beenden", bg="red", fg="white", command=close_application).pack(pady=2)

        ttk.Separator(control_frame_2, orient="horizontal").pack(fill="x", pady=5)

        # IMU Text
        imu_text_var = tk.StringVar()
        imu_text_var.set(
            f"Aktuelle IMU-Werte:\n"
            f"Roll: {0.0:.2f}°\n"
            f"Pitch: {0.0:.2f}°\n"
            f"Yaw: {0.0:.2f}°\n\n"
            f"Stellwerte:\n"
            f"1. LINAK: {0.0:.2f} mm\n"
            f"2. LINAK: {0.0:.2f} mm\n"
            f"3. LINAK: {0.0:.2f} mm\n"
            f"Cubemars Winkel: {0.0:.2f}°\n"
            f"Cubemars Geschwindigkeit: {0.0:.3f}°/s\n"
        )
        tk.Label(control_frame_2, textvariable=imu_text_var, font=("Arial", 12)).pack(pady=2)

        # global verdrahten
        imu_text = imu_text_var

        ttk.Separator(control_frame_2, orient="horizontal").pack(fill="x", pady=5)
        tk.Label(control_frame_2, text="IMU Server Surfboard-Simulator v1.0 ©", font=("Arial", 12)).pack(pady=2)
        tk.Label(control_frame_2, text="Bitte beachten Sie die Sicherheitsvorkehrungen.", font=("Arial", 10)).pack(pady=2)

        # --- display_frame (Log + Plot)
        tk.Label(display_frame, text="Log-Ausgabe", font=("Arial", 16)).pack(pady=5)
        log = scrolledtext.ScrolledText(display_frame, height=10)
        log.pack(fill=tk.BOTH, expand=True, pady=5)
        log.insert(tk.END, "⚠️ Noch keine Verbindung zum Arduino. Bitte verbinden Sie sich über den entsprechenden Button.\n")
        log.see(tk.END)

        # global verdrahten
        log_output.bind_handy(log)

        fig_local, ax_local = plt.subplots(figsize=(7, 4))
        canvas = FigureCanvasTkAgg(fig_local, master=display_frame)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True, pady=5)

        # global für update_plot
        fig = fig_local
        ax  = ax_local

        # Animation starten
        ani = FuncAnimation(fig_local, update_plot, interval=500)

# --------------------------- App-Hülle ---------------------------

class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Surfboard-Simulator – Zentrales Programm")
        self.geometry("1600x900")

        # Container für Seiten
        self.container = tk.Frame(self)
        self.container.pack(fill="both", expand=True)

        # Seiten-Registry
        self.pages = {}
        self.current_page = None

        # --- Navigation mit Sicherheitsabfrage, falls Server läuft ---
        def go_to(name: str):
            # Wenn wir gerade auf "handy" sind und wegwechseln wollen:
            if self.current_page == "handy" and name != "handy":
                # globalen Server-Status prüfen
                if SERVER_RUNNING:
                    proceed = messagebox.askokcancel(
                        "Server läuft",
                        "Der Server ist noch aktiv. Soll er gestoppt werden?"
                    )
                    if not proceed:
                        return  # Abbruch -> bleib auf Handy-Page
                    try:
                        stop_server()  # Server stoppen, bevor wir wechseln
                    except Exception as e:
                        handle_error(e)
                        return  # Falls Fehler, nicht wechseln

            # Seitenwechsel durchführen
            for _, frame in self.pages.items():
                frame.pack_forget()
            self.pages[name].pack(fill="both", expand=True)
            self.current_page = name

            # Aktives Log je nach Zielseite setzen
            if name == "vr":
                log_output.set_active("vr")
            elif name == "handy":
                log_output.set_active("handy")
            else:
                # Auf nicht-modalen Seiten nichts aktiv lassen
                log_output.set_active(None)

        def go_home():
            go_to("menu")

        # Seiten erzeugen
        self.pages["menu"]   = MainMenuPage(self.container, go_to)
        self.pages["editor"] = EditorPage(self.container, go_home)
        self.pages["config"] = ConfigPage(self.container, go_home)
        self.pages["vr"]     = VRModePage(self.container, go_home)
        self.pages["handy"]  = HandyModePage(self.container, go_home)

        # Menüleiste
        menubar = tk.Menu(self)
        navmenu = tk.Menu(menubar, tearoff=0)
        navmenu.add_command(label="Hauptmenü", command=go_home)
        navmenu.add_separator()
        navmenu.add_command(label="Editor", command=lambda: go_to("editor"))
        navmenu.add_command(label="Konfiguration", command=lambda: go_to("config"))
        navmenu.add_command(label="VR-Modus", command=lambda: go_to("vr"))
        navmenu.add_command(label="Handy-Modus", command=lambda: go_to("handy"))
        navmenu.add_separator()
        navmenu.add_command(label="Beenden", command=close_application)
        menubar.add_cascade(label="Navigation", menu=navmenu)
        self.config(menu=menubar)

        # Startseite
        go_to("menu")

        # Status-LED Ticker starten
        self.update_status_led()
    
    def update_status_led(self):
        try:
            global ARDUINO_CONNECTION, ARDUINO_ERROR
            if status_led_canvas:
                if not ARDUINO_ERROR:
                    if not ARDUINO_CONNECTION:
                        status_led_canvas.config(bg="yellow")
                    else:
                        if USE_ARDUINO and ping_arduino():
                            status_led_canvas.config(bg="green")
                        else:
                            status_led_canvas.config(bg="red")
                            ARDUINO_ERROR = True
            self.after(1000, self.update_status_led)
        except Exception as e:
            handle_error(e)

# --------------------------- Start ---------------------------
if __name__ == "__main__":
    # Konfig laden und in Globals anwenden
    _cfg = load_config()
    apply_config_to_globals(_cfg)
    root = App()
    try:
        set_hooks(
            log_func=_gui_log,
            get_folder_func=_get_imu_folder,
            set_unity_selection_func=_set_unity_selection
        )
        start_rest_api_in_thread()
        _gui_log("🌐 REST-API gestartet auf http://127.0.0.1:8765")
        start_vr_cache_player()
    except Exception as e:
        _gui_log(f"REST-API Startfehler: {e}")
    root.mainloop()
