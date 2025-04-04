import socket
import json
import threading
import tkinter as tk
from tkinter import scrolledtext
import tkinter.messagebox as messagebox
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import numpy as np
import serial
import math
from datetime import datetime, timezone
import subprocess
import requests
import traceback

# --------------------------- Globale Variablen ---------------------------
HOST = "0.0.0.0"
PORT = 12345
server_running = False
server_socket = None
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

# Name der IMU-Sensoren auf dem Handy (diese so bennennen wir in der HyperIMU-App)
accelerometer = "lsm6dso lsm6dso accelerometer"
gyroscope = "lsm6dso lsm6dso gyroscope"
orientation_sensor = "orientation sensor"

# Standard-Winkellimit (in Grad)
angle_limit_deg = 13
angle_limit = angle_limit_deg / 180.0 * math.pi

roll_data, pitch_data, yaw_data = [], [], []  # Daten für den Plot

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
P_MIN = P_MIN_DEG / 180.0 * math.pi
P_MAX = P_MAX_DEG / 180.0 * math.pi

# --------------------------- Timestamp-Konvertierung ---------------------------
def convert_timestamp(timestamp):
    """Konvertiert Unix-Timestamp in ein lesbares Datum und Uhrzeit."""
    # Falls der Timestamp in Millisekunden ist, in Sekunden umwandeln
    if len(str(timestamp)) > 10:
        timestamp = timestamp / 1000  # Millisekunden in Sekunden konvertieren

     # Konvertiere in UTC-Zeit mit Zeitzonen-Unterstützung
    dt = datetime.fromtimestamp(timestamp, tz=timezone.utc)
    
    return dt.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]  # Millisekunden anzeigen

# --------------------------- Komplementärfilter ---------------------------
def complementary_filter(acc_angle, gyro_rate, dt, alpha=0.98):
    """Komplementärfilter zur Stabilisierung der Orientierung"""
    return alpha * (acc_angle + gyro_rate * dt) + (1 - alpha) * acc_angle

# --------------------------- IMU-Datenverarbeitung ---------------------------
def process_imu_data(json_data):
    """Verarbeitet IMU-Daten und berechnet die Orientierung."""
    global TIMESTAMP
    try:
        imu_data = json.loads(json_data)

        # Sensorwerte extrahieren
        acceleration = imu_data.get(accelerometer, [0, 0, 0])
        gyro = imu_data.get(gyroscope, [0, 0, 0])
        orientation = imu_data.get(orientation_sensor, [0, 0, 0])

        TIMESTAMP = imu_data.get("Timestamp", "Keine Zeitangabe")
        log_output.insert(tk.END, f"Empfangene IMU-Daten um {convert_timestamp(TIMESTAMP)}: \n")
        log_output.insert(tk.END, f"Beschleunigung: {acceleration}\n")
        log_output.insert(tk.END, f"Gyroskop: {gyro}\n")
        log_output.insert(tk.END, f"Orientierung: {orientation}\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten

        # Reihenfolge an MATLAB anpassen: Roll, Pitch, Yaw
        roll = orientation[1]
        pitch = orientation[2]
        yaw = orientation[0]

        # Komplementärfilter anwenden
        dt = 0.1
        roll_filtered = complementary_filter(np.deg2rad(roll), gyro[0], dt)
        pitch_filtered = complementary_filter(np.deg2rad(pitch), gyro[1], dt)
        yaw_filtered = complementary_filter(np.deg2rad(yaw), gyro[2], dt, alpha=0.5)

        # Winkellimit anwenden (dynamisch über GUI einstellbar)
        angle_limit = np.deg2rad(angle_limit_deg)
        roll_filtered = np.clip(roll_filtered, -angle_limit, angle_limit)
        pitch_filtered = np.clip(pitch_filtered, -angle_limit, angle_limit)

        return roll_filtered, pitch_filtered, yaw_filtered

    except json.JSONDecodeError:
        print(f"❌ Fehler beim Dekodieren der JSON-Daten.")
        log_output.see(tk.END)  # Scrollt automatisch nach unten
        return None, None, None
    except Exception as e:
        handle_error(e)
        return None, None, None

# --------------------- Hilfsfunktionen für die Motorberechnung ---------------------
def float_to_uint(x, x_min, x_max, bits):
    """
    Wandelt einen float-Wert x, gegeben einen minimalen und maximalen Wert sowie eine Bitauflösung, in einen Ganzzahlwert um.
    """
    span = x_max - x_min
    if bits == 12:
        return int((x - x_min) * 4095.0 / span)
    elif bits == 16:
        return int((x - x_min) * 65535.0 / span)
    else:
        raise ValueError("Bitauflösung nicht unterstützt")

def matrix_mult_vector(M, v):
    """
    Multipliziert eine 3x3 Matrix M mit einem 3x1 Vektor v.
    """
    return [
        M[0][0]*v[0] + M[0][1]*v[1] + M[0][2]*v[2],
        M[1][0]*v[0] + M[1][1]*v[1] + M[1][2]*v[2],
        M[2][0]*v[0] + M[2][1]*v[1] + M[2][2]*v[2]
    ]

# ------------------ Berechnung der Motorpositionen ----------------------
def calculate_actuator_positions(roll, pitch, yaw):
    """
    Eingabe:
      roll, pitch, yaw - Eingangswinkel in Radiant.
    Ausgabe:
      Ein Dictionary mit den Stellwerten:
         - 'LINAK_1', 'LINAK_2', 'LINAK_3': Stellwerte (in den gleichen Einheiten wie im Arduino, bspw. 10*(Länge - L_init))
         - 'Cubemars': Umgerechneter Wert des yaw (als uint16) gemäß den Grenzen P_MIN und P_MAX.
    """
    global P_ALT, TIMESTAMP

    if roll is None or pitch is None or yaw is None:
        print("⚠️ Fehler bei der Berechnung der Motorpositionen: Keine gültigen Winkelwerte") 
        return None, None, None, None, None
    
    try:
        # Die Arduino-Variablen entsprechen:
        # roll -> angle_x, pitch -> angle_y, yaw -> angle_z
        angle_x = roll
        angle_y = pitch
        angle_z = yaw

        # Transformation der roll- und pitch-Winkel relativ zur yaw-Achse
        angle_x_trans = angle_x * math.cos(angle_z) - angle_y * math.sin(angle_z)
        angle_y_trans = angle_x * math.sin(angle_z) + angle_y * math.cos(angle_z)

        # Begrenze die transformierten Winkel, um mechanische Beschädigungen zu vermeiden
        angle_x_trans = max(min(angle_x_trans, angle_limit), -angle_limit)
        angle_y_trans = max(min(angle_y_trans, angle_limit), -angle_limit)

        # Rotationsmatrizen (entsprechend R_alpha und R_beta im Arduino)
        R_alpha = [
            [1, 0, 0],
            [0, math.cos(angle_x_trans), -math.sin(angle_x_trans)],
            [0, math.sin(angle_x_trans), math.cos(angle_x_trans)]
        ]
        R_beta = [
            [math.cos(angle_y_trans), 0, math.sin(angle_y_trans)],
            [0, 1, 0],
            [-math.sin(angle_y_trans), 0, math.cos(angle_y_trans)]
        ]

        # Basis-Vektoren der Adapterplatte (MaA1, MaA2, MaA3)
        MaA1 = [0, MaA, 0]
        MaA2 = [-0.5 * MaA * math.sqrt(3), -0.5 * MaA, 0]
        MaA3 = [0.5 * MaA * math.sqrt(3), -0.5 * MaA, 0]

        # Rotation: Zuerst um die y-Achse, dann um die x-Achse
        MaA1_y = matrix_mult_vector(R_beta, MaA1)
        MaA2_y = matrix_mult_vector(R_beta, MaA2)
        MaA3_y = matrix_mult_vector(R_beta, MaA3)

        MaA1_x = matrix_mult_vector(R_alpha, MaA1_y)
        MaA2_x = matrix_mult_vector(R_alpha, MaA2_y)
        MaA3_x = matrix_mult_vector(R_alpha, MaA3_y)

        # Hinzufügen des Höhenoffsets (MpMa)
        MaA1_O = [MaA1_x[0], MaA1_x[1], MaA1_x[2] + MpMa]
        MaA2_O = [MaA2_x[0], MaA2_x[1], MaA2_x[2] + MpMa]
        MaA3_O = [MaA3_x[0], MaA3_x[1], MaA3_x[2] + MpMa]

        # Berechnung der Verbindungsvektoren (entsprechend P1A1, P2A2, P3A3)
        P1A1 = [MaA1_O[0], MaA1_O[1] - MpP, MaA1_O[2]]
        P2A2 = [MaA2_O[0] + 0.5 * MpP * math.sqrt(3), MaA2_O[1] + 0.5 * MpP, MaA2_O[2]]
        P3A3 = [MaA3_O[0] - 0.5 * MpP * math.sqrt(3), MaA3_O[1] + 0.5 * MpP, MaA3_O[2]]

        # Bestimme die Längen der Verbindungsvektoren
        length1 = math.sqrt(P1A1[0]**2 + P1A1[1]**2 + P1A1[2]**2)
        length2 = math.sqrt(P2A2[0]**2 + P2A2[1]**2 + P2A2[2]**2)
        length3 = math.sqrt(P3A3[0]**2 + P3A3[1]**2 + P3A3[2]**2)

        # Berechnung der Stellwerte für die LINAK-Motoren
        # Die Umrechnung erfolgt hier analog zum Arduino: 10*(Länge - L_init)
        linak_out_1 = 10 * (length1 - L_init)
        linak_out_2 = 10 * (length2 - L_init)
        linak_out_3 = 10 * (length3 - L_init)

        # Begrenze die Stellwerte auf den zulässigen Bereich [0, 2500] mit 10 = 1 mm
        linak_out_1 = max(min(linak_out_1, 2500), 0)
        linak_out_2 = max(min(linak_out_2, 2500), 0)
        linak_out_3 = max(min(linak_out_3, 2500), 0)

        # Für den Cubemars-Aktor wird der yaw-Wert (angle_z) genutzt, begrenzt auf [P_MIN, P_MAX]
        p_des = angle_z
        p_des_int = float_to_uint(p_des, P_MIN, P_MAX, 16)

        # Geschwindigkeit des Cubemars-Aktors berechnen (Ableitung von p_des betrachtet im Einheitskreis,
        # um damit Wechsel von 0° zu 360° um umgekehrt verarbeiten zu können)
        if P_ALT[1] == 1740761935209: # Überspringen des ersten Wertes
            v_des = 0.0
        elif P_ALT[1] == TIMESTAMP:  # Falls zwei gleiche Zeitstempel auftreten, wird die Geschwindigkeit auf 0 gesetzt
                                    # Null-Division vermeiden
            v_des = 0.0
        else:
            v_des = (np.rad2deg(p_des) - np.rad2deg(P_ALT[0])) / ((TIMESTAMP - P_ALT[1]) / 1000)  # Winkeländerung in ° pro Sekunde        
            v_des = max(min(v_des, V_MAX), V_MIN)

        v_des_int = float_to_uint(v_des, V_MIN, V_MAX, 12)

        # Speichern des aktuellen Winkels und Timestamp für die nächste Iteration
        P_ALT[0] = p_des
        P_ALT[1] = TIMESTAMP
        
        # GUI aktualisieren
        update_gui(roll, pitch, yaw, linak_out_1, linak_out_2, linak_out_3, np.rad2deg(p_des), v_des)

        # Daten an Arduino senden
        if USE_ARDUINO:
            send_to_arduino([int(linak_out_1), int(linak_out_2), int(linak_out_3), int(p_des_int), int(v_des_int)])

        return linak_out_1, linak_out_2, linak_out_3, p_des_int, v_des_int
    except Exception as e:
        handle_error(e)
        return None, None, None, None, None

# --------------------------- Arduino Steuerung ---------------------------
def send_data_via_url(values):
    url = f"http://{IP_ARDUINO}/update?data=" + ",".join(map(str, values))
    try:
        response = requests.get(url, timeout=5)
        print("📡 Antwort vom Arduino:", response.text)
    except requests.RequestException as e:
        print("⚠️ Fehler beim Senden der Daten:", e)

def send_to_arduino(motors):
    """Sendet berechnete Motorstellungen an den Arduino"""
    if USE_ARDUINO:
        try:
            data_string = f"a,{motors[0]},{motors[1]},{motors[2]},{motors[3]},{motors[4]},z\n" # motors 0-2: LINAK, 3-4: Cubemars Winkel und Geschwindigkeit
            if CONNECTION_TYPE == "serial":
                arduino.write(data_string.encode())
            elif CONNECTION_TYPE == "ethernet":
                if URL_SEND:
                    send_data_via_url([0] + motors + [0]) # a und z immer null
                else:
                    arduino.sendall(data_string.encode())
            print(f"📡 Gesendet an Arduino: {data_string}")
            log_output.see(tk.END)  # Scrollt automatisch nach unten
        except Exception as e:
            print("⚠️ Fehler beim Senden der Daten an den Arduino")
            log_output.see(tk.END)
            handle_error(e)

# --------------------------- IP-Adresse ermitteln ---------------------------
def get_local_ip():
    """Ermittelt die IP-Adresse des Hosts."""
    return socket.gethostbyname(socket.gethostname())

# --------------------------- GUI-Funktionen ---------------------------
def drive_to_zero():
    if USE_ARDUINO and not server_running:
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
        if server_running:
            messagebox.showinfo("Warnung", "Server läuft. Bevor die Grundposition angefahren werden kann, muss der Server gestoppt werden.")
    log_output.see(tk.END)  # Scrollt automatisch nach unten

def ping_arduino():
    """Führt einen Ping-Test zum Arduino durch und gibt das Ergebnis zurück."""
    response = subprocess.run(
        ["ping", "-n", "1", IP_ARDUINO],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        creationflags=subprocess.CREATE_NO_WINDOW
    ) # hierdurch wird das Ping-Fenster unterdrückt
    print(f"🔗 Ping-Test zum Arduino: {response.returncode}")
    return response.returncode == 0

def start_server():
    """Startet den IMU-Server"""
    global server_socket, server_running, USE_ARDUINO, ARDUINO_ERROR, ARDUINO_CONNECTION
    try:
        if server_running:
            messagebox.showwarning(
                "Warnung",
                f"Der Server läuft bereits auf {get_local_ip()}:{PORT}."
            )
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
                    log_output.insert(tk.END, "⚠️ Ping-Test zum Arduino fehlgeschlagen. Fortfahren ohne Arduino-Verbindung.\n")
                    log_output.see(tk.END)  # Scrollt automatisch nach unten
            else:
                USE_ARDUINO = True
                ARDUINO_ERROR = False
                messagebox.showinfo("Info", "Ping-Test zum Arduino erfolgreich. Server wird gestartet.")

        server_running = True

        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.bind((HOST, PORT))
        server_socket.listen()

        log_output.insert(tk.END, f"✅ Server gestartet auf {get_local_ip()}:{PORT}\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten

        def listen_for_clients():
            """Akzeptiert mehrere Clients und verarbeitet ihre Daten."""
            while server_running:
                try:
                    client_socket, client_address = server_socket.accept()
                    log_output.insert(tk.END, f"✅ Verbunden mit {client_address}\n")
                    log_output.see(tk.END)  # Scrollt automatisch nach unten

                    thread = threading.Thread(target=handle_client, args=(client_socket,))
                    thread.start()

                except OSError:
                    break  # Falls der Server gestoppt wurde

        def handle_client(client_socket):
            """Verarbeitet die IMU-Daten eines Clients."""
            with client_socket:
                while server_running:
                    try:
                        json_data = client_socket.recv(1024).decode("utf-8")
                        if not json_data:
                            break

                        roll_filtered, pitch_filtered, yaw_filtered = process_imu_data(json_data)
                        calculate_actuator_positions(roll_filtered, pitch_filtered, yaw_filtered)

                        if USE_ARDUINO and ARDUINO_ERROR:
                            log_output.insert(tk.END, "⚠️ Fehler bei der Verbindung zum Arduino. Bitte erneut verbinden.\n")
                            log_output.see(tk.END)
                            ARDUINO_CONNECTION = False
                            break

                    except ConnectionResetError:
                        break  # Falls der Client abrupt trennt

            log_output.insert(tk.END, "🔌 Verbindung zum Client getrennt.\n")
            log_output.see(tk.END)  # Scrollt automatisch nach unten

        thread = threading.Thread(target=listen_for_clients, daemon=True)
        thread.start()
    except Exception as e:
        handle_error(e)

def stop_server():
    """Stoppt den Server"""
    global server_socket, server_running
    server_running = False
    if server_socket:
        server_socket.close()
        server_socket = None
    log_output.insert(tk.END, "🚫 Server gestoppt.\n")
    log_output.see(tk.END)  # Scrollt automatisch nach unten

def update_gui(roll, pitch, yaw, linak_out_1, linak_out_2, linak_out_3, p_des, v_des):
    """Aktualisiert das GUI-Textfeld mit den aktuellen Werten und den Plot"""
    global TIMESTAMP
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

    # Daten für den Plot aktualisieren
    if len(roll_data) > 100:
        roll_data.pop(0)
        pitch_data.pop(0)
        yaw_data.pop(0)

    roll_data.append(np.rad2deg(roll))
    pitch_data.append(np.rad2deg(pitch))
    yaw_data.append(np.rad2deg(yaw))

def update_plot(i):
    """Aktualisiert den Echtzeit-Plot"""
    ax.clear()
    ax.plot(roll_data, label="Roll", color="r")
    ax.plot(pitch_data, label="Pitch", color="g")
    ax.plot(yaw_data, label="Yaw", color="b")
    ax.set_ylim([-360, 360])
    ax.set_title("IMU Orientation")
    ax.set_xlabel("Time")
    ax.set_ylabel("Angle (°)")
    ax.legend()

def update_port():
    """Ändert den Port basierend auf der Nutzereingabe"""
    global PORT
    try:
        new_port = int(port_entry.get())
        PORT = new_port
        log_output.insert(tk.END, f"🔄 Port auf {PORT} geändert.\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten
    except ValueError:
        log_output.insert(tk.END, "⚠️ Ungültiger Port. Bitte eine Zahl eingeben.\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten
        
def update_angle_limit():
    """Aktualisiert das Winkellimit basierend auf der Nutzereingabe"""
    global angle_limit_deg
    try:
        new_limit = float(angle_limit_entry.get())
        angle_limit_deg = new_limit
        log_output.insert(tk.END, f"🔄 Winkellimit auf {angle_limit_deg}° geändert.\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten
    except ValueError:
        log_output.insert(tk.END, "⚠️ Ungültiges Winkellimit. Bitte eine Zahl eingeben.\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten

def clear_log():
    """Leert das Log-Fenster"""
    log_output.delete("1.0", tk.END)

def close_application():
    """Zeigt eine Bestätigungsabfrage an und beendet die Anwendung ordnungsgemäß."""
    if messagebox.askokcancel("Programm beenden", "Möchten Sie das Programm wirklich beenden?"):
        stop_server()  # Sicherstellen, dass der Server-Thread gestoppt wird
        root.quit()  # Beendet das Tkinter-Event-Loop
        root.destroy()  # Schließt das Fenster und entfernt es aus dem Task-Manager

def connect_to_arduino():
    """Verbindet zum Arduino basierend auf den GUI-Einstellungen"""
    global arduino, USE_ARDUINO, CONNECTION_TYPE, ARDUINO_CONNECTION, ARDUINO_ERROR
    CONNECTION_TYPE = connection_type_var.get()
    try:
        if CONNECTION_TYPE == "serial":
            try:
                arduino = serial.Serial(serial_port_var.get(), int(baud_rate_var.get()))
                print("✅ Verbindung zum Arduino über Serial erfolgreich!")
                log_output.insert(tk.END, "✅ Verbindung zum Arduino über Serial erfolgreich!\n")
                USE_ARDUINO = True
                ARDUINO_CONNECTION = True
                ARDUINO_ERROR = False
            except:
                print("⚠️ Keine Verbindung zum Arduino über Serial! Stelle sicher, dass es angeschlossen ist.")
                log_output.insert(tk.END, "⚠️ Keine Verbindung zum Arduino über Serial! Stelle sicher, dass es angeschlossen ist.\n")
                USE_ARDUINO = False
                ARDUINO_CONNECTION = False
                ARDUINO_ERROR = True
        elif CONNECTION_TYPE == "ethernet":
            try:
                arduino = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                arduino.settimeout(5)  # Setzt ein Zeitlimit von 5 Sekunden
                arduino.connect((ip_arduino_var.get(), int(port_arduino_var.get())))
                print("✅ Verbindung zum Arduino über Ethernet erfolgreich!")
                log_output.insert(tk.END, "✅ Verbindung zum Arduino über Ethernet erfolgreich!\n")
                USE_ARDUINO = True
                ARDUINO_CONNECTION = True
                ARDUINO_ERROR = False
            except socket.timeout:
                print("⚠️ Verbindung zum Arduino über Ethernet fehlgeschlagen: Zeitlimit überschritten!")
                log_output.insert(tk.END, "⚠️ Verbindung zum Arduino über Ethernet fehlgeschlagen: Zeitlimit überschritten!\n")
                USE_ARDUINO = False
                ARDUINO_CONNECTION = False
                ARDUINO_ERROR = True
            except:
                print("⚠️ Keine Verbindung zum Arduino über Ethernet! Stelle sicher, dass es angeschlossen ist.")
                log_output.insert(tk.END, "⚠️ Keine Verbindung zum Arduino über Ethernet! Stelle sicher, dass es angeschlossen ist.\n")
                USE_ARDUINO = False
                ARDUINO_CONNECTION = False
                ARDUINO_ERROR = True
        else:
            print("⚠️ Ungültiger Verbindungstyp zum Arduino. Bitte 'serial' oder 'ethernet' verwenden.")
            log_output.insert(tk.END, "⚠️ Ungültiger Verbindungstyp zum Arduino. Bitte 'serial' oder 'ethernet' verwenden.\n")
            USE_ARDUINO = False
            ARDUINO_CONNECTION = False
            ARDUINO_ERROR = True
        log_output.see(tk.END)  # Scrollt automatisch nach unten
    except Exception as e:
        handle_error(e)

def update_connection_settings():
    """Aktualisiert die Verbindungseinstellungen basierend auf der Nutzereingabe"""
    try:
        global SERIAL_PORT, BAUD_RATE, IP_ARDUINO, PORT_ARDUINO, ARDUINO_CONNECTION
        ARDUINO_CONNECTION = False
        if connection_type_var.get() == "serial":
            SERIAL_PORT = serial_port_var.get()
            BAUD_RATE = int(baud_rate_var.get())
            log_output.insert(tk.END, f"🔄 Serial-Port auf {SERIAL_PORT} und Baud-Rate auf {BAUD_RATE} geändert.\n")        
            log_output.see(tk.END, "⚠️ Verbindung zum Arduino muss wieder hergestellt werden. Hierfür auf den Knopf 'Mit Arduino verbinden' klicken!\n")
        elif connection_type_var.get() == "ethernet":
            IP_ARDUINO = ip_arduino_var.get()
            PORT_ARDUINO = int(port_arduino_var.get())
            log_output.insert(tk.END, f"🔄 IP auf {IP_ARDUINO} und Port auf {PORT_ARDUINO} geändert.\n")        
            log_output.see(tk.END, "⚠️ Verbindung zum Arduino muss wieder hergestellt werden. Hierfür auf den Knopf 'Mit Arduino verbinden' klicken!\n")
        log_output.see(tk.END)  # Scrollt automatisch nach unten
    except Exception as e:
        handle_error(e)

def update_status_led():
    """Aktualisiert die Status-LED basierend auf dem Verbindungsstatus zum Arduino."""
    try:
        global ARDUINO_CONNECTION, ARDUINO_ERROR
        if not ARDUINO_ERROR:
            if not ARDUINO_CONNECTION:
                status_led_canvas.config(bg="yellow")
            else:
                if USE_ARDUINO and ping_arduino():
                    status_led_canvas.config(bg="green")
                else:
                    status_led_canvas.config(bg="red")
                    ARDUINO_ERROR = True
        root.after(1000, update_status_led)  # Aktualisiert die LED alle 1000 ms (1 Sekunde)
    except Exception as e:
        handle_error(e)

def handle_error(exception):
    """Zentrale Fehlerbehandlungsfunktion."""
    error_message = f"Fehler: {str(exception)}"
    error_details = traceback.format_exc()
    log_output.insert(tk.END, f"⚠️ {error_message}\n{error_details}\n")
    log_output.see(tk.END)  # Scrollt automatisch nach unten
    messagebox.showerror("Fehler", f"{error_message}\n\nDetails:\n{error_details}")

# --------------------------- GUI-Setup ---------------------------
# Trensstrichlänge
separator_length = 80

# Globale Variablen
root = tk.Tk()
root.title("IMU Server Surfboard-Simulator")
root.geometry("1600x800")

# Konfiguriere das Grid des Hauptfensters
root.rowconfigure(0, weight=1)
root.columnconfigure(0, weight=1)
root.columnconfigure(1, weight=1)
root.columnconfigure(2, weight=2)

# Erstelle den ersten Frame für die Steuerungselemente (z.B. Buttons, Labels)
control_frame_1 = tk.Frame(root, borderwidth=2, relief="groove")
control_frame_1.grid(row=0, column=0, sticky="nsew", padx=5, pady=5)

# Erstelle den zweiten Frame für die Steuerungselemente
control_frame_2 = tk.Frame(root, borderwidth=2, relief="groove")
control_frame_2.grid(row=0, column=1, sticky="nsew", padx=5, pady=5)

# Erstelle den Frame für Log-Fenster und Matplotlib-Plot
display_frame = tk.Frame(root, borderwidth=2, relief="groove")
display_frame.grid(row=0, column=2, sticky="nsew", padx=5, pady=5)

# Globale Variablen für die GUI-Eingaben
connection_type_var = tk.StringVar(value="ethernet")
serial_port_var = tk.StringVar(value=SERIAL_PORT)
baud_rate_var = tk.StringVar(value=str(BAUD_RATE))
ip_arduino_var = tk.StringVar(value=IP_ARDUINO)
port_arduino_var = tk.StringVar(value=str(PORT_ARDUINO))

# --- Widgtes für die Steuerungselemente der Netzwerkschnittstelle ---
# Netzwerktitel
tk.Label(control_frame_1, text="Netzwerkverbindung", font=("Arial", 16)).pack(pady=5)

# IP-Adresse anzeigen
tk.Label(control_frame_1, text=f"Server-IP: {get_local_ip()}", font=("Arial", 12)).pack(pady=1)

# Trennstrich
separator1 = tk.Label(control_frame_1, text="_" * separator_length)
separator1.pack(pady=1)

# Port ändern
tk.Label(control_frame_1, text="Server-Port:").pack(pady=2)
port_entry = tk.Entry(control_frame_1)
port_entry.insert(0, str(PORT))
port_entry.pack(pady=2)

update_button = tk.Button(control_frame_1, text="Port aktualisieren", command=update_port)
update_button.pack(pady=2)

# Trennstrich
separator2 = tk.Label(control_frame_1, text="_" * separator_length)
separator2.pack(pady=2)

# Verbindungstyp auswählen
tk.Label(control_frame_1, text="Verbindungstyp mit dem Arduino (default: ethernet):").pack(pady=2)
connection_type_menu = tk.OptionMenu(control_frame_1, connection_type_var, "ethernet", "serial")
connection_type_menu.pack(pady=2)

# Verbindungseinstellungen für Serial
serial_frame = tk.Frame(control_frame_1)
tk.Label(serial_frame, text="Serial Port des Arduinos:").pack(pady=2)
serial_port_entry = tk.Entry(serial_frame, textvariable=serial_port_var)
serial_port_entry.pack(pady=2)
tk.Label(serial_frame, text="Baud Rate des Arduinos:").pack(pady=2)
baud_rate_entry = tk.Entry(serial_frame, textvariable=baud_rate_var)
baud_rate_entry.pack(pady=2)
serial_frame.pack(pady=2)

# Verbindungseinstellungen für Ethernet
ethernet_frame = tk.Frame(control_frame_1)
tk.Label(ethernet_frame, text="IP-Adresse des Arduinos:").pack(pady=2)
ip_arduino_entry = tk.Entry(ethernet_frame, textvariable=ip_arduino_var)
ip_arduino_entry.pack(pady=2)
tk.Label(ethernet_frame, text="Port des Arduinos:").pack(pady=2)
port_arduino_entry = tk.Entry(ethernet_frame, textvariable=port_arduino_var)
port_arduino_entry.pack(pady=2)
ethernet_frame.pack(pady=2)

# Aktualisierungsbutton für Verbindungseinstellungen
update_connection_button = tk.Button(control_frame_1, text="Verbindungseinstellungen aktualisieren", command=update_connection_settings)
update_connection_button.pack(pady=2)

# Trennstrich
separator3 = tk.Label(control_frame_1, text="_" * separator_length)
separator3.pack(pady=2)

# Button zum Verbinden mit Arduino
connect_button = tk.Button(control_frame_1, text="Mit Arduino verbinden", command=connect_to_arduino)
connect_button.pack(pady=2)

# Status-LED
tk.Label(control_frame_1, text="Arduino-Verbindungsstatus:").pack(pady=2)
tk.Label(control_frame_1, text="Grün: Verbunden, Gelb: Noch keine Verbindung, Rot: Fehler").pack(pady=2)
status_led_canvas = tk.Canvas(control_frame_1, width=30, height=30, bg="yellow")
status_led_canvas.pack(pady=2)

# Trennstrich
separator4 = tk.Label(control_frame_1, text="_" * separator_length)
separator4.pack(pady=2)

# Informationen zur Anwendung
tk.Label(control_frame_1, text="IMU Server Surfboard-Simulator v1.0 ©", font=("Arial", 12)).pack(pady=2)
tk.Label(control_frame_1, text="Sommersemester 2025", font=("Arial", 10)).pack(pady=2)
tk.Label(control_frame_1, text="Alle Rechte vorbehalten.", font=("Arial", 10)).pack(pady=2)
tk.Label(control_frame_1, text="Für den Einsatz in der Forschung und Lehre.", font=("Arial", 10)).pack(pady=2)
tk.Label(control_frame_1, text="Bitte beachten Sie die Sicherheitsvorkehrungen.", font=("Arial", 10)).pack(pady=2)

# --- Widgtes für die Steuerungselemente der Steuerung des Surfboard-Simulators ---
# Steuerungstitel
tk.Label(control_frame_2, text="Steuerung des Surfboard-Simulators", font=("Arial", 16)).pack(pady=5)

# Grundposition anfahren
tk.Label(control_frame_2, text="Grundposition werden alle LINAKs auf 0 mm gestellt.").pack(pady=2)
tk.Label(control_frame_2, text="Grundposition wird der Cubemars auf 0° gestellt.\n").pack(pady=2)
tk.Label(control_frame_2, text="Auf Grundposition kann nur bei verbundenem Arduino").pack(pady=2)
tk.Label(control_frame_2, text="und ausgeschaltetem Server gefahren werden!").pack(pady=2)
drive_to_zero_button = tk.Button(control_frame_2, text="Grundposition anfahren", command=drive_to_zero)
drive_to_zero_button.pack(pady=2)

# Trennstrich
separator5 = tk.Label(control_frame_2, text="_" * separator_length)
separator5.pack(pady=2)

# Winkellimit-Einstellung
tk.Label(control_frame_2, text="Winkellimit der Kippung (°):").pack(pady=2)
angle_limit_entry = tk.Entry(control_frame_2)
angle_limit_entry.insert(0, str(angle_limit_deg))
angle_limit_entry.pack(pady=2)

update_angle_button = tk.Button(control_frame_2, text="Winkellimit aktualisieren", command=update_angle_limit)
update_angle_button.pack(pady=2)

# Trennstrich
separator6 = tk.Label(control_frame_2, text="_" * separator_length)
separator6.pack(pady=2)

# Start/Stopp Buttons
start_button = tk.Button(control_frame_2, text="Server starten", command=start_server)
start_button.pack(pady=2)

stop_button = tk.Button(control_frame_2, text="Server stoppen", command=stop_server)
stop_button.pack(pady=2)

clear_button = tk.Button(control_frame_2, text="Log leeren", command=clear_log)
clear_button.pack(pady=2)

close_button = tk.Button(control_frame_2, text="Beenden", bg="red", fg="white", command=close_application)
close_button.pack(pady=2)

# Trennstrich
separator7 = tk.Label(control_frame_2, text="_" * separator_length)
separator7.pack(pady=2)

# Textfeld für aktuelle IMU-Werte
imu_text = tk.StringVar()
imu_text.set(
    f"Aktuelle IMU-Werte:\n"
    f"Roll: {0.0:.2f}°\n"
    f"Pitch: {0.0:.2f}°\n"
    f"Yaw: {0.0:.2f}°\n"
    f"\n"
    f"Stellwerte:\n"
    f"1. LINAK: {0.0:.2f} mm\n"
    f"2. LINAK: {0.0:.2f} mm\n"
    f"3. LINAK: {0.0:.2f} mm\n"
    f"Cubemars Winkel: {0.0:.2f}°\n"
    f"Cubemars Geschwindigkeit: {0.0:.3f}°/s\n"
)
imu_label = tk.Label(control_frame_2, textvariable=imu_text, font=("Arial", 12))
imu_label.pack(pady=2)


# --- Widgtes für das Log-Fenster ---
# Log-Fenster Titel
tk.Label(display_frame, text="Log-Ausgabe", font=("Arial", 16)).pack(pady=5)

# Log-Fenster
log_output = scrolledtext.ScrolledText(display_frame, height=10)
log_output.pack(fill=tk.BOTH, expand=True, pady=5)

# Initiale Meldung im Ausgabefenster
log_output.insert(tk.END, "⚠️ Noch keine Verbindung zum Arduino. Bitte verbinden Sie sich über den entsprechenden Button.\n")
log_output.see(tk.END)  # Scrollt automatisch nach unten

# --------------------------- Matplotlib in Tkinter integrieren ---------------------------
fig, ax = plt.subplots(figsize=(7, 4))  # Statt (5, 3)
canvas = FigureCanvasTkAgg(fig, master=display_frame)
canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True, pady=5)

# Matplotlib Echtzeit-Animation starten
ani = FuncAnimation(fig, update_plot, interval=500)

# Status-LED aktualisieren
update_status_led()

# GUI starten
root.mainloop()
