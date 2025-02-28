import socket
import json
import threading
import tkinter as tk
from tkinter import scrolledtext

# Initiale Werte
HOST = '0.0.0.0'
PORT = 12345
server_running = False
server_socket = None

def get_local_ip():
    """Ermittelt die IP-Adresse des Hosts."""
    return socket.gethostbyname(socket.gethostname())

def start_server():
    """Startet den IMU-Server."""
    global server_socket, server_running, PORT
    server_running = True

    server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server_socket.bind((HOST, PORT))
    server_socket.listen()

    log_output.insert(tk.END, "Server gestartet auf {}:{}\n".format(get_local_ip(), PORT))
    
    def listen_for_clients():
        while server_running:
            try:
                client_socket, client_address = server_socket.accept()
                log_output.insert(tk.END, f"Verbunden mit {client_address}\n")
                receive_data(client_socket)
            except:
                break

    thread = threading.Thread(target=listen_for_clients, daemon=True)
    thread.start()

def stop_server():
    """Stoppt den Server."""
    global server_socket, server_running
    server_running = False
    if server_socket:
        server_socket.close()
        server_socket = None
    log_output.insert(tk.END, "Server gestoppt.\n")

def receive_data(client_socket):
    """Empfängt und verarbeitet IMU-Daten."""
    with client_socket:
        while server_running:
            try:
                json_data = client_socket.recv(1024).decode('utf-8')
                if not json_data:
                    break
                imu_data = json.loads(json_data)
                log_output.insert(tk.END, f"Empfangene IMU-Daten: {imu_data}\n")
            except json.JSONDecodeError:
                log_output.insert(tk.END, "Fehler beim Dekodieren der JSON-Daten\n")
            except:
                break

def update_port():
    """Ändert den Port basierend auf der Nutzereingabe."""
    global PORT
    try:
        new_port = int(port_entry.get())
        PORT = new_port
        log_output.insert(tk.END, f"Port auf {PORT} geändert.\n")
    except ValueError:
        log_output.insert(tk.END, "Ungültiger Port. Bitte eine Zahl eingeben.\n")

def clear_log_and_stop():
    """Leert das Log-Fenster, stoppt den Server und zeigt eine Nachricht an."""
    stop_server()
    log_output.delete('1.0', tk.END)  # Löscht den gesamten Log
    log_output.insert(tk.END, "Log geleert. Server gestoppt.\n")

# GUI erstellen
root = tk.Tk()
root.title("IMU Server")

# IP-Adresse anzeigen
tk.Label(root, text=f"Server-IP: {get_local_ip()}").pack()

# Port ändern
tk.Label(root, text="Port:").pack()
port_entry = tk.Entry(root)
port_entry.insert(0, str(PORT))
port_entry.pack()

update_button = tk.Button(root, text="Port aktualisieren", command=update_port)
update_button.pack()

# Start/Stopp Buttons
start_button = tk.Button(root, text="Server starten", command=start_server)
start_button.pack()

stop_button = tk.Button(root, text="Server stoppen", command=stop_server)
stop_button.pack()

# Neuer Button: Log leeren + Server stoppen
clear_button = tk.Button(root, text="Leeren & Stoppen", command=clear_log_and_stop)
clear_button.pack()

# Log-Fenster
log_output = scrolledtext.ScrolledText(root, height=10, width=50)
log_output.pack()

# GUI starten
root.mainloop()
