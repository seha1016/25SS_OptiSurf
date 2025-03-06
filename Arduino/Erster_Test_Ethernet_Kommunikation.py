import requests
import time

def send_data(values, arduino_ip="192.168.1.100"):
    url = f"http://{arduino_ip}/update?data=" + ",".join(map(str, values))
    try:
        response = requests.get(url, timeout=5)
        print("Antwort vom Arduino:", response.text)
    except requests.RequestException as e:
        print("Fehler beim Senden der Daten:", e)

if __name__ == "__main__":
    i = 0
    while True:
        # Beispielwerte, diese können durch echte Sensorwerte ersetzt werden
        werte = [i, i+1, i+2, i+3, i+4, i+5]
        send_data(werte)
        time.sleep(0.1)  # 5 Sekunden warten, bevor die nächsten Werte gesendet werden
        i = i + 6
