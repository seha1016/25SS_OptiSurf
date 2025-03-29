#include <SPI.h>
#include <Ethernet.h>

byte mac[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};
IPAddress ip(192, 168, 0, 123);

EthernetServer server(80);

// Variablen zum Speichern der Werte
float a = 0, Linak1 = 0, linak2 = 0, linak3 = 0, drehmotor = 0, v_des_int= 0, z = 0;

void setup() {
    Serial.begin(9600);
    Ethernet.begin(mac, ip);
    server.begin();
    Serial.print("Server läuft auf: ");
    Serial.println(Ethernet.localIP());
}

void loop() {
    EthernetClient client = server.available();
    if (client) {
        String request = "";
        while (client.connected()) {
            if (client.available()) {
                char c = client.read();
                request += c;
                if (c == '\n') break;  // Erste Zeile der HTTP-Anfrage auslesen
            }
        }

        if (request.indexOf("GET /update?data=") != -1) {
            parseRequest(request);
        }

        // HTTP-Antwort senden
        client.println("HTTP/1.1 200 OK");
        client.println("Content-Type: text/plain");
        client.println("Connection: close");
        client.println();
        client.println("Ich habe Werte aktualisiert!");

        client.stop();
    }
    else{
      Serial.println(".");
      delay(50);
    }
}

// Funktion zum Extrahieren und Verarbeiten der Werte
void parseRequest(String request) {
    int startIndex = request.indexOf("data=") + 5;
    int endIndex = request.indexOf(' ', startIndex);
    if (endIndex == -1) endIndex = request.length();
    
    String data = request.substring(startIndex, endIndex);
    splitValues(data);
    
    Serial.println("");
    Serial.println("Neue Werte:");
    Serial.print("a: "); Serial.println(a);
    Serial.print("Linak1: "); Serial.println(Linak1);
    Serial.print("linak2: "); Serial.println(linak2);
    Serial.print("linak3: "); Serial.println(linak3);
    Serial.print("drehmotor: "); Serial.println(drehmotor);
    Serial.print("Speed Drehmotor: "); Serial.println(v_des_int);
    Serial.print("z: "); Serial.println(z);
}

// Funktion zum Zerlegen der Werte aus der Zeichenkette
void splitValues(String data) {
    int start = 0;
    int commaIndex;

    commaIndex = data.indexOf(',', start);
    a = data.substring(start, commaIndex).toInt();
    start = commaIndex + 1;

    commaIndex = data.indexOf(',', start);
    Linak1 = data.substring(start, commaIndex).toInt();
    start = commaIndex + 1;

    commaIndex = data.indexOf(',', start);
    linak2 = data.substring(start, commaIndex).toInt();
    start = commaIndex + 1;

    commaIndex = data.indexOf(',', start);
    linak3 = data.substring(start, commaIndex).toInt();
    start = commaIndex + 1;

    commaIndex = data.indexOf(',', start);
    drehmotor = data.substring(start, commaIndex).toInt();
    start = commaIndex + 1;

    commaIndex = data.indexOf(',', start);
    v_des_int = data.substring(start, commaIndex).toInt();
    start = commaIndex + 1;

    z = data.substring(start).toInt();
}
