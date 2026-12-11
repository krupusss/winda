
#include <Arduino.h>
#include <SPI.h>
#include <mcp_can.h>

// =====================================
// MCP2515
// =====================================

#define CAN_SCK  18
#define CAN_MOSI 17
#define CAN_MISO 16
#define CAN_CS   15

MCP_CAN CAN0(CAN_CS);

bool canReady = false;

// =====================================
// DANE TESTOWE
// =====================================

byte currentFloor = 0;
byte requestedFloor = 255;

bool stopActive = false;

bool leftOpen = false;
bool leftClosed = false;
bool rightClosed = false;
bool rightOpen = false;

bool stopReceived = false;
bool doorsReceived = false;

// =====================================
// HEARTBEAT
// =====================================

const unsigned long heartbeatInterval = 1000;
const unsigned long connectionTimeout = 4000;

unsigned long lastHeartbeatTX = 0;
unsigned long lastHeartbeatRX = 0;

bool connected = false;

// =====================================
// WYSYLANIE CAN
// =====================================

bool sendCAN(unsigned long id, byte value) {

    if (!canReady)
        return false;

    byte data[1] = {value};

    if (CAN0.sendMsgBuf(id, 0, 1, data) != CAN_OK) {

        Serial.print("CAN TX ERROR | ID: 0x");
        Serial.println(id, HEX);

        return false;
    }

    return true;
}

// =====================================
// DIAGNOSTYKA DRZWI
// =====================================

const char* doorPosition(bool opened, bool closed) {

    if (opened && closed)
        return "BLAD KRANCOWEK";

    if (opened)
        return "OTWARTE";

    if (closed)
        return "ZAMKNIETE";

    return "POLOZENIE POSREDNIE";
}

void printDoorStatus() {

    Serial.print("Lewe drzwi: ");
    Serial.println(
        doorPosition(leftOpen, leftClosed)
    );

    Serial.print("Prawe drzwi: ");
    Serial.println(
        doorPosition(rightOpen, rightClosed)
    );
}

// =====================================
// ODBIERANIE CAN
// =====================================

void receiveCAN() {

    if (!canReady)
        return;

    while (CAN0.checkReceive() == CAN_MSGAVAIL) {

        unsigned long id;
        byte len;
        byte data[8];

        if (CAN0.readMsgBuf(&id, &len, data) != CAN_OK)
            break;

        if (len != 1)
            continue;

        switch (id) {

            // Wybrane pietro

            case 0x100:

                if (data[0] > 3)
                    break;

                requestedFloor = data[0];

                Serial.print("ODEBRANO PIETRO: ");
                Serial.println(requestedFloor);

                // Potwierdzenie odbioru danych
                sendCAN(0x202, requestedFloor);

                break;

            // STOP

            case 0x101:

                if (!stopReceived ||
                    stopActive != (data[0] != 0)) {

                    stopActive = data[0] != 0;
                    stopReceived = true;

                    Serial.print("STOP: ");

                    Serial.println(stopActive
                        ? "AKTYWNY"
                        : "NIEAKTYWNY");
                }

                break;

            // Krancowki drzwi

            case 0x102: {

                bool newLO = bitRead(data[0], 0);
                bool newLC = bitRead(data[0], 1);
                bool newRC = bitRead(data[0], 2);
                bool newRO = bitRead(data[0], 3);

                bool changed =
                    !doorsReceived ||
                    newLO != leftOpen ||
                    newLC != leftClosed ||
                    newRC != rightClosed ||
                    newRO != rightOpen;

                leftOpen = newLO;
                leftClosed = newLC;
                rightClosed = newRC;
                rightOpen = newRO;

                doorsReceived = true;

                if (changed)
                    printDoorStatus();

                break;
            }

            // Heartbeat

            case 0x300:

                lastHeartbeatRX = millis();

                if (!connected) {

                    connected = true;

                    Serial.println("CAN - POLACZONO");
                }

                break;
        }
    }
}

// =====================================
// HEARTBEAT
// =====================================

void heartbeat() {

    unsigned long now = millis();

    if (now - lastHeartbeatTX >= heartbeatInterval) {

        lastHeartbeatTX = now;

        sendCAN(0x301, 1);
    }

    if (connected &&
        now - lastHeartbeatRX >= connectionTimeout) {

        connected = false;

        Serial.println("CAN - UTRATA KOMUNIKACJI");
    }
}

// =====================================
// RECZNE DANE TESTOWE
// =====================================

void serialTest() {

    while (Serial.available()) {

        char command = Serial.read();

        // Aktualne pietro testowe

        if (command >= '0' && command <= '3') {

            currentFloor = command - '0';

            sendCAN(0x200, currentFloor);

            Serial.print("TX - PIETRO TESTOWE: ");
            Serial.println(currentFloor);
        }

        // Test komunikatu kierunku

        if (command == 'u') {
            sendCAN(0x201, 1);
        }

        if (command == 'd') {
            sendCAN(0x201, 2);
        }

        if (command == 's') {
            sendCAN(0x201, 0);
        }

        // Test kodu diagnostycznego

        if (command == 'e') {
            sendCAN(0x203, 1);
        }

        if (command == 'r') {
            sendCAN(0x203, 0);
        }
    }
}

// =====================================
// SETUP
// =====================================

void setup() {

    Serial.begin(115200);

    SPI.begin(
        CAN_SCK,
        CAN_MISO,
        CAN_MOSI,
        CAN_CS
    );

    Serial.println("=== KONTROLER ZEWNĘTRZNY ===");

    if (CAN0.begin(
        MCP_ANY,
        CAN_500KBPS,
        MCP_8MHZ
    ) != CAN_OK) {

        Serial.println("MCP2515 - BLAD");
        return;
    }

    if (CAN0.setMode(MCP_NORMAL) != CAN_OK)
        return;

    canReady = true;

    Serial.println("MCP2515 - OK");
    Serial.println("CAN - 500 kb/s");

    Serial.println("=== KOMENDY TESTOWE ===");
    Serial.println("0-3 : aktualne pietro");
    Serial.println("u   : kierunek GORA");
    Serial.println("d   : kierunek DOL");
    Serial.println("s   : kierunek POSTOJ");
    Serial.println("e   : kod bledu 1");
    Serial.println("r   : kod bledu 0");
}

// =====================================
// LOOP
// =====================================

void loop() {

    if (!canReady)
        return;

    receiveCAN();
    heartbeat();
    serialTest();
}
