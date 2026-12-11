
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
// WEJSCIA
// =====================================

#define STOP_PIN 4

#define FLOOR_0 41
#define FLOOR_1 40
#define FLOOR_2 39
#define FLOOR_3 38

#define DOOR_L_OPEN   14
#define DOOR_L_CLOSED 13
#define DOOR_R_CLOSED 12
#define DOOR_R_OPEN   11

const int inputCount = 9;

const int inputPins[inputCount] = {
    STOP_PIN,
    FLOOR_0,
    FLOOR_1,
    FLOOR_2,
    FLOOR_3,
    DOOR_L_OPEN,
    DOOR_L_CLOSED,
    DOOR_R_CLOSED,
    DOOR_R_OPEN
};

const char* inputNames[inputCount] = {
    "STOP",
    "Parter",
    "Pietro 1",
    "Pietro 2",
    "Pietro 3",
    "K1 - Lewe otwarte",
    "K2 - Lewe zamkniete",
    "K3 - Prawe zamkniete",
    "K4 - Prawe otwarte"
};

const bool activeLevel[inputCount] = {
    HIGH,
    LOW,
    LOW,
    LOW,
    LOW,
    HIGH,
    LOW,
    LOW,
    HIGH
};

bool lastState[inputCount];
bool lastReading[inputCount];

unsigned long lastDebounce[inputCount] = {0};

const unsigned long debounceTime = 30;

// =====================================
// HEARTBEAT
// =====================================

const unsigned long heartbeatInterval = 1000;
const unsigned long connectionTimeout = 4000;

unsigned long lastHeartbeatTX = 0;
unsigned long lastHeartbeatRX = 0;

bool connected = false;

// =====================================
// OBSLUGA WEJSC
// =====================================

bool isActive(int index) {
    return lastState[index] == activeLevel[index];
}

bool doorsClosed() {
    return isActive(6) &&
           isActive(7) &&
           !isActive(5) &&
           !isActive(8);
}

bool requestAllowed() {
    return !isActive(0) && doorsClosed();
}

const char* doorPosition(bool opened, bool closed) {

    if (opened && closed)
        return "BLAD KRANCOWEK";

    if (opened)
        return "OTWARTE";

    if (closed)
        return "ZAMKNIETE";

    return "POLOZENIE POSREDNIE";
}

// =====================================
// WYSYLANIE CAN
// =====================================

bool sendCAN(unsigned long id, byte value) {

    if (!canReady)
        return false;

    byte data[1] = {value};

    byte result = CAN0.sendMsgBuf(
        id, 0, 1, data
    );

    if (result != CAN_OK) {
        Serial.print("CAN TX ERROR | ID: 0x");
        Serial.println(id, HEX);
        return false;
    }

    return true;
}

// =====================================
// STAN STOP
// =====================================

void sendStopStatus() {
    sendCAN(0x101, isActive(0));
}

// =====================================
// STAN KRANCOWEK
// =====================================

void sendDoorStatus() {

    byte status = 0;

    if (isActive(5)) status |= (1 << 0);
    if (isActive(6)) status |= (1 << 1);
    if (isActive(7)) status |= (1 << 2);
    if (isActive(8)) status |= (1 << 3);

    sendCAN(0x102, status);
}

// =====================================
// WYSWIETLANIE STANU DRZWI
// =====================================

void checkDoors() {

    Serial.println("-------------------------");

    Serial.print("Lewe drzwi: ");
    Serial.println(
        doorPosition(isActive(5), isActive(6))
    );

    Serial.print("Prawe drzwi: ");
    Serial.println(
        doorPosition(isActive(8), isActive(7))
    );

    Serial.print("STOP: ");
    Serial.println(isActive(0)
        ? "AKTYWNY"
        : "NIEAKTYWNY");

    Serial.print("Przyjmowanie zgloszen: ");
    Serial.println(requestAllowed()
        ? "DOZWOLONE"
        : "ZABLOKOWANE");

    Serial.println("-------------------------");
}

// =====================================
// WYBOR PIETRA
// =====================================

void sendFloor(byte floor) {

    if (!requestAllowed()) {

        Serial.println("ZGLOSZENIE ZABLOKOWANE");

        if (isActive(0))
            Serial.println("Powod: STOP");

        if (!doorsClosed())
            Serial.println("Powod: DRZWI");

        return;
    }

    if (sendCAN(0x100, floor)) {
        Serial.print("CAN TX - PIETRO: ");
        Serial.println(floor);
    }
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

            case 0x200:

                Serial.print("Aktualne pietro testowe: ");
                Serial.println(data[0]);

                break;

            case 0x201:

                Serial.print("Kierunek testowy: ");

                if (data[0] == 0)
                    Serial.println("POSTOJ");
                else if (data[0] == 1)
                    Serial.println("GORA");
                else if (data[0] == 2)
                    Serial.println("DOL");

                break;

            case 0x202:

                Serial.print("ACK - ODEBRANO PIETRO: ");
                Serial.println(data[0]);

                break;

            case 0x203:

                Serial.print("KOD DIAGNOSTYCZNY: ");
                Serial.println(data[0]);

                break;

            case 0x301:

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

        sendCAN(0x300, 1);
        sendStopStatus();
        sendDoorStatus();
    }

    if (connected &&
        now - lastHeartbeatRX >= connectionTimeout) {

        connected = false;

        Serial.println("CAN - UTRATA KOMUNIKACJI");
    }
}

// =====================================
// INICJALIZACJA CAN
// =====================================

bool setupCAN() {

    SPI.begin(
        CAN_SCK,
        CAN_MISO,
        CAN_MOSI,
        CAN_CS
    );

    if (CAN0.begin(
        MCP_ANY,
        CAN_500KBPS,
        MCP_8MHZ
    ) != CAN_OK) {

        Serial.println("MCP2515 - BLAD");
        return false;
    }

    if (CAN0.setMode(MCP_NORMAL) != CAN_OK)
        return false;

    Serial.println("MCP2515 - OK");
    Serial.println("CAN - 500 kb/s");

    return true;
}

// =====================================
// SETUP
// =====================================

void setup() {

    Serial.begin(115200);

    for (int i = 0; i < inputCount; i++) {

        pinMode(inputPins[i], INPUT_PULLUP);

        lastState[i] = digitalRead(inputPins[i]);
        lastReading[i] = lastState[i];
    }

    Serial.println("=== KONTROLER KABINOWY ===");

    canReady = setupCAN();

    for (int i = 0; i < inputCount; i++) {

        Serial.print(inputNames[i]);

        Serial.println(isActive(i)
            ? " - AKTYWNY"
            : " - NIEAKTYWNY");
    }

    checkDoors();
}

// =====================================
// LOOP
// =====================================

void loop() {

    unsigned long now = millis();

    bool stopChanged = false;
    bool doorChanged = false;
    bool floorPressed[4] = {false};

    for (int i = 0; i < inputCount; i++) {

        bool reading = digitalRead(inputPins[i]);

        if (reading != lastReading[i]) {

            lastDebounce[i] = now;
            lastReading[i] = reading;
        }

        if (now - lastDebounce[i] >= debounceTime) {

            if (reading != lastState[i]) {

                lastState[i] = reading;

                Serial.print(inputNames[i]);

                Serial.println(isActive(i)
                    ? " - AKTYWNY"
                    : " - NIEAKTYWNY");

                if (i == 0)
                    stopChanged = true;

                if (i >= 5)
                    doorChanged = true;

                if (i >= 1 && i <= 4 && isActive(i))
                    floorPressed[i - 1] = true;
            }
        }
    }

    if (stopChanged)
        sendStopStatus();

    if (doorChanged)
        sendDoorStatus();

    if (stopChanged || doorChanged)
        checkDoors();

    for (int floor = 0; floor < 4; floor++) {

        if (floorPressed[floor])
            sendFloor(floor);
    }

    receiveCAN();
    heartbeat();
}
