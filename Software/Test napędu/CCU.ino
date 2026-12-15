#include <Arduino.h>
#include <Wire.h>
#if __has_include(<esp_random.h>)
#include <esp_random.h>
#else
#include <esp_system.h>
#endif

#include <SPI.h>
#include <mcp_can.h>

MCP_CAN bus(15);
bool canReady = false, connected = false;
uint32_t lastRx = 0, lastTx = 0, lastInit = 0;
uint32_t txErrors = 0, rxErrors = 0;
byte lastCanFlags = 0;
constexpr uint32_t HB_MS = 100, LINK_MS = 400;

void initBus() {
  lastInit = millis();
  canReady = bus.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ) == CAN_OK &&
             bus.setMode(MCP_NORMAL) == CAN_OK;
  Serial.println(canReady ? "CAN OK, czekam na heartbeat" : "BLAD MCP2515");
}

bool sendFrame(unsigned long id, byte size, byte* payload) {
  if (!canReady) return false;
  if (bus.sendMsgBuf(id, 0, size, payload) == CAN_OK) return true;
  ++txErrors;
  return false;
}

bool tx(unsigned long id, byte value) {
  return sendFrame(id, 1, &value);
}

uint32_t unpack32(const byte* data) {
  uint32_t value = 0;
  for (int i=0; i<4; ++i) value |= uint32_t(data[i]) << (8*i);
  return value;
}

void pack32(byte* data, uint32_t value) {
  for (int i=0; i<4; ++i) data[i] = value >> (8*i);
}

bool serviceBus() {
  if (canReady) {
    byte flags = bus.getError();
    if (flags != lastCanFlags) {
      lastCanFlags = flags;
      if (flags) Serial.printf("MCP2515 EFLG=%02X TEC=%u REC=%u\n",
                               flags, bus.errorCountTX(), bus.errorCountRX());
    }
    if (flags & 0x20) { // TXBO
      canReady = false;
      connected = false;
      lastInit = millis();
    }
  }
  if (!canReady && millis() - lastInit >= 2000) initBus();
  return canReady;
}

void heartbeatRx() {
  lastRx = millis();
  if (!connected) Serial.println("CAN polaczono");
  connected = true;
}

void heartbeatTx(unsigned long id) {
  uint32_t now = millis();
  if (now - lastTx >= HB_MS) {
    lastTx = now;
    tx(id, 1);
  }
}


byte pendingFloors = 0, pendingFloor = 0, attempts = 0;
uint32_t token = 0, lastAttempt = 0;
constexpr uint32_t ACK_MS = 350;
constexpr byte MAX_ATTEMPTS = 4;
bool waitingAck = false;

const byte buttons[]={41,40,39,38,9};
bool stable[5], raw[5];
uint32_t changed[5]={};
byte currentFloor=255, direction=255, doorState=255, requests=0;
bool inhibited=true;

const char* doorStateName(byte state) {
  static const char* const names[] = {
    "sterowanie nieaktywne",
    "w trakcie odryglowywania",
    "w trakcie otwierania",
    "otwarte",
    "otwarte – oczekiwanie na ponowne zamknięcie",
    "w trakcie zamykania",
    "zamknięte – w trakcie ryglowania",
    "zamknięte i zaryglowane",
    "awaria drzwi"
  };
  if (state >= sizeof(names)/sizeof(names[0])) return "stan nieznany";
  return names[state];
}

byte destination=255;
bool betweenFloors=false;

// D1 = ostatnie osiagniete pietro, D4 = aktywny cel. Kropka oznacza przejazd.
void refreshDisplay() {
  constexpr byte digits[]={0x3F,0x06,0x5B,0x4F};
  static uint32_t previous=0;
  static bool first=true;
  if (!first && millis()-previous<200) return;
  previous=millis();
  first=false;
  bool valid=connected && currentFloor<=3;
  byte left=valid ? digits[currentFloor] : 0x40;
  if (valid && betweenFloors) left|=0x80;
  byte right=valid && destination<=3 ? digits[destination] : 0x40;
  static byte sentLeft=255, sentRight=255;
  if (left==sentLeft && right==sentRight) return;
  Wire.beginTransmission(0x38);
  Wire.write(byte(0));
  Wire.write(0x47);
  Wire.write(left);
  Wire.write(byte(0));
  Wire.write(byte(0));
  Wire.write(right);
  static bool error=false;
  bool failed=Wire.endTransmission()!=0;
  if (failed && !error) Serial.println("Brak SAA1064 pod 0x38");
  if (!failed) {
    sentLeft=left;
    sentRight=right;
  }
  error=failed;
}

void displayPanel() {
  Serial.printf("Pietro=%u Kierunek=%u Drzwi=%s Kolejka=%02X Blokada=%u\n",
    currentFloor,direction,doorStateName(doorState),requests,inhibited);
}

void supervise() {
  if (connected && millis()-lastRx>=LINK_MS) {
    connected=false;
    Serial.println("Utrata MCU");
  }
  if (!connected || inhibited) {
    waitingAck=false;
    pendingFloors=0;
  }
}

void handleFrame(unsigned long id, byte len, byte* d) {
  if (id == 0x202) {
    if (len != 6 || !waitingAck || unpack32(d) != token ||
        d[4] != pendingFloor || d[5] > 1) return;
    Serial.printf("Cel %u: %s\n", pendingFloor, d[5] ? "odrzucony" : "potwierdzony");
    waitingAck = false;
    return;
  }
  if (id==0x203 && len==1) Serial.printf("Diagnostyka %u\n",d[0]);
  if (id!=0x301 || len!=7 || (d[5]>3 && d[5]!=255) || d[6]>1 || d[0]>3 || d[1]>2 || d[2]>8 || d[3]>15 || d[4]>1) return;
  bool update=destination!=d[5] || !connected || currentFloor!=d[0] || direction!=d[1] ||
              doorState!=d[2] || requests!=d[3] || inhibited!=bool(d[4]);
  heartbeatRx();
  destination=d[5];
  betweenFloors=d[6];
  currentFloor=d[0];
  direction=d[1];
  doorState=d[2];
  requests=d[3];
  inhibited=d[4];
  if (update) displayPanel();
}
// Ograniczony budzet ramek, aby nie zaglodzic pozostalych zadan.
void receiveCAN() {
  for (int i = 0; i < 12 && bus.checkReceive() == CAN_MSGAVAIL; ++i) {
    unsigned long id;
    byte len = 0, data[8] = {};
    if (bus.readMsgBuf(&id, &len, data) != CAN_OK) {
      ++rxErrors;
      break;
    }
    supervise();
    handleFrame(id, len, data);
  }
}

void sendRequests() {
  supervise();
  if (!connected || inhibited) return;
  uint32_t now = millis();
  if (waitingAck && now-lastAttempt < ACK_MS) return;
  if (waitingAck && attempts >= MAX_ATTEMPTS) {
    Serial.printf("Brak ACK dla pietra %u\n", pendingFloor);
    waitingAck = false;
  }
  if (!waitingAck) {
    if (!pendingFloors) return;
    for (pendingFloor=0; !(pendingFloors & (1<<pendingFloor)); ++pendingFloor) {}
    pendingFloors &= ~(1<<pendingFloor);
    ++token;
    attempts = 0;
    waitingAck = true;
  }
  byte payload[5];
  pack32(payload, token);
  payload[4] = pendingFloor;
  sendFrame(0x100, 5, payload);
  lastAttempt = now;
  ++attempts;
}


void setup() {
  Serial.begin(115200);
  Wire.begin(5,4,100000);
  SPI.begin(18,16,17,15);
  token=esp_random();
  for (int i=0;i<5;++i) {
    pinMode(buttons[i],INPUT_PULLUP);
    raw[i]=stable[i]=digitalRead(buttons[i]);
  }
  initBus();
}

void loop() {
  if (!serviceBus()) { supervise(); refreshDisplay(); return; }
  receiveCAN();
  supervise();
  heartbeatTx(0x300);
  uint32_t now=millis();
  for (int i=0;i<5;++i) {
    bool value=digitalRead(buttons[i]);
    if (value!=raw[i]) {
      raw[i]=value;
      changed[i]=now;
    }
    if (value==stable[i] || now-changed[i]<30) continue;
    stable[i]=value;
    if (value || !connected || inhibited) continue;
    if (i==4) tx(0x110,1);
    else if (!waitingAck || pendingFloor!=i) pendingFloors |= 1<<i;
  }
  sendRequests();
  refreshDisplay();
}




