#include <Arduino.h>
#include <HX711.h>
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


HX711 leftScale,rightScale;
const byte sensors[]={4,14,13,12,11};
bool stable[5], raw[5];
uint32_t changed[5]={};
uint32_t lastLeft=0,lastRight=0;
bool forceSeen[2]={}, zeroSet=false;
int32_t forceRaw[2]={}, forceZero[2]={}, span[2]={};
uint32_t lastForce[2]={};
byte doorsMask=0, localBeamMask=0;

void sampleForce(HX711& sensor, int side) {
  if (!sensor.is_ready()) return;
  forceRaw[side]=sensor.read();
  lastForce[side]=millis();
  forceSeen[side]=true;
}

void pressure(int side, unsigned long id, uint32_t& last) {
  uint32_t now = millis();
  if (now-last < 200 || !forceSeen[side] || now-lastForce[side]>=350) return;
  last = now;
  int32_t value = forceRaw[side];
  byte b[4];
  for (int i=0;i<4;i++) b[i] = uint32_t(value) >> (8*i);
  sendFrame(id, 4, b);
}

constexpr byte laserPins[] = {19, 20}; // Odbiorniki na 8 cm i 80 cm
constexpr byte beamPresentLevel = LOW;
constexpr uint32_t BEAM_CLEAR_MS = 50;
uint32_t blockedAt[2]={};
void readBeams() {
  uint32_t now = millis();
  byte clearMask = 0;
  for (int i=0; i<2; ++i) {
    if (digitalRead(laserPins[i]) != beamPresentLevel) blockedAt[i] = now;
    else if (now-blockedAt[i] >= BEAM_CLEAR_MS) clearMask |= 1<<i;
  }
  localBeamMask=clearMask;
}

bool forceReady() {
  uint32_t now=millis();
  return forceSeen[0] && forceSeen[1] && now-lastForce[0]<350 && now-lastForce[1]<350 &&
         span[0]!=0 && span[1]!=0;
}

bool pressureAbove(float fraction) {
  if (!forceReady()) return false;
  for (int i=0;i<2;++i)
    if (float(forceRaw[i]-forceZero[i])/float(span[i])>=fraction) return true;
  return false;
}

void doorCommands() {
  if (!Serial.available()) return;
  char command=Serial.read();
  if (command=='?') {
    Serial.printf("RAW=%ld/%ld kalibracja=%u\n",long(forceRaw[0]),long(forceRaw[1]),forceReady());
    return;
  }
  bool stationary = doorsMask==9;
  if (command=='t' && stationary && forceSeen[0] && forceSeen[1] &&
      millis()-lastForce[0]<350 && millis()-lastForce[1]<350) {
    for (int i=0;i<2;++i) {
      forceZero[i]=forceRaw[i];
      span[i]=0;
    }
    zeroSet=true;
    Serial.println("Tara zapisana. Przyloz obciazenie 500 g osobno i wpisz l lub p.");
  } else if ((command=='l' || command=='p') && stationary && zeroSet) {
    int i=command=='p';
    if (!forceSeen[i] || millis()-lastForce[i]>=350) return;
    int32_t delta=forceRaw[i]-forceZero[i];
    if (delta>-32 && delta<32) { Serial.println("Za mala roznica do kalibracji"); return; }
    span[i]=delta;
    Serial.println("Punkt 500 g zapisany");
  }
}


void setup() {
  Serial.begin(115200);
  SPI.begin(18,16,17,15);
  for (int i=0;i<5;++i) {
    pinMode(sensors[i],INPUT_PULLUP);
    stable[i]=raw[i]=digitalRead(sensors[i]);
  }
  for (byte pin:laserPins) pinMode(pin,INPUT_PULLUP);
  leftScale.begin(5,6);
  rightScale.begin(7,8);
  initBus();
}

void loop() {
  bool online=serviceBus();
  uint32_t now=millis();
  doorsMask=0;
  for (int i=0;i<5;++i) {
    bool value=digitalRead(sensors[i]);
    if (value!=raw[i]) {
      raw[i]=value;
      changed[i]=now;
    }
    if ((i==0 && value) || now-changed[i]>=30) stable[i]=value;
    if (i && !stable[i] && !raw[i]) doorsMask |= 1<<(i-1);
  }
  readBeams();
  sampleForce(leftScale,0);
  sampleForce(rightScale,1);
  doorCommands();
  if (!online) return;
  // 0x080: licznik, STOP, K1..K4, bariery, gotowosc HX, prog nacisku.
  static byte sequence=0;
  static uint32_t previous=0xFFFFFFFF;
  uint32_t state=stable[0] | (doorsMask<<1) | (localBeamMask<<5) |
                 (forceReady()<<7) | (pressureAbove(1.0f)<<8);
  if (state!=previous || millis()-lastTx>=50) {
    byte packet[]={sequence,byte(stable[0]),doorsMask,localBeamMask,
                   byte(forceReady()),byte(pressureAbove(1.0f))};
    if (sendFrame(0x080,6,packet)) {
      previous=state;
      ++sequence;
      lastTx=millis();
    }
  }
  pressure(0,0x103,lastLeft);
  pressure(1,0x104,lastRight);
  for (int i=0; i<12 && bus.checkReceive()==CAN_MSGAVAIL; ++i) {
    unsigned long id;
    byte len,data[8];
    if (bus.readMsgBuf(&id,&len,data)!=CAN_OK) break;
  }
}

