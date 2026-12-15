#include <Arduino.h>
#include <Wire.h>
#include <SimpleFOC.h>
#include <ESP32Servo.h>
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

constexpr uint32_t STATUS_MS = 200, DOOR_MS = 3000;
constexpr byte NONE = 255;
bool stopKnown = false, doorKnown = false, stopped = true;
uint32_t intermediateSince[2] = {};
byte doors = 0, queue = 0, target = NONE, floorNow = 0;
enum Motion { IDLE, WAIT_DOORS, UP, DOWN, BLOCKED };
Motion motion = BLOCKED;
bool automatic = true;
// Mokxi GM2804, siedem par biegunow. Pozycja wieloobrotowa w radianach.
constexpr float FLOOR_RAD = 50.0f * 6.28318530718f;
constexpr float LANDING_TOL = 0.04f;
constexpr byte ENABLE_PIN = 2, FAULT_PIN = 0;
MagneticSensorI2C encoder(AS5600_I2C);
BLDCDriver3PWM bridge(42,40,38);
BLDCMotor lift(7);
bool motorReady=false, powered=false;
float zeroAngle=0, positionRad=0, progressAngle=0;
uint32_t lastProgress=0, lastProbe=0, stableSince=0;
bool settling=false;

byte encoderError=0;
bool encoderPresent() {
  Wire.beginTransmission(0x36);
  Wire.write(byte(0x0C));
  encoderError=Wire.endTransmission(false);
  if (encoderError) return false;
  if (Wire.requestFrom(byte(0x36),byte(2))!=2) { encoderError=100; return false; }
  Wire.read();
  Wire.read();
  return true;
}

void motorOff() {
  if (powered) lift.disable();
  digitalWrite(ENABLE_PIN,LOW);
  powered=false;
  settling=false;
}

void initLift() {
  pinMode(ENABLE_PIN,OUTPUT);
  pinMode(FAULT_PIN,INPUT_PULLUP);
  motorOff();
  Wire.begin(21,20,400000);
  if (!encoderPresent()) {
    Serial.printf("BLDC E1: AS5600 0x36, SDA21 SCL20, I2C kod=%u (100 = brak 2 bajtow)\n",encoderError);
    return;
  }
  if (digitalRead(FAULT_PIN)==LOW) {
    Serial.println("BLDC E2: nFAULT na GPIO0 = LOW przed kalibracja");
    return;
  }
  Serial.println("BLDC: AS5600 odpowiada, inicjalizacja PWM");
  encoder.init(&Wire);
  Wire.setClock(400000);
  lift.linkSensor(&encoder);
  bridge.voltage_power_supply=12;
  if (!bridge.init()) {
    Serial.println("BLDC E3: inicjalizacja PWM GPIO42/40/38 lub EN GPIO2");
    return;
  }
  lift.linkDriver(&bridge);
  lift.foc_modulation=FOCModulationType::SpaceVectorPWM;
  lift.controller=MotionControlType::angle;
  lift.voltage_limit=6;
  lift.velocity_limit=10;
  lift.P_angle.P=10;
  lift.PID_velocity.P=0.2f;
  lift.PID_velocity.I=20;
  lift.PID_velocity.D=0;
  lift.LPF_velocity.Tf=0.01f;
  if (!lift.init()) {
    Serial.println("BLDC E4: lift.init()");
    bridge.disable();
    return;
  }
  digitalWrite(ENABLE_PIN,HIGH);
  powered=true;
  Serial.println("BLDC: GPIO2 EN -> HIGH, start kalibracji FOC");
  if (!lift.initFOC()) {
    motorOff();
    Serial.println("BLDC E5: initFOC(), sprawdz VM, nSLEEP/nRESET, EN, U/V/W i ruch enkodera");
    bridge.disable();
    return;
  }
  motorOff();
  encoder.update();
  zeroAngle=float(lift.sensor_direction)*encoder.getAngle();
  motorReady=encoderPresent() && digitalRead(FAULT_PIN)==HIGH;
  if (!motorReady) Serial.printf("BLDC E6: po FOC I2C kod=%u nFAULT=%u\n",encoderError,digitalRead(FAULT_PIN));
  lastProbe=millis();
}

bool atLanding() {
  return motorReady && fabsf(positionRad-floorNow*FLOOR_RAD)<=LANDING_TOL;
}

void readPosition() {
  if (!motorReady) return;
  if (digitalRead(FAULT_PIN)==LOW ||
      (millis()-lastProbe>=25 && !encoderPresent())) {
    motorOff();
    motorReady=false;
    Serial.println("Blad DRV8313 lub AS5600. Reset symulacji.");
    return;
  }
  if (millis()-lastProbe>=25) lastProbe=millis();
  encoder.update();
  positionRad=float(lift.sensor_direction)*encoder.getAngle()-zeroAngle;
  if (!isfinite(positionRad) || positionRad < -1 || positionRad > 3*FLOOR_RAD+1) {
    motorOff();
    motorReady=false;
    Serial.println("Pozycja poza zakresem");
  }
}
bool seenRequest = false;
uint32_t lastToken = 0;
byte lastFloor = 0, lastResult = 1;

// Wpisz wspolczynnik impulsow ADC na niuton po kalibracji kazdej belki.
constexpr float countsPerNewton[2] = {0.0f, 0.0f};
struct ForceChannel {
  bool seen = false;
  bool tared = false;
  float filtered = 0, zero = 0;
  uint32_t timestamp = 0;
};
ForceChannel force[2];
byte hxFlags = 0;
bool hxHealthy[2] = {false,false};

struct Event { uint32_t time; const char* message; };
Event events[16] = {};
byte eventIndex = 0, eventCount = 0;
void logEvent(const char* message) {
  events[eventIndex] = {millis(), message};
  eventIndex = (eventIndex+1)%16;
  if (eventCount < 16) ++eventCount;
  Serial.println(message);
}

bool moving() { return motion==UP || motion==DOWN; }
bool canSelect() { return connected && stopKnown && !stopped && doorKnown; }
bool doorFault() {
  if (!doorKnown) return false;
  uint32_t now = millis();
  for (int i=0; i<2; ++i) {
    byte pair = (doors >> (i*2)) & 3;
    if (pair==3 || (pair==0 && now-intermediateSince[i]>=DOOR_MS)) return true;
  }
  return false;
}

byte beamMask=0, hxFlagsPacket=0, lastSequence=0;
bool sensorKnown=false, doorRequest=false;
uint32_t lastSensor=0;

bool safetyOnline() {
  return canReady && connected && millis()-lastRx<LINK_MS &&
         sensorKnown && millis()-lastSensor<STATUS_MS;
}
bool forceReady() { return safetyOnline() && (hxFlagsPacket&1); }
bool pressureLimitReached() { return hxFlagsPacket&2; }
bool laserClearNow() { return safetyOnline() && beamMask==3; }
bool doorwayClear() { return laserClearNow(); }
bool bothClosedNow() { return safetyOnline() && doors==6; }
bool bothOpenNow() { return safetyOnline() && doors==9; }

// Wylacznie makieta. Wyjscia rygli HIGH = wysun.
// Zewnetrzne rezystory pull-down musza utrzymac wylaczenie przy resecie.
constexpr byte SERVO_L = 13, SERVO_R = 14, LOCK_L = 11, LOCK_R = 12;
constexpr int LEFT_CLOSED = 30, LEFT_OPEN = 150;
constexpr int RIGHT_CLOSED = 150, RIGHT_OPEN = 30;
constexpr uint32_t TRAVEL_MS = 2300, RETRY_MS = 1500, COOL_OFF_MS = 250;
constexpr uint32_t LOCK_SETTLE_MS = 250;
constexpr byte MAX_RETRIES = 3;
enum DoorPhase { DISABLED, UNLOCKING, OPENING, OPEN, RETRY, CLOSING, LOCKING, LOCKED, FAULT };
DoorPhase phase = DISABLED;
Servo leftDoor, rightDoor;
uint32_t phaseAt = 0;
byte retries = 0;
bool lockPower = false;

void powerLocks(bool on) {
  digitalWrite(LOCK_L, on ? HIGH : LOW);
  digitalWrite(LOCK_R, on ? HIGH : LOW);
  lockPower = on;
}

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

void changePhase(byte next) {
  phase = static_cast<DoorPhase>(next);
  phaseAt = millis();
  Serial.printf("Drzwi: %s\n",doorStateName(phase));
}

// 0 = otwarte, 120 = zamkniete. Kat zadany, bez sprzezenia z serwa.
constexpr int STROKE = LEFT_OPEN - LEFT_CLOSED;
static_assert(STROKE==120 && RIGHT_CLOSED-RIGHT_OPEN==120, "Skok drzwi");
constexpr uint32_t MS_PER_DEGREE = 10;
int travel = 0, travelStart = 0;
bool passedMiddle = false;
bool fromClosed = false;

void driveAt(int degrees) {
  travel = degrees;
  leftDoor.write(LEFT_OPEN - travel);
  rightDoor.write(RIGHT_OPEN + travel);
}

bool advanceDoor(bool closing, uint32_t elapsed) {
  if (doors==0) passedMiddle=true;
  int distance = int(elapsed/MS_PER_DEGREE);
  int next = closing ? travelStart+distance : travelStart-distance;
  if (next<0) next=0;
  if (next>STROKE) next=STROKE;
  if (travel!=next) driveAt(next);
  return travel==(closing ? STROKE : 0) && passedMiddle;
}

bool attachDoors() {
  if (!leftDoor.attached()) leftDoor.attach(SERVO_L);
  if (!rightDoor.attached()) rightDoor.attach(SERVO_R);
  return leftDoor.attached() && rightDoor.attached();
}

void doorFault(const char* reason) {
  powerLocks(false);
  if (leftDoor.attached()) leftDoor.detach();
  if (rightDoor.attached()) rightDoor.detach();
  if (phase!=FAULT) Serial.println(reason);
  changePhase(FAULT);
}

void startOpening(bool retry) {
  fromClosed = bothClosedNow() || phase==LOCKED || phase==LOCKING;
  if (fromClosed) travel=STROKE;
  if (phase==DISABLED || phase==FAULT) travel=bothOpenNow() ? 0 : STROKE;
  bool reversing = phase==CLOSING && !lockPower;
  powerLocks(false);
  if (retry && retries<255) ++retries;
  if (reversing) {
    travelStart=travel;
    passedMiddle=!fromClosed;
    changePhase(OPENING);
  } else changePhase(UNLOCKING);
}

void startClosing() {
  if (!bothOpenNow()) return;
  if (!laserClearNow() || !forceReady() || pressureLimitReached()) return;
  if (!attachDoors()) { doorFault("Brak PWM serw"); return; }
  driveAt(0);
  travelStart=0;
  passedMiddle=false;
  changePhase(CLOSING);
}


void doorButton(bool stoppedHere) {
  if (!doorRequest) return;
  doorRequest=false;
  if (!stoppedHere) return;
  if (phase==OPENING || phase==UNLOCKING) return;

  retries = 0;
  bool openAtRest = (phase==DISABLED || phase==FAULT) && bothOpenNow();
  if (phase==OPEN || phase==RETRY || openAtRest) {
    if (!laserClearNow() || !forceReady() || pressureLimitReached()) {
      Serial.println("Zamykanie zablokowane: bariera lub tensometr");
      return;
    }
    startClosing();
  } else {
    startOpening(false);
  }
}

void serviceDoor() {
  uint32_t now=millis();
  bool linkOK=safetyOnline() && !stopped && !doorFault();
  bool stoppedHere=linkOK && !moving() && atLanding();
  bool active=phase!=DISABLED && phase!=FAULT;
  if (active && !linkOK) {
    doorFault("Blad STOP lub lacznosci");
    return;
  }
  if (active && phase!=LOCKED && !stoppedHere) {
    doorFault("Ruch kabiny podczas obslugi drzwi");
    return;
  }
  if ((doors&3)==3 || (doors&12)==12) {
    if (phase!=FAULT) doorFault("Sprzeczne czujniki drzwi");
    return;
  }
  if (phase==DISABLED && stoppedHere && bothOpenNow()) {
    if (!attachDoors()) { doorFault("Brak PWM serw"); return; }
    driveAt(0);
    changePhase(OPEN);
  }
  if ((phase==OPEN || phase==RETRY) && doors!=9) {
    doorFault("Utrata potwierdzenia otwarcia");
    return;
  }
  doorButton(stoppedHere);

  now=millis();
  uint32_t elapsed=now-phaseAt;
  switch (phase) {
    case UNLOCKING:
      if (elapsed<COOL_OFF_MS) break;
      if (!attachDoors()) { doorFault("Brak PWM serw"); break; }
      travelStart=travel;
      passedMiddle=!fromClosed;
      driveAt(travel);
      changePhase(OPENING);
      break;
    case OPENING:
      if (advanceDoor(false,elapsed) && bothOpenNow()) {
        changePhase(retries && retries<=MAX_RETRIES ? RETRY : OPEN);
        if (retries>MAX_RETRIES) Serial.println("Limit ponowien. Drzwi pozostaja otwarte.");
      } else if (elapsed>=TRAVEL_MS) doorFault("Brak potwierdzenia otwarcia");
      break;
    case RETRY:
      if (!laserClearNow() || !forceReady() || pressureLimitReached()) phaseAt=now;
      else if (elapsed>=RETRY_MS) startClosing();
      break;
    case CLOSING:
    case LOCKING:
      if (!laserClearNow() || !forceReady() || pressureLimitReached()) {
        startOpening(true);
        break;
      }
      if (phase==CLOSING) {
        if (advanceDoor(true,elapsed) && bothClosedNow()) {
          powerLocks(true);
          changePhase(LOCKING);
        } else if (elapsed>=TRAVEL_MS) doorFault("Brak potwierdzenia zamkniecia");
      } else if (!bothClosedNow()) doorFault("Utrata krancowki podczas ryglowania");
      else if (elapsed>=LOCK_SETTLE_MS) changePhase(LOCKED);
      break;
    case LOCKED:
      if (!bothClosedNow() || !forceReady()) doorFault("Utrata potwierdzenia zamkniecia lub HX711");
      else if (stoppedHere && (!laserClearNow() || pressureLimitReached())) startOpening(true);
      break;
    default:
      break;
  }
}


bool driveLocked() { return phase==LOCKED && lockPower && bothClosedNow(); }
bool canMove() {
  return motorReady && canSelect() && driveLocked() && doorwayClear() && forceReady() &&
         !pressureLimitReached() && target!=NONE;
}

void haltSimulation() {
  motorOff();
  if (moving()) tx(0x201,0);
  motion = IDLE;
}


void supervise() {
  if (!canReady || millis()-lastRx>=LINK_MS) connected=false;
  if (!canReady || millis()-lastSensor>=STATUS_MS) sensorKnown=false;
  if (!safetyOnline()) {
    if (stopKnown) logEvent("Brak aktualnych danych CCU lub SCU");
    stopKnown=doorKnown=false;
    if (phase!=FAULT && phase!=DISABLED) doorFault("Brak lacznosci");
    doorRequest=false;
  }
  uint32_t now=millis();
  static bool previousDoorFault = false;
  bool fault = doorFault();
  if (fault != previousDoorFault) {
    previousDoorFault = fault;
    logEvent(fault ? "Drzwi: sprzeczne wskazania lub ponad 3 s w polozeniu posrednim"
                   : "Drzwi: alarm ustapil lub dane utracono");
  }
  if (!canSelect() || fault) {
    doorRequest=false;
    haltSimulation();
    motion = BLOCKED;
    queue = 0;
    target = NONE;
    if (seenRequest || !atLanding()) automatic=false;
    // Po odrzuceniu stare zadanie nie moze ponownie trafic do kolejki.
    lastResult = 1;
  } else if (moving() && !canMove()) {
    haltSimulation();
    automatic = false;
    logEvent("Przerwano symulowana jazde: drzwi lub bariera");
  }
  for (int side=0; side<2; ++side) {
    auto& channel = force[side];
    bool healthy = connected && channel.seen && !(hxFlags&(1<<side)) &&
                   now-channel.timestamp<1000;
    if (!healthy) channel.seen = false;
    if (healthy==hxHealthy[side]) continue;
    hxHealthy[side] = healthy;
    if (side==0) logEvent(healthy ? "HX lewy: dane" : "HX lewy: brak danych");
    else logEvent(healthy ? "HX prawy: dane" : "HX prawy: brak danych");
  }
}

void handleRequest(byte len, byte* data) {
  if (len!=5 || data[4]>3) return;
  uint32_t token = unpack32(data);
  byte floor = data[4];
  if (!seenRequest || token!=lastToken || floor!=lastFloor) {
    seenRequest = true;
    lastToken = token;
    lastFloor = floor;
    lastResult = canSelect() && !doorFault() ? 0 : 1;
    if (lastResult==0) {
      queue |= 1<<floor;
      if (target==NONE) target=floor;
    }
  }
  byte response[6];
  pack32(response, token);
  response[4] = floor;
  response[5] = lastResult;
  sendFrame(0x202, 6, response);
}

void handleFrame(unsigned long id, byte len, byte* data) {
  if (id==0x100) {
    handleRequest(len, data);
    return;
  }
  if (id==0x103 || id==0x104) {
    if (len!=4 || !connected) return;
    auto& channel = force[id-0x103];
    float raw = static_cast<int32_t>(unpack32(data));
    if (channel.seen) channel.filtered += 0.25f*(raw-channel.filtered);
    else channel.filtered = raw;
    channel.seen = true;
    channel.timestamp = millis();
    return;
  }

  if (id==0x300 && len==1 && data[0]==1) heartbeatRx();
  if (id==0x110 && len==1 && data[0]==1 && safetyOnline() && !moving() && atLanding() && !stopped)
    doorRequest=true;
  if (id!=0x080 || len!=6 || data[1]>1 || data[2]>15 ||
      data[3]>3 || data[4]>1 || data[5]>1) return;
  if (sensorKnown && data[0]==lastSequence) return;
  lastSequence=data[0];
  lastSensor=millis();
  sensorKnown=true;
  if (!connected) return;
  if (!stopKnown || stopped!=bool(data[1])) logEvent(data[1]?"STOP":"STOP zwolniony");
  stopped=data[1];
  stopKnown=true;
  for (int side=0;side<2;++side) {
    byte mask=3<<(side*2);
    if (!doorKnown || (doors&mask)!=(data[2]&mask)) intermediateSince[side]=lastSensor;
  }
  doors=data[2];
  doorKnown=true;
  beamMask=data[3];
  hxFlagsPacket=data[4] | (data[5]<<1);
  supervise();
  serviceDoor();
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


void reportFloor(byte floor) {
  floorNow = floor;
  tx(0x200, floor);
  if (floor!=target) return;
  queue &= ~(1<<floor);
  target = NONE;
  haltSimulation();
  Serial.printf("Osiagnieto pietro %u\n", floor);
}

void startTrip(bool up) {
  if (!canMove() || up!=(target*FLOOR_RAD>positionRad) || (atLanding() && target==floorNow)) {
    Serial.println("Blokada jazdy lub niewlasciwy kierunek");
    return;
  }
  motion = up ? UP : DOWN;
  progressAngle=positionRad;
  lastProgress=millis();
  settling=false;
  lift.target=zeroAngle+target*FLOOR_RAD;
  digitalWrite(ENABLE_PIN,HIGH);
  lift.enable();
  powered=true;
  tx(0x201, up ? 1 : 2);
}

void serviceSimulation() {
  if (!canSelect() || doorFault()) return;
  if (target==NONE) {
    for (byte floor=0; floor<4; ++floor) {
      if (!(queue&(1<<floor))) continue;
      target = floor;
      break;
    }
  }
  if (!moving() && target==floorNow && atLanding()) {
    reportFloor(floorNow);
    return;
  }
  if (!moving()) {
    motion = target!=NONE && (doors!=0x06 || !doorwayClear() || !driveLocked()) ? WAIT_DOORS : IDLE;
    if (automatic && canMove()) startTrip(target*FLOOR_RAD>positionRad);
    return;
  }
  if (!canMove()) {
    haltSimulation();
    automatic=false;
    return;
  }
  lift.loopFOC();
  lift.move(zeroAngle+target*FLOOR_RAD);
  float error=fabsf(positionRad-target*FLOOR_RAD);
  uint32_t now=millis();
  if (motion==UP && floorNow+1<target && positionRad>=(floorNow+1)*FLOOR_RAD)
    reportFloor(floorNow+1);
  if (motion==DOWN && floorNow>target+1 && positionRad<=(floorNow-1)*FLOOR_RAD)
    reportFloor(floorNow-1);

  if (error<=LANDING_TOL && fabsf(lift.shaft_velocity)<0.15f) {
    if (!settling) stableSince=now;
    settling=true;
    if (now-stableSince>=150) reportFloor(target);
    return;
  }
  settling=false;
  if (fabsf(progressAngle-target*FLOOR_RAD)-error>0.02f) {
    lastProgress=now;
    progressAngle=positionRad;
  } else if (now-lastProgress>=2500) {
    haltSimulation();
    automatic=false;
    logEvent("BLDC: brak postepu do celu");
  }
}
void showStatus() {
  Serial.printf("BLDC=%u obroty=%.3f\n",motorReady,positionRad/6.2831853f);
  Serial.printf("Drzwi: %s\n",doorStateName(phase));
  Serial.printf("Wyjscia rygli gotowe: %u\n",driveLocked());
  Serial.printf("Bariera 8 cm=%s 80 cm=%s\n",
    !sensorKnown ? "brak danych" : (beamMask&1 ? "wolna" : "przerwana"),
    !sensorKnown ? "brak danych" : (beamMask&2 ? "wolna" : "przerwana"));
  const char* states[] = {"POSTOJ","CZEKAM NA DRZWI","GORA","DOL","BLOKADA"};
  Serial.printf("%s auto=%u CAN=%u STOP_OK=%u STOP=%u DRZWI_OK=%u MASKA=%02X PIETRO=%u CEL=%u KOLEJKA=%02X TX_ERR=%lu RX_ERR=%lu\n",
    states[motion], automatic, connected, stopKnown, stopped, doorKnown, doors,
    floorNow, target, queue, (unsigned long)txErrors, (unsigned long)rxErrors);
  for (int i=0; i<2; ++i) {
    Serial.printf("HX %c: ", i ? 'P' : 'L');
    if (!hxHealthy[i]) Serial.println("brak swiezych danych");
    else if (!force[i].tared) Serial.printf("%.1f ADC\n", force[i].filtered);
    else {
      float delta = force[i].filtered-force[i].zero;
      if (countsPerNewton[i]!=0) Serial.printf("%.2f N\n", delta/countsPerNewton[i]);
      else Serial.printf("%.1f ADC po tarowaniu\n", delta);
    }
  }
}

void serialTest() {
  if (!Serial.available()) return;
  char command = Serial.read();
  if (command=='u' || command=='d') {
    if (!moving()) startTrip(command=='u');
  } else if (command=='s') {
    automatic = false;
    haltSimulation();
  } else if (command=='a') {
    automatic = canSelect() && !doorFault() && !automatic;
    if (!automatic) haltSimulation();
    Serial.printf("Tryb auto=%u\n", automatic);
  } else if (command=='l' || command=='p') {
    byte side = command=='l' ? 0 : 1;
    if (!hxHealthy[side]) Serial.println("Tarowanie: brak danych");
    else {
      force[side].zero = force[side].filtered;
      force[side].tared = true;
      logEvent(side ? "Wytarowano HX prawy" : "Wytarowano HX lewy");
    }
  } else if (command=='j') {
    for (byte i=0; i<eventCount; ++i) {
      const auto& event = events[(eventIndex+16-eventCount+i)%16];
      Serial.printf("%lu ms  %s\n", (unsigned long)event.time, event.message);
    }
  } else if (command=='?') showStatus();
  else if (command=='e' || command=='r') tx(0x203, command=='e');
}


void setup() {


  pinMode(LOCK_L,OUTPUT);
  pinMode(LOCK_R,OUTPUT);
  powerLocks(false);
  Serial.begin(115200);
  SimpleFOCDebug::enable(&Serial);
  lift.useMonitoring(Serial);
  initLift();
  Serial.println(motorReady ? "GM2804 OK, parter" : "Blad inicjalizacji BLDC / AS5600");
  SPI.begin(18,16,17,15);
  initBus();
}

void loop() {
  readPosition();
  bool online=serviceBus();
  supervise();
  serviceDoor();
  if (online) receiveCAN();
  supervise();
  serviceDoor();
  serialTest();
  if (!online) return;
  serviceSimulation();
  if (millis()-lastTx>=HB_MS) {
    lastTx=millis();
    byte status[]={floorNow,byte(motion==UP ? 1 : motion==DOWN ? 2 : 0),
                   byte(phase),queue,byte(!canSelect() || doorFault()),target,byte(!atLanding())};
    sendFrame(0x301,7,status);
  }
}








