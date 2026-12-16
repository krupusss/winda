
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>

constexpr int PIETRA[] = {41, 40, 39, 38}; 
constexpr int SDA_LCD = 5, SCL_LCD = 4;
constexpr int K1 = 6, K2 = 7, SERWO = 8, WZNOW = 9, STOP_NC = 10;
constexpr int CEWKI[] = {11, 12, 13, 14};     // ULN2003 IN1..IN4
constexpr int TRIG = 15, ECHO = 16, BUZER = 17;

constexpr int KROKI = 4096;                
constexpr uint32_t KROK_US = 1500;         
constexpr uint32_t DRZWI_MS = 15;          
constexpr uint32_t POSTOJ_MS = 5000;
constexpr int PROG_CM = 20;
LiquidCrystal_I2C lcd(0x27, 20, 4);
Servo drzwi;

enum Stan { POSTOJ, JAZDA, OTWIERANIE, OTWARTE, ZAMYKANIE };
Stan stan = POSTOJ;
bool awaria = false, zamkniete = false;
bool kolejka[4] = {};
int pietro = 0, kierunek = 1, krokiOdPietra = 0, kat = 0;
uint32_t ostatniKrok, ruchDrzwi, otwarto, brakStyku, stopCzas, dzwonek;
bool dzwoni = false;


struct Przycisk {
  bool ostatni = false, stabilny = false;
  uint32_t zmiana = 0;
  bool nacisniety(int pin, uint32_t teraz) {
    bool stanPinu = digitalRead(pin) == LOW;
    if (stanPinu != ostatni) {
      ostatni = stanPinu;
      zmiana = teraz;
    }
    if (ostatni == stabilny || teraz - zmiana < 25) return false;
    stabilny = ostatni;
    return stabilny;
  }
};
Przycisk wybor[4], wznow;


volatile uint32_t poczatekEcha, szerokoscEcha;
volatile bool echoTrwa = false;
int odleglosc = -1;                        
bool impuls = false;

void IRAM_ATTR zboczeEcha() {
  uint32_t t = micros();
  if (digitalRead(ECHO)) {
    poczatekEcha = t;
    echoTrwa = true;
  } else if (echoTrwa) {
    szerokoscEcha = t - poczatekEcha;
    echoTrwa = false;
  }
}

void zmierz(uint32_t teraz) {
  static uint32_t startMs, startUs;
  static bool czekam = false;
  if (impuls) {
    if (micros() - startUs >= 12) {
      digitalWrite(TRIG, LOW);
      impuls = false;
    }
  } else if (czekam) {
    uint32_t us = szerokoscEcha;
    if (us || teraz - startMs >= 35) {
      odleglosc = (us >= 100 && us <= 24000) ? int((us + 29) / 58) : -1;
      czekam = false;
    }
  } else if (teraz - startMs >= 65) {
    startMs = teraz;
    echoTrwa = false;
    szerokoscEcha = 0;
    czekam = impuls = true;
    digitalWrite(TRIG, HIGH);
    startUs = micros();
  }
}



void ustawFaze(int faza) {
  const byte maska[] = {1, 3, 2, 6, 4, 12, 8, 9};
  for (int i = 0; i < 4; i++) digitalWrite(CEWKI[i], (maska[faza] >> i) & 1);
}

bool cosPrzedNami(int znak) {
  for (int i = pietro + znak; i >= 0 && i < 4; i += znak)
    if (kolejka[i]) return true;
  return false;
}

void otwieraj(uint32_t teraz) {
  stan = OTWIERANIE;
  ruchDrzwi = teraz;
}

void jedz(uint32_t teraz) {
  static int faza = 0;
  if (micros() - ostatniKrok < KROK_US) return;
 
  if (!zamkniete || digitalRead(K1) || digitalRead(K2) || digitalRead(STOP_NC)) {
    awaria = true;
    return;
  }
  faza = (faza + kierunek + 8) % 8;
  ustawFaze(faza);
  ostatniKrok = micros();
  if (++krokiOdPietra < KROKI) return;
  krokiOdPietra = 0;
  pietro += kierunek;
  if (kolejka[pietro]) {
    kolejka[pietro] = false;
    digitalWrite(BUZER, HIGH);
    dzwoni = true;
    dzwonek = teraz;
    otwieraj(teraz);
  }
}

void steruj(uint32_t teraz) {
  
  if (stan != JAZDA && kolejka[pietro]) {
    kolejka[pietro] = false;
    if (stan == OTWARTE) otwarto = teraz;
    else if (stan != OTWIERANIE) otwieraj(teraz);
  }

  switch (stan) {
    case POSTOJ:
      if (!zamkniete || kat != 0) break;
      if (!cosPrzedNami(kierunek)) {
        if (!cosPrzedNami(-kierunek)) break;
        kierunek = -kierunek;
      }
      stan = JAZDA;
      ostatniKrok = micros();
      break;
    case JAZDA:
      jedz(teraz);
      break;
    case OTWIERANIE:
      if (teraz - ruchDrzwi < DRZWI_MS) break;
      ruchDrzwi = teraz;
      if (kat < 90) drzwi.write(++kat);
      if (kat == 90) {
        stan = OTWARTE;
        otwarto = teraz;
      }
      break;
    case OTWARTE:
      if (teraz - otwarto >= POSTOJ_MS && odleglosc > PROG_CM) {
        stan = ZAMYKANIE;
        ruchDrzwi = teraz;
      }
      break;
    case ZAMYKANIE:
      if (odleglosc <= PROG_CM) {          
        otwieraj(teraz);
      } else if (teraz - ruchDrzwi >= DRZWI_MS) {
        ruchDrzwi = teraz;
        drzwi.write(--kat);
        if (kat == 0) {
          stan = POSTOJ;
          brakStyku = teraz;               
          zamkniete = false;
        }
      }
      break;
  }
}


void ekran(uint32_t teraz) {
  static char poprzedni[4][20] = {};
  static uint32_t odswiezono;
  static int indeks = 0;
  if (teraz - odswiezono < 5 || impuls) return;
  odswiezono = teraz;
  const char* opis[] = {"Zamkniete", "Jazda", "Otwieranie", "Otwarte", "Zamykanie"};
  const char* ruch = awaria ? "STOP" : stan != JAZDA ? "Postoj" :
                     kierunek > 0 ? "Gora" : "Dol";
  char w[4][21];
  snprintf(w[0], 21, "Pietro %d   %-9s", pietro, ruch);
  snprintf(w[1], 21, "K1:%d K2:%d  Kat:%3d", !digitalRead(K1), !digitalRead(K2), kat);
  const char* info = opis[stan];
  if (awaria) info = digitalRead(STOP_NC) ? "Zwolnij STOP" :
      (stan == JAZDA && !zamkniete ? "Sprawdz K1 i K2" : "Nacisnij WZNOW");
  else if (stan == POSTOJ && !zamkniete) info = "Czekam na K1 i K2";
  else if (stan == OTWARTE || stan == OTWIERANIE) {
    if (odleglosc < 0) info = "Brak echa HC-SR04P";
    else if (odleglosc <= PROG_CM) info = "Przeszkoda";
  }
  snprintf(w[2], 21, "%s", info);
  snprintf(w[3], 21, "Zgloszenia: %c %c %c %c", kolejka[0]?'0':'-', kolejka[1]?'1':'-',
           kolejka[2]?'2':'-', kolejka[3]?'3':'-');
  for (int i = 0; i < 80; i++) {
    int r = indeks / 20, k = indeks % 20;
    indeks = (indeks + 1) % 80;
    char znak = k < int(strlen(w[r])) ? w[r][k] : ' ';
    if (poprzedni[r][k] == znak) continue;
    lcd.setCursor(k, r);
    lcd.write(znak);
    poprzedni[r][k] = znak;
    break;
  }
}

void setup() {
  for (int pin : PIETRA) pinMode(pin, INPUT_PULLUP);
  for (int pin : CEWKI) pinMode(pin, OUTPUT);
  pinMode(K1, INPUT_PULLUP);
  pinMode(K2, INPUT_PULLUP);
  pinMode(STOP_NC, INPUT_PULLUP);
  pinMode(WZNOW, INPUT_PULLUP);
  pinMode(BUZER, OUTPUT);
  digitalWrite(BUZER, LOW);
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(ECHO), zboczeEcha, CHANGE);
  ustawFaze(0);
  drzwi.attach(SERWO, 544, 2400);
  drzwi.write(0);
  Wire.begin(SDA_LCD, SCL_LCD);
  lcd.init();
  lcd.backlight();
  brakStyku = millis();
}

void loop() {
  uint32_t teraz = millis();
  bool stop = digitalRead(STOP_NC) == HIGH;
  if (stop) stopCzas = teraz;
  if (digitalRead(K1) || digitalRead(K2)) brakStyku = teraz;
  
  zamkniete = teraz - brakStyku >= 50;
  if (stop || (stan == JAZDA && !zamkniete)) awaria = true;

  for (int i = 0; i < 4; i++)
    if (wybor[i].nacisniety(PIETRA[i], teraz)) kolejka[i] = true;
  bool reset = wznow.nacisniety(WZNOW, teraz);
  if (awaria && reset && !stop && teraz - stopCzas >= 50 &&
      (stan != JAZDA || zamkniete)) {
    awaria = false;
    ostatniKrok = micros();
    if (stan == ZAMYKANIE || stan == OTWARTE) otwieraj(teraz);
  }

  zmierz(teraz);
  if (!awaria) steruj(teraz);
  if (dzwoni && (awaria || teraz - dzwonek >= 250)) {
    digitalWrite(BUZER, LOW);
    dzwoni = false;
  }
  ekran(teraz);
}
