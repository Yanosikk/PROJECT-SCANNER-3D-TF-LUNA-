// Skaner LiDAR v4 WiFi: NEMA17 (pan -180..+180 tam i z powrotem, A4988 1/16) + SG90 (tilt) + TF-Luna + TCST1103.
// Strona WWW (http://192.168.4.1 w trybie AP) z podgladem 3D na zywo; ten sam skan idzie tez na USB.
//
// Flaga = luk 180 deg na glowicy. Czujnik zasloniety dla pan w (-180, 0], odsloniety dla (0, 180).
// Pan 0 = krawedz luku -> stan czujnika mowi, w ktora strone jechac; bazowanie nigdy nie przekracza pol obrotu.
//
// Komendy (USB 115200 albo WebSocket, linie konczone \n):
//   H                                   bazowanie na krawedzi flagi
//   S p0 p1 dp t0 t1 dt n [tryb pauza bazuj minEcho pewneEcho minCm maxCm]
//                                       skan, np. S -180 180 1 -30 60 2 3
//                                       tryb 0 = wiersze (silnik przemiata), 1 = kolumny (serwo przemiata)
//                                       pauza = ms przed pomiarem, bazuj 1 = zawsze bazuj przed skanem
//                                       filtr: ramki z echem < minEcho albo poza minCm..maxCm odrzucone,
//                                       punkt = mediana; "niepewny" gdy echo < pewneEcho albo ramki sie rozjezdzaja
//   P kat | T kat                       obrot pan / tilt [deg]
//   K                                   parkowanie (pan 0, tilt 0)
//   X                                   STOP (na USB kazdy znak w trakcie ruchu tez zatrzymuje)
//   R | O | ?                           odczyt Luny | stan transoptora | informacje (WiFi, adres strony)
//   Tester: J kroki [pol-okres_us]      ruch silnika o +-kroki (3200 = obrot)
//           E 1 | E 0                   silnik wlaczony na stale | wylaczony (znow sam sie wylacza po bezczynnosci)
//           A kat                       serwo wprost 0..180 (bez plynnego dojazdu)
// Wyjscie na USB jak w v2: "P,pan,tilt,dist_cm,amp", "# ..." komunikaty, "# END" na koniec skanu
// (skan_pc\skan_pc.py dziala bez zmian).
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <esp_system.h>
#include <SHA1Builder.h>
#include "strona.h"

// ================= WIFI - ZMIEN TUTAJ =================
const char *AP_SSID  = "SKANER";      // siec, ktora tworzy skaner
const char *AP_PASS  = "skaner123";   // min. 8 znakow; "" = siec bez hasla
const char *STA_SSID = "";            // nazwa domowej sieci - jesli wpisana, skaner najpierw probuje sie do niej podlaczyc
const char *STA_PASS = "";
const char *HOSTNAME = "skaner";      // w sieci domowej: http://skaner.local
constexpr wifi_power_t WIFI_TX_POWER = WIFI_POWER_11dBm;   // nizsza moc = mniejsze skoki pradu (brownout)

// ================= PINY (sprawdzone na sprzecie) =================
constexpr int PIN_ENABLE  = 3;   // A4988 ENABLE (LOW = wlaczony), na PCB brak podciagniecia
constexpr int PIN_STEP    = 8;
constexpr int PIN_DIR     = 1;
constexpr int PIN_SERVO   = 0;
constexpr int PIN_LUNA_RX = 7;   // <- TX Luny
constexpr int PIN_LUNA_TX = 6;   // -> RX Luny
constexpr int PIN_OPTO    = 21;  // HIGH = zasloniety

// ================= MECHANIKA =================
constexpr long  STEPS_PER_REV = 3200;
constexpr float STEPS_PER_DEG = STEPS_PER_REV / 360.0f;
constexpr bool  DIR_POSITIVE  = true;   // zmien, jesli "Pan +90" obraca glowice zgodnie z zegarem (patrzac z gory)
constexpr long  PAN_LIMIT_STEPS = STEPS_PER_REV / 2;   // +-180 deg od krawedzi - nigdy dalej (przewody)
constexpr float HOME_MAX_DEG  = 185.0f;
constexpr uint32_t US_START = 1500, US_FAST = 500, US_SCAN = 600, US_SLOW = 2000, US_EDGE = 4000;  // pol-okres kroku
constexpr long  RAMP_STEPS = 40;
constexpr uint32_t MOTOR_IDLE_OFF_MS = 1500;   // silnik wylaczany po bezczynnosci (cisza, nie grzeje sie)

constexpr int SERVO_CENTER = 90, TILT_SIGN = 1;
constexpr int SERVO_MIN = 20, SERVO_MAX = 160;   // tilt +-70 deg
constexpr int TILT_LIMIT = min(SERVO_CENTER - SERVO_MIN, SERVO_MAX - SERVO_CENTER);
constexpr uint32_t SERVO_STEP_MS = 8, ROW_SETTLE_MS = 250, COL_SETTLE_MS = 40;
constexpr uint32_t SERVO_IDLE_OFF_MS = 3000;   // brak impulsow PWM = serwo nie brzeczy

constexpr uint16_t MIN_AMP = 100;              // slabsze echo Luny = brak pomiaru (odczyt R i status)
struct Filter { float minAmp = 100, okAmp = 500, minCm = 20, maxCm = 800; };   // domyslne; strona ustawia przy kazdym skanie
Filter filt;
constexpr float LATERAL_M = 0.0477f, LENS_FWD_M = 0.0115f;   // Luna 47,7 mm w bok od osi pan, soczewka 11,5 mm przed osia tilt
constexpr uint32_t MAX_POINTS = 20000;         // punkty trzymane w pamieci (strona i tak dostaje wszystkie na zywo)

// ================= STAN =================
enum State : uint8_t { IDLE, HOMING, SCANNING, MOVING };
const char *STATE_NAME[] = {"GOTOWY", "BAZOWANIE", "SKAN", "RUCH"};
volatile State state = IDLE;
volatile long panSteps = 0;
volatile bool homed = false, motorOn = false, servoOn = false, stopReq = false, motorHold = false;
volatile int servoAngle = SERVO_CENTER;
volatile uint32_t lastActMs = 0;

struct Pt { int16_t pan; int16_t tilt10; uint16_t mm; uint16_t amp; uint8_t sure; };   // pan w krokach, mm = 0: brak echa
Pt *pts = nullptr;
uint32_t ptsCap = 0;
volatile uint32_t ptsCount = 0, scanTotal = 0, scanId = 0, scanStartMs = 0, scanEndMs = 0;

constexpr int CMD_ARGS = 14;
struct Cmd { char type; float v[CMD_ARGS]; };
QueueHandle_t cmdQ;

HardwareSerial LunaSerial(1);
struct LunaFrame { uint16_t dist, amp; float temp; };
constexpr int LUNA_RING = 16;
LunaFrame lunaRing[LUNA_RING];
volatile uint32_t lunaSeq = 0, lunaMs = 0;
portMUX_TYPE lunaMux = portMUX_INITIALIZER_UNLOCKED;

WebServer web(80);
WiFiServer wsServer(81);
String ipStr = "-", wifiInfo = "-";

// ================= WYJSCIE (USB + log na stronie) =================
SemaphoreHandle_t outMux;
constexpr int MSG_RING = 8;
char msgRing[MSG_RING][112];
volatile uint32_t msgSeq = 0;

void out(const char *fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  xSemaphoreTake(outMux, portMAX_DELAY);
  Serial0.print(buf);
  if (Serial) Serial.print(buf);
  if (buf[0] != 'P') {
    char *m = msgRing[msgSeq % MSG_RING];
    strlcpy(m, buf, sizeof msgRing[0]);
    m[strcspn(m, "\r\n")] = 0;
    msgSeq = msgSeq + 1;
  }
  xSemaphoreGive(outMux);
}

const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "wlaczenie zasilania";
    case ESP_RST_SW: return "programowy";
    case ESP_RST_PANIC: return "BLAD PROGRAMU";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT - za niskie zasilanie 5V/3.3V";
    case ESP_RST_EXT: return "przycisk RESET / linia RTS";
    case ESP_RST_USB: return "USB (wgrywanie/otwarcie portu)";
    default: return "inny";
  }
}

// ================= TF-LUNA (osobne zadanie, czyta ciagle) =================
void lunaTask(void *) {
  uint8_t b[9];
  int i = 0;
  for (;;) {
    while (LunaSerial.available()) {
      uint8_t c = LunaSerial.read();
      if (i < 2) { if (c == 0x59) b[i++] = c; else i = 0; continue; }
      b[i++] = c;
      if (i < 9) continue;
      i = 0;
      uint8_t cs = 0;
      for (int k = 0; k < 8; k++) cs += b[k];
      if (cs != b[8]) continue;
      portENTER_CRITICAL(&lunaMux);
      LunaFrame &f = lunaRing[(lunaSeq + 1) % LUNA_RING];
      f.dist = b[2] | (b[3] << 8);
      f.amp = b[4] | (b[5] << 8);
      f.temp = (b[6] | (b[7] << 8)) / 8.0f - 256.0f;
      lunaSeq = lunaSeq + 1;
      lunaMs = millis();
      portEXIT_CRITICAL(&lunaMux);
    }
    vTaskDelay(2);
  }
}

bool lunaLatest(LunaFrame &f) {
  portENTER_CRITICAL(&lunaMux);
  f = lunaRing[lunaSeq % LUNA_RING];
  bool fresh = lunaSeq > 0 && millis() - lunaMs < 500;
  portEXIT_CRITICAL(&lunaMux);
  return fresh;
}

bool frameValid(const LunaFrame &f) { return f.amp >= MIN_AMP && f.amp != 65535 && f.dist > 0; }

// Pauza na uspokojenie glowicy, pominiecie ramki zlapanej czesciowo w ruchu, potem n kolejnych ramek.
// Odrzuca ramki ze slabym/przesterowanym echem i spoza zakresu, wynik = mediana, gdy przeszla co najmniej polowa.
// Niepewny: srednie echo < okAmp albo ramki rozjezdzaja sie o > max(3 cm, 3 %) - typowe dla krawedzi, lustra, ekranu.
bool measure(int n, uint32_t settleMs, float &mm, float &amp, bool &sure) {
  delay(settleMs);
  uint32_t start = lunaSeq;
  uint32_t t0 = millis();
  while (lunaSeq < start + 1 + n) {
    if (stopReq || millis() - t0 > 20UL * (n + 2) + 100) break;
    delay(1);
  }
  uint16_t ds[20];
  float sa = 0;
  int got = 0;
  portENTER_CRITICAL(&lunaMux);
  uint32_t last = lunaSeq;
  for (uint32_t s = start + 2; s <= start + 1 + n && s <= last && got < 20; s++) {
    if (last - s >= LUNA_RING) continue;
    const LunaFrame &f = lunaRing[s % LUNA_RING];
    if (f.amp < filt.minAmp || f.amp == 65535 || f.dist < filt.minCm || f.dist > filt.maxCm) continue;
    ds[got++] = f.dist;
    sa += f.amp;
  }
  portEXIT_CRITICAL(&lunaMux);
  if (!got || got * 2 < n) return false;
  std::sort(ds, ds + got);
  float med = (got % 2) ? ds[got / 2] : (ds[got / 2 - 1] + ds[got / 2]) / 2.0f;
  mm = med * 10.0f;
  amp = sa / got;
  sure = amp >= filt.okAmp && (ds[got - 1] - ds[0]) <= max(3.0f, 0.03f * med);
  return true;
}

// ================= SILNIK, TRANSOPTOR, SERWO =================
void motor(bool on) {
  digitalWrite(PIN_ENABLE, on ? LOW : HIGH);
  if (on && !motorOn) delay(3);
  motorOn = on;
}

// LM393 bez histerezy - na krawedzi wyjscie moze drgac, wiec glosowanie z 5 odczytow
bool optoBlocked() {
  int h = 0;
  for (int i = 0; i < 5; i++) { h += digitalRead(PIN_OPTO); delayMicroseconds(40); }
  return h >= 3;
}

uint32_t lastYieldUs = 0;

void stepOnce(bool positive, uint32_t halfUs) {
  digitalWrite(PIN_DIR, (positive == DIR_POSITIVE) ? HIGH : LOW);
  digitalWrite(PIN_STEP, HIGH);
  delayMicroseconds(halfUs);
  digitalWrite(PIN_STEP, LOW);
  delayMicroseconds(halfUs);
  panSteps += positive ? 1 : -1;
  if (micros() - lastYieldUs > 8000) { vTaskDelay(1); lastYieldUs = micros(); }   // WiFi i strona dzialaja w trakcie ruchu
}

bool moveTo(long target, uint32_t halfUs) {
  target = constrain(target, -PAN_LIMIT_STEPS, PAN_LIMIT_STEPS);
  motor(true);
  long total = labs(target - panSteps);
  for (long done = 0; panSteps != target; done++) {
    if (stopReq) return false;
    long r = min(done, total - done);
    uint32_t us = r >= RAMP_STEPS ? halfUs : US_START - (long)(US_START - halfUs) * r / RAMP_STEPS;
    stepOnce(target > panSteps, max(us, halfUs));
  }
  lastActMs = millis();
  return true;
}

// jedzie w strone `positive`, az stan czujnika == want; false po maxDeg albo po STOP
bool seek(bool positive, bool want, float maxDeg, uint32_t us) {
  long n = 0, maxN = lroundf(maxDeg * STEPS_PER_DEG);
  while (optoBlocked() != want) {
    if (stopReq || ++n > maxN) return false;
    stepOnce(positive, us);
  }
  return true;
}

void servoWrite(int angle) { ledcWrite(PIN_SERVO, ((uint32_t)map(angle, 0, 180, 500, 2400) * 16383UL) / 20000UL); }

void servoOff() { ledcWrite(PIN_SERVO, 0); servoOn = false; }

void tiltTo(float deg) {
  int target = constrain((int)lroundf(SERVO_CENTER + TILT_SIGN * deg), SERVO_MIN, SERVO_MAX);
  if (!servoOn) { servoWrite(servoAngle); servoOn = true; delay(40); }
  while (servoAngle != target && !stopReq) {
    servoAngle += target > servoAngle ? 1 : -1;
    servoWrite(servoAngle);
    delay(SERVO_STEP_MS);
  }
  lastActMs = millis();
}

float tiltNow() { return (float)(servoAngle - SERVO_CENTER) / TILT_SIGN; }
float panDeg() { return panSteps / STEPS_PER_DEG; }

// ================= BAZOWANIE =================
// Krawedz domowa = przejscie zasloniety -> odsloniety przy ruchu w strone +. Ostatni dojazd zawsze z tej samej strony.
bool doHome() {
  state = HOMING;
  motor(true);
  bool ok = optoBlocked() ? seek(true, false, HOME_MAX_DEG, US_FAST)    // jestesmy w (-180, 0]
                          : seek(false, true, HOME_MAX_DEG, US_FAST);   // jestesmy w (0, 180)
  if (!ok) {
    if (!stopReq) out("ERR nie znaleziono krawedzi flagi w %.0f st. (komenda O, trymer, luk w szczelinie?)\n", HOME_MAX_DEG);
    homed = false;
    return false;
  }
  for (int i = 0; i < lroundf(4 * STEPS_PER_DEG) && !stopReq; i++) stepOnce(false, US_SLOW);
  if (stopReq) { homed = false; return false; }
  if (!optoBlocked() || !seek(true, false, 8, US_EDGE)) {
    out("ERR krawedz niepowtarzalna (drgania? sprawdz trymer)\n");
    homed = false;
    return false;
  }
  panSteps = 0;
  homed = true;
  lastActMs = millis();
  out("HOME OK (pan=0 na krawedzi luku)\n");
  return true;
}

// Po skanie: powrot do krawedzi z tej samej strony co przy bazowaniu -> ile krokow zgubiono
void checkHome() {
  if (!moveTo(lroundf(-4 * STEPS_PER_DEG), US_FAST)) return;
  if (!optoBlocked()) { out("# kontrola: czujnik odsloniety przy -4 st. - duza utrata krokow, zrob Bazuj\n"); homed = false; return; }
  long before = panSteps;
  if (seek(true, false, 10, US_EDGE)) {
    out("# blad pozycji po skanie: %ld krokow (%.2f st.)\n", panSteps, panDeg());
    panSteps = 0;
  } else {
    panSteps = before;
    if (!stopReq) out("# kontrola: nie znaleziono krawedzi w 10 st.\n");
  }
  moveTo(0, US_FAST);
}

// ================= SKAN =================
void storePoint(float mm, float amp, bool ok, bool sure) {
  float tilt = tiltNow();
  if (ok) out("P,%.3f,%.1f,%.1f,%.0f\n", panDeg(), tilt, mm / 10.0f, amp);
  else out("P,%.3f,%.1f,nan,0\n", panDeg(), tilt);
  if (ptsCap) {
    Pt &p = pts[ptsCount % ptsCap];
    p.pan = (int16_t)panSteps;
    p.tilt10 = (int16_t)lroundf(tilt * 10);
    p.mm = ok ? (uint16_t)min(lroundf(mm), 65535L) : 0;
    p.amp = ok ? (uint16_t)min(lroundf(amp), 65535L) : 0;
    p.sure = ok && sure;
  }
  ptsCount = ptsCount + 1;
}

void doScan(const Cmd &c) {
  float p0 = constrain(c.v[0], -180.0f, 180.0f), p1 = constrain(c.v[1], -180.0f, 180.0f), dp = fabsf(c.v[2]);
  float t0 = constrain(c.v[3], (float)-TILT_LIMIT, (float)TILT_LIMIT), t1 = constrain(c.v[4], (float)-TILT_LIMIT, (float)TILT_LIMIT);
  float dt = fabsf(c.v[5]);
  int n = constrain((int)c.v[6], 1, 20);
  bool columns = c.v[7] >= 0.5f;
  uint32_t settle = constrain((long)c.v[8], 0L, 1000L);
  bool alwaysHome = c.v[9] >= 0.5f;
  filt.minAmp = constrain(c.v[10], 0.0f, 30000.0f);
  filt.okAmp = constrain(c.v[11], filt.minAmp, 60000.0f);
  filt.minCm = constrain(c.v[12], 0.0f, 1200.0f);
  filt.maxCm = constrain(c.v[13], filt.minCm + 1, 1200.0f);
  if (dp * STEPS_PER_DEG < 0.99f || dt < 1.0f || p1 < p0 || t1 < t0) {
    out("ERR zle parametry (krok pan >= %.3f st., krok tilt >= 1 st., od <= do)\n", 1 / STEPS_PER_DEG);
    out("# END\n");
    return;
  }
  if ((alwaysHome || !homed) && !doHome()) { out("ERR skan przerwany - brak bazowania\n# END\n"); return; }
  state = SCANNING;
  int nPan = (int)floorf((p1 - p0) / dp + 1e-3f) + 1;
  int nTilt = (int)floorf((t1 - t0) / dt + 1e-3f) + 1;
  ptsCount = 0;
  scanTotal = (uint32_t)nPan * nTilt;
  scanStartMs = millis();
  scanEndMs = 0;
  scanId = scanId + 1;
  out("# START pan %.2f..%.2f/%.2f tilt %.1f..%.1f/%.1f n=%d tryb=%s punktow=%lu\n", p0, p1, dp, t0, t1, dt, n,
      columns ? "kolumny" : "wiersze", scanTotal);
  out("# filtr: echo >= %.0f (pewne >= %.0f), odleglosc %.0f..%.0f cm, mediana\n", filt.minAmp, filt.okAmp, filt.minCm, filt.maxCm);
  if (scanTotal > ptsCap) out("# pamiec skanera: ostatnie %lu punktow; calosc zapisuje strona i USB\n", ptsCap);
  out("# kolumny: P,pan_deg,tilt_deg,dist_cm,amp\n");
  auto panAt = [&](int i) { return lroundf((p0 + i * dp) * STEPS_PER_DEG); };
  float mm = 0, amp = 0;
  bool sure = false;
  if (!columns) {
    // wiersze: tilt stały, pan raz w jedna, raz w druga strone (serwo zawsze dojezdza od dolu)
    for (int r = 0; r < nTilt && !stopReq; r++) {
      tiltTo(t0 + r * dt);
      delay(ROW_SETTLE_MS);
      for (int k = 0; k < nPan && !stopReq; k++) {
        int i = (r % 2 == 0) ? k : nPan - 1 - k;
        if (!moveTo(panAt(i), US_SCAN)) break;
        bool ok = measure(n, settle, mm, amp, sure);
        if (!stopReq) storePoint(mm, amp, ok, sure);
      }
      out("# wiersz %d/%d, %lus\n", r + 1, nTilt, (millis() - scanStartMs) / 1000);
    }
  } else {
    // kolumny: pan jedzie raz od p0 do p1, serwo przemiata tilt na przemian w gore i w dol
    for (int k = 0; k < nPan && !stopReq; k++) {
      if (!moveTo(panAt(k), US_SCAN)) break;
      for (int j = 0; j < nTilt && !stopReq; j++) {
        int r = (k % 2 == 0) ? j : nTilt - 1 - j;
        tiltTo(t0 + r * dt);
        bool ok = measure(n, settle + COL_SETTLE_MS, mm, amp, sure);
        if (!stopReq) storePoint(mm, amp, ok, sure);
      }
      if (k % 30 == 29) out("# kolumna %d/%d, %lus\n", k + 1, nPan, (millis() - scanStartMs) / 1000);
    }
  }
  scanEndMs = millis();
  if (stopReq) {
    out("# PRZERWANO po %lu punktach\n", ptsCount);
  } else {
    tiltTo(0);
    checkHome();
    out("# KONIEC: %lu punktow w %lus\n", ptsCount, (scanEndMs - scanStartMs) / 1000);
  }
  out("# END\n");
}

// ================= ZADANIE RUCHU =================
void motionTask(void *) {
  Cmd c;
  for (;;) {
    if (xQueueReceive(cmdQ, &c, pdMS_TO_TICKS(50)) == pdTRUE) {
      stopReq = false;
      switch (c.type) {
        case 'H': doHome(); break;
        case 'S': doScan(c); break;
        case 'P':
          state = MOVING;
          if (!homed) out("ERR najpierw Bazuj (H)\n");
          else if (moveTo(lroundf(constrain(c.v[0], -180.0f, 180.0f) * STEPS_PER_DEG), US_FAST)) out("OK pan=%.2f\n", panDeg());
          break;
        case 'T':
          state = MOVING;
          tiltTo(c.v[0]);
          out("OK tilt=%.0f (serwo %d)\n", tiltNow(), servoAngle);
          break;
        case 'K':
          state = MOVING;
          tiltTo(0);
          if (!homed) out("ERR najpierw Bazuj (H)\n");
          else if (moveTo(0, US_FAST)) out("OK zaparkowano w 0\n");
          break;
        case 'J': {
          // bez bazowania limit +-180 liczy sie od pozycji przy wlaczeniu zasilania
          state = MOVING;
          long steps = constrain(lroundf(c.v[0]), -STEPS_PER_REV, STEPS_PER_REV);
          uint32_t us = c.v[1] >= 200 ? constrain((long)c.v[1], 200L, 5000L) : US_FAST;
          long target = panSteps + steps;
          if (labs(target) > PAN_LIMIT_STEPS) out("# limit +-180 st. (przewody) - ruch skrocony\n");
          if (moveTo(target, us)) out("OK pan=%.2f st. (%ld krokow)%s\n", panDeg(), panSteps, homed ? "" : " - bez bazowania");
          break;
        }
      }
      state = IDLE;
      lastActMs = millis();
      stopReq = false;
    } else {
      if (motorOn && !motorHold && millis() - lastActMs > MOTOR_IDLE_OFF_MS) motor(false);
      if (servoOn && millis() - lastActMs > SERVO_IDLE_OFF_MS) servoOff();
    }
  }
}

// ================= KOMENDY =================
void stopNow() {
  stopReq = true;
  xQueueReset(cmdQ);
  out("# STOP\n");
}

void info() {
  out("# SKANER v4 WiFi | %s | strona: http://%s (lub http://%s.local)\n", wifiInfo.c_str(), ipStr.c_str(), HOSTNAME);
  out("# stan=%s zbazowany=%d pan=%.2f tilt=%.0f pamiec=%lu pkt. Komendy: H S P T K X R O ? J E A\n", STATE_NAME[state],
      homed, panDeg(), tiltNow(), ptsCap);
}

void handleCommand(String line) {
  line.trim();
  if (!line.length()) return;
  char c = toupper(line[0]);
  Filter def;
  float v[CMD_ARGS] = {-180, 180, 1, -30, 60, 2, 3, 0, 30, 0, def.minAmp, def.okAmp, def.minCm, def.maxCm};
  int cnt = sscanf(line.c_str() + 1, "%f %f %f %f %f %f %f %f %f %f %f %f %f %f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5],
                   &v[6], &v[7], &v[8], &v[9], &v[10], &v[11], &v[12], &v[13]);
  switch (c) {
    case '?': info(); return;
    case 'X': stopNow(); return;
    case 'O': out("OK opto=%d (%s)\n", optoBlocked(), optoBlocked() ? "zasloniety" : "odsloniety"); return;
    case 'R': {
      LunaFrame f;
      if (lunaLatest(f)) out("OK dist=%u cm amp=%u temp=%.1f%s\n", f.dist, f.amp, f.temp, frameValid(f) ? "" : " (za slabe echo)");
      else out("ERR brak ramek z TF-Luna (RX=GPIO7, 5V, pin5 Luny niepodlaczony)\n");
      return;
    }
  }
  if (!strchr("HSPTKJEA", c)) { out("ERR nieznana komenda (H S P T K X R O ? J E A)\n"); return; }
  if (strchr("PTJEA", c) && cnt < 1) { out("ERR podaj liczbe, np. %c 90\n", c); return; }
  if (c == 'E' || c == 'A') {
    if (state != IDLE) { out("ERR zajety - najpierw Stop (X)\n"); return; }
    if (c == 'E') {
      motorHold = v[0] != 0;
      motor(motorHold);
      lastActMs = millis();
      out("OK silnik %s\n", motorHold ? "WLACZONY na stale (trzyma pozycje)" : "wylaczony");
    } else {
      servoAngle = constrain((int)lroundf(v[0]), 0, 180);
      servoWrite(servoAngle);
      servoOn = true;
      lastActMs = millis();
    }
    return;
  }
  Cmd cmd;
  cmd.type = c;
  memcpy(cmd.v, v, sizeof v);
  if (state != IDLE || xQueueSend(cmdQ, &cmd, 0) != pdTRUE) out("ERR zajety - najpierw Stop (X)\n");
}

void readPort(Stream &s, String &buf) {
  while (s.available()) {
    char ch = s.read();
    if (ch == '\n' || ch == '\r') {
      if (buf.length()) {
        char c = toupper(buf[0]);
        if (state != IDLE && !strchr("?ROA", c)) stopNow();   // jak w v2: dowolna komenda w trakcie = przerwij
        else handleCommand(buf);
      }
      buf = "";
    } else if (buf.length() < 80) buf += ch;
  }
}

// ================= WEBSOCKET (port 81, bez zewnetrznych bibliotek) =================
struct WsClient { WiFiClient c; bool open = false, live = false; uint32_t scan = 0xFFFFFFFF, sent = 0, msg = 0; uint8_t rx[160]; int rxLen = 0; };
constexpr int WS_MAX = 3;
WsClient wsc[WS_MAX];
static uint8_t wsFrame[6200];

bool wsSend(WsClient &w, const char *data, size_t len) {
  if (len > sizeof wsFrame - 4) return false;
  size_t h;
  wsFrame[0] = 0x81;
  if (len < 126) { wsFrame[1] = len; h = 2; }
  else { wsFrame[1] = 126; wsFrame[2] = len >> 8; wsFrame[3] = len & 0xFF; h = 4; }
  memcpy(wsFrame + h, data, len);
  if (w.c.write(wsFrame, h + len) != h + len) { w.c.stop(); w.open = false; return false; }
  return true;
}

void wsAccept() {
  WiFiClient nc = wsServer.accept();
  if (!nc) return;
  String key;
  uint32_t t0 = millis();
  String l;
  while (millis() - t0 < 1500 && nc.connected()) {
    if (!nc.available()) { delay(1); continue; }
    char ch = nc.read();
    if (ch == '\r') continue;
    if (ch != '\n') { if (l.length() < 200) l += ch; continue; }
    if (!l.length()) break;
    if (l.length() > 18 && l.substring(0, 18).equalsIgnoreCase("Sec-WebSocket-Key:")) { key = l.substring(18); key.trim(); }
    l = "";
  }
  int slot = -1;
  for (int i = 0; i < WS_MAX; i++) if (!wsc[i].open || !wsc[i].c.connected()) { slot = i; break; }
  if (!key.length() || slot < 0) { nc.print("HTTP/1.1 503 Busy\r\n\r\n"); nc.stop(); return; }
  key += "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
  SHA1Builder sha1;
  sha1.begin();
  sha1.add(key);
  sha1.calculate();
  uint8_t sha[21] = {0};
  sha1.getBytes(sha);
  static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  char acc[29];
  for (int i = 0, o = 0; i < 21; i += 3) {
    uint32_t v = (sha[i] << 16) | (sha[i + 1] << 8) | (i + 2 < 21 ? sha[i + 2] : 0);
    acc[o++] = B64[(v >> 18) & 63];
    acc[o++] = B64[(v >> 12) & 63];
    acc[o++] = B64[(v >> 6) & 63];
    acc[o++] = B64[v & 63];
  }
  acc[27] = '=';
  acc[28] = 0;
  nc.printf("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: %s\r\n\r\n", acc);
  nc.setNoDelay(true);
  WsClient &w = wsc[slot];
  if (w.c) w.c.stop();
  w.c = nc;
  w.open = true;
  w.live = false;
  w.scan = 0xFFFFFFFF;
  w.sent = 0;
  w.msg = msgSeq;
  w.rxLen = 0;
  char cfg[160];
  int n = snprintf(cfg, sizeof cfg, "{\"t\":\"c\",\"lat\":%.4f,\"fwd\":%.4f,\"cap\":%lu,\"tl\":%d,\"spd\":%.4f}", LATERAL_M,
                   LENS_FWD_M, ptsCap, TILT_LIMIT, STEPS_PER_DEG);
  wsSend(w, cfg, n);
}

// ramki od przegladarki (zawsze maskowane): tekst = komenda, 8 = zamkniecie, 9 = ping
void wsReceive(WsClient &w) {
  while (w.c.available() && w.rxLen < (int)sizeof w.rx) w.rx[w.rxLen++] = w.c.read();
  while (w.rxLen >= 2) {
    uint8_t op = w.rx[0] & 0x0F;
    size_t len = w.rx[1] & 0x7F, h = 2;
    if (len == 126) { if (w.rxLen < 4) return; len = (w.rx[2] << 8) | w.rx[3]; h = 4; }
    else if (len == 127) { w.c.stop(); w.open = false; return; }
    bool masked = w.rx[1] & 0x80;
    if (masked) h += 4;
    if (h + len > sizeof w.rx) { w.c.stop(); w.open = false; return; }
    if ((size_t)w.rxLen < h + len) return;
    uint8_t *p = w.rx + h;
    if (masked) for (size_t i = 0; i < len; i++) p[i] ^= w.rx[h - 4 + (i & 3)];
    if (op == 0x1 && len >= 1 && toupper(p[0]) == 'Q') w.live = p[len - 1] == '1';   // "Q 1" = tester: Luna 20x/s
    else if (op == 0x1) { String s; s.concat((const char *)p, len); handleCommand(s); }
    else if (op == 0x8) { w.c.stop(); w.open = false; return; }
    else if (op == 0x9) { uint8_t pong[2 + 125]; pong[0] = 0x8A; pong[1] = len; memcpy(pong + 2, p, len); w.c.write(pong, 2 + len); }
    memmove(w.rx, w.rx + h + len, w.rxLen - (h + len));
    w.rxLen -= h + len;
  }
}

void wsLoop() {
  static uint32_t lastStatus = 0, lastLive = 0, lastLiveSeq = 0;
  static char buf[6000], st[400], lv[120];
  wsAccept();
  bool doStatus = millis() - lastStatus >= 250;
  int sl = 0, ll = 0;
  if (millis() - lastLive >= 50) {
    lastLive = millis();
    LunaFrame f;
    bool lok = lunaLatest(f);
    uint32_t seq = lunaSeq;
    if (seq != lastLiveSeq || !lok) {
      lastLiveSeq = seq;
      ll = snprintf(lv, sizeof lv, "{\"t\":\"l\",\"ok\":%d,\"d\":%u,\"a\":%u,\"tc\":%.1f,\"o\":%d,\"ps\":%ld}", lok, f.dist,
                    f.amp, f.temp, optoBlocked(), panSteps);
    }
  }
  if (doStatus) {
    lastStatus = millis();
    LunaFrame f;
    bool lok = lunaLatest(f);
    uint32_t el = scanStartMs ? ((scanEndMs ? scanEndMs : millis()) - scanStartMs) / 1000 : 0;
    sl = snprintf(st, sizeof st,
                  "{\"t\":\"s\",\"st\":\"%s\",\"h\":%d,\"pan\":%.2f,\"tilt\":%.1f,\"o\":%d,\"m\":%d,\"sv\":%d,\"lok\":%d,"
                  "\"d\":%u,\"a\":%u,\"tc\":%.1f,\"n\":%lu,\"tot\":%lu,\"el\":%lu,\"scan\":%lu,\"ip\":\"%s\","
                  "\"ps\":%ld,\"sa\":%d,\"hold\":%d}",
                  STATE_NAME[state], homed, panDeg(), tiltNow(), optoBlocked(), motorOn, servoOn, lok, f.dist, f.amp,
                  f.temp, ptsCount, scanTotal, el, scanId, ipStr.c_str(), panSteps, servoAngle, motorHold);
  }
  for (int i = 0; i < WS_MAX; i++) {
    WsClient &w = wsc[i];
    if (!w.open) continue;
    if (!w.c.connected()) { w.c.stop(); w.open = false; continue; }
    wsReceive(w);
    if (!w.open) continue;
    if (doStatus && !wsSend(w, st, sl)) continue;
    if (ll && w.live && !wsSend(w, lv, ll)) continue;
    char tmp[200];
    while (w.msg < msgSeq) {
      if (msgSeq - w.msg > MSG_RING) w.msg = msgSeq - MSG_RING;
      const char *m = msgRing[w.msg % MSG_RING];
      int n = snprintf(tmp, sizeof tmp, "{\"t\":\"m\",\"m\":\"");
      for (const char *q = m; *q && n < (int)sizeof tmp - 4; q++) {
        if (*q == '"' || *q == '\\') tmp[n++] = '\\';
        tmp[n++] = *q;
      }
      n += snprintf(tmp + n, sizeof tmp - n, "\"}");
      w.msg++;
      if (!wsSend(w, tmp, n)) break;
    }
    if (!w.open) continue;
    uint32_t sid = scanId, cnt = ptsCount;
    if (w.scan != sid) {
      int n = snprintf(tmp, sizeof tmp, "{\"t\":\"new\",\"scan\":%lu}", sid);
      if (!wsSend(w, tmp, n)) continue;
      w.scan = sid;
      w.sent = 0;
    }
    if (!ptsCap) continue;
    if (cnt > ptsCap && w.sent < cnt - ptsCap) w.sent = cnt - ptsCap;
    if (w.sent < cnt) {
      int n = snprintf(buf, sizeof buf, "{\"t\":\"p\",\"i\":%lu,\"d\":[", w.sent);
      int k = 0;
      while (w.sent < cnt && k < 200 && n < (int)sizeof buf - 48) {
        const Pt &p = pts[w.sent % ptsCap];
        n += snprintf(buf + n, sizeof buf - n, "%s%.3f,%.1f,%u,%u,%u", k ? "," : "", p.pan / STEPS_PER_DEG, p.tilt10 / 10.0f,
                      p.mm, p.amp, p.sure);
        w.sent++;
        k++;
      }
      n += snprintf(buf + n, sizeof buf - n, "]}");
      wsSend(w, buf, n);
    }
  }
}

// ================= HTTP =================
bool ptValid(const Pt &p) { return p.mm > 0; }   // filtr echa i odleglosci zrobiony juz przy pomiarze

void ptXYZ(const Pt &p, float &x, float &y, float &z) {
  float pr = p.pan / STEPS_PER_DEG * DEG_TO_RAD, tr = p.tilt10 / 10.0f * DEG_TO_RAD, r = LENS_FWD_M + p.mm / 1000.0f;
  float ct = cosf(tr), cp = cosf(pr), sp = sinf(pr);
  x = -sp * LATERAL_M + ct * cp * r;
  y = cp * LATERAL_M + ct * sp * r;
  z = sinf(tr) * r;
}

void sendCloud(bool ply) {
  uint32_t cnt = ptsCount, first = cnt > ptsCap ? cnt - ptsCap : 0, valid = 0;
  for (uint32_t i = first; i < cnt && ptsCap; i++) valid += ptValid(pts[i % ptsCap]);
  web.setContentLength(CONTENT_LENGTH_UNKNOWN);
  web.sendHeader("Content-Disposition", ply ? "attachment; filename=\"skan.ply\"" : "attachment; filename=\"skan.csv\"");
  web.send(200, ply ? "application/octet-stream" : "text/csv", "");
  String chunk;
  chunk.reserve(2400);
  if (ply) chunk = "ply\nformat ascii 1.0\nelement vertex " + String(valid) +
                   "\nproperty float x\nproperty float y\nproperty float z\nproperty float amp\nproperty uchar pewny\nend_header\n";
  else chunk = "x,y,z,pan_deg,tilt_deg,dist_cm,amp,pewny\n";
  char line[96];
  for (uint32_t i = first; i < cnt && ptsCap; i++) {
    const Pt &p = pts[i % ptsCap];
    if (!ptValid(p)) continue;
    float x, y, z;
    ptXYZ(p, x, y, z);
    if (ply) snprintf(line, sizeof line, "%.4f %.4f %.4f %u %u\n", x, y, z, p.amp, p.sure);
    else snprintf(line, sizeof line, "%.4f,%.4f,%.4f,%.3f,%.1f,%.1f,%u,%u\n", x, y, z, p.pan / STEPS_PER_DEG, p.tilt10 / 10.0f,
                  p.mm / 10.0f, p.amp, p.sure);
    chunk += line;
    if (chunk.length() > 2000) { web.sendContent(chunk); chunk = ""; }
  }
  if (chunk.length()) web.sendContent(chunk);
  web.sendContent("");
}

// ================= START =================
void wifiStart() {
  bool sta = false;
  if (strlen(STA_SSID)) {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(HOSTNAME);
    WiFi.begin(STA_SSID, STA_PASS);
    out("# lacze z siecia %s ...\n", STA_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(250);
    sta = WiFi.status() == WL_CONNECTED;
    if (sta) { ipStr = WiFi.localIP().toString(); wifiInfo = String("siec domowa ") + STA_SSID; }
    else { out("# nie udalo sie - uruchamiam wlasna siec %s\n", AP_SSID); WiFi.disconnect(true); }
  }
  if (!sta) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, strlen(AP_PASS) >= 8 ? AP_PASS : nullptr);
    ipStr = WiFi.softAPIP().toString();
    wifiInfo = String("WiFi ") + AP_SSID + (strlen(AP_PASS) >= 8 ? String(", haslo ") + AP_PASS : String(", bez hasla"));
  }
  WiFi.setTxPower(WIFI_TX_POWER);
  WiFi.setSleep(false);
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
}

void setup() {
  // najpierw silnik OFF - zanim cokolwiek innego
  pinMode(PIN_ENABLE, OUTPUT);
  digitalWrite(PIN_ENABLE, HIGH);
  pinMode(PIN_STEP, OUTPUT);
  digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT);
  digitalWrite(PIN_DIR, LOW);
  pinMode(PIN_OPTO, INPUT_PULLDOWN);

  outMux = xSemaphoreCreateMutex();
  cmdQ = xQueueCreate(1, sizeof(Cmd));
  Serial.setTxTimeoutMs(0);
  Serial.begin(115200);
  Serial0.begin(115200);
  ledcAttach(PIN_SERVO, 50, 14);
  servoWrite(SERVO_CENTER);
  servoOn = true;
  lastActMs = millis();
  LunaSerial.setRxBufferSize(1024);
  LunaSerial.begin(115200, SERIAL_8N1, PIN_LUNA_RX, PIN_LUNA_TX);
  out("B,%s\n", resetReason());

  wifiStart();
  for (uint32_t c = MAX_POINTS; c >= 2000 && !pts; c -= 2000)
    if (ESP.getMaxAllocHeap() > c * sizeof(Pt) + 50000) { pts = (Pt *)malloc(c * sizeof(Pt)); if (pts) ptsCap = c; }

  web.on("/", [] { web.send(200, "text/html; charset=utf-8", PAGE); });
  web.on("/scan.csv", [] { sendCloud(false); });
  web.on("/scan.ply", [] { sendCloud(true); });
  web.onNotFound([] { web.sendHeader("Location", "/"); web.send(302, "text/plain", ""); });
  web.begin();
  wsServer.begin();

  xTaskCreate(lunaTask, "luna", 3072, nullptr, 3, nullptr);
  xTaskCreate(motionTask, "ruch", 6144, nullptr, 2, nullptr);
  info();
}

void loop() {
  static String b0, b1;
  readPort(Serial, b0);
  readPort(Serial0, b1);
  web.handleClient();
  wsLoop();
  delay(2);
}
