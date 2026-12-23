// Sentinelle v4 (gyroscope, score de confiance, auto-test, OTA)
// Sentinelle v3 - compatible avec l'appli web GitHub (BLE) ET MIT App Inventor (Bluetooth classique)
// Carte : ESP32 Dev Module, Partition Scheme = "Huge APP" (obligatoire : les deux Bluetooth ensemble sont gros)
// Si ca plante au demarrage : mets USE_BLE ou USE_SPP a 0 pour n'utiliser qu'un seul Bluetooth.
// ESP32 + MPU6050 + buzzer + bouton
// Reconnait : CHUTE, nid de poule, bosse, choc lateral, choc fort
#include <Wire.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_sleep.h>
#if defined(__has_include)
#if __has_include("modele.h")
#include "modele.h"
#define HAVE_MODEL 1
#endif
#endif
#ifndef HAVE_MODEL
#define HAVE_MODEL 0
#define MODEL_N 0
#endif
#define USE_BLE 1   // 1 = appli web GitHub
#define USE_SPP 1   // 1 = appli MIT App Inventor
#if USE_SPP
#include "BluetoothSerial.h"
#endif

#define SDA_PIN 21
#define SCL_PIN 22
#define BTN_PIN 4
#define BUZ_PIN 25
#define BTN2_PIN 27   // 2e bouton (vers GND)
#define BAT_PIN 34    // mesure batterie (pont 100k/100k)
#define VCHG_PIN 35   // detection du chargeur USB (pont 100k/100k)
#define WAKE_PIN 33   // INT du MPU6050 : reveille l'ESP32 de la veille profonde
#define LED_PIN 2
#define MPU 0x68
#define MAXH 10
#define SVC_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define TX_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
#define USE_OTA 0   // 1 = mise a jour sans fil (partition "Minimal SPIFFS" + remplis le WiFi ci-dessous)
#if USE_OTA
#include <WiFi.h>
#include <ArduinoOTA.h>
const char* WIFI_SSID = "MON_WIFI"; const char* WIFI_PASS = "MON_MOT_DE_PASSE";
void otaMode() {   // bouton maintenu a l'allumage : WiFi + mise a jour, sans Bluetooth, pendant 5 min
  WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID, WIFI_PASS);
  ArduinoOTA.setHostname("sentinelle"); ArduinoOTA.begin();
  unsigned long t0 = millis();
  while (millis() - t0 < 300000UL) { ArduinoOTA.handle(); digitalWrite(2, (millis() / 150) % 2); delay(5); }
  ESP.restart();
}
#endif
enum { CHUTE, NID, BOSSE, LATERAL, CHOC };

float seuilG = 3.0; uint16_t dureeS = 15; bool armed = true, confirmOn = true;
Preferences prefs;
bool alarmOn, inEvent, bleOn, pHist, pCfg, synced, lastBtn, btnIgn;
unsigned long alarmStart, lockUntil, evStart, ffLast, lowStart, lastSample, lastLive, btnStart, durLast;
uint32_t tOff;
float rx = 0, ry = 0, rz = 1, lx = 0, ly = 0, lz = 1;   // rx..rz = gravite au repos (reference)
float peak, vf, sx, sy, sz, sg, sg2, livePeak;
int sn; uint8_t over;
float gyroMag, gyroHold, gyroPk; uint8_t score; bool selfOk;
uint8_t powerMode, buzType, btn2Mode;   // choisis depuis l'appli : alimentation, buzzer, bouton 2
bool lowBatWarned, lastBtn2, btn2Ign, plugged; int batPct, batMv, batRaw; float batCal = 1.0;
unsigned long lastBat, restartAt, btn2Start;
float spdNow, spdEvent = -1; unsigned long spdAt;      // vitesse GPS envoyee par le telephone (km/h)
int curSrc, pairSrc; bool authBle, authSpp, pairing, unpairDone; unsigned long pairUntil;   // appairage securise
bool sleepOn, woke, safeMode, modelOn; unsigned long lastAct; uint8_t crashCount;
RTC_DATA_ATTR float rtcRef[3]; RTC_DATA_ATTR bool rtcValid, rtcTheft, rtcSelfOk;   // gardes pendant la veille
unsigned long fallAt, sppAskUntil;   // chute en attente d'annulation ; telephone App Inventor a confirmer
BLECharacteristic *txC;
bool bleC, sppC;
#if USE_SPP
BluetoothSerial SerialBT;
volatile bool sppNew; uint8_t sppMac[6];
void sppEvent(esp_spp_cb_event_t e, esp_spp_cb_param_t *p) { if (e == ESP_SPP_SRV_OPEN_EVT) { memcpy(sppMac, p->srv_open.rem_bda, 6); sppNew = true; } }
#endif
bool theft; unsigned long theftArm; uint8_t tcount, fails; unsigned long resendAt; String resendMsg;
uint8_t pre[100], rec[250], preI, half, recType; int recN; bool recOn, recReady, pRec; float pairMax;

uint32_t epoch() { return synced ? tOff + millis() / 1000 : 0; }
void txTo(int src, String s) {   // envoi vers un seul telephone (0 = BLE, 1 = Bluetooth classique)
#if USE_BLE
  if (src == 0 && bleC) { txC->setValue((uint8_t*)s.c_str(), s.length()); txC->notify(); }
#endif
#if USE_SPP
  if (src == 1 && sppC) { SerialBT.print(s); SerialBT.write('\n'); }
#endif
}
void tx(String s) { if (bleC && authBle) txTo(0, s); if (sppC && authSpp) txTo(1, s); }   // seulement les telephones appaires
void sendCfg() { tx("C:" + String(seuilG, 1) + "," + String(dureeS) + "," + String(armed ? 1 : 0) + "," + String(confirmOn ? 1 : 0) + "," + String(theft ? 1 : 0)); tx("Z:" + String(selfOk ? 1 : 0)); tx("W:" + String(powerMode) + "," + String(buzType) + "," + String(btn2Mode)); tx("Y:" + String(sleepOn ? 1 : 0)); tx("I:" + String(modelOn ? 1 : 0) + "," + String((HAVE_MODEL && MODEL_N > 0) ? 1 : 0)); lastBat = 0; }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#define TONE_ATTACH() ledcAttach(BUZ_PIN, 2000, 8)
#define TONE(f) ledcWriteTone(BUZ_PIN, f)
#else
#define TONE_ATTACH() do { ledcSetup(0, 2000, 8); ledcAttachPin(BUZ_PIN, 0); } while (0)
#define TONE(f) ledcWriteTone(0, f)
#endif
void buzSet(bool on) {   // buzType : 0 = actif (2 broches ou module 3 broches classique), 1 = module 3 broches declenche a 0, 2 = passif
  if (buzType == 2) TONE(on ? (((millis() / 250) % 2) ? 2800 : 2000) : 0);
  else digitalWrite(BUZ_PIN, (buzType == 1) ? !on : on);
}
void beep(int ms) { buzSet(true); delay(ms); buzSet(false); }
void saveCfg() {
  prefs.putFloat("seuil", seuilG); prefs.putUShort("duree", dureeS);
  prefs.putBool("armed", armed); prefs.putBool("conf", confirmOn);
}

// ---- historique des chutes (memoire flash) ----
void saveEvent(float g) {
  uint8_t n = prefs.getUChar("n", 0);
  if (n >= MAXH) {
    for (uint8_t i = 1; i < n; i++) {
      prefs.putULong(("t" + String(i - 1)).c_str(), prefs.getULong(("t" + String(i)).c_str(), 0));
      prefs.putFloat(("g" + String(i - 1)).c_str(), prefs.getFloat(("g" + String(i)).c_str(), 0));
    }
    n = MAXH - 1;
  }
  prefs.putULong(("t" + String(n)).c_str(), epoch());
  prefs.putFloat(("g" + String(n)).c_str(), g);
  prefs.putUChar("n", n + 1);
}
void sendHist() {
  uint8_t n = prefs.getUChar("n", 0);
  tx("N:" + String(n));
  for (uint8_t i = 0; i < n; i++) {
    delay(40);
    tx("H:" + String(prefs.getULong(("t" + String(i)).c_str(), 0)) + "," +
       String(prefs.getFloat(("g" + String(i)).c_str(), 0), 1));
  }
}

// ---- alarme ----
void startAlarm(float g, bool save) {
  if (alarmOn) return;
  alarmOn = true; alarmStart = millis();
  if (save) { fallAt = millis(); saveEvent(g); resendMsg = "E:0," + String(epoch()) + "," + String(g, 1); tx(resendMsg); tx("Q:" + String(score)); resendAt = millis() + 800; }
  else tx("E:T");
}
void endAlarm(bool user);
void stopAlarm() { endAlarm(true); }
void endAlarm(bool user) {
  if (user) fallAt = 0;
  alarmOn = false; buzSet(false); digitalWrite(LED_PIN, LOW);
  lockUntil = millis() + 3000; over = 0; tx(user ? "OFF" : "END");   // OFF = coupee par une personne, END = fin de duree
}
void startTheft(float g) {   // antivol : le velo gare a bouge
  alarmOn = true; alarmStart = millis();
  tx("E:5," + String(epoch()) + "," + String(g, 1));
}
void updAlarm() {
  if (!alarmOn) return;
  unsigned long t = millis() - alarmStart;
  if (t > (unsigned long)dureeS * 1000UL) { endAlarm(false); return; }
  bool on = (t % 400) < 250;
  buzSet(on); digitalWrite(LED_PIN, on);
}

// ---- capteur ----
bool initMPU() {
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU); Wire.write(0x1C); Wire.write(0x18); Wire.endTransmission(); // +-16 g
  Wire.beginTransmission(MPU); Wire.write(0x1B); Wire.write(0x10); Wire.endTransmission(); // gyro +-1000 deg/s
  Wire.beginTransmission(MPU); Wire.write(0x38); Wire.write(0x00); Wire.endTransmission();   // plus d'interruption de mouvement
  Wire.beginTransmission(MPU); Wire.write(0x6C); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(MPU); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(); // filtre
  return true;
}
bool readAccel(float &ax, float &ay, float &az) {   // accelerometre + gyroscope en une lecture
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, 14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) { uint8_t h = Wire.read(), l = Wire.read(); v[i] = (h << 8) | l; }
  ax = v[0] / 2048.0; ay = v[1] / 2048.0; az = v[2] / 2048.0;
  float gx = v[4] / 32.8, gy = v[5] / 32.8, gz = v[6] / 32.8;      // degres par seconde
  gyroMag = sqrt(gx * gx + gy * gy + gz * gz);
  return true;
}

// ---- reconnaissance du choc ----
float fracVert(float ax, float ay, float az, float g) {   // 1 = choc vertical, 0 = choc de cote
  float rn = sqrt(rx * rx + ry * ry + rz * rz);
  return fabs(ax * rx + ay * ry + az * rz) / (rn * g + 1e-6);
}

#if HAVE_MODEL
int modelPredict(const float *x) {   // arbre de decision appris sur tes essais
  int n = 0, guard = 0;
  while (MODEL_F[n] >= 0 && guard++ < 32) n = (x[MODEL_F[n]] <= MODEL_T[n]) ? MODEL_L[n] : MODEL_R[n];
  return MODEL_C[n];
}
#endif
void finishEvent() {
  inEvent = false; lockUntil = millis() + 500;
  float tilt = 0, sd = 1;
  if (sn > 10) {                                  // etat du velo apres le choc
    float mx = sx / sn, my = sy / sn, mz = sz / sn, mg = sg / sn;
    sd = sqrt(fmaxf(sg2 / sn - mg * mg, 0));      // 0 = immobile
    float mn = sqrt(mx * mx + my * my + mz * mz) + 1e-6;
    float rn = sqrt(rx * rx + ry * ry + rz * rz) + 1e-6;
    tilt = acos(constrain((mx * rx + my * ry + mz * rz) / (mn * rn), -1.0f, 1.0f)) * 57.3;
  }
  bool ff = ffLast > 0 && (long)(evStart - ffLast) < 400;   // chute libre juste avant
  bool still = sd < 0.05;
  unsigned long dur = durLast - evStart;
  uint8_t type;
  // score de confiance de chute (0-100) : choc + inclinaison + immobilite + chute libre + rotation rapide
  float sc = fminf(25, 15 * peak / seuilG);
  sc += tilt > 70 ? 35 : tilt > 40 ? 28 : tilt > 25 ? 12 : 0;
  sc += still ? 15 : 0;
  sc += ff ? 10 : 0;
  sc += gyroPk > 500 ? 25 : gyroPk > 250 ? 18 : gyroPk > 120 ? 8 : 0;
  bool spdFresh = spdAt && (millis() - spdAt) < 2500;                 // contexte de vitesse (GPS du telephone)
  if (spdFresh && spdEvent >= 10 && spdNow < 2) sc += 20;            // il roulait puis arret net : tres suspect
  if (spdFresh && spdEvent >= 0 && spdEvent < 3) sc -= 10;           // choc a l'arret : moins suspect
  if (sc < 0) sc = 0;
  score = (uint8_t)fminf(sc, 100);
  if (peak >= seuilG) type = score >= 50 ? CHUTE : CHOC;
  else if (vf > 0.7) type = dur < 80 ? NID : BOSSE;
  else type = LATERAL;
  // mesures de l'evenement envoyees a l'appli (pour le tableau de bord, le banc d'essai et l'entrainement de l'IA)
  tx("F:" + String((int)(peak * 10)) + "," + String((int)dur) + "," + String((int)(vf * 100)) + "," + String((int)tilt));
  tx("J:" + String(constrain((int)(sd * 100), 0, 999)) + "," + String(ff ? 1 : 0) + "," + String((int)gyroPk) + "," + String((int)spdEvent) + "," + String(spdFresh ? (int)spdNow : -1));
#if HAVE_MODEL
  if (modelOn && MODEL_N > 0) {   // IA embarquee : securite, une chute tres probable selon les regles reste une chute
    float x[9] = {peak, (float)dur, vf, tilt, sd, (float)(ff ? 1 : 0), gyroPk, spdEvent, spdFresh ? spdNow : -1};
    int mt = modelPredict(x);
    if (mt == CHUTE || (type == CHUTE && score >= 85)) type = CHUTE; else if (type == CHUTE) type = CHOC; else type = mt;
  }
#endif
  recOn = false; recReady = true; recType = type;
  Serial.printf("type=%d pic=%.1fg incl=%.0f vert=%.2f duree=%lums immobile=%d chutelibre=%d gyro=%.0f score=%d\n",
                type, peak, tilt, vf, dur, still, ff, gyroPk, score);
  if (type == CHUTE) startAlarm(peak, true);
  else { tx("E:" + String(type) + "," + String(epoch()) + "," + String(peak, 1)); tx("Q:" + String(score)); }
}

void process(float ax, float ay, float az) {
  float g = sqrt(ax * ax + ay * ay + az * az);
  unsigned long now = millis();
  lx = ax; ly = ay; lz = az;
  if (fabs(g - 1) > 0.15 || gyroMag > 25) lastAct = now;   // le velo bouge : pas de veille
  gyroHold = fmaxf(gyroMag, gyroHold * 0.995f);   // rotation max recente (~0,5 s)
  if (g > livePeak) livePeak = g;
  if (theft) {   // mode antivol : le moindre deplacement declenche l'alarme
    if (now > theftArm && !alarmOn && now > lockUntil) {
      tcount = fabs(g - 1) > 0.25 ? tcount + 1 : 0;
      if (tcount >= 3) { tcount = 0; startTheft(g); }
    }
    return;
  }
  pairMax = fmaxf(pairMax, g);   // enregistrement brut : 1 valeur / 10 ms, en 1/10 de g
  if (++half >= 2) {
    half = 0; uint8_t v = (uint8_t)fminf(pairMax * 10, 255); pairMax = 0;
    pre[preI] = v; preI = (preI + 1) % 100;
    if (recOn && recN < 250) rec[recN++] = v;
  }
  if (g < 0.5) { if (!lowStart) lowStart = now; if (now - lowStart >= 30) ffLast = now; }
  else lowStart = 0;

  if (!inEvent) {
    if (fabs(g - 1) < 0.08) { rx += (ax - rx) * 0.002; ry += (ay - ry) * 0.002; rz += (az - rz) * 0.002; }
    if (!armed || alarmOn || now < lockUntil) { over = 0; return; }
    over = g > 1.8 ? over + 1 : 0;
    if (over < 2) return;
    over = 0;
    if (!confirmOn && g >= seuilG) { startAlarm(g, true); return; }   // mode immediat
    inEvent = true; evStart = now; durLast = now; peak = g; vf = fracVert(ax, ay, az, g);
    sx = sy = sz = sg = sg2 = 0; sn = 0;
    for (int i = 0; i < 100; i++) rec[i] = pre[(preI + i) % 100];   // 1 s avant le choc
    recN = 100; recOn = true; recReady = false; gyroPk = gyroHold;
    spdEvent = (spdAt && millis() - spdAt < 5000) ? spdNow : -1;   // vitesse juste avant le choc
  } else {
    unsigned long t = now - evStart;
    if (g > peak) { peak = g; vf = fracVert(ax, ay, az, g); }
    if (t < 250 && g > 1.5) durLast = now;
    if (gyroMag > gyroPk) gyroPk = gyroMag;
    if (t >= 800) { sx += ax; sy += ay; sz += az; sg += g; sg2 += g * g; sn++; }
    if (t >= 1500) finishEvent();
  }
}

// ---- envoi de l'enregistrement (2,5 s : 1 s avant + 1,5 s apres le choc) ----
void sendRec() {
  if (!recReady) { tx("R:N"); return; }
  tx("R:" + String(recType) + "," + String(recN));
  for (int i = 0; i < recN; i += 9) {
    String m = "D:";
    for (int j = i; j < i + 9 && j < recN; j++) { char h[3]; sprintf(h, "%02x", rec[j]); m += h; }
    delay(30); tx(m);
  }
  tx("R:E");
}

// ---- Bluetooth ----
void handleCmd(String m) {   // commandes recues des 2 appli
    bool &au = curSrc ? authSpp : authBle;
    if (m.startsWith("AUTH:")) {                          // le telephone presente son jeton secret
      String tok = prefs.getString("tok", "");
      if (tok.length() && m.substring(5) == tok) { au = true; txTo(curSrc, "A:1"); pCfg = true; } else txTo(curSrc, "A:0");
      return;
    }
    if (m == "PAIR") { pairing = true; pairSrc = curSrc; pairUntil = millis() + 20000; txTo(curSrc, "A:P"); beep(150); return; }   // a confirmer avec le bouton
    if (!au) return;                                      // telephone non appaire : tout est ignore
    if (m.startsWith("S:")) { seuilG = constrain(m.substring(2).toFloat(), 1.5, 15.0); saveCfg(); pCfg = true; }
    else if (m.startsWith("D:")) { dureeS = constrain(m.substring(2).toInt(), 3, 120); saveCfg(); pCfg = true; }
    else if (m.startsWith("A:")) { armed = m.substring(2).toInt() == 1; saveCfg(); pCfg = true; }
    else if (m.startsWith("M:")) { confirmOn = m.substring(2).toInt() == 1; saveCfg(); pCfg = true; }
    else if (m.startsWith("V:")) { theft = m.substring(2).toInt() == 1; tcount = 0; if (theft) theftArm = millis() + 10000; pCfg = true; }
    else if (m.startsWith("T:")) { tOff = strtoul(m.substring(2).c_str(), NULL, 10) - millis() / 1000; synced = true; }
    else if (m == "STOP") { fallAt = 0; if (alarmOn) stopAlarm(); }
    else if (m == "TEST") startAlarm(0, false);
    else if (m == "CAL") { rx = lx; ry = ly; rz = lz; }
    else if (m.startsWith("K:")) { spdNow = m.substring(2).toFloat(); spdAt = millis(); }   // vitesse GPS du telephone
    else if (m.startsWith("I:")) { modelOn = m.substring(2).toInt() == 1; prefs.putBool("ia", modelOn); pCfg = true; }
    else if (m.startsWith("Y:")) { sleepOn = m.substring(2).toInt() == 1; prefs.putBool("sleep", sleepOn); pCfg = true; }
    else if (m == "UNPAIR") { prefs.remove("tok"); prefs.remove("mac"); authBle = authSpp = false; }
    else if (m.startsWith("VB:")) {   // calibrage : tension reelle mesuree au multimetre (en mV)
      float mv = m.substring(3).toFloat();
      if (batRaw > 1000 && mv > 2500 && mv < 4500) { batCal = mv / batRaw; prefs.putFloat("bcal", batCal); lastBat = 0; }
    }
    else if (m == "H?") pHist = true;
    else if (m.startsWith("P:")) {   // composants branches : P:alimentation,buzzer,bouton2
      int a, b, c;
      if (sscanf(m.c_str() + 2, "%d,%d,%d", &a, &b, &c) == 3) {
        prefs.putUChar("pow", constrain(a, 0, 1)); prefs.putUChar("buz", constrain(b, 0, 2)); prefs.putUChar("b2", constrain(c, 0, 2));
        tx("RST"); restartAt = millis() + 700;
      }
    }
    else if (m == "BZ") { beep(250); delay(120); beep(250); }
    else if (m == "R?") pRec = true;
    else if (m == "C?") pCfg = true;
    else if (m == "CLR") { prefs.putUChar("n", 0); pHist = true; }
}

#if USE_BLE
class SrvCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) { bleC = true; authBle = false; }
  void onDisconnect(BLEServer *s) { bleC = false; authBle = false; BLEDevice::startAdvertising(); }
};
class RxCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) {
    String m = String(c->getValue().c_str()); m.trim();
    curSrc = 0; handleCmd(m);
  }
};
void initBLE() {
  BLEDevice::init("Sentinelle");
  BLEServer *srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCB());
  BLEService *svc = srv->createService(SVC_UUID);
  txC = svc->createCharacteristic(TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  txC->addDescriptor(new BLE2902());
  BLECharacteristic *r = svc->createCharacteristic(RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  r->setCallbacks(new RxCB());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID); adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}
#endif

// ---- bouton : appui = stop alarme ; appui long 2 s = activer/desactiver ----
void confirmPair() {   // bouton appuye pendant l'appairage : jeton secret cree puis envoye au telephone
  char t[13]; for (int i = 0; i < 6; i++) sprintf(t + 2 * i, "%02x", (unsigned)(esp_random() & 0xFF));
  prefs.putString("tok", t); pairing = false;
  if (pairSrc) authSpp = true; else authBle = true;
  txTo(pairSrc, "A:T," + String(t)); pCfg = true; beep(300);
}
bool cancelPending() {   // le buzzer s'est tu mais le telephone compte encore : le bouton annule (2 min)
  if (!fallAt || millis() - fallAt > 120000UL) return false;
  fallAt = 0; tx("OFF"); beep(150); return true;
}
void confirmSpp() {   // App Inventor : ce telephone est memorise par son adresse Bluetooth
#if USE_SPP
  prefs.putBytes("mac", sppMac, 6); authSpp = true; pCfg = true; pHist = true; beep(300);
#endif
  sppAskUntil = 0;
}
void handleButton() {
  bool p = digitalRead(BTN_PIN) == LOW;
  if (p && !lastBtn) { btnStart = millis(); btnIgn = false; unpairDone = false; lastAct = millis(); if (alarmOn) { stopAlarm(); btnIgn = true; } else if (cancelPending()) btnIgn = true; else if (pairing) { confirmPair(); btnIgn = true; } else if (millis() < sppAskUntil) { confirmSpp(); btnIgn = true; } }
  if (p && !btnIgn && millis() - btnStart >= 2000) {
    armed = !armed; saveCfg(); pCfg = true; btnIgn = true;
    if (armed) { beep(150); delay(100); beep(150); } else beep(600);
  }
  if (!p && lastBtn && !btnIgn && millis() - btnStart < 1000) {   // appui court : etat de la detection
    if (armed) { beep(150); delay(100); beep(150); } else beep(600);
  }
  if (p && !unpairDone && millis() - btnStart >= 8000) { unpairDone = true; prefs.remove("tok"); prefs.remove("mac"); authBle = authSpp = false; beep(900); }   // appui de 8 s : oublier le telephone
  lastBtn = p;
}

void mpuSleepSetup() {   // le MPU6050 surveille le mouvement et leve INT pour reveiller l'ESP32
  uint8_t R[][2] = {{0x6B, 0x00}, {0x1C, 0x01}, {0x1F, 8}, {0x20, 1}, {0x69, 0x15}, {0x37, 0x30}, {0x38, 0x40}, {0x6C, 0x87}, {0x6B, 0x20}};
  for (auto &r : R) { Wire.beginTransmission(MPU); Wire.write(r[0]); Wire.write(r[1]); Wire.endTransmission(); }
  Wire.beginTransmission(MPU); Wire.write(0x3A); Wire.endTransmission(false); Wire.requestFrom(MPU, 1); Wire.read();   // efface le drapeau
}
void goSleep() {
  rtcRef[0] = rx; rtcRef[1] = ry; rtcRef[2] = rz; rtcValid = true; rtcTheft = theft; rtcSelfOk = selfOk;
  mpuSleepSetup(); delay(80);
  if (digitalRead(WAKE_PIN) == HIGH) { initMPU(); lastAct = millis(); return; }   // le velo bouge encore : on ne dort pas
  Serial.println("veille profonde"); beep(60);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)WAKE_PIN, 1); esp_deep_sleep_start();
}
void handleButton2() {   // bouton 2 : 1 = arrete l'alarme, 2 = SOS manuel (appui long 1,5 s)
  if (btn2Mode == 0) return;
  bool p = digitalRead(BTN2_PIN) == LOW;
  if (p && !lastBtn2) { btn2Start = millis(); btn2Ign = false; if (alarmOn) { stopAlarm(); btn2Ign = true; } else if (cancelPending()) btn2Ign = true; }
  if (p && !btn2Ign && btn2Mode == 2 && millis() - btn2Start >= 1500) { btn2Ign = true; score = 100; beep(100); startAlarm(0, true); }
  lastBtn2 = p;
}
int liPct(int mv) {   // tension LiPo -> pourcentage
  static const int V[] = {3300, 3500, 3600, 3700, 3750, 3800, 3900, 4000, 4100, 4200}, P[] = {0, 5, 10, 25, 40, 55, 70, 82, 93, 100};
  if (mv <= V[0]) return 0;
  for (int i = 1; i < 10; i++) if (mv <= V[i]) return P[i - 1] + (P[i] - P[i - 1]) * (mv - V[i - 1]) / (V[i] - V[i - 1]);
  return 100;
}
void handleBattery() {   // powerMode 0 = alimente par USB, sans batterie (tests) : rien n'est mesure
  if (powerMode == 0 || millis() - lastBat < 30000) return;
  lastBat = millis();
  long s = 0, c = 0;
  for (int i = 0; i < 16; i++) { s += analogReadMilliVolts(BAT_PIN); c += analogReadMilliVolts(VCHG_PIN); }
  batRaw = (int)(s / 16 * 2); batMv = (int)(batRaw * batCal); plugged = (c / 16 * 2) > 4000; batPct = liPct(batMv);
  tx("B:" + String(batPct) + "," + String(plugged ? 1 : 0) + "," + String(batMv));
  if (batPct < 15 && !plugged && !lowBatWarned) { lowBatWarned = true; beep(400); delay(150); beep(400); }
  if (batPct > 25 || plugged) lowBatWarned = false;
}
void selfTest() {   // LED + buzzer + capteur verifies au demarrage (boitier pose immobile)
  digitalWrite(LED_PIN, HIGH); beep(120); delay(120);
  float ax, ay, az, s = 0, s2 = 0; int n = 0;
  for (int i = 0; i < 60; i++) { if (readAccel(ax, ay, az)) { float g = sqrt(ax * ax + ay * ay + az * az); s += g; s2 += g * g; n++; } delay(5); }
  float m = n ? s / n : 0, sd = n ? sqrt(fmaxf(s2 / n - m * m, 0)) : 9;
  selfOk = n > 40 && m > 0.8 && m < 1.2 && sd < 0.2 && gyroMag < 60;
  for (int i = 0; i < (selfOk ? 2 : 6); i++) { digitalWrite(LED_PIN, HIGH); delay(selfOk ? 150 : 80); digitalWrite(LED_PIN, LOW); delay(selfOk ? 150 : 80); }
  if (!selfOk) { beep(300); delay(100); beep(300); }       // echec : 6 flashs rapides + 2 bips longs
  Serial.printf("autotest: %s (g=%.2f bruit=%.3f gyro=%.0f)\n", selfOk ? "OK" : "ECHEC", m, sd, gyroMag);
}

void setup() {
  Serial.begin(115200);
  pinMode(BUZ_PIN, OUTPUT); pinMode(LED_PIN, OUTPUT); pinMode(BTN_PIN, INPUT_PULLUP);
#if USE_OTA
  if (digitalRead(BTN_PIN) == LOW) { delay(1500); if (digitalRead(BTN_PIN) == LOW) otaMode(); }
#endif
  prefs.begin("chute", false);
  seuilG = prefs.getFloat("seuil", 3.0); dureeS = prefs.getUShort("duree", 15);
  armed = prefs.getBool("armed", true); confirmOn = prefs.getBool("conf", true);
  powerMode = prefs.getUChar("pow", 0); buzType = prefs.getUChar("buz", 0); btn2Mode = prefs.getUChar("b2", 0);
  pinMode(BTN2_PIN, INPUT_PULLUP); pinMode(WAKE_PIN, INPUT_PULLDOWN);
  sleepOn = prefs.getBool("sleep", false);
  modelOn = prefs.getBool("ia", false);
  batCal = prefs.getFloat("bcal", 1.0);   // calibrage de la mesure de batterie
  woke = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0;
  { esp_reset_reason_t rr = esp_reset_reason();           // trop de plantages de suite : mode sur (alarme seule, sans Bluetooth)
    crashCount = prefs.getUChar("crash", 0);
    if (rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) crashCount++; else if (rr != ESP_RST_SW) crashCount = 0;
    prefs.putUChar("crash", crashCount); safeMode = crashCount >= 3; }
  if (buzType == 2) TONE_ATTACH();
  buzSet(false);
  Wire.begin(SDA_PIN, SCL_PIN); Wire.setClock(400000);
  while (!initMPU()) { Serial.println("MPU6050 introuvable"); for (int i = 0; i < 3; i++) { beep(100); delay(100); } delay(1000); }
  float ax, ay, az, a = 0, b = 0, c = 0;          // calibrage : velo droit et immobile au demarrage
  for (int i = 0; i < 100; i++) { if (readAccel(ax, ay, az)) { a += ax; b += ay; c += az; } delay(5); }
  if (woke && rtcValid) { rx = rtcRef[0]; ry = rtcRef[1]; rz = rtcRef[2]; selfOk = rtcSelfOk; theft = rtcTheft; }   // reveil : pas de recalibrage
  else { rx = a / 100; ry = b / 100; rz = c / 100; selfTest(); }
  lx = rx; ly = ry; lz = rz; lastAct = millis();
#if USE_SPP
  if (!safeMode) { SerialBT.register_callback(sppEvent); SerialBT.begin("Sentinelle"); SerialBT.setTimeout(20); }
#endif
#if USE_BLE
  if (!safeMode) initBLE();
#endif
  if (safeMode) { for (int i = 0; i < 4; i++) { beep(80); delay(80); } Serial.println("MODE SUR : plantages repetes, alarme seule"); }
  else if (!woke) { beep(100); delay(100); beep(100); }
  if (woke && theft) { theftArm = 0; startTheft(1.5); }   // antivol : le velo a bouge pendant la veille
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  { esp_task_wdt_config_t twdt = {10000, 0, true}; esp_task_wdt_reconfigure(&twdt); }
#else
  esp_task_wdt_init(10, true);
#endif
  esp_task_wdt_add(NULL);   // chien de garde : si la boucle se bloque 10 s, la carte redemarre
}

void loop() {
#if USE_SPP
  sppC = !safeMode && SerialBT.hasClient(); if (!sppC) authSpp = false;
  if (sppNew && sppC) { sppNew = false; uint8_t m[6];
    if (prefs.getBytes("mac", m, 6) == 6 && !memcmp(m, sppMac, 6)) { authSpp = true; pCfg = true; pHist = true; }
    else { sppAskUntil = millis() + 30000; beep(150); } }   // telephone inconnu : appuyer sur le bouton
  while (!safeMode && SerialBT.available()) { String l = SerialBT.readStringUntil('\n'); l.trim(); if (l.length()) { curSrc = 1; handleCmd(l); } }
#endif
  { bool c = bleC || sppC; if (c && !bleOn) pCfg = true; bleOn = c; }
  esp_task_wdt_reset();
  if (crashCount && millis() > 60000) { crashCount = 0; prefs.putUChar("crash", 0); }
  if (pairing && millis() > pairUntil) { pairing = false; txTo(pairSrc, "A:X"); }
  handleButton(); handleButton2(); handleBattery(); updAlarm();
  if (restartAt && millis() > restartAt) ESP.restart();
  if (millis() - lastSample >= 5) {
    lastSample = millis();
    float ax, ay, az;
    if (readAccel(ax, ay, az)) { fails = 0; process(ax, ay, az); }
    else if (++fails > 50) { fails = 0; initMPU(); }   // capteur bloque : on le relance
    if (bleOn && millis() - lastLive >= 200) { lastLive = millis(); tx("G:" + String(livePeak, 2)); livePeak = 0; }
  }
  if (resendAt && millis() > resendAt) { resendAt = 0; if (alarmOn) { tx(resendMsg); tx("Q:" + String(score)); } }   // 2e envoi de l'alerte, par securite
  if (!alarmOn) digitalWrite(LED_PIN, pairing ? (millis() % 300) < 150 : (armed && (millis() % 2000) < 60));                // LED : flash = detection active
  if (bleOn) lastAct = millis();
  if (sleepOn && !bleOn && !alarmOn && !pairing && !inEvent && millis() - lastAct > 300000UL) goSleep();   // 5 min d'immobilite
  if (pCfg) { pCfg = false; sendCfg(); }
  if (pHist) { pHist = false; sendHist(); }
  if (pRec) { pRec = false; sendRec(); }
}
