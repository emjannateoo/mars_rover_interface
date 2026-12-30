// ════════════════════════════════════════════════════════════════════════════
//  Mars Rover — firmware intégré (Phase 1)
//
//  Pilotage double : FlySky iBUS  OU  Web/PC (WebSocket)  →  MÊME cinématique.
//  + servos pan/tilt à glissement fluide
//  + estimation des 3 vitesses du corps (vx/vy/ω) depuis les encodeurs
//  + serveur WiFi/WebSocket servant le dashboard (LittleFS) + télémétrie
//  + downlink radio SiK optionnel
//
//  Toutes les broches/constantes : config.h
// ════════════════════════════════════════════════════════════════════════════

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <IBusBM.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <Adafruit_HTU21DF.h>   // capteur température / humidité (I2C)
#include <NewPing.h>            // sonar HC-SR04
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ════════════════════════════════════════════════════════════════════════════
//  0. CONFIG — TOUTES les broches & constantes (tout est dans ce seul fichier)
//
//  👉 C'est LE bloc à modifier quand tu câbles le vrai robot sur l'établi.
//
//  Capteurs utilisés : HC-SR04 (sonar) · HTU21D (temp/hum, I2C) · MQ-5 (gaz) + encodeurs.
//
//  ⚠️ NOTES BROCHES (à vérifier sur ton câblage) :
//     • MQ-5 / HC-SR04 : broches choisies LIBRES (32 / 4 / 34) — ajuste si besoin.
//     • HC-SR04 Echo (5V) → passe par un level shifter avant GPIO34.
//     • MQ-5 AO peut dépasser 3.3V → pont diviseur avant l'ADC.
//     • GPIO16/17 : radio SiK (Serial2) **et** GPS → exclusifs (ENABLE_RADIO=0 si GPS).
//     • GPIO12 : encodeur BL — broche de strapping (boot KO si HIGH au reset).
// ════════════════════════════════════════════════════════════════════════════

// ── Réseau WiFi (hotspot du téléphone) ───────────────────────────────────────
#if __has_include("wifi_local.h")
#include "wifi_local.h"
#else
#define WIFI_SSID "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#endif
#define WIFI_TIMEOUT_MS  15000

// ── Bus I2C (HTU21D 0x40 · MPU6050 0x68 · PCA9685 0x41) ──────────────────────
#define I2C_SDA          21
#define I2C_SCL          22

// ── Récepteur FlySky iBUS (UART1 = Serial1, RX seul) ─────────────────────────
#define FLYSKY_RX        4       // GPIO4 — signal iBUS récepteur (broche libre, E/S)

// ── Moteurs BTS7960 — broches GPIO (PWM inversé : 255=arrêt, 0=plein) ─────────
#define MOT_FL_PWM       19      // Front Left
#define MOT_FL_DIR       18
#define MOT_FR_PWM       13      // Front Right
#define MOT_FR_DIR       15
#define MOT_BL_PWM       27      // Back Left
#define MOT_BL_DIR       14
#define MOT_BR_PWM       33      // Back Right
#define MOT_BR_DIR       25
// PWM moteurs : méthode CLASSIQUE analogWrite() — pas de LEDC.
//   analogWrite(pin, duty) : duty 255 = arrêt, 0 = pleine vitesse (BTS7960 inversé)

// ── Encodeurs roues (1 voie → magnitude seule, pas de sens) ──────────────────
#define MOT_FL_ENC       5       // Front Left
#define MOT_FR_ENC       23      // Front Right
#define MOT_BL_ENC       12      // Back Left  (⚠️ strapping pin)
#define MOT_BR_ENC       26      // Back Right
#define ENC_PPR          12      // impulsions/tour (avant réducteur)
#define GEAR_RATIO       50      // rapport réducteur planétaire

// ── Géométrie châssis (mesurer sur le vrai robot) — k = (λ+ℓ)/R ──────────────
#define WHEEL_LAMBDA_M   0.225f  // λ — demi-empattement latéral (m)
#define WHEEL_L_M        0.225f  // ℓ — demi-empattement longitudinal (m)
#define WHEEL_RADIUS_M   0.076f  // R — rayon de roue (m)

// ── PCA9685 — servos pan/tilt caméra (PAS de bras) ───────────────────────────
#define PCA_ADDR         0x41    // A0 bridgé
#define PCA_FREQ_HZ      50
#define SERVO_MIN_US     500
#define SERVO_MAX_US     2500
#define CAM_PAN_CH       15      // pan
#define CAM_TILT_CH      13      // tilt
#define PAN_MIN_DEG      30
#define PAN_MAX_DEG      140
#define PAN_CENTER_DEG   100
#define TILT_MIN_DEG     60
#define TILT_MAX_DEG     115
#define TILT_CENTER_DEG  87
#define SERVO_SLEW_DEG_PER_S  120   // vitesse de glissement servo (fluidité)

// ── Capteurs (seulement : HTU21D + MQ-5 + HC-SR04) ───────────────────────────
// HTU21D temp/humidité : sur le bus I2C (0x40) — pas de broche dédiée.
#define PIN_MQ5_AO       36     // MQ-5 sortie analogique (ADC1) — via pont diviseur
#define PIN_HCSR04_TRIG  32      // HC-SR04 Trig (sortie)
#define PIN_HCSR04_ECHO  34      // HC-SR04 Echo (entrée, via level shifter 5V→3.3V)
#define SONAR_MAX_CM     200     // portée max sonar (cm)

// ── Radio télémétrie SiK (UART2, optionnel) ──────────────────────────────────
#define ENABLE_RADIO     1       // radio SiK sur Serial2 (16/17) — downlink télémétrie
#define RADIO_BAUD       57600
#define RADIO_RX         16
#define RADIO_TX         17

// ── Sensibilité manette ──────────────────────────────────────────────────────
#define DEADBAND         0.05f   // zone morte centre (0.0–1.0)
#define MAX_SPEED        0.30f   // vitesse max vx/vy (0.15 = prudent · 0.50+ = rapide)
#define MAX_OMEGA        0.06f   // vitesse max rotation (k amplifie) — déjà bonne, inchangée
#define EXPO             0.40f   // courbe expo (0=linéaire, 1=doux au centre)

// ── Loi trapézoïdale (limiteur d'accélération, boucle ouverte, sans PID) ─────
// On lisse la CONSIGNE vx/vy/omega : montée à pente constante (accel), tenue,
// descente (décel). Évite l'à-coup (jerk), pics de courant et patinage.
// MAX_ACCEL en (unités de vitesse)/s : 0.30 ⇒ atteint MAX_SPEED (0.15) en ~0.5 s.
#define MAX_ACCEL        0.60f   // accel linéaire vx/vy   (mettre 0 = désactivé · ~0.5 s pour MAX_SPEED)
#define MAX_ALPHA        0.12f   // accel angulaire omega  (atteint MAX_OMEGA en ~0.5 s)

// ── Temporisations & sécurité ────────────────────────────────────────────────
#define RC_SIGNAL_TIMEOUT_MS      150
#define WS_COMMAND_TIMEOUT_MS     500
#define TELEM_INTERVAL_MS         100
#define RADIO_TELEM_INTERVAL_MS   500
#define USB_TELEM_INTERVAL_MS     500
#define SPEED_CALC_INTERVAL_MS    100
#define SENSOR_INTERVAL_MS        200     // MQ-5 + HC-SR04 (rapides)
#define HTU_INTERVAL_MS           1000    // HTU21D (lecture lente ~50ms, alternée)
#define SERVO_SLEW_INTERVAL_MS    15
#define SERIAL_LINE_MAX_LENGTH    80
#define PIN_LED_STATUS            2       // LED embarquée

// ── Déclarations anticipées ──────────────────────────────────────────────────
void motorsInit();
void setMotor(uint8_t pwmPin, uint8_t dirPin, bool invert, int speed, char dir);
void setMecanum(float vx, float vy, float omega);
void motorsStop();

// ════════════════════════════════════════════════════════════════════════════
//  1. MOTEURS — cinématique propre + couche "polarité câblage"
// ════════════════════════════════════════════════════════════════════════════

// ── Polarité de câblage (IDENTIQUE à motor_test.cpp qui fonctionne) ───────────
//  Côté droit monté en miroir → FL et BR inversés. Si une roue tourne à l'envers
//  sur l'établi, bascule son flag ici (true/false).
#define MOT_FL_INV  true
#define MOT_FR_INV  false
#define MOT_BL_INV  false
#define MOT_BR_INV  true

// Signe de la dernière commande par roue (pour donner un sens aux encodeurs 1 voie)
volatile int8_t g_wheelCmdSign[4] = { 0, 0, 0, 0 };

void motorsInit() {
  // Méthode classique : broches PWM + DIR en sortie, pilotées par analogWrite()
  pinMode(MOT_FL_PWM, OUTPUT); pinMode(MOT_FR_PWM, OUTPUT);
  pinMode(MOT_BL_PWM, OUTPUT); pinMode(MOT_BR_PWM, OUTPUT);
  pinMode(MOT_FL_DIR, OUTPUT); pinMode(MOT_FR_DIR, OUTPUT);
  pinMode(MOT_BL_DIR, OUTPUT); pinMode(MOT_BR_DIR, OUTPUT);

  motorsStop();
  Serial.printf("[MOTORS] 4x BTS7960 OK — FL(%d/%d) FR(%d/%d) BL(%d/%d) BR(%d/%d)\n",
                MOT_FL_PWM, MOT_FL_DIR, MOT_FR_PWM, MOT_FR_DIR,
                MOT_BL_PWM, MOT_BL_DIR, MOT_BR_PWM, MOT_BR_DIR);
}

// setMotor IDENTIQUE à motor_test.cpp (speed 0–100, dir 'f'/'b', invert = câblage)
void setMotor(uint8_t pwmPin, uint8_t dirPin, bool invert, int speed, char dir) {
  speed = constrain(speed, 0, 100);
  bool fwd = (dir == 'f');
  if (invert) fwd = !fwd;
  digitalWrite(dirPin, fwd ? HIGH : LOW);
  analogWrite(pwmPin, map(speed, 0, 100, 255, 0));    // PWM inversé : 255 = arrêt
}

// Cinématique Mecanum IDENTIQUE à motor_test.cpp.
//  Repère : vx = strafe, vy = avant/arrière, omega = rotation.
void setMecanum(float vx, float vy, float omega) {
  const float k = (WHEEL_LAMBDA_M + WHEEL_L_M) / WHEEL_RADIUS_M;

  float fl =  vx - vy - k * omega;
  float fr = -vx - vy + k * omega;
  float bl =  vx - vy + k * omega;
  float br = -vx - vy - k * omega;

  float mx = fabsf(fl);
  if (fabsf(fr) > mx) mx = fabsf(fr);
  if (fabsf(bl) > mx) mx = fabsf(bl);
  if (fabsf(br) > mx) mx = fabsf(br);
  if (mx < 1.0f) mx = 1.0f;

  // Sens commandé (pour donner un signe à la vitesse mesurée par les encodeurs)
  g_wheelCmdSign[0] = fl >= 0 ? +1 : -1;
  g_wheelCmdSign[1] = fr >= 0 ? +1 : -1;
  g_wheelCmdSign[2] = bl >= 0 ? +1 : -1;
  g_wheelCmdSign[3] = br >= 0 ? +1 : -1;

  setMotor(MOT_FL_PWM, MOT_FL_DIR, MOT_FL_INV, (int)(fabsf(fl/mx)*100), fl >= 0 ? 'f' : 'b');
  setMotor(MOT_FR_PWM, MOT_FR_DIR, MOT_FR_INV, (int)(fabsf(fr/mx)*100), fr >= 0 ? 'f' : 'b');
  setMotor(MOT_BL_PWM, MOT_BL_DIR, MOT_BL_INV, (int)(fabsf(bl/mx)*100), bl >= 0 ? 'f' : 'b');
  setMotor(MOT_BR_PWM, MOT_BR_DIR, MOT_BR_INV, (int)(fabsf(br/mx)*100), br >= 0 ? 'f' : 'b');
}

void motorsStop() {
  analogWrite(MOT_FL_PWM, 255); analogWrite(MOT_FR_PWM, 255);
  analogWrite(MOT_BL_PWM, 255); analogWrite(MOT_BR_PWM, 255);
  for (int i = 0; i < 4; i++) g_wheelCmdSign[i] = 0;
}

// ════════════════════════════════════════════════════════════════════════════
//  2. SERVOS PAN/TILT — glissement fluide (non bloquant)
// ════════════════════════════════════════════════════════════════════════════
Adafruit_PWMServoDriver pca(PCA_ADDR);
bool g_pcaReady = false;

struct ServoSlew {
  float current;   // angle courant (°), glisse vers target
  float target;    // angle visé (°)
  int   lastWritten;
};
ServoSlew g_pan  = { (float)PAN_CENTER_DEG,  (float)PAN_CENTER_DEG,  -1 };
ServoSlew g_tilt = { (float)TILT_CENTER_DEG, (float)TILT_CENTER_DEG, -1 };

void writeServoDeg(uint8_t ch, int deg) {
  if (!g_pcaReady) return;
  deg = constrain(deg, 0, 180);
  pca.writeMicroseconds(ch, map(deg, 0, 180, SERVO_MIN_US, SERVO_MAX_US));
}

void setPanTarget(int deg)  { g_pan.target  = constrain(deg, PAN_MIN_DEG,  PAN_MAX_DEG); }
void setTiltTarget(int deg) { g_tilt.target = constrain(deg, TILT_MIN_DEG, TILT_MAX_DEG); }

// Fait glisser un servo vers sa cible ; n'écrit en I2C que si le degré entier change.
void slewServo(ServoSlew& s, uint8_t ch, float step) {
  float diff = s.target - s.current;
  if (fabsf(diff) <= step) s.current = s.target;
  else                     s.current += (diff > 0 ? step : -step);

  int deg = (int)lroundf(s.current);
  if (deg != s.lastWritten) { writeServoDeg(ch, deg); s.lastWritten = deg; }
}

void servoSlewUpdate(uint32_t dtMs) {
  float step = SERVO_SLEW_DEG_PER_S * (dtMs / 1000.0f);
  slewServo(g_pan,  CAM_PAN_CH,  step);
  slewServo(g_tilt, CAM_TILT_CH, step);
}

void servoInit() {
  Wire.begin(I2C_SDA, I2C_SCL);
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(PCA_FREQ_HZ);
  g_pcaReady = true;
  writeServoDeg(CAM_PAN_CH,  PAN_CENTER_DEG);
  writeServoDeg(CAM_TILT_CH, TILT_CENTER_DEG);
  Serial.printf("[PCA] OK @ 0x%02X — pan=%d° tilt=%d°\n", PCA_ADDR, PAN_CENTER_DEG, TILT_CENTER_DEG);
}

// ════════════════════════════════════════════════════════════════════════════
//  3. ENCODEURS → RPM par roue → 3 vitesses du corps (cinématique inverse)
// ════════════════════════════════════════════════════════════════════════════
volatile long g_encCount[4] = { 0, 0, 0, 0 };
float g_wheelRpm[4]  = { 0, 0, 0, 0 };   // signé (sens depuis la commande)
float g_bodyVx = 0, g_bodyVy = 0, g_bodyW = 0;   // vitesses estimées (RPM-space)

void IRAM_ATTR encISR_FL() { g_encCount[0]++; }
void IRAM_ATTR encISR_FR() { g_encCount[1]++; }
void IRAM_ATTR encISR_BL() { g_encCount[2]++; }
void IRAM_ATTR encISR_BR() { g_encCount[3]++; }

void encodersInit() {
  pinMode(MOT_FL_ENC, INPUT_PULLUP); attachInterrupt(digitalPinToInterrupt(MOT_FL_ENC), encISR_FL, RISING);
  pinMode(MOT_FR_ENC, INPUT_PULLUP); attachInterrupt(digitalPinToInterrupt(MOT_FR_ENC), encISR_FR, RISING);
  pinMode(MOT_BL_ENC, INPUT_PULLUP); attachInterrupt(digitalPinToInterrupt(MOT_BL_ENC), encISR_BL, RISING);
  pinMode(MOT_BR_ENC, INPUT_PULLUP); attachInterrupt(digitalPinToInterrupt(MOT_BR_ENC), encISR_BR, RISING);
  Serial.println("[ENC] 4 encodeurs armés");
}

void updateSpeeds(uint32_t intervalMs) {
  if (intervalMs == 0) return;
  long counts[4];
  noInterrupts();
  for (int i = 0; i < 4; i++) { counts[i] = g_encCount[i]; g_encCount[i] = 0; }
  interrupts();

  float vw[4];                                   // vitesse linéaire roue (m/s, signée)
  const float circ = 2.0f * PI * WHEEL_RADIUS_M; // circonférence de roue
  for (int i = 0; i < 4; i++) {
    float motorRpm = ((float)counts[i] / ENC_PPR) / (intervalMs / 1000.0f) * 60.0f;
    float wheelRpm = (motorRpm / GEAR_RATIO) * g_wheelCmdSign[i];  // ⚠️ sens = commande
    g_wheelRpm[i] = wheelRpm;                     // RPM gardé pour les barres du UI
    vw[i] = (wheelRpm / 60.0f) * circ;            // → m/s
  }

  // Cinématique inverse (cohérente avec setMecanum ci-dessus) → unités physiques
  // fl=vx-vy-kω · fr=-vx-vy+kω · bl=vx-vy+kω · br=-vx-vy-kω   (0=FL 1=FR 2=BL 3=BR)
  const float L = WHEEL_LAMBDA_M + WHEEL_L_M;
  g_bodyVy = -(vw[0] + vw[1] + vw[2] + vw[3]) / 4.0f;          // avant  (m/s)
  g_bodyVx =  (vw[0] - vw[1] + vw[2] - vw[3]) / 4.0f;          // strafe (m/s)
  g_bodyW  =  ((vw[1] + vw[2]) - (vw[0] + vw[3])) / (4.0f * L); // lacet  (rad/s)
}

// ════════════════════════════════════════════════════════════════════════════
//  4. SOURCES DE COMMANDE + ARBITRAGE
// ════════════════════════════════════════════════════════════════════════════
struct DriveCmd { float vx, vy, omega; uint32_t lastMs; };
DriveCmd g_rc     = { 0, 0, 0, 0 };
DriveCmd g_ws     = { 0, 0, 0, 0 };
DriveCmd g_serial = { 0, 0, 0, 0 };

bool        g_estop      = false;
const char* g_controlSrc = "STOP";
bool        g_petMode    = false;

// Mode de pilotage choisi depuis l'UI : QUI a le droit de conduire (plus de
// priorité automatique). E-STOP reste prioritaire quel que soit le mode.
enum CtrlMode { CM_FLYSKY, CM_WEB, CM_RADIO };
CtrlMode g_ctrlMode = CM_FLYSKY;            // défaut sûr : la manette au démarrage
const char* ctrlModeName(CtrlMode m) {
  return (m == CM_FLYSKY) ? "FLYSKY" : (m == CM_WEB) ? "WEB" : "RADIO";
}
void setCtrlMode(const char* m) {           // accepte "flysky" | "web" | "radio"
  if      (strstr(m, "flysky")) g_ctrlMode = CM_FLYSKY;
  else if (strstr(m, "web"))    g_ctrlMode = CM_WEB;
  else if (strstr(m, "radio"))  g_ctrlMode = CM_RADIO;
  else return;
  Serial.printf("[MODE] pilotage -> %s\n", ctrlModeName(g_ctrlMode));
}

// Commande normalisée [-1,+1] de la source active (pour le miroir UI)
float g_normVx = 0, g_normVy = 0, g_normW = 0;

IBusBM ibus;

// iBUS (1000-2000) → float avec zone morte, expo et plafond MAX_SPEED
float ibusToFloat(uint16_t raw) {
  float val = ((int)raw - 1500) / 500.0f;
  val = constrain(val, -1.0f, 1.0f);
  if (fabsf(val) < DEADBAND) return 0.0f;
  float sign = (val >= 0) ? 1.0f : -1.0f;
  float a = fabsf(val);
  val = sign * (a * (1.0f - EXPO) + a * a * a * EXPO);
  return val * MAX_SPEED;
}

void readRC() {
  ibus.loop();
  uint16_t r1 = ibus.readChannel(0);   // vx strafe
  uint16_t r2 = ibus.readChannel(1);   // vy avant
  uint16_t r3 = ibus.readChannel(2);   // tilt
  uint16_t r4 = ibus.readChannel(3);   // omega
  uint16_t r6 = ibus.readChannel(5);   // pan

  bool valid = (r1 >= 900 && r1 <= 2100);   // comme motor_test.cpp : CH1 suffit
  if (!valid) return;

  g_rc.vx    = -ibusToFloat(r1);                          // straffe : stick droite = droite
  g_rc.vy    = -ibusToFloat(r2);                          // stick haut = avant
  g_rc.omega =  ibusToFloat(r4) * (MAX_OMEGA / MAX_SPEED);
  g_rc.lastMs = millis();

  // Servos : la manette ne fait que poser la CIBLE, le glissement reste fluide
  if (r6 >= 1000 && r6 <= 2000) setPanTarget(map(r6, 1000, 2000, PAN_MIN_DEG, PAN_MAX_DEG));
  if (r3 >= 1000 && r3 <= 2000) setTiltTarget(map(r3, 1000, 2000, TILT_MIN_DEG, TILT_MAX_DEG));
}

// État lissé (ce qui est RÉELLEMENT envoyé aux moteurs après la rampe).
float g_appliedVx = 0, g_appliedVy = 0, g_appliedW = 0;

// Rapproche `current` de `target` d'au plus `maxStep` ⇒ rampe trapézoïdale.
float rampToward(float current, float target, float maxStep) {
  if (maxStep <= 0.0f)      return target;                    // limiteur désactivé
  if (target > current)     return min(current + maxStep, target);  // montée (accel)
  if (target < current)     return max(current - maxStep, target);  // descente (décel)
  return current;                                            // croisière
}

// Choisit la source active et pilote. Priorité : E-STOP > RC > Web/Serial > arrêt.
void driveArbiter() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  float dt = (lastMs == 0) ? 0.0f : (now - lastMs) / 1000.0f;  // s écoulés
  lastMs = now;
  float vx = 0, vy = 0, omega = 0;

  if (g_estop) {
    g_controlSrc = "E-STOP";
    motorsStop();
    g_appliedVx = g_appliedVy = g_appliedW = 0;   // pas de rampe : arrêt net
    g_normVx = g_normVy = g_normW = 0;
    return;
  }

  // La source active est IMPOSÉE par le mode choisi dans l'UI (plus de priorité auto).
  DriveCmd* cmd     = &g_rc;
  uint32_t  timeout = RC_SIGNAL_TIMEOUT_MS;
  switch (g_ctrlMode) {
    case CM_FLYSKY: cmd = &g_rc;     timeout = RC_SIGNAL_TIMEOUT_MS; g_controlSrc = "FLYSKY"; break;
    case CM_WEB:    cmd = &g_ws;     timeout = WS_COMMAND_TIMEOUT_MS; g_controlSrc = "WEB";    break;
    case CM_RADIO:  cmd = &g_serial; timeout = WS_COMMAND_TIMEOUT_MS; g_controlSrc = "RADIO";  break;
  }

  bool fresh = (cmd->lastMs != 0) && ((now - cmd->lastMs) < timeout);
  if (fresh) {
    vx = cmd->vx; vy = cmd->vy; omega = cmd->omega;
  } else {
    // Source choisie silencieuse → consigne nulle (la rampe ramène à l'arrêt en douceur).
    g_controlSrc = "STOP";
    vx = vy = omega = 0;
  }

  // vx/vy/omega = CIBLE de la source active. On lisse vers cette cible à
  // accélération bornée ⇒ profil trapézoïdal (montée, tenue, descente).
  float stepLin = MAX_ACCEL * dt;     // pas max ce cycle pour vx/vy
  float stepAng = MAX_ALPHA * dt;     // pas max ce cycle pour omega
  g_appliedVx = rampToward(g_appliedVx, vx,    stepLin);
  g_appliedVy = rampToward(g_appliedVy, vy,    stepLin);
  g_appliedW  = rampToward(g_appliedW,  omega, stepAng);

  setMecanum(g_appliedVx, g_appliedVy, g_appliedW);

  // Miroir UI : on renvoie la commande LISSÉE (ce que font vraiment les roues)
  g_normVx = constrain(g_appliedVx / MAX_SPEED, -1.0f, 1.0f);
  g_normVy = constrain(g_appliedVy / MAX_SPEED, -1.0f, 1.0f);
  g_normW  = constrain(g_appliedW  / MAX_OMEGA, -1.0f, 1.0f);
}

// ════════════════════════════════════════════════════════════════════════════
//  5. CAPTEURS — HTU21D (temp/hum) · MQ-5 (gaz) · HC-SR04 (distance)
// ════════════════════════════════════════════════════════════════════════════
Adafruit_HTU21DF htu;
NewPing sonar(PIN_HCSR04_TRIG, PIN_HCSR04_ECHO, SONAR_MAX_CM);
bool  g_htuReady = false;
float g_temp = 0, g_hum = 0;   // HTU21D
float g_gas  = 0;              // MQ-5 brut (0–4095)
float g_dist = 0;              // HC-SR04 (cm)

void sensorsInit() {
  analogReadResolution(12);
  g_htuReady = htu.begin();    // I2C déjà démarré par servoInit()
  Serial.println(g_htuReady ? "[HTU21D] OK @ 0x40" : "[HTU21D] absent");
}

// Rapide (~12 ms max pour le sonar) — appelé toutes les SENSOR_INTERVAL_MS
void readFastSensors() {
  g_gas = analogRead(PIN_MQ5_AO);         // brut 0–4095 (≈ ppm relatif)
  unsigned int cm = sonar.ping_cm();      // 0 si aucun écho
  if (cm > 0) g_dist = cm;
}

// Lent (~50 ms) — appelé à 1 Hz, on alterne temp/humidité pour limiter le blocage
void readHtuSensor() {
  if (!g_htuReady) return;
  static bool readTemp = true;
  if (readTemp) { float t = htu.readTemperature(); if (!isnan(t)) g_temp = t; }
  else          { float h = htu.readHumidity();    if (!isnan(h)) g_hum  = h; }
  readTemp = !readTemp;
}

// ════════════════════════════════════════════════════════════════════════════
//  6. WiFi + AsyncWebServer + WebSocket + télémétrie
// ════════════════════════════════════════════════════════════════════════════
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

void handleWsJson(const char* msg) {
  JsonDocument doc;
  if (deserializeJson(doc, msg)) return;
  const char* type = doc["type"] | "";

  if (strcmp(type, "move") == 0) {
    // Le navigateur envoie des joysticks normalisés [-1,+1] → on plafonne comme la RC
    g_ws.vx    = (float)(doc["vx"]    | 0.0) * MAX_SPEED;
    g_ws.vy    = (float)(doc["vy"]    | 0.0) * MAX_SPEED;
    g_ws.omega = (float)(doc["omega"] | 0.0) * MAX_OMEGA;
    g_ws.lastMs = millis();

  } else if (strcmp(type, "cam") == 0) {
    // pan/tilt en degrés absolus dans la plage (entier ou flottant accepté)
    if (!doc["pan"].isNull())  setPanTarget((int)lroundf((float)(doc["pan"]  | 0.0)));
    if (!doc["tilt"].isNull()) setTiltTarget((int)lroundf((float)(doc["tilt"] | 0.0)));

  } else if (strcmp(type, "estop") == 0) {
    g_estop = (bool)(doc["on"] | true);
    // motorsStop() est exécuté par controlTask via driveArbiter (un seul contexte moteur)

  } else if (strcmp(type, "mode") == 0) {
    g_petMode = (bool)(doc["pet"] | false);
    // Rediffuse à tous les clients (le PC vision écoute ce message)
    char out[64];
    snprintf(out, sizeof(out), "{\"type\":\"mode\",\"pet\":%s}", g_petMode ? "true" : "false");
    ws.textAll(out);

  } else if (strcmp(type, "ctrlmode") == 0) {
    // Choix de la source de pilotage depuis l'UI : "flysky" | "web" | "radio"
    setCtrlMode(doc["mode"] | "");
  }
}

void onWsEvent(AsyncWebSocket* s, AsyncWebSocketClient* c, AwsEventType type,
               void* arg, uint8_t* data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("[WS] client #%u connecté\n", c->id());
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("[WS] client #%u déconnecté\n", c->id());
  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo* info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
      char buf[256];
      size_t n = min(len, sizeof(buf) - 1);
      memcpy(buf, data, n); buf[n] = '\0';
      handleWsJson(buf);
    }
  }
}

void broadcastTelemetry() {
  if (ws.count() == 0) return;
  JsonDocument doc;
  // Commande active (normalisée) → miroir 3D / joysticks
  doc["vx"] = g_normVx; doc["vy"] = g_normVy; doc["omega"] = g_normW;
  doc["controlSrc"] = g_controlSrc;          // source qui conduit réellement (ou STOP)
  doc["ctrlMode"]   = ctrlModeName(g_ctrlMode);  // mode SÉLECTIONNÉ dans l'UI
  doc["petMode"] = g_petMode;
  // Servos (angle courant glissé)
  doc["pan"]  = (int)lroundf(g_pan.current);
  doc["tilt"] = (int)lroundf(g_tilt.current);
  // Vitesses mesurées (encodeurs) — les "3 vitesses du corps"
  JsonObject spd = doc["spd"].to<JsonObject>();
  spd["vx"] = g_bodyVx; spd["vy"] = g_bodyVy; spd["w"] = g_bodyW;
  // RPM par roue
  JsonArray rpm = doc["rpm"].to<JsonArray>();
  for (int i = 0; i < 4; i++) rpm.add(g_wheelRpm[i]);
  // Capteurs réels : HTU21D + MQ-5 + HC-SR04 (+ RSSI WiFi)
  doc["temp"] = g_temp; doc["hum"]  = g_hum;
  doc["gas"]  = g_gas;  doc["dist"] = g_dist;
  doc["rssi"] = WiFi.RSSI();

  char out[512];
  size_t n = serializeJson(doc, out, sizeof(out));
  ws.textAll(out, n);
}

void wifiInit() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);          // garde la radio active → moins de gigue de timing
  WiFi.setAutoReconnect(true);   // rejoint le hotspot automatiquement s'il décroche
  // Affiche l'IP dès qu'elle est obtenue (connexion en arrière-plan)
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t) {
    Serial.printf("\n[WIFI] connecté — IP : %s\n", WiFi.localIP().toString().c_str());
  }, ARDUINO_EVENT_WIFI_STA_GOT_IP);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  // ⚠️ PAS d'attente bloquante : sinon le setup gèle 15 s avant que les moteurs
  //    ne répondent. La connexion se fait en tâche de fond.
  Serial.printf("[WIFI] connexion à %s en arrière-plan...\n", WIFI_SSID);
}

void serverInit() {
  // ⚠️ ORDRE IMPORTANT : enregistrer le WebSocket AVANT serveStatic("/").
  //    Sinon serveStatic attrape toutes les URLs (dont l'upgrade /ws) et le
  //    WebSocket ne se connecte jamais ("ESP32 not connected" côté dashboard).
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  if (LittleFS.begin()) {
    server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
    Serial.println("[FS] LittleFS monté — dashboard servi sur /");
  } else {
    Serial.println("[FS] ERREUR LittleFS — lance 'pio run -e esp32dev -t uploadfs'");
  }

  server.begin();
  Serial.println("[WS] serveur prêt sur /ws");
}

// ════════════════════════════════════════════════════════════════════════════
//  7. Commandes série (debug + pont PC USB) — reprend motor_test.cpp
// ════════════════════════════════════════════════════════════════════════════
String g_rxLine = "";

void handleSerial(const String& line) {
  if (line.equalsIgnoreCase("ping")) { Serial.println("[PONG]"); return; }

  if (line == "x" || line == "X") {                 // stop
    g_serial.vx = g_serial.vy = g_serial.omega = 0;
    g_serial.lastMs = millis();
    motorsStop();
    Serial.println("[STOP]");
    return;
  }
  if (line == "r" || line == "R") {                 // libère vers RC
    g_serial.lastMs = 0;
    Serial.println("[MODE] contrôle RC");
    return;
  }
  if (line.startsWith("v") || line.startsWith("V")) {  // v <vx> <vy> <omega>
    float vx = 0, vy = 0, w = 0;
    if (sscanf(line.c_str(), "%*c %f %f %f", &vx, &vy, &w) == 3) {
      // Décimales = normalisé déjà à l'échelle ; entiers = pourcentage
      bool normalized = line.indexOf('.') >= 0;
      if (normalized) {
        g_serial.vx = constrain(vx, -MAX_SPEED, MAX_SPEED);
        g_serial.vy = -constrain(vy, -MAX_SPEED, MAX_SPEED);
        g_serial.omega = constrain(w, -MAX_OMEGA, MAX_OMEGA);
      } else {
        g_serial.vx = constrain(vx, -100.f, 100.f) * MAX_SPEED / 100.f;
        g_serial.vy = -constrain(vy, -100.f, 100.f) * MAX_SPEED / 100.f;
        g_serial.omega = constrain(w, -100.f, 100.f) * MAX_OMEGA / 100.f;
      }
      g_serial.lastMs = millis();
      Serial.printf("[SER] %+.3f,%+.3f,%+.3f\n", g_serial.vx, g_serial.vy, g_serial.omega);
    } else {
      Serial.println("[ERR] format: v <vx> <vy> <omega>");
    }
    return;
  }
  if (line.startsWith("mode") || line.startsWith("MODE")) {  // mode flysky|web|radio
    String l = line; l.toLowerCase();
    setCtrlMode(l.c_str());
    return;
  }
  if (line.length() > 0) Serial.println("[ERR] cmd inconnue (ping|x|r|v|mode ..)");
}

void pumpSerial(Stream& in, String& buf) {
  while (in.available()) {
    char c = in.read();
    if (c == '\n' || c == '\r') { buf.trim(); handleSerial(buf); buf = ""; }
    else if (buf.length() < SERIAL_LINE_MAX_LENGTH) buf += c;
    else buf = "";
  }
}

// ════════════════════════════════════════════════════════════════════════════
//  8. Radio SiK (downlink optionnel)
// ════════════════════════════════════════════════════════════════════════════
void sendTelemetry(Print& out) {
  out.printf("[TEL] SRC:%s vx:%.2f vy:%.2f w:%.2f RPM:%.0f,%.0f,%.0f,%.0f "
             "PAN:%d TILT:%d T:%.1f H:%.0f GAS:%.0f D:%.0f\r\n",
             g_controlSrc, g_bodyVx, g_bodyVy, g_bodyW,
             g_wheelRpm[0], g_wheelRpm[1], g_wheelRpm[2], g_wheelRpm[3],
             (int)lroundf(g_pan.current), (int)lroundf(g_tilt.current),
             g_temp, g_hum, g_gas, g_dist);
}

void sendUsbTelemetry() {
  sendTelemetry(Serial);
}

#if ENABLE_RADIO
void sendRadioTelemetry() {
  sendTelemetry(Serial2);
}
#endif

// ════════════════════════════════════════════════════════════════════════════
//  TÂCHE TEMPS-RÉEL — manette + pilotage moteur (cœur 1, prioritaire)
//
//  Isolée du WiFi (cœur 0) et des lectures capteurs/télémétrie bloquantes (loop)
//  pour que les moteurs soient rafraîchis à cadence FIXE (200 Hz), exactement
//  comme dans motor_test.cpp. C'est ce qui élimine la vitesse faible + saccades.
//  ⚠️ Aucune I2C ici (servos/capteurs restent dans loop) → pas de conflit de bus.
// ════════════════════════════════════════════════════════════════════════════
void controlTask(void* pv) {
  static String usbBuf = "";
  const TickType_t period = pdMS_TO_TICKS(5);   // 200 Hz
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    readRC();                    // ibus.loop() + canaux → g_rc + cibles servo
    pumpSerial(Serial, usbBuf);  // commandes série (ping / x / r / v ..)
    driveArbiter();              // E-STOP > RC > Web/Série → moteurs
    vTaskDelayUntil(&last, period);
  }
}

// ════════════════════════════════════════════════════════════════════════════
//  SETUP / LOOP
// ════════════════════════════════════════════════════════════════════════════
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);   // désactive le brown-out (pic moteur)
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== MARS ROVER — firmware intégré ===");

  pinMode(PIN_LED_STATUS, OUTPUT);

  motorsInit();
  servoInit();        // démarre aussi le bus I2C (Wire.begin)
  encodersInit();
  sensorsInit();      // HTU21D (après Wire.begin) + résolution ADC

  // iBUS sur UART1 (Serial1), RX = GPIO35 — la manette marche TOUJOURS (indépendant)
  Serial1.begin(115200, SERIAL_8N1, FLYSKY_RX, -1);
  ibus.begin(Serial1, IBUSBM_NOTIMER);
  Serial.printf("[IBUS] récepteur sur GPIO%d\n", FLYSKY_RX);

#if ENABLE_RADIO
  Serial2.begin(RADIO_BAUD, SERIAL_8N1, RADIO_RX, RADIO_TX);
  Serial.printf("[RADIO] SiK sur UART2 (%d/%d) @ %d\n", RADIO_RX, RADIO_TX, RADIO_BAUD);
#endif

  wifiInit();
  serverInit();

  // Lance le pilotage moteur dans sa propre tâche prioritaire sur le cœur 1
  xTaskCreatePinnedToCore(controlTask, "control", 4096, NULL, 4, NULL, 1);
  Serial.println("[RTOS] controlTask démarrée (coeur 1, 200 Hz)");

  Serial.println("[READY] FlySky + Web + Série actifs");
}

// loop() = tâche cœur 1 priorité basse : servos (I2C), capteurs, télémétrie web.
// Le pilotage moteur tourne dans controlTask (prioritaire) → jamais affamé.
void loop() {
  static uint32_t tServo = 0, tSpeed = 0, tSensor = 0, tHtu = 0, tTelem = 0, tUsbTelem = 0, tWifi = 0;
  uint32_t now = millis();

  // Relance WiFi si déconnecté (filet en plus de l'auto-reconnect) — non bloquant
  if (WiFi.status() != WL_CONNECTED && now - tWifi >= 4000) {
    tWifi = now;
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }

  // Glissement servo (I2C — uniquement ici)
  if (now - tServo >= SERVO_SLEW_INTERVAL_MS) { servoSlewUpdate(now - tServo); tServo = now; }

  // Vitesses encodeurs
  if (now - tSpeed >= SPEED_CALC_INTERVAL_MS) { updateSpeeds(now - tSpeed); tSpeed = now; }

  // Capteurs : MQ-5 + sonar (rapide) et HTU21D (lent, 1 Hz) — bloquants, OK ici
  if (now - tSensor >= SENSOR_INTERVAL_MS) { readFastSensors(); tSensor = now; }
  if (now - tHtu    >= HTU_INTERVAL_MS)    { readHtuSensor();   tHtu    = now; }

  // Télémétrie WebSocket
  if (now - tTelem >= TELEM_INTERVAL_MS) { broadcastTelemetry(); tTelem = now; }

  // Télémétrie USB pour l'interface PyQt.
  if (now - tUsbTelem >= USB_TELEM_INTERVAL_MS) { sendUsbTelemetry(); tUsbTelem = now; }

#if ENABLE_RADIO
  // Lien radio SiK : le PC sol peut envoyer des commandes (v/x/r) ET reçoit [TEL].
  // Lecture + écriture de Serial2 dans le MÊME contexte (loop) → pas de conflit.
  static uint32_t tRadio = 0;
  static String radioBuf = "";
  pumpSerial(Serial2, radioBuf);
  if (now - tRadio >= RADIO_TELEM_INTERVAL_MS) { sendRadioTelemetry(); tRadio = now; }
#endif

  ws.cleanupClients();
  delay(2);   // laisse respirer l'IDLE / le scheduler
}
