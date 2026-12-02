

#include <Arduino.h>
#include <esp_task_wdt.h>

// ---------------- Broches ----------------
const int PIN_LENS   = 34;   // thermistance lentille (centre de la vitre)
const int PIN_HEATER = 25;   // commande du MOSFET

// ---------------- Thermistance (NTC 10 k, B = 3950) ----------------
const float R_FIXED = 10000.0;   // resistance fixe du diviseur (ohms)
const float R0      = 10000.0;   // resistance de la NTC a 25 C
const float B_COEF  = 3950.0;    // a verifier avec un bain d'eau + thermometre
const float T0_K    = 298.15;
const float VREF_MV = 3300.0;    // tension du diviseur (3V3)

// ---------------- Reglages ----------------
float targetLensC = 35.0;              // consigne lentille (au-dessus du point de rosee)
const float KP = 100.0;                 // % de puissance par degre d'ecart
const float DUTY_MAX_PCT = 100.0;       // 
const float LENS_CUTOFF_C  = 42.0;
const float LENS_RESUME_C  = 40.0;
const unsigned long MAX_RUN_MIN = 30;  // arret automatique
const unsigned long LOOP_MS = 500;

// ---------------- PWM (compatible coeur ESP32 v2 et v3) ----------------
const int PWM_FREQ = 1000;
const int PWM_BITS = 8;
const int PWM_MAX  = 255;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  void pwmSetup()        { ledcAttach(PIN_HEATER, PWM_FREQ, PWM_BITS); ledcWrite(PIN_HEATER, 0); }
  void pwmWrite(int d)   { ledcWrite(PIN_HEATER, d); }
#else
  const int PWM_CH = 0;
  void pwmSetup()        { ledcSetup(PWM_CH, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_HEATER, PWM_CH); ledcWrite(PWM_CH, 0); }
  void pwmWrite(int d)   { ledcWrite(PWM_CH, d); }
#endif

// ---------------- Etat ----------------
bool autoMode = true;
float manualPct = 0.0;
bool faultLatched = false;
bool lockout = false;
unsigned long startMs = 0;
unsigned long lastLoop = 0;

// Lit la thermistance. Retourne NAN si ouverte ou en court-circuit.
float readTempC(int pin) {
  long sum = 0;
  for (int i = 0; i < 16; i++) {
    sum += analogReadMilliVolts(pin);
    delayMicroseconds(200);
  }
  float v = sum / 16.0;
  if (v < 100.0 || v > 3000.0) return NAN;          // court-circuit / circuit ouvert
  float r = R_FIXED * v / (VREF_MV - v);            // resistance de la NTC
  float invT = 1.0 / T0_K + log(r / R0) / B_COEF;   // equation du coefficient B
  return 1.0 / invT - 273.15;
}

void handleSerial() {
  while (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    if (s.length() == 0) continue;
    char c = s[0];
    float val = s.substring(1).toFloat();
    if (c == 'a') { autoMode = true; }
    else if (c == 'p') { autoMode = false; manualPct = constrain(val, 0.0, 100.0); }
    else if (c == 't') { targetLensC = constrain(val, 20.0, 38.0); }
    else if (c == 'x') { autoMode = false; manualPct = 0.0; }
  }
}

void setup() {
  // Chauffage OFF avant tout
  pinMode(PIN_HEATER, OUTPUT);
  digitalWrite(PIN_HEATER, LOW);

  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_LENS, ADC_11db);
  pwmSetup();

  // Watchdog : si la boucle se bloque 5 s, l'ESP32 redemarre (chauffage OFF)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg;
  cfg.timeout_ms = 5000;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  esp_task_wdt_reconfigure(&cfg);
#else
  esp_task_wdt_init(5, true);
#endif
  esp_task_wdt_add(NULL);

  startMs = millis();
  Serial.println("t_s,T_lens_C,duty_pct,mode,etat");
}

void loop() {
  esp_task_wdt_reset();
  handleSerial();

  if (millis() - lastLoop < LOOP_MS) return;
  lastLoop = millis();

  float tLens = readTempC(PIN_LENS);
  const char* etat = "OK";
  float duty = 0.0;

  // --- Securites ---
  if (isnan(tLens)) { faultLatched = true; }
  if (millis() - startMs > MAX_RUN_MIN * 60UL * 1000UL) { faultLatched = true; etat = "TEMPS"; }

  if (!faultLatched) {
    if (tLens >= LENS_CUTOFF_C) lockout = true;
    if (lockout && tLens <= LENS_RESUME_C) lockout = false;
  }

  if (faultLatched) {
    if (strcmp(etat, "OK") == 0) etat = "DEFAUT";
    duty = 0.0;
  } else if (lockout) {
    etat = "SURCHAUFFE";
    duty = 0.0;
  } else if (autoMode) {
    duty = KP * (targetLensC - tLens);   // regulation proportionnelle
  } else {
    duty = manualPct;
  }

  duty = constrain(duty, 0.0, DUTY_MAX_PCT);   // plafond de puissance
  pwmWrite((int)(duty / 100.0 * PWM_MAX + 0.5));

  // --- Journal CSV ---
  Serial.print(millis() / 1000.0, 1); Serial.print(',');
  Serial.print(tLens, 1);             Serial.print(',');
  Serial.print(duty, 1);              Serial.print(',');
  Serial.print(autoMode ? "auto" : "manuel"); Serial.print(',');
  Serial.println(etat);
}
