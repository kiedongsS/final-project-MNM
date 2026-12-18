/*
 * ============================================================
 *  SENSOR NODE (V2)
 *  Sistem Alarm Intrusi dengan Verifikasi Ganda (Suara + Gerak)
 * ============================================================
 *  Board   : ESP32 DevKit (Arduino IDE, ESP32 core 2.x ATAU 3.x)
 *  Sensor  : 1x KY-037 (suara)  +  1x PIR HC-SR501 (gerak)
 *
 *  Fitur mikrokontroler yang dipakai di node ini:
 *   - External interrupt + ISR : DO KY-037 dan OUT PIR (hanya set flag + timestamp)
 *   - Hardware timer           : sampling ADC periodik 4 kHz (non-blocking)
 *   - ADC + pengolahan sinyal  : peak-to-peak per jendela 20 ms, baseline bergerak (EMA),
 *                                deteksi lonjakan, KALIBRASI OTOMATIS saat Exit Delay
 *   - UART2                    : paket berchecksum, ACK + kirim ulang, heartbeat, config
 *   - Watchdog timer           : reset otomatis bila program hang
 *   - FSM non-blocking         : tanpa delay() di loop
 *
 *  PROTOKOL UART (19200 8N1)  format:  $<isi>*<XOR-hex 2 digit>\n
 *    Sensor -> Panel :  $EVT,seq,S|M,level,thr*CS     event suara (S) / gerak (M)
 *                       $CAL,seq,thr,base,noise*CS    hasil kalibrasi
 *                       $HB,uptimeDetik,thr,pirSiap*CS  heartbeat tiap 1 detik
 *    Panel  -> Sensor:  $ACK,seq*CS    $STA,kodeState*CS    $CFG,thr*CS
 *
 *  Kode state panel: 0 DISARMED, 1 EXIT, 2 ARMED, 3 VERIFY, 4 ALARM, 5 COOLDOWN, 6 ERROR
 *
 *  Perintah via Serial Monitor (115200): 'H' = simulasi program hang (uji watchdog)
 * ============================================================
 */
#include <Arduino.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>

// ---------------- PIN ----------------
#define PIN_DO       25      // KY-037 DO  (interrupt)
#define PIN_AO       34      // KY-037 AO  (ADC1, input-only)
#define PIN_PIR      27      // PIR OUT    (interrupt)
#define PIN_UART_RX  16      // <- TX panel
#define PIN_UART_TX  17      // -> RX panel
#define PIN_LED      2       // LED bawaan board
#define UART_BAUD    19200

// ---------------- PARAMETER (dikalibrasi lewat pengujian) ----------------
const uint32_t SAMPLE_PERIOD_US = 250;    // 4 kHz
const uint16_t WINDOW_SAMPLES   = 80;     // 80 x 250 us = jendela 20 ms
const uint32_t CAPTURE_MS       = 40;     // waktu ukur level setelah trigger DO
const uint32_t SOUND_LOCK_MS    = 1000;   // jeda setelah event suara terkirim
const uint32_t REJECT_LOCK_MS   = 150;    // jeda setelah event suara ditolak
const uint16_t MIN_LEVEL        = 400;    // threshold awal (sebelum kalibrasi)
const float    SPIKE_RATIO      = 3.0f;   // level harus >= 3x baseline
const float    BASE_FLOOR       = 40.0f;
const float    BASE_ALPHA       = 0.02f;  // kecepatan adaptasi baseline
const float    CAL_MARGIN       = 1.5f;   // threshold = noiseMax x 1.5 + offset
const uint16_t CAL_OFFSET       = 100;
const uint16_t CAL_MAX          = 3000;
const uint32_t PIR_WARMUP_MS    = 30000;  // PIR perlu pemanasan
const uint32_t PIR_LOCK_MS      = 1000;
const uint32_t HB_INTERVAL_MS   = 1000;
const uint32_t ACK_WAIT_MS      = 150;
const uint8_t  ACK_MAX_TRIES    = 3;
const uint32_t STA_STALE_MS     = 3500;   // status panel dianggap basi bila > 3,5 detik
const uint32_t WDT_TIMEOUT_S    = 5;
#define DEBUG_STATS 1

// ---------------- VARIABEL ISR ----------------
volatile bool     gotS = false, gotM = false;
volatile uint32_t tS = 0;
volatile uint32_t tickCount = 0;
hw_timer_t* sampleTimer = nullptr;

void IRAM_ATTR isrSound() { if (!gotS) { tS = (uint32_t)esp_timer_get_time(); gotS = true; } }
void IRAM_ATTR isrPir()   { gotM = true; }
void IRAM_ATTR onSampleTimer() { tickCount++; }

// ---------------- VARIABEL PROGRAM ----------------
enum SoundState : uint8_t { SS_IDLE, SS_CAPTURE, SS_LOCKOUT };
SoundState sState = SS_IDLE;

uint32_t lastTick = 0;
uint16_t minV = 4095, maxV = 0, winCount = 0;
uint16_t lastP2P = 0, peak = 0;
float    baseline = 100.0f;
uint16_t thr = MIN_LEVEL;

uint32_t tCaptureStart = 0, lockoutUntil = 0, ledOffAt = 0;
uint32_t lastHbMs = 0, lastStatMs = 0, lastMotionMs = 0;
uint32_t evSound = 0, evRejected = 0, evMotion = 0;
bool     pirReady = false;

// status panel
int      panelState = -1;
uint32_t lastStaMs = 0;

// kalibrasi
bool     calActive = false;
uint32_t calStart = 0;
uint16_t noiseMax = 0;

// antrian kirim + ACK
struct Pending {
  bool     active;
  uint8_t  tries;
  long     seq;
  uint32_t firstTx, lastTx;
  char     body[56];
};
Pending pend[4];
long alarmSeq = 0;

char    rxBuf[96];
uint8_t rxLen = 0;

// ============================================================
//  UART
// ============================================================
void sendPacket(const char* body) {
  uint8_t cs = 0;
  for (const char* p = body; *p; p++) cs ^= (uint8_t)*p;
  Serial2.printf("$%s*%02X\n", body, cs);
}

void queueSend(long seq, const char* body) {
  for (int i = 0; i < 4; i++) {
    if (!pend[i].active) {
      pend[i].active = true;
      pend[i].tries = 1;
      pend[i].seq = seq;
      pend[i].firstTx = pend[i].lastTx = millis();
      strncpy(pend[i].body, body, sizeof(pend[i].body) - 1);
      pend[i].body[sizeof(pend[i].body) - 1] = 0;
      sendPacket(pend[i].body);
      Serial.printf("[TX] %s\n", pend[i].body);
      return;
    }
  }
  Serial.println("[UART] antrian penuh, paket dibuang");
}

bool parsePacket(char* line, char* body, size_t bodySize) {
  size_t n = strlen(line);
  if (n < 5 || line[0] != '$') return false;
  char* star = strrchr(line, '*');
  if (!star || strlen(star) < 3) return false;
  uint8_t cs = 0;
  for (char* p = line + 1; p < star; p++) cs ^= (uint8_t)*p;
  uint8_t rx = (uint8_t)strtoul(star + 1, NULL, 16);
  if (cs != rx) return false;
  size_t len = star - (line + 1);
  if (len >= bodySize) return false;
  memcpy(body, line + 1, len);
  body[len] = 0;
  return true;
}

// ---------------- kalibrasi ----------------
void startCalibration(uint32_t now) {
  calActive = true;
  calStart = now;
  noiseMax = 0;
  Serial.println("[CAL] kalibrasi dimulai (exit delay) - harap tenang");
}

void finishCalibration() {
  calActive = false;
  uint32_t t = (uint32_t)((float)noiseMax * CAL_MARGIN) + CAL_OFFSET;
  if (t < MIN_LEVEL) t = MIN_LEVEL;
  if (t > CAL_MAX) t = CAL_MAX;
  thr = (uint16_t)t;
  alarmSeq++;
  char body[56];
  snprintf(body, sizeof(body), "CAL,%ld,%u,%u,%u", alarmSeq, thr, (unsigned)baseline, noiseMax);
  queueSend(alarmSeq, body);
  Serial.printf("[CAL] selesai: noiseMax=%u baseline=%.0f -> threshold=%u\n", noiseMax, baseline, thr);
}

void onPanelState(int ns, uint32_t now) {
  lastStaMs = now;
  if (ns == panelState) return;
  int prev = panelState;
  panelState = ns;
  Serial.printf("[STA] state panel = %d\n", ns);
  if (ns == 1) startCalibration(now);
  else if (prev == 1) {
    if (ns == 2) finishCalibration();
    else { calActive = false; Serial.println("[CAL] dibatalkan"); }
  }
}

bool eventsAllowed(uint32_t now) {
  bool stale = (lastStaMs == 0) || ((now - lastStaMs) > STA_STALE_MS);
  return stale || panelState == 2 || panelState == 3 || panelState == 6;
}

void handleLine(char* line) {
  char body[64];
  if (!parsePacket(line, body, sizeof(body))) {
    Serial.println("[UART] paket rusak / checksum salah -> ditolak");
    return;
  }
  if (strncmp(body, "ACK,", 4) == 0) {
    long seq = atol(body + 4);
    for (int i = 0; i < 4; i++) {
      if (pend[i].active && pend[i].seq == seq) {
        pend[i].active = false;
        Serial.printf("[UART] ACK seq=%ld (%lu ms)\n", seq, (unsigned long)(millis() - pend[i].firstTx));
      }
    }
  } else if (strncmp(body, "STA,", 4) == 0) {
    onPanelState(atoi(body + 4), millis());
  } else if (strncmp(body, "CFG,", 4) == 0) {
    long v = atol(body + 4);
    if (v >= 50 && v <= 4000) {
      thr = (uint16_t)v;
      Serial.printf("[CFG] threshold dari panel = %u\n", thr);
    }
  }
}

void pollSerial2() {
  uint8_t guard = 0;
  while (Serial2.available() && guard++ < 64) {
    char c = Serial2.read();
    if (c == '\r') continue;
    if (c == '\n') {
      rxBuf[rxLen] = 0;
      if (rxLen > 0) handleLine(rxBuf);
      rxLen = 0;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    } else {
      rxLen = 0;
    }
  }
}

// ============================================================
//  ADC (dipicu hardware timer)
// ============================================================
void handleWindow() {
  uint16_t p = maxV - minV;
  minV = 4095;
  maxV = 0;
  winCount = 0;
  lastP2P = p;

  if (calActive && (millis() - calStart) > 1000) {      // abaikan 1 detik pertama
    if (p > noiseMax) noiseMax = p;
  }
  if (sState == SS_IDLE) {
    float a = (millis() < 2000) ? 0.2f : BASE_ALPHA;    // 2 detik pertama: adaptasi cepat
    if (p < baseline * SPIKE_RATIO + BASE_FLOOR) baseline += a * ((float)p - baseline);
  } else if (sState == SS_CAPTURE) {
    if (p > peak) peak = p;
  }
}

void processSamples() {
  uint32_t cur = tickCount;
  uint8_t guard = 0;
  while (lastTick != cur && guard < 16) {
    lastTick++;
    guard++;
    uint16_t v = analogRead(PIN_AO);
    if (v < minV) minV = v;
    if (v > maxV) maxV = v;
    if (++winCount >= WINDOW_SAMPLES) handleWindow();
  }
  if (guard >= 16) lastTick = tickCount;
}

// ============================================================
//  Event suara
// ============================================================
void clearSoundFlag() {
  noInterrupts();
  gotS = false;
  interrupts();
}

void finalizeSound(uint32_t now) {
  uint32_t t1;
  noInterrupts();
  t1 = tS;
  gotS = false;
  interrupts();

  evSound++;
  float base = (baseline < BASE_FLOOR) ? BASE_FLOOR : baseline;
  bool valid = (peak >= thr) && ((float)peak >= SPIKE_RATIO * base);
  bool allowed = eventsAllowed(now);

  Serial.printf("[SUARA] level=%u base=%.0f thr=%u -> %s%s\n", peak, base, thr,
                valid ? "VALID" : "DITOLAK", (valid && !allowed) ? " (tidak dikirim: state panel)" : "");

  if (valid && allowed) {
    alarmSeq++;
    char body[56];
    snprintf(body, sizeof(body), "EVT,%ld,S,%u,%u", alarmSeq, peak, thr);
    queueSend(alarmSeq, body);
    Serial.printf("[SUARA] respon sensor: %lu ms sejak trigger\n",
                  (unsigned long)(((uint32_t)esp_timer_get_time() - t1) / 1000));
    digitalWrite(PIN_LED, HIGH);
    ledOffAt = now + 150;
    lockoutUntil = now + SOUND_LOCK_MS;
  } else {
    if (!valid) evRejected++;
    lockoutUntil = now + REJECT_LOCK_MS;
  }
  sState = SS_LOCKOUT;
}

// ============================================================
//  Setup
// ============================================================
int detectActiveEdge(uint8_t pin) {
  // Ruangan tenang: DO idle HIGH -> trigger FALLING, idle LOW -> RISING
  pinMode(pin, INPUT);
  delay(100);
  int highs = 0;
  for (int i = 0; i < 50; i++) { if (digitalRead(pin)) highs++; delay(5); }
  if (highs >= 45) { Serial.println("[DO] idle HIGH -> trigger FALLING"); return FALLING; }
  if (highs <= 5)  { Serial.println("[DO] idle LOW  -> trigger RISING");  return RISING;  }
  Serial.printf("[DO] PERINGATAN: tidak stabil (%d/50 HIGH). Putar potensiometer KY-037 sampai tenang!\n", highs);
  return FALLING;
}

void setupWatchdog() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg;
  cfg.timeout_ms = WDT_TIMEOUT_S * 1000;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);
}

void setupSampleTimer() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  sampleTimer = timerBegin(1000000);
  timerAttachInterrupt(sampleTimer, &onSampleTimer);
  timerAlarm(sampleTimer, SAMPLE_PERIOD_US, true, 0);
#else
  sampleTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(sampleTimer, &onSampleTimer, true);
  timerAlarmWrite(sampleTimer, SAMPLE_PERIOD_US, true);
  timerAlarmEnable(sampleTimer);
#endif
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  memset(pend, 0, sizeof(pend));

  Serial.println();
  Serial.println("=== SENSOR NODE V2 ===");
  Serial.printf("Reset reason: %d\n", (int)esp_reset_reason());
  Serial.println("Pastikan ruangan TENANG saat kalibrasi polaritas DO...");

  analogSetAttenuation(ADC_11db);
  int edge = detectActiveEdge(PIN_DO);
  attachInterrupt(digitalPinToInterrupt(PIN_DO), isrSound, edge);

  pinMode(PIN_PIR, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_PIR), isrPir, RISING);

  setupSampleTimer();
  lastTick = tickCount;
  setupWatchdog();

  alarmSeq = (long)(esp_random() % 30000);   // seq awal acak (hindari bentrok setelah reboot)
  Serial.printf("PIR pemanasan %lu detik. Siap.\n", (unsigned long)(PIR_WARMUP_MS / 1000));
}

// ============================================================
//  Loop utama (non-blocking)
// ============================================================
void loop() {
  esp_task_wdt_reset();
  uint32_t now = millis();

  pollSerial2();
  processSamples();

  // ---- PIR siap setelah pemanasan ----
  if (!pirReady && now >= PIR_WARMUP_MS) {
    pirReady = true;
    noInterrupts(); gotM = false; interrupts();
    Serial.println("[PIR] siap");
  }

  // ---- FSM suara ----
  switch (sState) {
    case SS_IDLE:
      if (gotS) {
        if (calActive) clearSoundFlag();          // saat kalibrasi, suara tidak dilaporkan
        else { peak = lastP2P; tCaptureStart = now; sState = SS_CAPTURE; }
      }
      break;
    case SS_CAPTURE:
      if (now - tCaptureStart >= CAPTURE_MS) finalizeSound(now);
      break;
    case SS_LOCKOUT:
      if ((int32_t)(now - lockoutUntil) >= 0) { clearSoundFlag(); sState = SS_IDLE; }
      break;
  }

  // ---- Event gerak (PIR) ----
  if (gotM) {
    noInterrupts(); gotM = false; interrupts();
    if (pirReady && (now - lastMotionMs) >= PIR_LOCK_MS) {
      lastMotionMs = now;
      evMotion++;
      if (eventsAllowed(now)) {
        alarmSeq++;
        char body[56];
        snprintf(body, sizeof(body), "EVT,%ld,M,0,%u", alarmSeq, thr);
        queueSend(alarmSeq, body);
        digitalWrite(PIN_LED, HIGH);
        ledOffAt = now + 150;
      } else {
        Serial.println("[PIR] gerak terdeteksi, tidak dikirim (state panel)");
      }
    }
  }

  // ---- Kirim ulang bila ACK belum datang ----
  for (int i = 0; i < 4; i++) {
    if (pend[i].active && (now - pend[i].lastTx) >= ACK_WAIT_MS) {
      if (pend[i].tries >= ACK_MAX_TRIES) {
        pend[i].active = false;
        Serial.printf("[UART] ACK TIMEOUT seq=%ld\n", pend[i].seq);
      } else {
        sendPacket(pend[i].body);
        pend[i].tries++;
        pend[i].lastTx = now;
        Serial.printf("[UART] kirim ulang seq=%ld (%u/%u)\n", pend[i].seq, pend[i].tries, ACK_MAX_TRIES);
      }
    }
  }

  // ---- Heartbeat ----
  if (now - lastHbMs >= HB_INTERVAL_MS) {
    lastHbMs = now;
    char hb[40];
    snprintf(hb, sizeof(hb), "HB,%lu,%u,%d", (unsigned long)(now / 1000), thr, pirReady ? 1 : 0);
    sendPacket(hb);
  }

  // ---- LED indikator ----
  if (ledOffAt && (int32_t)(now - ledOffAt) >= 0) {
    digitalWrite(PIN_LED, LOW);
    ledOffAt = 0;
  }

#if DEBUG_STATS
  if (now - lastStatMs >= 2000) {
    lastStatMs = now;
    Serial.printf("[STAT] base=%.0f p2p=%u thr=%u | suara=%lu ditolak=%lu gerak=%lu | panel=%d pir=%d\n",
                  baseline, lastP2P, thr, (unsigned long)evSound, (unsigned long)evRejected,
                  (unsigned long)evMotion, panelState, pirReady ? 1 : 0);
  }
#endif

  // ---- Uji watchdog ----
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'H') {
      Serial.println("[TEST] Simulasi hang... watchdog harus me-reset dalam beberapa detik");
      while (true) { }
    }
  }
}
