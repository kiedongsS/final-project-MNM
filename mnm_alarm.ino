/*
 * ============================================================
 *  ALARM PANEL (V2)
 *  Sistem Alarm Intrusi dengan Verifikasi Ganda (Suara + Gerak)
 * ============================================================
 *  Board   : ESP32 DevKit (Arduino IDE, ESP32 core 2.x ATAU 3.x)
 *  Library : LiquidCrystal_I2C (Frank de Brabander) -> install via Library Manager
 *            Wire, Preferences, esp_task_wdt = bawaan core ESP32
 *
 *  ALUR (FSM):
 *    DISARMED --tahan 2 dtk--> EXIT (20 dtk, sensor kalibrasi) --> ARMED
 *    ARMED --event pertama--> VERIFY (10 dtk) --event JENIS LAIN--> ALARM (latched)
 *                                 \--waktu habis--> catat "suspect" --> ARMED
 *    ALARM --tombol (setelah 1 dtk)--> COOLDOWN (5 dtk) --> ARMED
 *    Sensor offline (heartbeat hilang) --> ERROR (otomatis pulih saat sensor kembali)
 *
 *  MODE DETEKSI (untuk pengujian false alarm, ubah saat DISARMED):
 *    DUAL  = butuh suara DAN gerak  (verifikasi ganda)
 *    SUARA = suara saja memicu alarm
 *    GERAK = gerak saja memicu alarm
 *
 *  TOMBOL:  singkat (<0,8 dtk) : (ALARM) acknowledge | (lainnya) ganti halaman LCD
 *           sedang (0,8-2 dtk) : ganti MODE deteksi (hanya saat DISARMED)
 *           panjang (>=2 dtk)  : ARM / DISARM
 *
 *  Perintah via Serial Monitor (115200):
 *     'l' = cetak log   'c' = hapus log   'H' = simulasi hang (uji watchdog)
 * ============================================================
 */
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <esp_system.h>

// ---------------- PIN ----------------
#define PIN_UART_RX  16      // <- TX sensor node
#define PIN_UART_TX  17      // -> RX sensor node
#define PIN_SDA      21
#define PIN_SCL      22
#define PIN_BUZZER   14
#define PIN_LED_R    25
#define PIN_LED_Y    26
#define PIN_LED_G    27
#define PIN_BTN      19      // tombol ke GND (INPUT_PULLUP)

#define LCD_ADDR     0x27    // jika LCD kosong, coba 0x3F
#define UART_BAUD    19200

// ---------------- PARAMETER ----------------
const uint32_t EXIT_MS         = 20000;
const uint32_t VERIFY_MS       = 10000;
const uint32_t COOLDOWN_MS     = 5000;
const uint32_t ALARM_GUARD_MS  = 1000;    // tombol diabaikan 1 detik pertama alarm
const uint32_t HB_TIMEOUT_MS   = 3500;
const uint32_t STA_PERIOD_MS   = 500;
const uint32_t DEBOUNCE_MS     = 30;
const uint32_t MED_PRESS_MS    = 800;
const uint32_t LONG_PRESS_MS   = 2000;
const uint32_t BUZZ_PERIOD_MS  = 200;
const uint32_t MSG_MS          = 2000;
const uint32_t WDT_TIMEOUT_S   = 5;
#define LOG_SIZE 10

// ---------------- TIPE DATA ----------------
enum State : uint8_t { ST_DISARMED = 0, ST_EXIT = 1, ST_ARMED = 2, ST_VERIFY = 3,
                       ST_ALARM = 4, ST_COOLDOWN = 5, ST_ERROR = 6 };
enum Mode : uint8_t { MODE_DUAL = 0, MODE_SOUND = 1, MODE_MOTION = 2 };
enum BtnEvent : uint8_t { BTN_NONE, BTN_SHORT, BTN_MED, BTN_LONG };

struct LogEntry {
  uint32_t bootNo;
  uint32_t upSec;
  uint16_t level;
  uint8_t  kind;      // 'A' alarm, 'U' suspect (tidak terkonfirmasi)
  uint8_t  first;     // 'S' / 'M'
  uint8_t  second;    // 'S' / 'M' / 0
  uint8_t  mode;
  uint16_t pad;
};

// ---------------- VARIABEL ----------------
LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);
Preferences prefs;

State    state = ST_DISARMED;
bool     armed = false;
uint8_t  mode = MODE_DUAL;
uint32_t bootNo = 0, total = 0, nAlarm = 0, nSuspect = 0, wdtCount = 0;
LogEntry logBuf[LOG_SIZE];
LogEntry curEvt;

uint32_t lastRxMs = 0, lastStaMs = 0, lastCfgMs = 0;
uint32_t rxOk = 0, rxBad = 0, ignoredEvt = 0;
bool     staDirty = true;
uint16_t storedThr = 0, sensorThr = 0;
bool     pirReady = false;
uint32_t sensorUp = 0;

uint32_t exitStart = 0, vStart = 0, alarmStart = 0, cooldownStart = 0, beepUntil = 0;
char     vFirst = 0;
uint16_t vLevel = 0;
uint8_t  page = 0;

long     seen[8] = {-1, -1, -1, -1, -1, -1, -1, -1};
uint8_t  seenIdx = 0;

char     msgText[17] = "";
uint32_t msgUntil = 0;

// tombol
bool     btnRaw = HIGH, btnStable = HIGH, longFired = false;
uint32_t btnChangeMs = 0, pressStartMs = 0;

char     lcdCache[2][17] = {"", ""};
uint32_t lastLcdMs = 0;

char    rxBuf[96];
uint8_t rxLen = 0;

// ============================================================
//  Utilitas
// ============================================================
const char* stateText(State s) {
  switch (s) {
    case ST_DISARMED: return "DISARMED";
    case ST_EXIT:     return "EXIT";
    case ST_ARMED:    return "ARMED";
    case ST_VERIFY:   return "VERIFY";
    case ST_ALARM:    return "ALARM";
    case ST_COOLDOWN: return "COOLDOWN";
    default:          return "ERROR";
  }
}

const char* modeText(uint8_t m) {
  return (m == MODE_SOUND) ? "SUARA" : (m == MODE_MOTION) ? "GERAK" : "DUAL";
}

void causeText(const LogEntry& e, char* out, size_t n) {
  if (e.second) snprintf(out, n, "%c+%c", e.first, e.second);
  else snprintf(out, n, "%s", e.first == 'S' ? "SUARA" : "GERAK");
}

void beepFor(uint32_t ms) { beepUntil = millis() + ms; }

void showMsg(const char* m) {
  snprintf(msgText, sizeof(msgText), "%s", m);
  msgUntil = millis() + MSG_MS;
}

void setArmed(bool v) {
  if (armed != v) {
    armed = v;
    prefs.putBool("armed", armed);
  }
}

State idleState() { return armed ? ST_ARMED : ST_DISARMED; }

void changeState(State s) {
  if (s == state) return;
  Serial.printf("[FSM] %s -> %s\n", stateText(state), stateText(s));
  state = s;
  staDirty = true;
  if (s == ST_EXIT) exitStart = millis();
  if (s == ST_DISARMED) setArmed(false);
  if (s == ST_ARMED) setArmed(true);
}

// ============================================================
//  UART
// ============================================================
void sendPacket(const char* body) {
  uint8_t cs = 0;
  for (const char* p = body; *p; p++) cs ^= (uint8_t)*p;
  Serial2.printf("$%s*%02X\n", body, cs);
}

void sendAck(long seq) {
  char b[24];
  snprintf(b, sizeof(b), "ACK,%ld", seq);
  sendPacket(b);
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

bool isDuplicate(long seq) {
  for (int i = 0; i < 8; i++) if (seen[i] == seq) return true;
  seen[seenIdx] = seq;
  seenIdx = (seenIdx + 1) % 8;
  return false;
}

// ============================================================
//  NVS + log
// ============================================================
void logEntry(const LogEntry& e) {
  total++;
  logBuf[(total - 1) % LOG_SIZE] = e;
  prefs.putBytes("log", logBuf, sizeof(logBuf));
  prefs.putUInt("total", total);
}

void printLog() {
  Serial.printf("=== LOG NVS: %lu kejadian (alarm=%lu, suspect=%lu) | boot ke-%lu | WDT reset %lu x | mode=%s | thr=%u ===\n",
                (unsigned long)total, (unsigned long)nAlarm, (unsigned long)nSuspect,
                (unsigned long)bootNo, (unsigned long)wdtCount, modeText(mode), storedThr);
  uint32_t n = (total < LOG_SIZE) ? total : LOG_SIZE;
  for (uint32_t i = 0; i < n; i++) {
    const LogEntry& e = logBuf[(total - 1 - i) % LOG_SIZE];
    char c[8];
    causeText(e, c, sizeof(c));
    Serial.printf("#%lu %s  sebab=%s  level=%u  mode=%s  boot=%lu  uptime=%lus\n",
                  (unsigned long)(total - i), e.kind == 'A' ? "ALARM  " : "SUSPECT", c, e.level,
                  modeText(e.mode), (unsigned long)e.bootNo, (unsigned long)e.upSec);
  }
}

// ============================================================
//  Logika event
// ============================================================
void triggerAlarm(char first, char second, uint16_t level) {
  curEvt.bootNo = bootNo;
  curEvt.upSec = millis() / 1000;
  curEvt.level = level;
  curEvt.kind = 'A';
  curEvt.first = (uint8_t)first;
  curEvt.second = (uint8_t)second;
  curEvt.mode = mode;
  curEvt.pad = 0;
  nAlarm++;
  prefs.putUInt("nA", nAlarm);
  logEntry(curEvt);
  alarmStart = millis();
  Serial.printf("[ALARM] sebab=%c%c%c level=%u mode=%s\n", first, second ? '+' : ' ', second ? second : ' ',
                level, modeText(mode));
  changeState(ST_ALARM);
}

void logSuspect() {
  LogEntry e;
  memset(&e, 0, sizeof(e));
  e.bootNo = bootNo;
  e.upSec = millis() / 1000;
  e.level = vLevel;
  e.kind = 'U';
  e.first = (uint8_t)vFirst;
  e.mode = mode;
  nSuspect++;
  prefs.putUInt("nU", nSuspect);
  logEntry(e);
  Serial.printf("[SUSPECT] %c tidak terkonfirmasi dalam %lu detik -> dicatat\n", vFirst, (unsigned long)(VERIFY_MS / 1000));
}

void handleEvent(long seq, char type, unsigned level) {
  sendAck(seq);
  if (isDuplicate(seq)) return;
  Serial.printf("[RX] EVT seq=%ld jenis=%c level=%u (state=%s, mode=%s)\n", seq, type, level, stateText(state), modeText(mode));

  if (state == ST_ARMED) {
    if (mode == MODE_SOUND) {
      if (type == 'S') triggerAlarm('S', 0, level); else ignoredEvt++;
    } else if (mode == MODE_MOTION) {
      if (type == 'M') triggerAlarm('M', 0, level); else ignoredEvt++;
    } else {
      vFirst = type;
      vLevel = (type == 'S') ? level : 0;
      vStart = millis();
      changeState(ST_VERIFY);
    }
  } else if (state == ST_VERIFY) {
    if (type != vFirst) {
      uint16_t lv = (type == 'S') ? (uint16_t)level : vLevel;
      triggerAlarm(vFirst, type, lv);
    }
  } else {
    ignoredEvt++;
  }
}

void handleLine(char* line) {
  char body[64];
  if (!parsePacket(line, body, sizeof(body))) {
    rxBad++;
    Serial.println("[UART] paket rusak / checksum salah -> ditolak");
    return;
  }
  rxOk++;
  lastRxMs = millis();
  if (state == ST_ERROR) {
    Serial.println("[UART] sensor kembali online");
    changeState(idleState());
  }

  if (strncmp(body, "EVT,", 4) == 0) {
    long seq = 0;
    char type = 0;
    unsigned lvl = 0, thr = 0;
    if (sscanf(body, "EVT,%ld,%c,%u,%u", &seq, &type, &lvl, &thr) == 4 && (type == 'S' || type == 'M')) {
      handleEvent(seq, type, lvl);
    } else {
      rxBad++;
      Serial.println("[UART] format EVT tidak valid");
    }
  } else if (strncmp(body, "CAL,", 4) == 0) {
    long seq = 0;
    unsigned thr = 0, base = 0, noise = 0;
    if (sscanf(body, "CAL,%ld,%u,%u,%u", &seq, &thr, &base, &noise) == 4) {
      sendAck(seq);
      if (!isDuplicate(seq)) {
        storedThr = (uint16_t)thr;
        prefs.putUInt("thr", storedThr);
        Serial.printf("[CAL] disimpan ke NVS: thr=%u (baseline=%u, noiseMax=%u)\n", thr, base, noise);
        showMsg("Kalibrasi OK");
      }
    }
  } else if (strncmp(body, "HB,", 3) == 0) {
    unsigned long up = 0;
    unsigned thr = 0;
    int pir = 0;
    if (sscanf(body, "HB,%lu,%u,%d", &up, &thr, &pir) == 3) {
      if (up + 2 < sensorUp) Serial.println("[UART] sensor node ter-reset");
      sensorUp = up;
      sensorThr = (uint16_t)thr;
      pirReady = (pir == 1);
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
//  Tombol
// ============================================================
BtnEvent readButton(uint32_t now) {
  bool raw = digitalRead(PIN_BTN);
  if (raw != btnRaw) { btnRaw = raw; btnChangeMs = now; }
  BtnEvent ev = BTN_NONE;
  if ((now - btnChangeMs) >= DEBOUNCE_MS && raw != btnStable) {
    btnStable = raw;
    if (btnStable == LOW) {
      pressStartMs = now;
      longFired = false;
    } else if (!longFired) {
      ev = ((now - pressStartMs) >= MED_PRESS_MS) ? BTN_MED : BTN_SHORT;
    }
  }
  if (btnStable == LOW && !longFired && (now - pressStartMs) >= LONG_PRESS_MS) {
    longFired = true;
    ev = BTN_LONG;
  }
  return ev;
}

void handleButton(BtnEvent ev, uint32_t now, bool online) {
  if (ev == BTN_NONE) return;

  if (state == ST_ALARM) {                                   // alarm latched
    if (ev == BTN_SHORT && (now - alarmStart) >= ALARM_GUARD_MS) {
      Serial.println("[BTN] alarm di-acknowledge oleh petugas");
      cooldownStart = now;
      changeState(ST_COOLDOWN);
    }
    return;
  }

  if (ev == BTN_SHORT) {
    page = (page + 1) % 3;
  } else if (ev == BTN_MED) {
    if (state == ST_DISARMED) {
      mode = (mode + 1) % 3;
      prefs.putUChar("mode", mode);
      beepFor(60);
      char m[17];
      snprintf(m, sizeof(m), "Mode: %s", modeText(mode));
      showMsg(m);
      Serial.printf("[BTN] mode deteksi = %s\n", modeText(mode));
    } else {
      showMsg("DISARM dulu");
    }
  } else if (ev == BTN_LONG) {
    if (state == ST_DISARMED) {
      if (!online) showMsg("SENSOR OFFLINE");
      else if (!pirReady) showMsg("PIR PEMANASAN");
      else changeState(ST_EXIT);
    } else if (state == ST_ERROR) {
      setArmed(false);
      showMsg("DISARMED");
    } else {
      beepFor(100);
      changeState(ST_DISARMED);
    }
  }
}

// ============================================================
//  Output: LED + buzzer (non-blocking)
// ============================================================
void updateOutputs(uint32_t now) {
  bool r = false, y = false, g = false, b = false;
  switch (state) {
    case ST_DISARMED: y = true; break;
    case ST_EXIT:     y = ((now / 250) % 2) == 0; b = (now % 1000) < 50; break;
    case ST_ARMED:    g = true; break;
    case ST_VERIFY:   g = true; y = ((now / 150) % 2) == 0; break;
    case ST_ALARM:    r = true; b = ((now / BUZZ_PERIOD_MS) % 2) == 0; break;
    case ST_COOLDOWN: g = ((now / 250) % 2) == 0; break;
    case ST_ERROR:    y = ((now / 500) % 2) == 0; b = (now % 5000) < 100; break;
  }
  if (beepUntil && (int32_t)(beepUntil - now) > 0) b = true;
  digitalWrite(PIN_LED_R, r);
  digitalWrite(PIN_LED_Y, y);
  digitalWrite(PIN_LED_G, g);
  digitalWrite(PIN_BUZZER, b);
}

// ============================================================
//  LCD
// ============================================================
void lcdLine(uint8_t row, const char* text) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);
  if (strcmp(buf, lcdCache[row]) != 0) {
    lcd.setCursor(0, row);
    lcd.print(buf);
    strcpy(lcdCache[row], buf);
  }
}

void updateLcd(uint32_t now) {
  if (now - lastLcdMs < 200) return;
  lastLcdMs = now;
  char l1[40], l2[40], c[8];

  if (msgUntil && (int32_t)(msgUntil - now) > 0) {
    lcdLine(0, msgText);
    lcdLine(1, " ");
    return;
  }

  switch (state) {
    case ST_EXIT:
      if (mode == MODE_MOTION) {
        snprintf(l1, sizeof(l1), "SIAP-SIAP %2lus", (unsigned long)((EXIT_MS - (now - exitStart) + 999) / 1000));
        snprintf(l2, sizeof(l2), "Silakan keluar");
      } else {
        snprintf(l1, sizeof(l1), "KALIBRASI %2lus", (unsigned long)((EXIT_MS - (now - exitStart) + 999) / 1000));
        snprintf(l2, sizeof(l2), "Harap tenang...");
      }
      break;
    case ST_VERIFY:
      snprintf(l1, sizeof(l1), "VERIFIKASI %2lus", (unsigned long)((VERIFY_MS - (now - vStart) + 999) / 1000));
      snprintf(l2, sizeof(l2), "Tunggu: %s", vFirst == 'S' ? "GERAK" : "SUARA");
      break;
    case ST_ALARM:
      causeText(curEvt, c, sizeof(c));
      snprintf(l1, sizeof(l1), "!! ALARM !!");
      snprintf(l2, sizeof(l2), "%s Lv:%u", c, curEvt.level);
      break;
    case ST_COOLDOWN:
      snprintf(l1, sizeof(l1), "COOLDOWN %lus", (unsigned long)((COOLDOWN_MS - (now - cooldownStart) + 999) / 1000));
      snprintf(l2, sizeof(l2), "Alarm di-ACK");
      break;
    case ST_ERROR:
      snprintf(l1, sizeof(l1), "SENSOR OFFLINE");
      snprintf(l2, sizeof(l2), "Cek kabel UART");
      break;
    default:
      if (page == 0) {
        snprintf(l1, sizeof(l1), "%s %s", stateText(state), modeText(mode));
        snprintf(l2, sizeof(l2), "A:%lu U:%lu T:%u", (unsigned long)nAlarm, (unsigned long)nSuspect, sensorThr);
      } else if (page == 1) {
        if (total == 0) {
          snprintf(l1, sizeof(l1), "Belum ada log");
          snprintf(l2, sizeof(l2), " ");
        } else {
          const LogEntry& e = logBuf[(total - 1) % LOG_SIZE];
          causeText(e, c, sizeof(c));
          snprintf(l1, sizeof(l1), "#%lu %s", (unsigned long)total, e.kind == 'A' ? "ALARM" : "SUSPECT");
          snprintf(l2, sizeof(l2), "%s Lv:%u", c, e.level);
        }
      } else {
        snprintf(l1, sizeof(l1), "RX:%lu Bad:%lu", (unsigned long)rxOk, (unsigned long)rxBad);
        snprintf(l2, sizeof(l2), "Boot:%lu WDT:%lu", (unsigned long)bootNo, (unsigned long)wdtCount);
      }
      break;
  }
  lcdLine(0, l1);
  lcdLine(1, l2);
}

// ============================================================
//  Setup
// ============================================================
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

void setup() {
  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_LED_Y, OUTPUT);
  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);
  digitalWrite(PIN_BUZZER, LOW);

  Wire.begin(PIN_SDA, PIN_SCL);
  lcd.init();
  lcd.backlight();

  // ---- NVS: pulihkan konfigurasi setelah reset ----
  prefs.begin("alarm2", false);
  bootNo = prefs.getUInt("boot", 0) + 1;
  prefs.putUInt("boot", bootNo);
  armed = prefs.getBool("armed", false);
  mode = prefs.getUChar("mode", MODE_DUAL);
  if (mode > MODE_MOTION) mode = MODE_DUAL;
  storedThr = (uint16_t)prefs.getUInt("thr", 0);
  total = prefs.getUInt("total", 0);
  nAlarm = prefs.getUInt("nA", 0);
  nSuspect = prefs.getUInt("nU", 0);
  wdtCount = prefs.getUInt("wdt", 0);
  memset(logBuf, 0, sizeof(logBuf));
  if (prefs.getBytesLength("log") == sizeof(logBuf)) prefs.getBytes("log", logBuf, sizeof(logBuf));

  esp_reset_reason_t rr = esp_reset_reason();
  bool wdtReset = (rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_WDT);
  if (wdtReset) {
    wdtCount++;
    prefs.putUInt("wdt", wdtCount);
  }

  Serial.println();
  Serial.println("=== ALARM PANEL V2 ===");
  Serial.printf("Boot ke-%lu | reset reason=%d %s | armed=%d | mode=%s | thr=%u | log=%lu\n",
                (unsigned long)bootNo, (int)rr, wdtReset ? "(WATCHDOG RESET)" : "", armed,
                modeText(mode), storedThr, (unsigned long)total);

  // ---- Tes output + layar boot ----
  lcdLine(0, "ALARM PANEL V2");
  char b2[24];
  snprintf(b2, sizeof(b2), wdtReset ? "Boot %lu WDT RST" : "Boot ke-%lu", (unsigned long)bootNo);
  lcdLine(1, b2);
  digitalWrite(PIN_LED_R, HIGH); delay(200); digitalWrite(PIN_LED_R, LOW);
  digitalWrite(PIN_LED_Y, HIGH); delay(200); digitalWrite(PIN_LED_Y, LOW);
  digitalWrite(PIN_LED_G, HIGH); delay(200); digitalWrite(PIN_LED_G, LOW);
  digitalWrite(PIN_BUZZER, HIGH); delay(80); digitalWrite(PIN_BUZZER, LOW);
  delay(1000);

  state = idleState();               // status ARMED dipulihkan dari NVS
  lastRxMs = millis();               // masa tenggang menunggu heartbeat pertama
  setupWatchdog();
}

// ============================================================
//  Loop utama (non-blocking)
// ============================================================
void loop() {
  esp_task_wdt_reset();
  uint32_t now = millis();

  pollSerial2();
  bool online = (now - lastRxMs) <= HB_TIMEOUT_MS;

  // ---- Supervisi sensor (alarm yang sedang latched tidak diganggu) ----
  if (state != ST_ALARM && !online && state != ST_ERROR) {
    Serial.println("[ERR] heartbeat hilang -> SENSOR OFFLINE");
    changeState(ST_ERROR);
  }

  // ---- Timer state ----
  if (state == ST_EXIT && (now - exitStart) >= EXIT_MS) {
    beepFor(400);
    changeState(ST_ARMED);
  }
  if (state == ST_VERIFY && (now - vStart) >= VERIFY_MS) {
    logSuspect();
    changeState(ST_ARMED);
  }
  if (state == ST_COOLDOWN && (now - cooldownStart) >= COOLDOWN_MS) {
    changeState(idleState());
  }

  handleButton(readButton(now), now, online);

  // ---- Kirim status ke sensor (juga memberi tahu kapan mic harus diam) ----
  if (staDirty || (now - lastStaMs) >= STA_PERIOD_MS) {
    char s[16];
    // Kode 7 = Exit Delay TANPA kalibrasi (mode GERAK): sensor tidak mengkalibrasi suara
    int staCode = (state == ST_EXIT && mode == MODE_MOTION) ? 7 : (int)state;
    snprintf(s, sizeof(s), "STA,%d", staCode);
    sendPacket(s);
    lastStaMs = now;
    staDirty = false;
  }

  // ---- Sinkronkan threshold hasil kalibrasi dari NVS ke sensor ----
  if (online && storedThr > 0 && sensorThr > 0 && sensorThr != storedThr &&
      state != ST_EXIT && (now - lastCfgMs) >= 1000) {
    char s[24];
    snprintf(s, sizeof(s), "CFG,%u", storedThr);
    sendPacket(s);
    lastCfgMs = now;
    Serial.printf("[CFG] kirim threshold %u ke sensor (sensor memakai %u)\n", storedThr, sensorThr);
  }

  updateOutputs(now);
  updateLcd(now);

  // ---- Perintah USB ----
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'l') {
      printLog();
    } else if (c == 'c') {
      total = nAlarm = nSuspect = 0;
      memset(logBuf, 0, sizeof(logBuf));
      prefs.putBytes("log", logBuf, sizeof(logBuf));
      prefs.putUInt("total", 0);
      prefs.putUInt("nA", 0);
      prefs.putUInt("nU", 0);
      Serial.println("[NVS] log dihapus");
    } else if (c == 'H') {
      Serial.println("[TEST] Simulasi hang... watchdog harus me-reset dalam beberapa detik");
      while (true) { }
    }
  }
}
