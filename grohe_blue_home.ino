/**
 * Grohe Blue Home  ESP8266 Controller
 * =====================================
 * Board  : NodeMCU 1.0 / ESP-12E
 * Core   : ESP8266 Arduino Core 3.0.2
 *
 */

#include <ESP8266WiFi.h>
#include <ESPAsyncWebServer.h>
#include <DNSServer.h>
#include <ArduinoOTA.h>
#include <EEPROM.h>

//  Pin-Belegung 
#define PIN_CO2_SENSOR     D7   // Bin?r: HIGH = Alarm, LOW = OK
#define PIN_MOISTURE       D6   // Bin?r: HIGH = trocken, LOW = nass
#define PIN_PUMP_DC        D2   // D0 Pumpe Wasser (DC)
#define PIN_PUMP_AC        D3   // D4 Pumpe Filter (AC)
#define PIN_PUMP_WATER_OUT D8   // D2 Pumpe Ausgang Wasser
#define PIN_PUMP_CO2_OUT   D1   // D3 Pumpe Ausgang CO2

//  Konstanten
#define EEPROM_SIZE       154
#define EEPROM_SSID_ADDR    0
#define EEPROM_PASS_ADDR   64
#define EEPROM_DELAY_ADDR 128   // 4 x uint16_t = 8 bytes (one delay per pump)
#define EEPROM_SEL_ADDR   136   // 1 byte: pump selection bitmask (bit0=p1, bit1=p2, bit2=p4, bit3=p3)
#define EEPROM_DUR_ADDR   137   // 1 byte: saved duration in seconds
#define EEPROM_A0_ADDR    138   // 1 byte: A0 logic enabled (0=off, 1=on)
#define EEPROM_DURSLOTS_ADDR 139 // 5 x uint16_t = 10 bytes: configurable button durations
#define EEPROM_A0DUR_ADDR    149 // 1 x uint16_t = 2 bytes: A0 trigger duration
#define EEPROM_POSTFLUSH_ADDR      151 // 1 x uint16_t = 2 bytes: post-flush offset in seconds
#define EEPROM_POSTFLUSH_MODE_ADDR 153 // 1 byte: post-flush mode (0=AC/DC later, 1=AC/DC earlier)
#define AP_SSID          "GroheBlueHome"
#define AP_PASS          "grohe1234"
#define DNS_PORT          53
#define HTTP_PORT         80
#define OTA_HOSTNAME     "GroheBlueHome"
#define OTA_PASSWORD     "GroUp123"

//  Gateway-Watchdog
#define GW_IP            "192.168.178.1"
#define GW_MAX_RETRIES   5
#define GW_CHECK_INTERVAL 60000UL   // alle 60 s pruefen

//  Webserver-Watchdog
#define WS_WATCHDOG_INTERVAL  600000UL   // 10 min ohne Request -> Neustart
#define HEAP_MIN               4096       // < 4 KB freier Heap -> Neustart
#define CO2_PRE_CHARGE_MS      500UL     // CO2 Vorstart vor DC/AC
#define PERIODIC_RESTART_MS 3600000UL   // stündlicher Neustart gegen Heap-Fragmentierung

//  A0-Spannungsüberwachung
#define A0_READ_INTERVAL   20UL     // A0 alle 20 ms lesen (schnelle Hallsensor-Pulse erfassen)
#define A0_MAX_V           3.3f     // NodeMCU A0 Maximalspannung (0–3,3 V)
#define A0_THRESHOLD_V     3.1f     // Schwelle: unter 3,1 V → CO2-Toggle
#define A0_OVERSAMPLE      8        // Anzahl Messungen pro Lesezyklus (8x200µs = 1,6 ms)
#define A0_RETRIGGER_BLOCK_MS 2000UL // nach Auslösung für 2 s keine erneute Auslösung

//  Objekte
AsyncWebServer server(HTTP_PORT);
DNSServer      dnsServer;

//  Zustand
String savedSSID = "";
String savedPass = "";
bool   apMode    = true;

static int           gwFailCount      = 0;
static unsigned long lastGwCheck      = 0;
static unsigned long lastRequestMs    = 0;
static bool          pendingRestart   = false;
static unsigned long restartAt        = 0;
static bool          postFlushActive  = false;
static unsigned long postFlushUntilMs = 0;

// Startverzoegerung pro Pumpe in ms (Reihenfolge: DC -> AC -> Wasser -> CO2)
// Index: 0=Pumpe Wasser DC, 1=Pumpe Filter AC, 2=Ausgang Wasser, 3=Ausgang CO2
uint16_t pumpDelay[4]  = {0, 250, 250, 250};

// Persisted pump selection (bit0=p1, bit1=p2, bit2=p4, bit3=p3) and duration
static uint8_t savedPumpSel  = 0x0F; // all selected by default
static uint8_t savedDuration = 5;

bool co2OK      = true;
bool moistureOK = true;

static float         a0VoltageV      = 0.0f;
static unsigned long lastA0Read      = 0;
static unsigned long lastA0TriggerMs = 0;
static bool          a0WasBelow      = false;
static bool          a0LogicEnabled  = true;

static uint16_t durSlots[5]  = {5, 10, 20, 30, 60}; // configurable button durations
static uint16_t a0Duration   = 5;                    // duration used by A0 auto-trigger

// Post-flush offset between the two pump groups (DC/AC vs. WATER_OUT/CO2_OUT) at cycle end
static uint16_t postFlushSec  = 2; // configurable offset in seconds (was hard-coded 2 s)
static uint8_t  postFlushMode = 0; // 0 = DC/AC stop later (default), 1 = DC/AC stop earlier

bool          pumpRunning    = false;
unsigned long pumpStartMs    = 0;
unsigned long pumpDurationMs = 0;

//  EEPROM
void eepromWriteString(int addr, const String &s, int maxLen) {
  for (int i = 0; i < maxLen; i++)
    EEPROM.write(addr + i, i < (int)s.length() ? s[i] : 0);
}
String eepromReadString(int addr, int maxLen) {
  String s = "";
  for (int i = 0; i < maxLen; i++) {
    char c = EEPROM.read(addr + i);
    if (!c) break;
    s += c;
  }
  return s;
}
void eepromWriteU16(int addr, uint16_t v) {
  EEPROM.write(addr,     v & 0xFF);
  EEPROM.write(addr + 1, v >> 8);
}
uint16_t eepromReadU16(int addr) {
  return (uint16_t)EEPROM.read(addr) | ((uint16_t)EEPROM.read(addr + 1) << 8);
}
void loadDelays() {
  const uint16_t defaults[4] = {0, 250, 250, 250};
  for (int i = 0; i < 4; i++) {
    uint16_t v = eepromReadU16(EEPROM_DELAY_ADDR + i * 2);
    pumpDelay[i] = (v == 0xFFFF) ? defaults[i] : v;
  }
}
void saveDelays() {
  for (int i = 0; i < 4; i++)
    eepromWriteU16(EEPROM_DELAY_ADDR + i * 2, pumpDelay[i]);
  EEPROM.commit();
}
void loadSelection() {
  uint8_t sel = EEPROM.read(EEPROM_SEL_ADDR);
  savedPumpSel  = (sel == 0xFF) ? 0x0F : sel;
  uint8_t dur   = EEPROM.read(EEPROM_DUR_ADDR);
  savedDuration = (dur == 0xFF || dur == 0) ? 5 : dur;
}
void saveSelection(uint8_t sel, uint8_t dur) {
  EEPROM.write(EEPROM_SEL_ADDR, sel);
  EEPROM.write(EEPROM_DUR_ADDR, dur);
  EEPROM.commit();
  savedPumpSel  = sel;
  savedDuration = dur;
}
void loadA0Logic() {
  uint8_t v = EEPROM.read(EEPROM_A0_ADDR);
  a0LogicEnabled = (v != 0); // 0xFF (unwritten) = enabled by default
}
void saveA0Logic() {
  EEPROM.write(EEPROM_A0_ADDR, a0LogicEnabled ? 1 : 0);
  EEPROM.commit();
}
void loadDurSlots() {
  const uint16_t defaults[5] = {5, 10, 20, 30, 60};
  for (int i = 0; i < 5; i++) {
    uint16_t v = eepromReadU16(EEPROM_DURSLOTS_ADDR + i * 2);
    durSlots[i] = (v == 0xFFFF || v == 0) ? defaults[i] : v;
  }
  uint16_t v = eepromReadU16(EEPROM_A0DUR_ADDR);
  a0Duration = (v == 0xFFFF || v == 0) ? 5 : v;
}
void saveDurSlots() {
  for (int i = 0; i < 5; i++)
    eepromWriteU16(EEPROM_DURSLOTS_ADDR + i * 2, durSlots[i]);
  eepromWriteU16(EEPROM_A0DUR_ADDR, a0Duration);
  EEPROM.commit();
}
void loadPostFlush() {
  uint16_t v = eepromReadU16(EEPROM_POSTFLUSH_ADDR);
  postFlushSec = (v == 0xFFFF) ? 2 : v;
  uint8_t m = EEPROM.read(EEPROM_POSTFLUSH_MODE_ADDR);
  postFlushMode = (m == 1) ? 1 : 0;
}
void savePostFlush() {
  eepromWriteU16(EEPROM_POSTFLUSH_ADDR, postFlushSec);
  EEPROM.write(EEPROM_POSTFLUSH_MODE_ADDR, postFlushMode);
  EEPROM.commit();
}

//  Sensoren
void readSensors() {
  co2OK      = (digitalRead(PIN_CO2_SENSOR) == LOW);
  moistureOK = (digitalRead(PIN_MOISTURE)   == HIGH);
}

// A0 lesen und CO2-Wasser bei Spannungsabfall umschalten
void handleA0() {
  if (millis() - lastA0Read < A0_READ_INTERVAL) return;
  lastA0Read = millis();
  uint32_t sum = 0;
  for (uint8_t i = 0; i < A0_OVERSAMPLE; i++) {
    sum += analogRead(A0);
    delayMicroseconds(200);
  }
  a0VoltageV = (sum / (float)A0_OVERSAMPLE) * (A0_MAX_V / 1023.0f);

  if (!a0LogicEnabled) return;

  bool isBelow = (a0VoltageV < A0_THRESHOLD_V);
  if (isBelow && !a0WasBelow) {
    if (millis() - lastA0TriggerMs >= A0_RETRIGGER_BLOCK_MS) {
      lastA0TriggerMs = millis();
      if (pumpRunning || postFlushActive) {
        stopAllPumpsWithFlush();
      } else {
        readSensors();
        pumpDurationMs = (unsigned long)a0Duration * 1000UL;
        pumpStartMs    = millis();
        pumpRunning    = true;
        bool sel[4] = {true, true, true, co2OK}; // DC, AC, WATER_OUT, CO2_OUT
        startPumpSeq(sel);
      }
    }
  }
  a0WasBelow = isBelow;
}

// Non-blocking sequencer globals
static const uint8_t SEQ_PINS[4] = {
  PIN_PUMP_DC, PIN_PUMP_AC, PIN_PUMP_WATER_OUT, PIN_PUMP_CO2_OUT
};
// All pumps are active-high
static const uint8_t SEQ_ON[4]  = {HIGH, HIGH, HIGH, HIGH};
static const uint8_t SEQ_OFF[4] = {LOW,  LOW,  LOW,  LOW};
static bool          seqActive = false;
static uint8_t       seqStep   = 0;
static bool          seqSel[4] = {};
static unsigned long seqFireAt = 0;

//  Pumpen
void stopAllPumps() {
  seqActive       = false;
  postFlushActive = false;
  digitalWrite(PIN_PUMP_DC,        LOW);
  digitalWrite(PIN_PUMP_AC,        LOW);
  digitalWrite(PIN_PUMP_CO2_OUT,   LOW);
  digitalWrite(PIN_PUMP_WATER_OUT, LOW);
  pumpRunning = false;
}
void stopAllPumpsWithFlush() {
  seqActive = false;
  pumpRunning = false;
  if (postFlushMode == 1) {
    // DC/AC pumps stop earlier: switch them off now, keep the output valves
    // running for postFlushSec longer.
    digitalWrite(PIN_PUMP_DC, LOW);
    digitalWrite(PIN_PUMP_AC, LOW);
  } else {
    // DC/AC pumps stop later (default): switch the output valves off now,
    // keep DC/AC running for postFlushSec longer.
    digitalWrite(PIN_PUMP_CO2_OUT,   LOW);
    digitalWrite(PIN_PUMP_WATER_OUT, LOW);
  }
  postFlushActive  = true;
  postFlushUntilMs = millis() + (unsigned long)postFlushSec * 1000UL;
}
void handlePumpTimer() {
  if (pumpRunning && millis() - pumpStartMs >= pumpDurationMs)
    stopAllPumpsWithFlush();
}
void handlePostFlush() {
  if (!postFlushActive) return;
  if (millis() >= postFlushUntilMs) {
    if (postFlushMode == 1) {
      digitalWrite(PIN_PUMP_CO2_OUT,   LOW);
      digitalWrite(PIN_PUMP_WATER_OUT, LOW);
    } else {
      digitalWrite(PIN_PUMP_DC, LOW);
      digitalWrite(PIN_PUMP_AC, LOW);
    }
    postFlushActive = false;
  }
}

void startPumpSeq(bool sel[4]) {
  memcpy(seqSel, sel, sizeof(seqSel));
  // CO2_OUT and WATER_OUT fire immediately (pre-charge), then DC/AC follow after CO2_PRE_CHARGE_MS
  bool hasPreStart = seqSel[3] || seqSel[2];
  if (hasPreStart) {
    if (seqSel[3]) { digitalWrite(PIN_PUMP_CO2_OUT,   HIGH); seqSel[3] = false; }
    if (seqSel[2]) { digitalWrite(PIN_PUMP_WATER_OUT, HIGH); seqSel[2] = false; }
    seqStep = 0;
    while (seqStep < 4 && !seqSel[seqStep]) seqStep++;
    if (seqStep < 4) {
      seqFireAt = millis() + CO2_PRE_CHARGE_MS;
      seqActive = true;
    }
  } else {
    seqStep = 0;
    while (seqStep < 4 && !seqSel[seqStep]) seqStep++;
    if (seqStep < 4) {
      seqFireAt = millis() + pumpDelay[seqStep];
      seqActive = true;
    }
  }
}

void tickStartSeq() {
  if (!seqActive || millis() < seqFireAt) return;
  digitalWrite(SEQ_PINS[seqStep], SEQ_ON[seqStep]);
  seqStep++;
  while (seqStep < 4 && !seqSel[seqStep]) seqStep++;
  if (seqStep < 4)
    seqFireAt = millis() + pumpDelay[seqStep];
  else
    seqActive = false;
}

static void scheduleRestart(unsigned long delayMs) {
  pendingRestart = true;
  restartAt      = millis() + delayMs;
}

//  CSS (PROGMEM)
static const char CSS[] PROGMEM =
  "<style>"
  "@import url('https://fonts.googleapis.com/css2?family=Rajdhani:wght@400;600;700&family=Share+Tech+Mono&display=swap');"
  ":root{--bg:#0a0e17;--su:#111827;--bo:#1e3a5f;--ac:#00b4d8;--a2:#0077b6;"
         "--gr:#00e676;--re:#ff1744;--tx:#e2e8f0;--mu:#64748b;}"
  "*{box-sizing:border-box;margin:0;padding:0}"
  "body{background:var(--bg);color:var(--tx);font-family:'Rajdhani',sans-serif;min-height:100vh;"
       "background-image:radial-gradient(ellipse at 20% 20%,rgba(0,180,216,.08) 0%,transparent 60%),"
       "radial-gradient(ellipse at 80% 80%,rgba(0,119,182,.06) 0%,transparent 60%);}"
  "nav{background:rgba(17,24,39,.92);border-bottom:1px solid var(--bo);"
      "display:flex;align-items:center;padding:0 20px;height:54px;"
      "position:sticky;top:0;z-index:99;}"
  ".logo{font-size:.95rem;font-weight:700;color:var(--ac);letter-spacing:.1em;"
        "text-transform:uppercase;margin-right:auto;white-space:nowrap;}"
  "nav a{color:var(--mu);text-decoration:none;font-size:.82rem;font-weight:600;"
        "padding:16px 11px;border-bottom:2px solid transparent;transition:.2s;}"
  "nav a:hover,nav a.act{color:var(--ac);border-bottom-color:var(--ac);}"
  "main{max-width:700px;margin:0 auto;padding:26px 14px;}"
  "h1{font-size:1.35rem;font-weight:700;margin-bottom:20px;}"
  ".card{background:var(--su);border:1px solid var(--bo);border-radius:12px;"
        "padding:20px;margin-bottom:16px;}"
  ".ct{font-size:.66rem;font-weight:700;letter-spacing:.2em;color:var(--mu);"
      "text-transform:uppercase;margin-bottom:13px;}"
  ".amp{display:flex;align-items:center;gap:13px;}"
  ".dot{width:17px;height:17px;border-radius:50%;flex-shrink:0;box-shadow:0 0 9px currentColor;}"
  ".dot.g{background:var(--gr);color:var(--gr);}"
  ".dot.r{background:var(--re);color:var(--re);}"
  ".albl{font-size:.93rem;font-weight:600;}"
  ".sep{border:none;border-top:1px solid rgba(255,255,255,.05);margin:9px 0;}"
  ".cg{display:grid;grid-template-columns:1fr 1fr;gap:9px;}"
  ".cc{background:rgba(255,255,255,.03);border:1px solid var(--bo);"
      "border-radius:8px;padding:11px 13px;cursor:pointer;"
      "display:flex;align-items:center;gap:9px;transition:.2s;}"
  ".cc:hover{border-color:var(--a2);}"
  ".cc input[type=checkbox],.cc input[type=radio]{accent-color:var(--ac);width:15px;height:15px;flex-shrink:0;}"
  ".cc label{cursor:pointer;font-size:.86rem;font-weight:600;}"
  ".cc input:checked+label{color:var(--ac);}"
  ".cc:has(input:checked){border-color:var(--ac);background:rgba(0,180,216,.07);}"
  ".dr{display:flex;flex-wrap:wrap;gap:7px;}"
  ".db{background:rgba(255,255,255,.04);border:1px solid var(--bo);"
      "color:var(--mu);border-radius:6px;padding:7px 15px;cursor:pointer;"
      "font-family:'Rajdhani',sans-serif;font-size:.86rem;font-weight:600;transition:.2s;}"
  ".db:hover{border-color:var(--a2);color:var(--tx);}"
  ".db.sel{border-color:var(--ac);color:var(--ac);background:rgba(0,180,216,.1);}"
  ".bstart{display:block;width:100%;padding:12px;border:none;border-radius:10px;"
          "background:linear-gradient(135deg,var(--a2),var(--ac));"
          "color:#fff;font-family:'Rajdhani',sans-serif;font-size:.97rem;"
          "font-weight:700;letter-spacing:.1em;cursor:pointer;text-transform:uppercase;"
          "transition:.2s;margin-top:7px;}"
  ".bstart:hover{filter:brightness(1.14);}"
  ".bstart:active{transform:scale(.98);}"
  ".bstart:disabled{background:var(--mu);cursor:not-allowed;filter:none;}"
  ".banner{background:rgba(0,180,216,.1);border:1px solid var(--ac);"
          "border-radius:10px;padding:12px 15px;display:none;"
          "align-items:center;gap:11px;margin-bottom:16px;}"
  ".pulse{width:9px;height:9px;border-radius:50%;background:var(--ac);"
         "animation:pu 1s infinite;flex-shrink:0;}"
  "@keyframes pu{0%,100%{opacity:1;transform:scale(1)}50%{opacity:.3;transform:scale(.6)}}"
  ".bstop{background:rgba(255,23,68,.12);border:1px solid var(--re);"
         "color:var(--re);border-radius:6px;padding:5px 12px;cursor:pointer;"
         "font-family:'Rajdhani',sans-serif;font-weight:700;font-size:.8rem;margin-left:auto;}"
  ".fg{margin-bottom:13px;}"
  ".fg label{display:block;font-size:.7rem;font-weight:700;"
            "letter-spacing:.12em;color:var(--mu);margin-bottom:5px;text-transform:uppercase;}"
  ".fg input{width:100%;background:rgba(255,255,255,.05);border:1px solid var(--bo);"
            "border-radius:8px;padding:9px 12px;color:var(--tx);font-size:.9rem;"
            "font-family:'Rajdhani',sans-serif;outline:none;transition:.2s;}"
  ".fg input:focus{border-color:var(--ac);}"
  ".bsave{padding:10px 24px;border:none;border-radius:8px;background:var(--a2);"
         "color:#fff;font-family:'Rajdhani',sans-serif;font-size:.9rem;"
         "font-weight:700;letter-spacing:.1em;cursor:pointer;text-transform:uppercase;transition:.2s;}"
  ".bsave:hover{filter:brightness(1.14);}"
  ".mono{font-family:'Share Tech Mono',monospace;font-size:.8rem;color:var(--ac);}"
  ".foot{text-align:center;color:var(--mu);font-size:.69rem;letter-spacing:.1em;padding:26px 0 10px;}"
  ".foot a{color:var(--ac);text-decoration:none;}"
  "</style>";

// Build page header into a stream
static void pageStart(AsyncResponseStream *r, const char* title, const char* activeNav) {
  r->print(F("<!DOCTYPE html><html lang='de'><head>"
             "<meta charset='UTF-8'>"
             "<meta name='viewport' content='width=device-width,initial-scale=1'>"
             "<title>"));
  r->print(title);
  r->print(F("</title>"));
  r->print(FPSTR(CSS));
  r->print(F("</head><body>"
             "<nav>"
             "<div class='logo'>&#x2022;&nbsp;Grohe Blue "
             "<span style='color:var(--re);font-size:.66em;letter-spacing:.04em;'>HACKED EDITION</span>"
             "</div>"));

  struct { const char* href; const char* label; } nav[] = {
    {"/",        "Main"},
    {"/pumpen",  "Pumpen"},
    {"/config",  "Einstellungen"}
  };
  for (auto& n : nav) {
    r->print(F("<a href='"));
    r->print(n.href);
    r->print(F("'"));
    if (strcmp(n.href, activeNav) == 0) r->print(F(" class='act'"));
    r->print(F(">"));
    r->print(n.label);
    r->print(F("</a>"));
  }
  r->print(F("</nav><main>"));
}

static void pageEnd(AsyncResponseStream *r) {
  r->print(F("<div class='foot'>Grohe Blue Home &bull; Hacked Edition</div>"
             "</main></body></html>"));
}

//  GET /  Main
static void handleMain(AsyncWebServerRequest *request) {
  AsyncResponseStream *r = request->beginResponseStream("text/html; charset=utf-8");
  pageStart(r, "Grohe Blue Home", "/");

  r->print(F("<h1>Main</h1>"
             "<div class='banner' id='bn'>"
               "<div class='pulse'></div>"
               "<span style='font-weight:600;'>L&auml;uft &mdash; noch "
                 "<span class='mono' id='cd'>&#8211;</span>"
               "</span>"
               "<button class='bstop' id='sbtn' type='button'>&#9646;&#9646; STOPP</button>"
             "</div>"
             "<div class='card'>"
               "<div class='ct'>Sensoren</div>"
               "<div class='amp'>"
                 "<div class='dot' id='c2d'></div>"
                 "<span class='albl' id='c2l'>&#8230;</span>"
               "</div>"
               "<hr class='sep'>"
               "<div class='amp' style='margin-top:7px;'>"
                 "<div class='dot' id='mod'></div>"
                 "<span class='albl' id='mol'>&#8230;</span>"
               "</div>"
             "</div>"
             "<div class='card'>"
               "<div class='ct'>Dauer</div>"
               "<div class='dr'>"));

  for (int i = 0; i < 5; i++) {
    r->printf("<button type='button' class='db%s' onclick='sd(this,%u)'>%u&nbsp;s</button>",
              savedDuration == durSlots[i] ? " sel" : "", durSlots[i], durSlots[i]);
  }

  r->printf("</div><input type='hidden' id='dv' value='%d'>"
            "</div>"
            "<div class='card'>"
              "<div class='ct'>Zapfen</div>"
              "<button type='button' class='bstart bpreset' id='bw'>Wasser</button>"
              "<button type='button' class='bstart bpreset' id='bwc'>Wasser + CO&sup2;</button>"
              "<button type='button' class='bstart bpreset' id='bc'>CO&sup2;</button>"
            "</div>", savedDuration);

  r->print(F("<script>"
             "function sd(el,v){"
               "document.querySelectorAll('.db').forEach(function(b){b.classList.remove('sel');});"
               "el.classList.add('sel');"
               "document.getElementById('dv').value=v;"
             "}"
             "function dot(id,ok){"
               "document.getElementById(id).className='dot '+(ok?'g':'r');"
             "}"
             "function runPreset(params){"
               "var dur=document.getElementById('dv').value;"
               "fetch('/run',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:params+'&duration='+dur})"
               ".then(function(){poll();}).catch(function(){});"
             "}"
             "function poll(){"
               "fetch('/api/status')"
               ".then(function(r){return r.json();})"
               ".then(function(d){"
                 "dot('c2d',d.co2_ok);"
                 "document.getElementById('c2l').textContent="
                   "d.co2_ok?'CO² Druck OK':'CO² Druck zu niedrig!';"
                 "dot('mod',d.moisture_ok);"
                 "document.getElementById('mol').textContent="
                   "d.moisture_ok?'Feuchtigkeit OK — Trocken':'Feuchtigkeit! Leckage erkannt';"
                 "var bn=document.getElementById('bn');"
                 "bn.style.display=d.pump_running?'flex':'none';"
                 "if(d.pump_running)"
                   "document.getElementById('cd').textContent=d.remaining_sec+' s';"
                 "document.getElementById('bw').disabled=d.pump_running;"
                 "document.getElementById('bwc').disabled=d.pump_running||!d.co2_ok;"
                 "document.getElementById('bc').disabled=d.pump_running||!d.co2_ok;"
               "})"
               ".catch(function(){});"
             "}"
             "document.getElementById('sbtn').addEventListener('click',function(){"
               "fetch('/stop',{method:'POST'})"
               ".then(function(){poll();}).catch(function(){});"
             "});"
             "document.getElementById('bw').addEventListener('click',function(){runPreset('p1=1&p4=1');});"
             "document.getElementById('bwc').addEventListener('click',function(){runPreset('p1=1&p2=1&p4=1&p3=1');});"
             "document.getElementById('bc').addEventListener('click',function(){runPreset('p1=1&p2=1&p3=1');});"
             "poll();"
             "setInterval(poll,1000);"
             "</script>"
           ));

  pageEnd(r);
  request->send(r);
}

//  GET /pumpen
static void handlePumpen(AsyncWebServerRequest *request) {
  AsyncResponseStream *r = request->beginResponseStream("text/html; charset=utf-8");
  pageStart(r, "Pumpen", "/pumpen");

  r->print(F("<h1>Pumpen</h1>"
             "<div class='banner' id='bn'>"
               "<div class='pulse'></div>"
               "<span style='font-weight:600;'>L&auml;uft &mdash; noch "
                 "<span class='mono' id='cd'>&#8211;</span>"
               "</span>"
               "<button class='bstop' id='sbtn' type='button'>&#9646;&#9646; STOPP</button>"
             "</div>"
             "<div class='card'>"
               "<div class='ct'>Sensoren</div>"
               "<div class='amp'>"
                 "<div class='dot' id='c2d'></div>"
                 "<span class='albl' id='c2l'>&#8230;</span>"
               "</div>"
               "<hr class='sep'>"
               "<div class='amp' style='margin-top:7px;'>"
                 "<div class='dot' id='mod'></div>"
                 "<span class='albl' id='mol'>&#8230;</span>"
               "</div>"
             "</div>"
             "<form id='pf' action='/run' method='POST'>"
             "<div class='card'>"
               "<div class='ct'>Pumpen w&auml;hlen</div>"
               "<div class='cg'>"));

  // Checkboxes with persisted state
  // bitmask: bit0=p1, bit1=p2, bit2=p4, bit3=p3
  struct { const char* name; const char* id; const char* label; uint8_t bit; } pumps[4] = {
    {"p1","p1","1&nbsp;&middot;&nbsp;Pumpe Wasser <span class='mono'>(DC)</span>", 0x01},
    {"p2","p2","2&nbsp;&middot;&nbsp;Pumpe Filter <span class='mono'>(AC)</span>", 0x02},
    {"p4","p4","3&nbsp;&middot;&nbsp;Ausgang Wasser",                             0x04},
    {"p3","p3","4&nbsp;&middot;&nbsp;Ausgang CO&sup2;",                           0x08},
  };
  for (auto& p : pumps) {
    r->printf("<div class='cc'><input type='checkbox' name='%s' id='%s' value='1'%s>"
              "<label for='%s'>%s</label></div>",
              p.name, p.id, (savedPumpSel & p.bit) ? " checked" : "", p.id, p.label);
  }

  r->print(F(           "</div>"
             "</div>"
             "<div class='card'>"
               "<div class='ct'>Dauer</div>"
               "<div class='dr'>"));

  // Duration buttons with persisted state
  for (int i = 0; i < 5; i++) {
    r->printf("<button type='button' class='db%s' onclick='sd(this,%u)'>%u&nbsp;s</button>",
              savedDuration == durSlots[i] ? " sel" : "", durSlots[i], durSlots[i]);
  }

  r->printf("</div><input type='hidden' name='duration' id='dv' value='%d'>"
             "</div>"
             "<div style='display:flex;gap:9px;margin-top:7px;'>"
             "<button type='button' class='bsave' id='savebtn' style='flex:0 0 auto;'>"
               "&#10003;&nbsp;Auswahl speichern"
             "</button>"
             "<button type='submit' class='bstart' id='go' style='flex:1;margin-top:0;'>"
               "&#9654;&nbsp;Pumpen starten"
             "</button>"
             "</div>"
             "</form>", savedDuration);

  r->print(F("<script>"
             "function sd(el,v){"
               "document.querySelectorAll('.db').forEach(function(b){b.classList.remove('sel');});"
               "el.classList.add('sel');"
               "document.getElementById('dv').value=v;"
             "}"
             "function dot(id,ok){"
               "document.getElementById(id).className='dot '+(ok?'g':'r');"
             "}"
             "function poll(){"
               "fetch('/api/status')"
               ".then(function(r){return r.json();})"
               ".then(function(d){"
                 "dot('c2d',d.co2_ok);"
                 "document.getElementById('c2l').textContent="
                   "d.co2_ok?'CO\u00B2 Druck OK':'CO\u00B2 Druck zu niedrig!';"
                 "dot('mod',d.moisture_ok);"
                 "document.getElementById('mol').textContent="
                   "d.moisture_ok?'Feuchtigkeit OK \u2014 Trocken':'Feuchtigkeit! Leckage erkannt';"
                 "var bn=document.getElementById('bn');"
                 "bn.style.display=d.pump_running?'flex':'none';"
                 "if(d.pump_running)"
                   "document.getElementById('cd').textContent=d.remaining_sec+' s';"
                 "document.getElementById('go').disabled=d.pump_running;"
                 "var p3=document.getElementById('p3');"
                 "p3.disabled=!d.co2_ok;"
                 "if(!d.co2_ok)p3.checked=false;"
               "})"
               ".catch(function(){});"
             "}"
             "document.getElementById('pf').addEventListener('submit',function(e){"
               "e.preventDefault();"
               "fetch('/run',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams(new FormData(this))})"
               ".then(function(){poll();}).catch(function(){});"
             "});"
             "document.getElementById('sbtn').addEventListener('click',function(){"
               "fetch('/stop',{method:'POST'})"
               ".then(function(){poll();}).catch(function(){});"
             "});"
             "document.getElementById('savebtn').addEventListener('click',function(){"
               "var b=this;"
               "fetch('/savesel',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams(new FormData(document.getElementById('pf')))})"
               ".then(function(){b.textContent='\\u2713 Gespeichert!';setTimeout(function(){b.innerHTML='\\u2713&nbsp;Auswahl speichern';},1500);})"
               ".catch(function(){});"
             "});"
             "poll();"
             "setInterval(poll,1000);"
             "</script>;"
           ));

  pageEnd(r);
  request->send(r);
}

//  GET /config
static void handleConfig(AsyncWebServerRequest *request) {
  AsyncResponseStream *r = request->beginResponseStream("text/html; charset=utf-8");
  pageStart(r, "Einstellungen", "/config");

  r->print(F("<h1>Einstellungen</h1>"
             "<div class='card'>"
               "<div class='ct'>WLAN-Konfiguration</div>"));
  if (!apMode && savedSSID.length()) {
    r->print(F("<p style='font-size:.78rem;color:var(--mu);margin-bottom:13px;'>"
                 "Verbunden mit: <span class='mono' id='wssid-cur'></span>"
               "</p>"));
  }
  r->print(F("<form id='wf' action='/savewifi' method='POST'>"
               "<div class='fg'>"
                 "<label>SSID (Netzwerkname)</label>"));
  r->printf("<input type='text' name='ssid' id='wssid' placeholder='Ihr WLAN-Name' value='%s'>",
            savedSSID.c_str());
  r->print(F("</div>"
               "<div class='fg'>"
                 "<label>Passwort</label>"));
  r->printf("<input type='password' name='pass' id='wpass' placeholder='&#8226;&#8226;&#8226;&#8226;&#8226;&#8226;&#8226;&#8226;' value='%s'>",
            savedPass.c_str());
  r->print(F("</div>"
               "<button type='submit' id='wsave' class='bsave'>Speichern &amp; verbinden</button>"
             "</form>"
             "</div>"
             "<script>"
               "(function(){"
                 "var p=document.getElementById('wpass');"
                 "var b=document.getElementById('wsave');"));
  if (!apMode && savedSSID.length()) {
    r->printf("document.getElementById('wssid-cur').textContent='%s';", savedSSID.c_str());
  }
  r->print(F(   "function chk(){b.disabled=p.value.trim()==='';}"
                 "p.addEventListener('input',chk);"
                 "chk();"
               "})();"
             "</script>"
             "<div class='card'>"
               "<div class='ct'>Startverz&ouml;gerung pro Pumpe (ms)</div>"
               "<p style='font-size:.78rem;color:var(--mu);margin-bottom:13px;'>"
                 "Wartezeit vor dem Starten jeder Pumpe in der Reihenfolge 1&rarr;4.</p>"
               "<form action='/saveconfig' method='POST'>"));

  const char* pumpNames[4] = {
    "1 &middot; Pumpe Wasser (DC)",
    "2 &middot; Pumpe Filter (AC)",
    "3 &middot; Ausgang Wasser",
    "4 &middot; Ausgang CO&sup2;"
  };
  const char* pumpParams[4] = {"d0","d1","d2","d3"};
  for (int i = 0; i < 4; i++) {
    r->print(F("<div class='fg'><label>"));
    r->print(pumpNames[i]);
    r->printf("</label><input type='number' name='%s' min='0' max='5000' value='%u'></div>",
              pumpParams[i], pumpDelay[i]);
  }

  r->print(F("<button type='submit' class='bsave'>Speichern</button>"
             "</form></div>"
             "<div class='card'>"
               "<div class='ct'>Laufzeiten (Sekunden)</div>"
               "<p style='font-size:.78rem;color:var(--mu);margin-bottom:13px;'>"
                 "Werte f&uuml;r die 5 Dauer-Schaltfl&auml;chen. "
                 "Der 6.&nbsp;Wert gilt f&uuml;r den A0-Ausl&ouml;ser.</p>"
               "<form action='/savedurslots' method='POST'>"
                 "<div style='display:grid;grid-template-columns:1fr 1fr;gap:9px;margin-bottom:13px;'>"));
  const char* slotLabels[6] = {"Taste 1","Taste 2","Taste 3","Taste 4","Taste 5","A0-Ausl&ouml;ser"};
  const char* slotParams[6] = {"s0","s1","s2","s3","s4","a0d"};
  for (int i = 0; i < 5; i++) {
    r->print(F("<div class='fg'><label>"));
    r->print(slotLabels[i]);
    r->printf("</label><input type='number' name='%s' min='1' max='999' value='%u'></div>",
              slotParams[i], durSlots[i]);
  }
  r->print(F("<div class='fg'><label>A0-Ausl&ouml;ser</label>"));
  r->printf("<input type='number' name='a0d' min='1' max='999' value='%u'></div>", a0Duration);
  r->print(F(   "</div>"
               "<button type='submit' class='bsave'>Speichern</button>"
             "</form></div>"
             "<div class='card'>"
               "<div class='ct'>Nachlauf (Sekunden)</div>"
               "<p style='font-size:.78rem;color:var(--mu);margin-bottom:13px;'>"
                 "Zeitversatz zwischen den Pumpen Wasser/Filter (DC/AC) und den "
                 "Ausg&auml;ngen Wasser/CO&sup2; am Zyklusende.</p>"
               "<form action='/savepostflush' method='POST'>"
                 "<div class='fg'><label>Nachlaufzeit (s)</label>"));
  r->printf("<input type='number' name='pfs' min='0' max='60' value='%u'></div>", postFlushSec);
  r->print(F(   "<div class='fg'><label>Modus</label>"
                 "<div class='cg'>"
                   "<div class='cc'><input type='radio' name='pfm' id='pfm0' value='0'"));
  r->print(postFlushMode == 0 ? F(" checked") : F(""));
  r->print(F(   "><label for='pfm0'>DC/AC stoppen sp&auml;ter</label></div>"
                   "<div class='cc'><input type='radio' name='pfm' id='pfm1' value='1'"));
  r->print(postFlushMode == 1 ? F(" checked") : F(""));
  r->print(F(   "><label for='pfm1'>DC/AC stoppen fr&uuml;her</label></div>"
                 "</div></div>"
               "<button type='submit' class='bsave'>Speichern</button>"
             "</form></div>"
             "<div class='card'>"
               "<div class='ct'>System</div>"
               "<p style='font-size:.78rem;color:var(--mu);margin-bottom:13px;'>"
                 "Ger&auml;t sofort neu starten. Laufende Pumpzyklen werden gestoppt.</p>"
               "<button type='button' id='rebootbtn' class='bstart' "
                 "style='background:linear-gradient(135deg,#c62828,var(--re));'>"
                 "&#8635;&nbsp;Neustart"
               "</button>"
             "</div>"
             "<script>"
               "document.getElementById('rebootbtn').addEventListener('click',function(){"
                 "if(!confirm('Ger\\u00e4t jetzt neu starten?'))return;"
                 "this.disabled=true;this.textContent='Neustart\\u2026';"
                 "fetch('/reboot',{method:'POST'}).catch(function(){});"
               "});"
             "</script>"
             "<div class='card'>"
               "<div class='ct'>A0-Spannungslogik</div>"
               "<p style='font-size:.78rem;color:var(--mu);margin-bottom:13px;'>"
                 "CO&sup2;-Wasser automatisch ein-/ausschalten, wenn A0-Spannung unter 3,1&nbsp;V f&auml;llt.</p>"
               "<form action='/savea0logic' method='POST'>"
                 "<div class='cc' style='margin-bottom:13px;'>"));
  r->printf("<input type='checkbox' name='a0en' id='a0en' value='1'%s>"
            "<label for='a0en'>A0-Logik aktiv</label>",
            a0LogicEnabled ? " checked" : "");
  r->print(F(   "</div>"
               "<button type='submit' class='bsave'>Speichern</button>"
             "</form></div>"));
  pageEnd(r);
  request->send(r);
}

//  POST /saveconfig
static void handleSaveConfig(AsyncWebServerRequest *request) {
  const char* params[4] = {"d0","d1","d2","d3"};
  for (int i = 0; i < 4; i++) {
    if (request->hasParam(params[i], true)) {
      int v = request->getParam(params[i], true)->value().toInt();
      if (v < 0)    v = 0;
      if (v > 5000) v = 5000;
      pumpDelay[i] = (uint16_t)v;
    }
  }
  saveDelays();
  request->redirect("/config");
}

//  POST /savea0logic  -- persist A0 logic enable flag to EEPROM
static void handleSaveA0Logic(AsyncWebServerRequest *request) {
  a0LogicEnabled = request->hasParam("a0en", true);
  saveA0Logic();
  request->redirect("/config");
}

//  POST /savedurslots  -- persist configurable duration slots to EEPROM
static void handleSaveDurSlots(AsyncWebServerRequest *request) {
  const char* params[5] = {"s0","s1","s2","s3","s4"};
  for (int i = 0; i < 5; i++) {
    if (request->hasParam(params[i], true)) {
      int v = request->getParam(params[i], true)->value().toInt();
      if (v < 1)   v = 1;
      if (v > 999) v = 999;
      durSlots[i] = (uint16_t)v;
    }
  }
  if (request->hasParam("a0d", true)) {
    int v = request->getParam("a0d", true)->value().toInt();
    if (v < 1)   v = 1;
    if (v > 999) v = 999;
    a0Duration = (uint16_t)v;
  }
  saveDurSlots();
  request->redirect("/config");
}

//  POST /savepostflush  -- persist post-flush offset/mode to EEPROM
static void handleSavePostFlush(AsyncWebServerRequest *request) {
  if (request->hasParam("pfs", true)) {
    int v = request->getParam("pfs", true)->value().toInt();
    if (v < 0)  v = 0;
    if (v > 60) v = 60;
    postFlushSec = (uint16_t)v;
  }
  if (request->hasParam("pfm", true)) {
    int v = request->getParam("pfm", true)->value().toInt();
    postFlushMode = (v == 1) ? 1 : 0;
  }
  savePostFlush();
  request->redirect("/config");
}

//  POST /reboot
static void handleReboot(AsyncWebServerRequest *request) {
  request->send(200, "application/json", "{\"ok\":true}");
  scheduleRestart(500);
}

//  POST /run
static void handleRun(AsyncWebServerRequest *request) {
  startPumpsFromRequest(request, true);
}

//  POST /stop
static void handleStop(AsyncWebServerRequest *request) {
  stopAllPumpsWithFlush();
  request->send(200, "application/json", "{\"ok\":true}");
}

//  POST /savesel  -- persist pump checkbox + duration selection to EEPROM
static void handleSaveSel(AsyncWebServerRequest *request) {
  uint8_t sel = 0;
  if (request->hasParam("p1", true)) sel |= 0x01;
  if (request->hasParam("p2", true)) sel |= 0x02;
  if (request->hasParam("p4", true)) sel |= 0x04;
  if (request->hasParam("p3", true)) sel |= 0x08;
  uint8_t dur = request->hasParam("duration", true)
              ? (uint8_t)request->getParam("duration", true)->value().toInt() : 5;
  saveSelection(sel, dur);
  request->send(200, "application/json", "{\"ok\":true}");
}

// Helper: start pumps from query params (used by both web UI and script API)
static void startPumpsFromRequest(AsyncWebServerRequest *request, bool post) {
  readSensors();
  int dur = request->hasParam("duration", post)
          ? request->getParam("duration", post)->value().toInt() : 5;
  if (dur <= 0) dur = 5;
  stopAllPumps();

  bool anySelected = request->hasParam("p1", post) || request->hasParam("p2", post) ||
                     request->hasParam("p3", post) || request->hasParam("p4", post);
  if (anySelected) {
    pumpDurationMs = (unsigned long)dur * 1000UL;
    pumpStartMs    = millis();
    pumpRunning    = true;

    bool sel[4] = {
      request->hasParam("p1", post),
      request->hasParam("p2", post),
      request->hasParam("p4", post),
      request->hasParam("p3", post) && co2OK  // blocked when CO2 sensor error
    };
    startPumpSeq(sel);
  }
  request->send(200, "application/json", "{\"ok\":true}");
}

//  GET /api/run?duration=N[&p1=1][&p2=1][&p3=1][&p4=1]  -- for scripts/automation
//  GET /api/stop  -- stop all pumps
static void handleApiRun(AsyncWebServerRequest *request) {
  startPumpsFromRequest(request, false);
}
static void handleApiStop(AsyncWebServerRequest *request) {
  stopAllPumpsWithFlush();
  request->send(200, "application/json", "{\"ok\":true}");
}

//  POST /savewifi
static void handleSaveWifi(AsyncWebServerRequest *request) {
  String ssid = request->hasParam("ssid", true) ? request->getParam("ssid", true)->value() : "";
  String pass = request->hasParam("pass", true) ? request->getParam("pass", true)->value() : "";
  if (ssid.length() > 0 && pass.length() > 0) {
    eepromWriteString(EEPROM_SSID_ADDR, ssid, 64);
    eepromWriteString(EEPROM_PASS_ADDR, pass, 64);
    EEPROM.commit();
    request->send(200, "text/html",
      "<!DOCTYPE html><html><head><meta charset='UTF-8'>"
      "<style>body{background:#0a0e17;color:#e2e8f0;font-family:sans-serif;"
      "text-align:center;padding-top:80px;}</style></head><body>"
      "<h2 style='color:#00e676'>&#10003; Gespeichert! Neustart in 3 s&#8230;</h2>"
      "<script>setTimeout(function(){location.href='/';},3500);</script>"
      "</body></html>");
    scheduleRestart(3500);
  } else {
    request->redirect("/config");
  }
}

//  GET /api/status
static void handleApiStatus(AsyncWebServerRequest *request) {
  lastRequestMs = millis();
  readSensors();
  bool active = pumpRunning || postFlushActive;
  unsigned long rem = 0;
  if (pumpRunning)
    rem = (pumpDurationMs - (millis() - pumpStartMs)) / 1000;
  else if (postFlushActive)
    rem = (postFlushUntilMs - millis()) / 1000;
  char buf[128];
  snprintf(buf, sizeof(buf),
    "{\"co2_ok\":%s,\"moisture_ok\":%s,\"pump_running\":%s,\"remaining_sec\":%lu,\"a0_voltage\":%.3f}",
    co2OK      ? "true" : "false",
    moistureOK ? "true" : "false",
    active ? "true" : "false",
    rem,
    a0VoltageV);
  request->send(200, "application/json", buf);
}

//  Gateway-Watchdog
void checkGateway() {
  if (apMode) return;
  if (millis() - lastGwCheck < GW_CHECK_INTERVAL) return;
  lastGwCheck = millis();

  bool reachable = (WiFi.status() == WL_CONNECTED) &&
                   (WiFi.gatewayIP().toString() == GW_IP);
  if (reachable) {
    gwFailCount = 0;
  } else {
    gwFailCount++;
    Serial.printf("Gateway nicht erreichbar (%d/%d)\n", gwFailCount, GW_MAX_RETRIES);
    if (gwFailCount >= GW_MAX_RETRIES) {
      Serial.println("Gateway-Verbindung verloren - Neustart...");
      stopAllPumps();
      delay(500);
      ESP.restart();
    }
  }
}

//  Webserver-Watchdog
void checkWebserver() {
  if (apMode || WiFi.status() != WL_CONNECTED) return;
  if (lastRequestMs && millis() - lastRequestMs > WS_WATCHDOG_INTERVAL) {
    Serial.println("Webserver-Watchdog: kein Request – Neustart...");
    stopAllPumps();
    delay(100);
    ESP.restart();
  }
}

//  Stündlicher Neustart
void checkPeriodicRestart() {
  if (pendingRestart || millis() < PERIODIC_RESTART_MS) return;
  if (pumpRunning || postFlushActive || seqActive) return;  // warten bis Zyklus fertig
  Serial.println("Periodischer Neustart (1 h)...");
  stopAllPumps();
  scheduleRestart(500);
}

//  WLAN verbinden
bool connectWifi(const String &ssid, const String &pass) {
  if (!ssid.length()) return false;
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), pass.c_str());
  unsigned long t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < 12000)
    delay(300);
  return WiFi.status() == WL_CONNECTED;
}

//  setup()
void setup() {
  Serial.begin(115200);

  pinMode(PIN_CO2_SENSOR,     INPUT_PULLUP);
  pinMode(PIN_MOISTURE,       INPUT_PULLUP);
  pinMode(PIN_PUMP_DC,        OUTPUT);
  pinMode(PIN_PUMP_AC,        OUTPUT);
  pinMode(PIN_PUMP_CO2_OUT,   OUTPUT);
  pinMode(PIN_PUMP_WATER_OUT, OUTPUT);
  stopAllPumps();

  EEPROM.begin(EEPROM_SIZE);
  savedSSID = eepromReadString(EEPROM_SSID_ADDR, 64);
  savedPass = eepromReadString(EEPROM_PASS_ADDR, 64);
  loadDelays();
  loadSelection();
  loadA0Logic();
  loadDurSlots();
  loadPostFlush();

  if (connectWifi(savedSSID, savedPass)) {
    apMode = false;
    Serial.println("WLAN: " + WiFi.localIP().toString());
    ArduinoOTA.setHostname(OTA_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() { stopAllPumps(); });
    ArduinoOTA.begin();
  } else {
    apMode = true;
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
    Serial.println("Hotspot: " + WiFi.softAPIP().toString());
  }

  server.on("/",            HTTP_GET,  handleMain);
  server.on("/pumpen",      HTTP_GET,  handlePumpen);
  server.on("/config",      HTTP_GET,  handleConfig);
  server.on("/run",         HTTP_POST, handleRun);
  server.on("/stop",        HTTP_POST, handleStop);
  server.on("/savesel",     HTTP_POST, handleSaveSel);
  server.on("/savewifi",    HTTP_POST, handleSaveWifi);
  server.on("/saveconfig",  HTTP_POST, handleSaveConfig);
  server.on("/savea0logic",   HTTP_POST, handleSaveA0Logic);
  server.on("/savedurslots",  HTTP_POST, handleSaveDurSlots);
  server.on("/savepostflush", HTTP_POST, handleSavePostFlush);
  server.on("/reboot",        HTTP_POST, handleReboot);
  server.on("/api/status",  HTTP_GET,  handleApiStatus);
  server.on("/api/run",     HTTP_GET,  handleApiRun);
  server.on("/api/stop",    HTTP_GET,  handleApiStop);

  server.onNotFound([](AsyncWebServerRequest *request) { request->redirect("/"); });

  server.begin();
  lastRequestMs = millis();
  Serial.println("HTTP bereit.");
}

//  loop()
void loop() {
  if (!apMode) ArduinoOTA.handle();
  if ( apMode) dnsServer.processNextRequest();
  handleA0();
  handlePumpTimer();
  handlePostFlush();
  tickStartSeq();
  checkGateway();
  checkWebserver();
  checkPeriodicRestart();

  if (pendingRestart && millis() >= restartAt) {
    stopAllPumps();
    ESP.restart();
  }

  if (ESP.getFreeHeap() < HEAP_MIN) {
    Serial.println("Heap kritisch – Neustart...");
    stopAllPumps();
    delay(100);
    ESP.restart();
  }
}
