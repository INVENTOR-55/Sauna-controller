// =============================================================================
//  Řídicí jednotka elektrické sauny – ESP32-S3 (Arduino IDE)
//
//  Jádro 1 (loop):  Controller (stavový automat + bezpečnost + regulace),
//                   Relays, TempSensor, UI (LCD 16x2 + enkodér), Settings (NVS)
//  Jádro 0 (task):  Net (Wi-Fi, NTP, Web UI, MQTT/HA) – nikdy neblokuje řízení
//
//  Potřebné knihovny:
//    - PubSubClient (Nick O'Leary)
//    - LiquidCrystal I2C (Frank de Brabander / Marco Schwartz)
//  Deska: ESP32S3 Dev Module, Partition Scheme s OTA (např. "Default 4MB with spiffs").
//
//  v1.3.0: nový typ čidla "Vlastní" – kalibrační tabulka vzorků (teplota <-> odpor),
//          až CUSTOM_MAX_POINTS vzorků, editace na LCD i na webu.
// =============================================================================

#include <Arduino.h>
#include <stddef.h>
#include <math.h>
#include <time.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_sntp.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <PubSubClient.h>

// =============================================================================
//  DEKLARACE – Config / Shared / Settings / ovladače / Controller / UI / Net
// =============================================================================

// ----- Config --------------------------------------------------------------
#define FW_VERSION "1.3.0"

// ============================ PINY (ESP32-S3) ================================
// Vyhnuto se: strapping piny GPIO0/3/45/46, USB GPIO19/20, UART0 GPIO43/44,
// flash/PSRAM GPIO26-37. Teplotní čidlo je na ADC1 (ADC2 koliduje s Wi-Fi).
constexpr uint8_t PIN_I2C_SDA = 8;
constexpr uint8_t PIN_I2C_SCL = 9;
constexpr uint8_t LCD_I2C_ADDR = 0x3F;  // PCF8574 = 0x27, PCF8574A = 0x3F

constexpr uint8_t PIN_ENC_A = 10;
constexpr uint8_t PIN_ENC_B = 11;
constexpr uint8_t PIN_ENC_SW = 12;

constexpr uint8_t PIN_RELAY_PH[3] = { 4, 5, 6 };  // relé stykačů fáze 1..3
constexpr uint8_t PIN_RELAY_LIGHT = 13;           // relé osvětlení
constexpr uint8_t PIN_ADC_TEMP = 1;               // GPIO1 = ADC1_CH0

// Aktivní úroveň relé modulu (většina modulů je aktivní v LOW)
constexpr uint8_t RELAY_ON_LEVEL = LOW;
constexpr uint8_t RELAY_OFF_LEVEL = HIGH;

// ============================ DISPLEJ / OVLÁDÁNÍ =============================
constexpr uint8_t LCD_COLS = 16;
constexpr uint8_t LCD_ROWS = 2;
constexpr int8_t ENC_STEPS_PER_DETENT = 4;  // KY-040 = 4, některé enkodéry 2
constexpr uint16_t BTN_DEBOUNCE_MS = 25;
constexpr uint16_t BTN_LONG_MS = 800;
constexpr uint32_t MENU_TIMEOUT_MS = 60000;  // návrat na info obrazovku
constexpr uint16_t FLAME_FRAME_MS = 350;     // perioda animace plaménku

// Podsvícení LCD (30 min .. 10080 min = 1 týden)
constexpr uint16_t BL_TIMEOUT_MIN_MIN = 30;
constexpr uint16_t BL_TIMEOUT_MIN_MAX = 10080;  // 7 * 24 * 60
constexpr uint16_t BL_FAULT_PERIOD_MS = 550;
constexpr uint16_t BL_NOTIFY_PERIOD_MS = 180;

enum BlWakeFlag : uint8_t {
  BL_WAKE_ENC_TURN = 1 << 0,   // otočení enkodérem
  BL_WAKE_ENC_PRESS = 1 << 1,  // stisk enkodéru
  BL_WAKE_WEB = 1 << 2,        // návštěva / aktivita na webu
  BL_WAKE_HEATING = 1 << 3     // probíhá nahřívání
};

enum BlBlinkFlag : uint8_t {
  BL_BLINK_FAULT = 1 << 0,  // chyba (ST_FAULT)
  BL_BLINK_READY = 1 << 1,  // nahřáto (ST_READY)
  BL_BLINK_END = 1 << 2     // konec časovače
};

// ============================ BEZPEČNOST =====================================
constexpr float HARD_MAX_TEMP_C = 120.0f;     // nad tímto: latched CHYBA (PŘEHŘÁTÍ)
constexpr uint8_t SOFT_MAX_TEMP_LIMIT = 110;  // nejvyšší nastavitelný soft limit
constexpr uint8_t TARGET_MIN_C = 40;
constexpr uint8_t MAXTEMP_MIN_C = 50;
constexpr uint16_t MANUAL_TIMEOUT_MIN_MIN = 10;
constexpr uint16_t MANUAL_TIMEOUT_MAX_MIN = 180;  // tvrdý strop ručního provozu (3 h)
constexpr uint16_t SCHEDULE_RUN_MAX_MIN = 360;    // tvrdý strop provozu z časovače
constexpr float SENSOR_MIN_C = -30.0f;
constexpr float SENSOR_MAX_C = 200.0f;
constexpr uint32_t NO_RISE_MIN = 45;  // topení běží, teplota nestoupá -> chyba
constexpr float NO_RISE_DEG = 3.0f;
constexpr uint32_t WDT_TIMEOUT_S = 15;

// ============================ ADC / ČIDLO ====================================
// Zapojení: 3V3 -> Rref -> [ADC pin] -> čidlo -> GND   (čidlo "dole")
constexpr float ADC_SUPPLY_MV = 3300.0f;     // skutečné napětí 3V3 (změř)
constexpr float ADC_SHORT_MV = 40.0f;        // pod tím = zkrat čidla
constexpr float ADC_OPEN_MARGIN_MV = 80.0f;  // nad (Vcc - margin) = rozpojeno

// ----- Vlastní čidlo (kalibrační tabulka) -----------------------------------
// Počet vzorků je omezen jen pamětí; 200 vzorků = 1600 B v NVS. Dá se zvýšit.
constexpr uint16_t CUSTOM_MAX_POINTS = 200;
constexpr float CAL_TEMP_MIN_C = -50.0f;
constexpr float CAL_TEMP_MAX_C = 400.0f;
constexpr float CAL_OHM_MIN = 1.0f;
constexpr float CAL_OHM_MAX = 10000000.0f;

// ============================ SÍŤ ============================================
#define TZ_PRAGUE "CET-1CEST,M3.5.0,M10.5.0/3"
#define DEFAULT_WIFI_SSID ""
#define DEFAULT_WIFI_PASS ""

// ============================ VÝČTY ==========================================
enum SaunaState : uint8_t { ST_IDLE = 0,
                            ST_HEATING,
                            ST_READY,
                            ST_FAULT };
enum RunSource : uint8_t { SRC_NONE = 0,
                           SRC_MANUAL,
                           SRC_SCHEDULE };
enum FaultCode : uint8_t { FAULT_NONE = 0,
                           FAULT_SENSOR_OPEN,
                           FAULT_SENSOR_SHORT,
                           FAULT_SENSOR_RANGE,
                           FAULT_OVERTEMP,
                           FAULT_NO_RISE,
                           FAULT_COUNT };
enum SensorState : uint8_t { SS_INIT = 0,
                             SS_OK,
                             SS_OPEN,
                             SS_SHORT,
                             SS_RANGE };
enum RegMode : uint8_t { REG_ALL = 0,
                         REG_STAGED,
                         REG_HOLD,
                         REG_COUNT };
enum SensorType : uint8_t { SENS_NTC = 0,
                            SENS_PT1000,
                            SENS_KTY81,
                            SENS_CUSTOM,
                            SENS_COUNT };

// ============================ KONFIGURACE (ukládá se do NVS jako blob) =======
constexpr uint32_t CFG_MAGIC = 0x5A0A0004UL;
constexpr uint16_t CFG_VERSION = 4;

struct Config {
  uint32_t magic;
  uint16_t version;

  // --- základní režim ---
  uint8_t targetTemp;         // cílová teplota [°C]
  uint8_t maxTemp;            // soft limit [°C] – nad ním se topení vypne
  uint16_t manualTimeoutMin;  // ruční časovač [min], max 180
  bool timerEnabled;          // denní časovač
  uint16_t timerOnMin;        // minuty od půlnoci
  uint16_t timerOffMin;
  bool autoStartBan;          // zákaz automatického spínání (pouze ruční start)

  // --- regulace (pokročilý režim) ---
  uint8_t regMode;        // RegMode
  uint8_t hystX10;        // hystereze v desetinách °C
  uint8_t stage2Delta;    // rozdíl pod cílem pro 2. fázi [°C]
  uint8_t stage3Delta;    // rozdíl pod cílem pro 3. fázi [°C]
  uint8_t holdPhases;     // počet fází v udržovacím režimu (1..2)
  bool phaseRotate;       // rotace "vedoucí" fáze
  uint16_t minOnSec;      // min. doba sepnutí stykače
  uint16_t minOffSec;     // min. doba rozepnutí stykače
  uint8_t stageDelaySec;  // prodleva mezi sepnutím dvou fází
  bool readySignal;       // probliknutí světla při dosažení teploty

  // --- čidlo ---
  uint8_t sensorType;  // SensorType
  float refOhm;        // pevný rezistor děliče [Ω]
  float ntcR25;        // NTC: odpor při 25 °C [Ω]
  float ntcBeta;       // NTC: konstanta B
  float calOffset;     // kalibrace: T = T_raw*gain + offset
  float calGain;

  // --- LCD podsvícení ---
  uint16_t blTimeoutMin;  // vypnutí podsvícení po nečinnosti [min] (30..10080)
  uint8_t blWakeMask;     // bitová maska BlWakeFlag
  uint8_t blBlinkMask;    // bitová maska BlBlinkFlag

  // --- síť ---
  bool wifiEnabled;
  char ssid[33];
  char wifiPass[65];
  bool mqttEnabled;
  char mqttHost[64];
  uint16_t mqttPort;
  char mqttUser[32];
  char mqttPass[32];
  char mqttBase[48];
  bool haDiscovery;
  char otaPass[32];  // heslo pro ArduinoOTA (Arduino IDE)
};

Config cfg;  // jediná instance konfigurace

// ----- Shared --------------------------------------------------------------
struct Status {
  float temp;
  bool tempValid;
  uint8_t sensor;
  float mv, ohm;
  uint8_t state, source, fault;
  bool phase[3];
  bool light;
  bool inhibit;
  bool autoStartBan;
  uint32_t remainSec;
  uint8_t target;
  char lastStop[20];
  uint32_t uptimeS;
};
void statusPublish(const Status& s);
void statusRead(Status& s);

enum CmdType : uint8_t { CMD_START,
                         CMD_STOP,
                         CMD_LIGHT_TOGGLE,
                         CMD_LIGHT_ON,
                         CMD_LIGHT_OFF,
                         CMD_ACK_FAULT };
struct Cmd {
  CmdType type;
};
bool cmdSend(CmdType t);
bool cmdReceive(Cmd& c);

struct NetInfo {
  bool wifi;
  bool mqtt;
  bool ntpSynced;
  int rssi;
  char ip[16];
};
void netRead(NetInfo& out);
void netSetWifi(bool up, int rssi, const char* ip);
void netSetMqtt(bool up);
void netSetNtp(bool synced);

extern volatile bool g_otaActive;
extern volatile bool g_forceNtp;
extern volatile bool g_wifiChanged;
extern volatile uint32_t g_lastWebHitMs;
extern volatile uint8_t g_uiEvents;

enum UiEventFlag : uint8_t {
  UI_EVT_RUN_END = 1 << 0
};

void sharedBegin();
bool timeNow(struct tm* out);
const char* stateText(uint8_t s);
const char* faultText(uint8_t f);
const char* resetReasonText();

// ----- Settings ------------------------------------------------------------
namespace Settings {
void begin();
void loop();
void lock();
void unlock();
void markDirty();
void saveNow();
void sanitize();
void defaults(Config& c);
bool backup();
bool restore();
void reset();
void saveLastFault(uint8_t f);
uint8_t loadLastFault();
}

// ----- Cal – kalibrační tabulka vlastního čidla -----------------------------
struct CalPoint {
  float temp;  // [°C]
  float ohm;   // [Ω]
};
enum CalResult : uint8_t { CAL_OK = 0,
                           CAL_FULL,
                           CAL_BAD,
                           CAL_NONMONO };

namespace Cal {
int count();
bool get(int i, float& temp, float& ohm);
uint8_t set(int idx, float temp, float ohm);  // idx < 0 = nový vzorek, jinak nahradí vzorek idx
bool remove(int idx);
void clear();
uint8_t setAll(CalPoint* pts, int n);  // nahradí celou tabulku (pole se seřadí)
float tempFromOhm(float ohm);
void load();
void loop();
void saveNow();
bool backup();
bool restoreBackup();
}

// ----- Lcd -----------------------------------------------------------------
class Lcd {
public:
  void begin(uint8_t addr, uint8_t sda, uint8_t scl);
  void clear();
  void put(uint8_t col, uint8_t row, const char* s, uint8_t maxLen = 16);
  void putc(uint8_t col, uint8_t row, char c);
  void useCharset(uint8_t id, const uint8_t g[][8], uint8_t n);
  void setChar(uint8_t slot, const uint8_t g[8]);
  void cursor(bool on, uint8_t col = 0, uint8_t row = 0);
  void backlight(bool on);
  void flush();
  void invalidate();
private:
  LiquidCrystal_I2C* _lcd = nullptr;
  char _fb[LCD_ROWS][LCD_COLS];
  char _shown[LCD_ROWS][LCD_COLS];
  uint8_t _charset = 0xFF;
  bool _curOn = false;
  uint8_t _curCol = 0, _curRow = 0;
};

// ----- Encoder -------------------------------------------------------------
struct EncEvents {
  int8_t steps;
  bool fast;
  bool click;
  bool longPress;
};

class Encoder {
public:
  void begin();
  EncEvents poll();
private:
  int32_t _lastPos = 0;
  uint32_t _lastStepMs = 0;
  bool _raw = false, _stable = false, _longSent = false;
  uint32_t _changeAt = 0, _pressAt = 0;
};

// ----- TempSensor ----------------------------------------------------------
class TempSensor {
public:
  void begin();
  void update();
  float temperature() const { return _temp; }
  SensorState state() const { return _state; }
  float mv() const { return _mv; }
  float ohm() const { return _ohm; }
private:
  float _temp = NAN, _mv = 0, _ohm = 0;
  SensorState _state = SS_INIT;
  uint8_t _bad = 0;
  uint32_t _last = 0;
  bool _started = false;
};
extern TempSensor sensor;

// ----- Relays --------------------------------------------------------------
class Relays {
public:
  void begin();
  void update();
  void setDesiredMask(uint8_t mask);
  void forceAllOff();
  void lockout(bool on);
  bool phaseOn(uint8_t i) const { return _on[i]; }
  uint8_t mask() const {
    return (_on[0] ? 1 : 0) | (_on[1] ? 2 : 0) | (_on[2] ? 4 : 0);
  }
  void setLight(bool on);
  bool light() const { return _light; }
  void startBlink(uint8_t times, uint16_t periodMs);
private:
  void writePhase(uint8_t i, bool on);
  void writeLight(bool on);
  bool _on[3] = { false, false, false };
  uint32_t _changedAt[3] = { 0, 0, 0 };
  uint32_t _lastOnEvent = 0;
  uint8_t _desired = 0;
  bool _lockout = false;
  bool _light = false;
  uint8_t _blinkLeft = 0;
  uint16_t _blinkPeriod = 300;
  uint32_t _blinkAt = 0;
};
extern Relays relays;

// ----- Controller ----------------------------------------------------------
class Controller {
public:
  void begin(TempSensor* s, Relays* r);
  void update();

  bool startManual();
  void stop(const char* reason);
  void toggleLight();
  bool ackFault();
  void fillStatus(Status& s);

  SaunaState state() const { return _state; }
  FaultCode fault() const { return _fault; }
  bool isRunning() const { return _state == ST_HEATING || _state == ST_READY; }
  uint32_t remainSec() const;
  const char* lastStop() const { return _lastStop; }

private:
  bool canStart() const;
  void startSchedule();
  void enterFault(FaultCode f);
  void handleCmd(const Cmd& c);
  void safetyCheck();
  void scheduleCheck();
  void regulate(float T);
  void setLastStop(const char* t) { strlcpy(_lastStop, t, sizeof(_lastStop)); }
  float effTarget() const;

  TempSensor* _s = nullptr;
  Relays* _r = nullptr;
  SaunaState _state = ST_IDLE;
  FaultCode _fault = FAULT_NONE;
  RunSource _src = SRC_NONE;
  uint32_t _runStart = 0, _runLimitMs = 0;
  uint8_t _want = 0, _rot = 0;
  bool _reached = false, _signaled = false, _inhibit = false;
  bool _schedInit = false, _prevInWin = false;
  bool _nrActive = false;
  float _nrRef = 0;
  uint32_t _nrSince = 0;
  char _lastStop[20] = "";
  uint32_t _lastStatus = 0;
};
extern Controller controller;

// ----- UI ------------------------------------------------------------------
class UI {
public:
  void begin();
  void update();
  void goInfo();
  void openMenu(bool advanced);
  void message(const char* l0, const char* l1, uint32_t ms = 1500);
private:
  enum Mode : uint8_t { M_INFO,
                        M_MENU,
                        M_EDIT,
                        M_TEXT,
                        M_DIAG,
                        M_CONFIRM,
                        M_MSG,
                        M_CAL,
                        M_CALPT,
                        M_CALDEL };
  void handleInfo(const struct EncEvents& e);
  void handleMenu(const struct EncEvents& e);
  void handleEdit(const struct EncEvents& e);
  void handleText(const struct EncEvents& e);
  void handleDiag(const struct EncEvents& e);
  void handleConfirm(const struct EncEvents& e);
  void handleCal(const struct EncEvents& e);
  void handleCalPt(const struct EncEvents& e);
  void handleCalDel(const struct EncEvents& e);
  void activate();
  void startText(uint8_t id);
  void finishText();
  void openCalPoint(int idx, bool live);
  void saveCalPoint();
  void drawInfo();
  void drawMenu();
  void drawEdit();
  void drawText();
  void drawDiag();
  void drawConfirm();
  void drawCal();
  void drawCalPt();
  void drawCalDel();

  bool wakeBacklight(uint32_t now, bool absorbInput);
  void updateBacklight(uint32_t now);
  void triggerBacklightPulse(uint8_t toggles);

  Mode _mode = M_INFO, _afterMsg = M_INFO;
  bool _adv = false;
  int _idx = 0, _val = 0, _diagPage = 0;
  int _menuTop = 0;
  uint8_t _menuLastLvl = 255;
  bool _yes = false;
  uint8_t _gateCount = 0;
  uint32_t _gateAt = 0;
  int8_t _infoDialAcc = 0;
  uint32_t _infoDialAt = 0;
  uint8_t _menuLvl = 0;
  uint32_t _lastInput = 0, _lastDraw = 0, _msgUntil = 0;
  char _msg0[17] = "", _msg1[17] = "";
  Status _st = {};

  bool _blAwake = true;
  bool _blPhysOn = true;
  bool _blPrevFault = false;
  SaunaState _blPrevState = ST_IDLE;
  uint8_t _blPulseLeft = 0;
  uint32_t _blNextMs = 0;
  uint32_t _seenWebHitMs = 0;

  // textový editor
  uint8_t _tid = 0, _tmax = 0, _tlen = 0, _tpos = 0, _tidx = 0;
  char _tbuf[66] = "";

  // editor kalibrační tabulky vlastního čidla
  int _calIdx = 0, _calTop = 0;  // kurzor a scroll v seznamu
  int _cpIdx = -1;               // editovaný vzorek (-1 = nový)
  uint8_t _cpStage = 0;          // 0 = teplota, 1 = odpor
  int _cpTemp = 250;             // teplota v desetinách °C
  long _cpOhm = 10000;           // odpor v Ω
  bool _cpLive = false;          // odpor se při potvrzení teploty převezme z čidla
  bool _calDelAll = false;
};
extern UI ui;

enum ItemKind : uint8_t { K_INT,
                          K_BOOL,
                          K_ENUM,
                          K_TIME,
                          K_ACTION,
                          K_CONFIRM,
                          K_TEXT,
                          K_DIAG,
                          K_GATE,
                          K_SWITCH,
                          K_CAL };
struct MenuItem {
  const char* label;
  ItemKind kind;
  int (*get)();
  void (*set)(int);
  int16_t mn, mx, step;
  uint8_t div;
  const char* unit;
  const char* const* names;
  void (*act)();
  void (*fmt)(char*);
};

// ----- Net -----------------------------------------------------------------
namespace Net {
void begin();
}

// ----- globální instance displeje a enkodéru ------------------------------
Lcd lcd;
Encoder encoder;

// =============================================================================
//  IMPLEMENTACE
// =============================================================================

// ===== Shared – sdílený stav, fronta příkazů, texty ==========================
volatile bool g_otaActive = false;
volatile bool g_forceNtp = false;
volatile bool g_wifiChanged = false;
volatile uint32_t g_lastWebHitMs = 0;
volatile uint8_t g_uiEvents = 0;

static SemaphoreHandle_t s_stMux = nullptr;
static QueueHandle_t s_q = nullptr;
static Status s_st = {};
static NetInfo s_net = {};
static portMUX_TYPE s_netMux = portMUX_INITIALIZER_UNLOCKED;

void sharedBegin() {
  s_stMux = xSemaphoreCreateMutex();
  s_q = xQueueCreate(8, sizeof(Cmd));
  portENTER_CRITICAL(&s_netMux);
  memset(&s_net, 0, sizeof(s_net));
  strcpy(s_net.ip, "-");
  portEXIT_CRITICAL(&s_netMux);
}

void statusPublish(const Status& s) {
  if (!s_stMux) return;
  xSemaphoreTake(s_stMux, portMAX_DELAY);
  s_st = s;
  xSemaphoreGive(s_stMux);
}

void statusRead(Status& s) {
  if (!s_stMux) {
    memset(&s, 0, sizeof(s));
    return;
  }
  xSemaphoreTake(s_stMux, portMAX_DELAY);
  s = s_st;
  xSemaphoreGive(s_stMux);
}

void netRead(NetInfo& out) {
  portENTER_CRITICAL(&s_netMux);
  out = s_net;
  portEXIT_CRITICAL(&s_netMux);
}

void netSetWifi(bool up, int rssi, const char* ip) {
  portENTER_CRITICAL(&s_netMux);
  s_net.wifi = up;
  s_net.rssi = rssi;
  strlcpy(s_net.ip, ip ? ip : "-", sizeof(s_net.ip));
  portEXIT_CRITICAL(&s_netMux);
}

void netSetMqtt(bool up) {
  portENTER_CRITICAL(&s_netMux);
  s_net.mqtt = up;
  portEXIT_CRITICAL(&s_netMux);
}

void netSetNtp(bool synced) {
  portENTER_CRITICAL(&s_netMux);
  s_net.ntpSynced = synced;
  portEXIT_CRITICAL(&s_netMux);
}

bool cmdSend(CmdType t) {
  Cmd c{ t };
  return s_q && xQueueSend(s_q, &c, 0) == pdTRUE;
}
bool cmdReceive(Cmd& c) {
  return s_q && xQueueReceive(s_q, &c, 0) == pdTRUE;
}

bool timeNow(struct tm* out) {
  time_t t = time(nullptr);
  // 1735689600L = 1. 1. 2025 00:00:00 UTC (ověřuje, že NTP už nastavil platný čas)
  if (t < 1735689600L) return false;
  if (out) localtime_r(&t, out);
  return true;
}

const char* stateText(uint8_t s) {
  static const char* const n[] = { "STOP", "HREJE", "HOTOVO", "CHYBA" };
  return s < 4 ? n[s] : "?";
}
const char* faultText(uint8_t f) {
  static const char* const n[] = { "OK", "Cidlo odpojeno", "Cidlo zkrat", "Cidlo mimo rozs.",
                                   "PREHRATI", "Neroste teplota" };
  return f < FAULT_COUNT ? n[f] : "Interni chyba";
}
const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "Zapnuti";
    case ESP_RST_SW: return "Restart SW";
    case ESP_RST_PANIC: return "Reset: panic";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "Reset: watchdog";
    case ESP_RST_BROWNOUT: return "Reset: podpeti";
    default: return "Start systemu";
  }
}

// ===== Settings – NVS ========================================================
static SemaphoreHandle_t s_cfgMux = nullptr;
static bool s_dirty = false;
static uint32_t s_dirtyAt = 0;
static const char* CFG_NS = "sauna";
static const char* CFG_NS_BAK = "saunabak";

void Settings::lock() {
  if (s_cfgMux) xSemaphoreTakeRecursive(s_cfgMux, portMAX_DELAY);
}
void Settings::unlock() {
  if (s_cfgMux) xSemaphoreGiveRecursive(s_cfgMux);
}

void Settings::defaults(Config& c) {
  memset(&c, 0, sizeof(c));
  c.magic = CFG_MAGIC;
  c.version = CFG_VERSION;
  c.targetTemp = 80;
  c.maxTemp = 105;
  c.manualTimeoutMin = 120;
  c.timerEnabled = false;
  c.timerOnMin = 17 * 60;
  c.timerOffMin = 19 * 60;
  c.autoStartBan = false;
  c.regMode = REG_STAGED;
  c.hystX10 = 20;
  c.stage2Delta = 6;
  c.stage3Delta = 12;
  c.holdPhases = 1;
  c.phaseRotate = true;
  c.minOnSec = 30;
  c.minOffSec = 30;
  c.stageDelaySec = 3;
  c.readySignal = true;
  c.sensorType = SENS_NTC;
  c.refOhm = 10000;
  c.ntcR25 = 10000;
  c.ntcBeta = 3950;
  c.calOffset = 0;
  c.calGain = 1;
  c.blTimeoutMin = 2880;  // 2 dny
  c.blWakeMask = BL_WAKE_ENC_TURN | BL_WAKE_ENC_PRESS | BL_WAKE_WEB | BL_WAKE_HEATING;
  c.blBlinkMask = BL_BLINK_FAULT | BL_BLINK_READY;
  c.wifiEnabled = true;
  strlcpy(c.ssid, DEFAULT_WIFI_SSID, sizeof(c.ssid));
  strlcpy(c.wifiPass, DEFAULT_WIFI_PASS, sizeof(c.wifiPass));
  c.mqttEnabled = false;
  c.mqttPort = 1883;
  strcpy(c.mqttBase, "sauna");
  c.haDiscovery = true;
  strcpy(c.otaPass, "sauna");
}

template <typename T>
static void clampVal(T& v, long lo, long hi);

template <typename T>
static void clampVal(T& v, long lo, long hi) {
  long cv = (long)v;
  if (cv < lo) cv = lo;
  else if (cv > hi) cv = hi;
  v = (T)cv;
}

static void clampf(float& v, float lo, float hi, float def) {
  if (isnan(v)) v = def;
  else if (v < lo) v = lo;
  else if (v > hi) v = hi;
}
void Settings::sanitize() {
  lock();
  clampVal(cfg.maxTemp, MAXTEMP_MIN_C, SOFT_MAX_TEMP_LIMIT);
  clampVal(cfg.targetTemp, TARGET_MIN_C, SOFT_MAX_TEMP_LIMIT);
  clampVal(cfg.manualTimeoutMin, MANUAL_TIMEOUT_MIN_MIN, MANUAL_TIMEOUT_MAX_MIN);
  clampVal(cfg.timerOnMin, 0, 1439);
  clampVal(cfg.timerOffMin, 0, 1439);
  clampVal(cfg.regMode, 0, REG_COUNT - 1);
  clampVal(cfg.hystX10, 5, 100);
  clampVal(cfg.stage2Delta, 2, 30);
  clampVal(cfg.stage3Delta, 4, 40);
  if (cfg.stage3Delta <= cfg.stage2Delta) cfg.stage3Delta = cfg.stage2Delta + 2;
  clampVal(cfg.holdPhases, 1, 2);
  clampVal(cfg.minOnSec, 5, 600);
  clampVal(cfg.minOffSec, 5, 600);
  clampVal(cfg.stageDelaySec, 1, 60);
  clampVal(cfg.sensorType, 0, SENS_COUNT - 1);
  clampf(cfg.refOhm, 100, 1000000, 10000);
  clampf(cfg.ntcR25, 100, 1000000, 10000);
  clampf(cfg.ntcBeta, 1000, 6000, 3950);
  clampf(cfg.calOffset, -50, 50, 0);
  clampf(cfg.calGain, 0.5f, 1.5f, 1);
  clampVal(cfg.blTimeoutMin, BL_TIMEOUT_MIN_MIN, BL_TIMEOUT_MIN_MAX);
  cfg.blWakeMask &= 0x0F;
  cfg.blBlinkMask &= 0x07;
  cfg.ssid[sizeof(cfg.ssid) - 1] = 0;
  cfg.wifiPass[sizeof(cfg.wifiPass) - 1] = 0;
  cfg.mqttHost[sizeof(cfg.mqttHost) - 1] = 0;
  cfg.mqttUser[sizeof(cfg.mqttUser) - 1] = 0;
  cfg.mqttPass[sizeof(cfg.mqttPass) - 1] = 0;
  cfg.mqttBase[sizeof(cfg.mqttBase) - 1] = 0;
  cfg.otaPass[sizeof(cfg.otaPass) - 1] = 0;
  if (cfg.mqttPort == 0) cfg.mqttPort = 1883;
  if (!cfg.mqttBase[0]) strcpy(cfg.mqttBase, "sauna");
  if (!cfg.otaPass[0]) strcpy(cfg.otaPass, "sauna");
  unlock();
}

static bool readBlob(const char* ns, Config& out) {
  Preferences p;
  if (!p.begin(ns, true)) return false;
  bool ok = false;
  if (p.getBytesLength("cfg") == sizeof(Config)) {
    Config tmp;
    p.getBytes("cfg", &tmp, sizeof(tmp));
    if (tmp.magic == CFG_MAGIC && tmp.version == CFG_VERSION) {
      out = tmp;
      ok = true;
    }
  }
  p.end();
  return ok;
}
static bool writeBlob(const char* ns, const Config& c) {
  Preferences p;
  if (!p.begin(ns, false)) return false;
  bool ok = p.putBytes("cfg", &c, sizeof(c)) == sizeof(c);
  p.end();
  return ok;
}

// ===== Cal – kalibrační tabulka vlastního čidla ===============================
// Tabulka je seřazená podle teploty vzestupně. Odpor musí být v tomto pořadí
// přísně monotónní (stále roste = PTC, nebo stále klesá = NTC). Mezi vzorky se
// interpoluje lineárně v závislosti teploty na ln(R), mimo tabulku se
// extrapoluje podle nejbližšího úseku. Je-li vzorků < 2, čidlo hlásí
// "mimo rozsah" -> topení se bezpečně vypne (chyba).
static CalPoint g_cal[CUSTOM_MAX_POINTS];
static CalPoint s_calBak[CUSTOM_MAX_POINTS];  // záloha při editaci (jen pod zámkem)
static int g_calN = 0;
static bool s_calDirty = false;
static uint32_t s_calDirtyAt = 0;

static const uint32_t CAL_MAGIC = 0xCA110001UL;
struct CalBlob {
  uint32_t magic;
  uint16_t n;
  uint16_t reserved;
  CalPoint p[CUSTOM_MAX_POINTS];
};
static constexpr size_t CAL_HDR = offsetof(CalBlob, p);

static bool calValid(const CalPoint& p) {
  return isfinite(p.temp) && isfinite(p.ohm) && p.temp >= CAL_TEMP_MIN_C && p.temp <= CAL_TEMP_MAX_C && p.ohm >= CAL_OHM_MIN && p.ohm <= CAL_OHM_MAX;
}

static bool calMono(const CalPoint* p, int n) {
  if (n < 2) return true;
  bool inc = p[1].ohm > p[0].ohm;
  for (int i = 0; i < n - 1; i++) {
    if (inc && !(p[i + 1].ohm > p[i].ohm)) return false;
    if (!inc && !(p[i + 1].ohm < p[i].ohm)) return false;
  }
  return true;
}

static void calMarkDirty() {
  s_calDirty = true;
  s_calDirtyAt = millis();
}

static void calRemoveAt(int i) {  // volat pod zámkem
  memmove(&g_cal[i], &g_cal[i + 1], (size_t)(g_calN - i - 1) * sizeof(CalPoint));
  g_calN--;
}

int Cal::count() {
  Settings::lock();
  int n = g_calN;
  Settings::unlock();
  return n;
}

bool Cal::get(int i, float& temp, float& ohm) {
  bool ok = false;
  Settings::lock();
  if (i >= 0 && i < g_calN) {
    temp = g_cal[i].temp;
    ohm = g_cal[i].ohm;
    ok = true;
  }
  Settings::unlock();
  return ok;
}

uint8_t Cal::set(int idx, float temp, float ohm) {
  CalPoint np = { temp, ohm };
  if (!calValid(np)) return CAL_BAD;
  uint8_t rc = CAL_OK;
  Settings::lock();
  memcpy(s_calBak, g_cal, sizeof(g_cal));
  int bakN = g_calN;

  if (idx >= 0 && idx < g_calN) calRemoveAt(idx);

  int pos = 0;
  while (pos < g_calN && g_cal[pos].temp < temp - 0.05f) pos++;
  if (pos < g_calN && fabsf(g_cal[pos].temp - temp) <= 0.05f) {
    g_cal[pos] = np;  // stejná teplota -> přepsat
  } else if (g_calN >= (int)CUSTOM_MAX_POINTS) {
    rc = CAL_FULL;
  } else {
    memmove(&g_cal[pos + 1], &g_cal[pos], (size_t)(g_calN - pos) * sizeof(CalPoint));
    g_cal[pos] = np;
    g_calN++;
  }

  if (rc == CAL_OK && !calMono(g_cal, g_calN)) rc = CAL_NONMONO;

  if (rc != CAL_OK) {
    memcpy(g_cal, s_calBak, sizeof(g_cal));
    g_calN = bakN;
  } else {
    calMarkDirty();
  }
  Settings::unlock();
  return rc;
}

bool Cal::remove(int idx) {
  bool ok = false;
  Settings::lock();
  if (idx >= 0 && idx < g_calN) {
    calRemoveAt(idx);
    calMarkDirty();
    ok = true;
  }
  Settings::unlock();
  return ok;
}

void Cal::clear() {
  Settings::lock();
  g_calN = 0;
  calMarkDirty();
  Settings::unlock();
}

uint8_t Cal::setAll(CalPoint* pts, int n) {
  if (n < 0 || n > (int)CUSTOM_MAX_POINTS) return CAL_FULL;
  for (int i = 0; i < n; i++)
    if (!calValid(pts[i])) return CAL_BAD;
  for (int i = 1; i < n; i++) {  // insertion sort podle teploty
    CalPoint k = pts[i];
    int j = i - 1;
    while (j >= 0 && pts[j].temp > k.temp) {
      pts[j + 1] = pts[j];
      j--;
    }
    pts[j + 1] = k;
  }
  for (int i = 0; i < n - 1; i++)
    if (pts[i + 1].temp - pts[i].temp <= 0.05f) return CAL_BAD;
  if (!calMono(pts, n)) return CAL_NONMONO;
  Settings::lock();
  memcpy(g_cal, pts, (size_t)n * sizeof(CalPoint));
  g_calN = n;
  calMarkDirty();
  Settings::unlock();
  return CAL_OK;
}

float Cal::tempFromOhm(float r) {
  if (!(r > 0)) return NAN;
  float res = NAN;
  Settings::lock();
  int n = g_calN;
  if (n >= 2) {
    bool inc = g_cal[n - 1].ohm > g_cal[0].ohm;
    int seg = -1;
    for (int i = 0; i < n - 1; i++) {
      float a = g_cal[i].ohm, b = g_cal[i + 1].ohm;
      if ((r >= a && r <= b) || (r <= a && r >= b)) {
        seg = i;
        break;
      }
    }
    if (seg < 0) {  // mimo tabulku -> extrapolace podle krajního úseku
      float minOhm = inc ? g_cal[0].ohm : g_cal[n - 1].ohm;
      bool low = r < minOhm;
      seg = (low == inc) ? 0 : n - 2;
    }
    float la = logf(g_cal[seg].ohm), lb = logf(g_cal[seg + 1].ohm), lr = logf(r);
    float ta = g_cal[seg].temp, tb = g_cal[seg + 1].temp;
    res = ta + (tb - ta) * (lr - la) / (lb - la);
  }
  Settings::unlock();
  return res;
}

static bool calWrite(const char* ns) {
  CalBlob* b = (CalBlob*)malloc(sizeof(CalBlob));
  if (!b) return false;
  Settings::lock();
  b->magic = CAL_MAGIC;
  b->reserved = 0;
  b->n = (uint16_t)g_calN;
  memcpy(b->p, g_cal, (size_t)g_calN * sizeof(CalPoint));
  size_t len = CAL_HDR + (size_t)g_calN * sizeof(CalPoint);
  Settings::unlock();
  Preferences p;
  bool ok = false;
  if (p.begin(ns, false)) {
    ok = p.putBytes("cal", b, len) == len;
    p.end();
  }
  free(b);
  return ok;
}

static bool calRead(const char* ns, CalPoint* out, int& n) {
  Preferences p;
  if (!p.begin(ns, true)) return false;
  bool ok = false;
  size_t len = p.getBytesLength("cal");
  if (len >= CAL_HDR && len <= sizeof(CalBlob)) {
    CalBlob* b = (CalBlob*)malloc(sizeof(CalBlob));
    if (b) {
      p.getBytes("cal", b, len);
      if (b->magic == CAL_MAGIC && b->n <= CUSTOM_MAX_POINTS && len == CAL_HDR + (size_t)b->n * sizeof(CalPoint)) {
        bool good = true;
        for (int i = 0; i < b->n && good; i++) good = calValid(b->p[i]);
        if (good && calMono(b->p, b->n)) {
          memcpy(out, b->p, (size_t)b->n * sizeof(CalPoint));
          n = b->n;
          ok = true;
        }
      }
      free(b);
    }
  }
  p.end();
  return ok;
}

void Cal::load() {
  CalPoint* tmp = (CalPoint*)malloc(sizeof(CalPoint) * CUSTOM_MAX_POINTS);
  if (!tmp) return;
  int n = 0;
  if (calRead(CFG_NS, tmp, n)) {
    Settings::lock();
    memcpy(g_cal, tmp, (size_t)n * sizeof(CalPoint));
    g_calN = n;
    Settings::unlock();
  }
  free(tmp);
}

void Cal::saveNow() {
  Settings::lock();
  s_calDirty = false;
  Settings::unlock();
  calWrite(CFG_NS);
}

void Cal::loop() {
  bool need = false;
  Settings::lock();
  if (s_calDirty && (uint32_t)(millis() - s_calDirtyAt) > 2000) need = true;
  Settings::unlock();
  if (need) saveNow();
}

bool Cal::backup() {
  return calWrite(CFG_NS_BAK);
}

bool Cal::restoreBackup() {
  CalPoint* tmp = (CalPoint*)malloc(sizeof(CalPoint) * CUSTOM_MAX_POINTS);
  if (!tmp) return false;
  int n = 0;
  bool ok = calRead(CFG_NS_BAK, tmp, n);
  if (ok) {
    Settings::lock();
    memcpy(g_cal, tmp, (size_t)n * sizeof(CalPoint));
    g_calN = n;
    Settings::unlock();
    saveNow();
  }
  free(tmp);
  return ok;
}

// ===== Settings – pokračování =================================================
void Settings::begin() {
  s_cfgMux = xSemaphoreCreateRecursiveMutex();
  defaults(cfg);
  Config tmp;
  if (readBlob(CFG_NS, tmp)) cfg = tmp;
  else Serial.println(F("[CFG] bez platne konfigurace -> vychozi hodnoty"));
  sanitize();
  Cal::load();
}

void Settings::markDirty() {
  lock();
  s_dirty = true;
  s_dirtyAt = millis();
  unlock();
}

void Settings::saveNow() {
  Config copy;
  lock();
  copy = cfg;
  s_dirty = false;
  unlock();
  writeBlob(CFG_NS, copy);
}

void Settings::loop() {
  bool needSave = false;
  lock();
  if (s_dirty && (uint32_t)(millis() - s_dirtyAt) > 2000) {
    needSave = true;
  }
  unlock();
  if (needSave) saveNow();
  Cal::loop();
}

bool Settings::backup() {
  Config copy;
  lock();
  copy = cfg;
  unlock();
  bool ok = writeBlob(CFG_NS_BAK, copy);
  ok = Cal::backup() && ok;
  return ok;
}

bool Settings::restore() {
  Config tmp;
  if (!readBlob(CFG_NS_BAK, tmp)) return false;
  lock();
  cfg = tmp;
  unlock();
  sanitize();
  saveNow();
  Cal::restoreBackup();  // starší záloha bez tabulky ponechá stávající vzorky
  g_wifiChanged = true;
  return true;
}

void Settings::reset() {
  lock();
  defaults(cfg);
  unlock();
  saveNow();
  Cal::clear();
  Cal::saveNow();
  g_wifiChanged = true;
}

void Settings::saveLastFault(uint8_t f) {
  Preferences p;
  if (p.begin(CFG_NS, false)) {
    p.putUChar("lf", f);
    p.end();
  }
}
uint8_t Settings::loadLastFault() {
  Preferences p;
  if (!p.begin(CFG_NS, true)) return 0;
  uint8_t f = p.getUChar("lf", 0);
  p.end();
  return f;
}

// ===== Lcd – tenká nad-stavba nad LiquidCrystal_I2C ===========================
void Lcd::begin(uint8_t addr, uint8_t sda, uint8_t scl) {
  Wire.begin(sda, scl);
  Wire.setClock(100000);
  Wire.setTimeOut(30);
  _lcd = new LiquidCrystal_I2C(addr, LCD_COLS, LCD_ROWS);
  _lcd->init();
  _lcd->backlight();
  memset(_fb, ' ', sizeof(_fb));
  memset(_shown, 0, sizeof(_shown));
}

void Lcd::clear() {
  memset(_fb, ' ', sizeof(_fb));
  _curOn = false;
}
void Lcd::invalidate() {
  memset(_shown, 0, sizeof(_shown));
}
void Lcd::putc(uint8_t col, uint8_t row, char c) {
  if (col < LCD_COLS && row < LCD_ROWS) _fb[row][col] = c;
}
void Lcd::put(uint8_t col, uint8_t row, const char* s, uint8_t maxLen) {
  for (uint8_t i = 0; s[i] && i < maxLen; i++) putc(col + i, row, s[i]);
}
void Lcd::cursor(bool on, uint8_t col, uint8_t row) {
  _curOn = on;
  _curCol = col;
  _curRow = row;
}
void Lcd::backlight(bool on) {
  if (_lcd) {
    if (on) _lcd->backlight();
    else _lcd->noBacklight();
  }
}

void Lcd::useCharset(uint8_t id, const uint8_t g[][8], uint8_t n) {
  if (_charset == id) return;
  for (uint8_t i = 0; i < n && i < 8; i++) _lcd->createChar(i, (uint8_t*)g[i]);
  _charset = id;
  invalidate();
}

void Lcd::setChar(uint8_t slot, const uint8_t g[8]) {
  if (!_lcd || slot >= 8) return;
  _lcd->createChar(slot, (uint8_t*)g);
  for (uint8_t r = 0; r < LCD_ROWS; r++)
    for (uint8_t c = 0; c < LCD_COLS; c++)
      if (_shown[r][c] == (char)slot) _shown[r][c] = 0;
}

void Lcd::flush() {
  for (uint8_t r = 0; r < LCD_ROWS; r++)
    for (uint8_t c = 0; c < LCD_COLS; c++)
      if (_fb[r][c] != _shown[r][c]) {
        _lcd->setCursor(c, r);
        _lcd->write((uint8_t)_fb[r][c]);
        _shown[r][c] = _fb[r][c];
      }
  if (_curOn) {
    _lcd->setCursor(_curCol, _curRow);
    _lcd->cursor();
  } else _lcd->noCursor();
}

// ===== Encoder – rotační enkodér + tlačítko ==================================
static volatile int32_t s_pos = 0;
static volatile uint8_t s_prev = 0;
static volatile int8_t s_acc = 0;
static const int8_t DRAM_ATTR ENC_TABLE[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };

static void IRAM_ATTR encIsr() {
  uint8_t a = gpio_get_level((gpio_num_t)PIN_ENC_A);
  uint8_t b = gpio_get_level((gpio_num_t)PIN_ENC_B);
  s_prev = ((s_prev << 2) | (a << 1) | b) & 0x0F;
  int8_t d = ENC_TABLE[s_prev];
  if (!d) return;
  s_acc += d;
  if (s_acc >= ENC_STEPS_PER_DETENT) {
    s_pos++;
    s_acc = 0;
  } else if (s_acc <= -ENC_STEPS_PER_DETENT) {
    s_pos--;
    s_acc = 0;
  }
}

void Encoder::begin() {
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  s_prev = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encIsr, CHANGE);
}

EncEvents Encoder::poll() {
  EncEvents e = { 0, false, false, false };
  uint32_t now = millis();

  int32_t p = s_pos;
  int32_t d = p - _lastPos;
  if (d) {
    _lastPos = p;
    if (d > 20) d = 20;
    if (d < -20) d = -20;
    e.steps = (int8_t)d;
    e.fast = (now - _lastStepMs) < 60;
    _lastStepMs = now;
  }

  bool raw = digitalRead(PIN_ENC_SW) == LOW;
  if (raw != _raw) {
    _raw = raw;
    _changeAt = now;
  }
  if (now - _changeAt > BTN_DEBOUNCE_MS && raw != _stable) {
    _stable = raw;
    if (_stable) {
      _pressAt = now;
      _longSent = false;
    } else if (!_longSent) e.click = true;
  }
  if (_stable && !_longSent && now - _pressAt >= BTN_LONG_MS) {
    e.longPress = true;
    _longSent = true;
  }

  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    switch (ch) {
      case 'n':
      case 'N':
        e.steps -= 1;
        _lastStepMs = now;
        break;
      case 'd':
      case 'D':
        e.steps += 1;
        _lastStepMs = now;
        break;
      case 'o':
      case 'O':
        e.click = true;
        break;
      case 'k':
      case 'K':
        e.longPress = true;
        break;
      default:
        break;
    }
  }

  return e;
}

// ===== TempSensor – čidlo teploty ============================================
TempSensor sensor;

void TempSensor::begin() {
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ADC_TEMP, ADC_11db);
  pinMode(PIN_ADC_TEMP, INPUT);
}

static float rToTemp(float r) {
  switch (cfg.sensorType) {
    case SENS_NTC:
      {
        if (r <= 0 || cfg.ntcR25 <= 0) return NAN;
        float inv = 1.0f / 298.15f + logf(r / cfg.ntcR25) / cfg.ntcBeta;
        return 1.0f / inv - 273.15f;
      }
    case SENS_PT1000:
      {
        const float A = 3.9083e-3f, Bc = -5.775e-7f, R0 = 1000.0f;
        float disc = A * A - 4 * Bc * (1.0f - r / R0);
        if (disc < 0) return NAN;
        return (-A + sqrtf(disc)) / (2 * Bc);
      }
    case SENS_KTY81:
      {
        const float A = 7.88e-3f, Bc = 1.937e-5f, R25 = 1000.0f;
        float disc = A * A - 4 * Bc * (1.0f - r / R25);
        if (disc < 0) return NAN;
        return 25.0f + (-A + sqrtf(disc)) / (2 * Bc);
      }
    case SENS_CUSTOM:
      return Cal::tempFromOhm(r);
  }
  return NAN;
}

void TempSensor::update() {
  uint32_t now = millis();
  if (_started && (uint32_t)(now - _last) < 250) return;
  _started = true;
  _last = now;

  uint32_t sum = 0, mn = 0xFFFFFFFF, mx = 0;
  for (int i = 0; i < 16; i++) {
    uint32_t v = analogReadMilliVolts(PIN_ADC_TEMP);
    sum += v;
    if (v < mn) mn = v;
    if (v > mx) mx = v;
  }
  float mv = (float)(sum - mn - mx) / 14.0f;
  _mv = mv;

  SensorState s;
  float t = NAN;
  if (mv < ADC_SHORT_MV) {
    s = SS_SHORT;
    _ohm = 0;
  } else if (mv > ADC_SUPPLY_MV - ADC_OPEN_MARGIN_MV) {
    s = SS_OPEN;
    _ohm = INFINITY;
  } else {
    _ohm = cfg.refOhm * mv / (ADC_SUPPLY_MV - mv);
    t = rToTemp(_ohm) * cfg.calGain + cfg.calOffset;
    s = (isnan(t) || t < SENSOR_MIN_C || t > SENSOR_MAX_C) ? SS_RANGE : SS_OK;
  }

  if (s == SS_OK) {
    _bad = 0;
    _temp = isnan(_temp) || _state != SS_OK ? t : _temp + 0.35f * (t - _temp);
    _state = SS_OK;
  } else {
    if (_bad < 255) _bad++;
    if (_bad >= 3) _state = s;
  }
}

// ===== Relays – výstupy ======================================================
Relays relays;

void Relays::begin() {
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(PIN_RELAY_PH[i], RELAY_OFF_LEVEL);
    pinMode(PIN_RELAY_PH[i], OUTPUT);
    digitalWrite(PIN_RELAY_PH[i], RELAY_OFF_LEVEL);
    _on[i] = false;
    _changedAt[i] = millis();
  }
  digitalWrite(PIN_RELAY_LIGHT, RELAY_OFF_LEVEL);
  pinMode(PIN_RELAY_LIGHT, OUTPUT);
  digitalWrite(PIN_RELAY_LIGHT, RELAY_OFF_LEVEL);
  _light = false;
  _lastOnEvent = millis();
}

void Relays::writePhase(uint8_t i, bool on) {
  digitalWrite(PIN_RELAY_PH[i], on ? RELAY_ON_LEVEL : RELAY_OFF_LEVEL);
  _on[i] = on;
  _changedAt[i] = millis();
}
void Relays::writeLight(bool on) {
  digitalWrite(PIN_RELAY_LIGHT, on ? RELAY_ON_LEVEL : RELAY_OFF_LEVEL);
  _light = on;
}

void Relays::setDesiredMask(uint8_t mask) {
  _desired = _lockout ? 0 : (mask & 0x07);
}

void Relays::forceAllOff() {
  _desired = 0;
  for (uint8_t i = 0; i < 3; i++)
    if (_on[i]) writePhase(i, false);
}

void Relays::lockout(bool on) {
  _lockout = on;
  if (on) forceAllOff();
}

void Relays::update() {
  uint32_t now = millis();
  if (_lockout) _desired = 0;

  for (uint8_t i = 0; i < 3; i++)
    if (_on[i] && !(_desired & (1 << i)) && now - _changedAt[i] >= (uint32_t)cfg.minOnSec * 1000UL)
      writePhase(i, false);

  if (!_lockout && now - _lastOnEvent >= (uint32_t)cfg.stageDelaySec * 1000UL) {
    for (uint8_t i = 0; i < 3; i++)
      if (!_on[i] && (_desired & (1 << i)) && now - _changedAt[i] >= (uint32_t)cfg.minOffSec * 1000UL) {
        writePhase(i, true);
        _lastOnEvent = now;
        break;
      }
  }

  if (_blinkLeft && now - _blinkAt >= _blinkPeriod) {
    _blinkAt = now;
    _blinkLeft--;
    writeLight(!_light);
  }
}

void Relays::setLight(bool on) {
  _blinkLeft = 0;
  writeLight(on);
}

void Relays::startBlink(uint8_t times, uint16_t periodMs) {
  _blinkLeft = times * 2 - 1;
  _blinkPeriod = periodMs;
  _blinkAt = millis();
  writeLight(!_light);
}

// ===== Controller – stavový automat, regulace, bezpečnost ====================
Controller controller;

void Controller::begin(TempSensor* s, Relays* r) {
  _s = s;
  _r = r;
  _state = ST_IDLE;
  _fault = FAULT_NONE;
  _src = SRC_NONE;
  _r->forceAllOff();
  setLastStop(resetReasonText());
}

float Controller::effTarget() const {
  float t = cfg.targetTemp, lim = cfg.maxTemp - 2.0f;
  return t < lim ? t : lim;
}

bool Controller::canStart() const {
  return _state != ST_FAULT && !g_otaActive && _s->state() == SS_OK;
}

bool Controller::startManual() {
  if (!canStart()) return false;
  _src = SRC_MANUAL;
  _runStart = millis();
  uint32_t tmo = cfg.manualTimeoutMin;
  if (tmo > MANUAL_TIMEOUT_MAX_MIN) tmo = MANUAL_TIMEOUT_MAX_MIN;
  _runLimitMs = tmo * 60000UL;
  if (!isRunning()) {
    _state = ST_HEATING;
    _want = 0;
    _reached = false;
    _signaled = false;
    _nrActive = false;
  }
  return true;
}

void Controller::startSchedule() {
  if (cfg.autoStartBan || !canStart() || _state != ST_IDLE) return;
  _src = SRC_SCHEDULE;
  _runStart = millis();
  _runLimitMs = (uint32_t)SCHEDULE_RUN_MAX_MIN * 60000UL;
  _state = ST_HEATING;
  _want = 0;
  _reached = false;
  _signaled = false;
  _nrActive = false;
}

void Controller::stop(const char* reason) {
  bool wasRun = isRunning();
  _r->forceAllOff();
  _want = 0;
  _reached = false;
  _signaled = false;
  _nrActive = false;
  if (_state != ST_FAULT) {
    _state = ST_IDLE;
    _src = SRC_NONE;
  }
  setLastStop(reason);
  if (wasRun) g_uiEvents |= UI_EVT_RUN_END;
}

void Controller::toggleLight() {
  _r->setLight(!_r->light());
}

void Controller::enterFault(FaultCode f) {
  _fault = f;
  _state = ST_FAULT;
  _src = SRC_NONE;
  _want = 0;
  _reached = false;
  _signaled = false;
  _nrActive = false;
  _r->lockout(true);
  setLastStop(faultText(f));
  Settings::saveLastFault(f);
}

bool Controller::ackFault() {
  if (_state != ST_FAULT) return true;
  bool sensorOk = _s->state() == SS_OK;
  if (!sensorOk) return false;
  if (_s->temperature() >= HARD_MAX_TEMP_C - 10.0f) return false;
  _fault = FAULT_NONE;
  _state = ST_IDLE;
  return true;
}

void Controller::handleCmd(const Cmd& c) {
  switch (c.type) {
    case CMD_START: startManual(); break;
    case CMD_STOP: stop("Vzdalene"); break;
    case CMD_LIGHT_TOGGLE: toggleLight(); break;
    case CMD_LIGHT_ON: _r->setLight(true); break;
    case CMD_LIGHT_OFF: _r->setLight(false); break;
    case CMD_ACK_FAULT: ackFault(); break;
  }
}

void Controller::safetyCheck() {
  SensorState ss = _s->state();
  FaultCode f = FAULT_NONE;
  if (ss == SS_OPEN) f = FAULT_SENSOR_OPEN;
  else if (ss == SS_SHORT) f = FAULT_SENSOR_SHORT;
  else if (ss == SS_RANGE) f = FAULT_SENSOR_RANGE;
  else if (ss == SS_OK && _s->temperature() >= HARD_MAX_TEMP_C) f = FAULT_OVERTEMP;
  if (f != FAULT_NONE && _state != ST_FAULT) {
    enterFault(f);
    return;
  }

  if (ss == SS_OK) {
    float T = _s->temperature();
    if (T >= cfg.maxTemp) {
      if (!_inhibit) {
        _inhibit = true;
        _r->forceAllOff();
      }
    } else if (T <= cfg.maxTemp - 3.0f) _inhibit = false;
  }

  if (_state == ST_HEATING && _r->mask() != 0 && ss == SS_OK && _s->temperature() < effTarget() - 5.0f) {
    float T = _s->temperature();
    uint32_t now = millis();
    if (!_nrActive) {
      _nrActive = true;
      _nrRef = T;
      _nrSince = now;
    } else if (T >= _nrRef + NO_RISE_DEG) {
      _nrRef = T;
      _nrSince = now;
    } else if (now - _nrSince > NO_RISE_MIN * 60000UL) enterFault(FAULT_NO_RISE);
  } else _nrActive = false;

  if (isRunning() && millis() - _runStart >= _runLimitMs) {
    if (cfg.readySignal) _r->startBlink(4, 65);
    stop(_src == SRC_MANUAL ? "Rucni casovac" : "Limit casovace");
  }
}

static bool inWindow(int m, int on, int off) {
  if (on == off) return false;
  return on < off ? (m >= on && m < off) : (m >= on || m < off);
}

void Controller::scheduleCheck() {
  struct tm tm;
  if (!timeNow(&tm)) return;
  int m = tm.tm_hour * 60 + tm.tm_min;
  bool win = inWindow(m, cfg.timerOnMin, cfg.timerOffMin);
  if (!_schedInit) {
    _prevInWin = win;
    _schedInit = true;
    return;
  }
  if (cfg.timerEnabled) {
    if (win && !_prevInWin && _state == ST_IDLE && !cfg.autoStartBan) startSchedule();
    if (!win && _prevInWin && _src == SRC_SCHEDULE) {
      if (cfg.readySignal) _r->startBlink(4, 65);
      stop("Konec casovace");
    }
  }
  _prevInWin = win;
}

void Controller::regulate(float T) {
  float err = effTarget() - T;
  float h = cfg.hystX10 / 10.0f;
  float E2 = (float)cfg.stage2Delta;
  if (E2 < 2 * h) E2 = 2 * h;
  float E3 = (float)cfg.stage3Delta;
  if (E3 < E2 + h) E3 = E2 + h;
  float E[4] = { 0, h, E2, E3 };
  uint8_t prev = _want, w = _want;

  auto staged = [&]() {
    while (w < 3 && err > E[w + 1]) w++;
    while (w > 0 && err <= E[w] - h) w--;
  };

  switch (cfg.regMode) {
    case REG_ALL:
      if (err > h) w = 3;
      else if (err <= 0) w = 0;
      break;
    case REG_STAGED:
      staged();
      break;
    case REG_HOLD:
      if (!_reached) {
        staged();
        if (err <= 0) _reached = true;
      } else if (err > E2) {
        _reached = false;
        staged();
      } else if (err > h) w = cfg.holdPhases;
      else if (err <= 0) w = 0;
      break;
  }
  _want = w;
  if (prev == 0 && w > 0 && cfg.phaseRotate) _rot = (_rot + 1) % 3;

  uint8_t mask = 0;
  for (uint8_t i = 0; i < w; i++) mask |= 1 << ((_rot + i) % 3);
  if (_inhibit) mask = 0;
  _r->setDesiredMask(mask);

  float reheatDelta = E2 > 5.0f ? E2 : 5.0f;
  if (_state == ST_HEATING && err <= 0) {
    _state = ST_READY;
    if (cfg.readySignal && !_signaled) {
      _r->startBlink(4, 65);
      _signaled = true;
    }
  } else if (_state == ST_READY && err > reheatDelta) {
    _state = ST_HEATING;
  }
}

void Controller::update() {
  Cmd c;
  while (cmdReceive(c)) handleCmd(c);

  _s->update();
  _r->lockout(_state == ST_FAULT || g_otaActive);

  if (g_otaActive) {
    if (isRunning()) stop("Aktualizace OTA");
  } else {
    safetyCheck();
    scheduleCheck();
    if (isRunning() && _s->state() == SS_OK) regulate(_s->temperature());
    else {
      _want = 0;
      _r->setDesiredMask(0);
    }
  }
  _r->update();

  uint32_t now = millis();
  if (now - _lastStatus >= 250) {
    _lastStatus = now;
    Status s;
    fillStatus(s);
    statusPublish(s);
  }
}

uint32_t Controller::remainSec() const {
  if (!isRunning()) return 0;
  uint32_t el = (millis() - _runStart) / 1000, lim = _runLimitMs / 1000;
  uint32_t rem = el < lim ? lim - el : 0;
  if (_src == SRC_SCHEDULE) {
    struct tm tm;
    if (timeNow(&tm)) {
      int m = tm.tm_hour * 60 + tm.tm_min;
      int d = ((int)cfg.timerOffMin - m + 1440) % 1440;
      int secs = d * 60 - tm.tm_sec;
      if (secs < 0) secs = 0;
      if ((uint32_t)secs < rem) rem = secs;
    }
  }
  return rem;
}

void Controller::fillStatus(Status& s) {
  s.temp = _s->temperature();
  s.tempValid = _s->state() == SS_OK;
  s.sensor = _s->state();
  s.mv = _s->mv();
  s.ohm = _s->ohm();
  s.state = _state;
  s.source = _src;
  s.fault = _fault;
  for (uint8_t i = 0; i < 3; i++) s.phase[i] = _r->phaseOn(i);
  s.light = _r->light();
  s.inhibit = _inhibit;
  s.autoStartBan = cfg.autoStartBan;
  s.remainSec = remainSec();
  s.target = cfg.targetTemp;
  strlcpy(s.lastStop, _lastStop, sizeof(s.lastStop));
  s.uptimeS = (uint32_t)(esp_timer_get_time() / 1000000ULL);
}

// ===== UI – LCD + enkodér, menu, podsvícení ==================================
UI ui;

#define DEG "\xDF"
enum { CH_FLAME_A = 1,
       CH_FLAME_B = 2,
       CH_BULB_A = 3,
       CH_BULB_B = 4,
       CH_WARN = 5,
       CH_TEMP = 6,
       CH_TARGET = 7 };

// 4 úrovně zaplnění teploměru (0/3 .. 3/3 fází) do slotu CH_TEMP (6)
static const uint8_t GLYPH_TEMP_STAGE[4][8] = {
  { 0x04, 0x0A, 0x0A, 0x0A, 0x0A, 0x11, 0x11, 0x0E },
  { 0x04, 0x0A, 0x0A, 0x0A, 0x0A, 0x11, 0x1F, 0x0E },
  { 0x04, 0x0A, 0x0A, 0x0E, 0x0E, 0x1F, 0x1F, 0x0E },
  { 0x04, 0x0E, 0x0E, 0x0E, 0x0E, 0x1F, 0x1F, 0x0E }
};

static const uint8_t GLYPHS_NORMAL[8][8] = {
  { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
  { 0x04, 0x0C, 0x0E, 0x1E, 0x1F, 0x1B, 0x1B, 0x0E },
  { 0x04, 0x06, 0x0E, 0x0F, 0x1F, 0x1B, 0x1B, 0x0E },
  { 0x0E, 0x11, 0x11, 0x11, 0x0A, 0x0E, 0x0A, 0x04 },
  { 0x0E, 0x11, 0x11, 0x11, 0x0A, 0x0E, 0x0A, 0x04 },
  { 0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04, 0x00 },
  { 0x04, 0x0A, 0x0A, 0x0A, 0x0A, 0x11, 0x11, 0x0E },
  { 0x00, 0x04, 0x06, 0x1F, 0x1F, 0x06, 0x04, 0x00 }
};

enum {
  BOOT_EMPTY_L = 1,
  BOOT_EMPTY_M = 2,
  BOOT_EMPTY_R = 3,
  BOOT_FILL_L = 4,
  BOOT_FILL_M = 5,
  BOOT_FILL_R = 6,
  BOOT_FACE = 7
};

static const uint8_t GLYPHS_BOOT[8][8] = {
  { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
  { 0b01111, 0b11000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11000, 0b01111 },
  { 0b11111, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111 },
  { 0b11110, 0b00011, 0b00001, 0b00001, 0b00001, 0b00001, 0b00011, 0b11110 },
  { 0b01111, 0b11000, 0b10111, 0b10111, 0b10111, 0b10111, 0b11000, 0b01111 },
  { 0b11111, 0b00000, 0b11111, 0b11111, 0b11111, 0b11111, 0b00000, 0b11111 },
  { 0b11110, 0b00011, 0b11101, 0b11101, 0b11101, 0b11101, 0b00011, 0b11110 },
  { 0b00000, 0b01010, 0b01010, 0b00000, 0b10001, 0b01110, 0b00000, 0b00000 }
};

static uint32_t s_flameAt = 0;
static bool s_flameOn = false;
static char flameGlyph() {
  uint32_t now = millis();
  if (now - s_flameAt >= FLAME_FRAME_MS) {
    s_flameAt = now;
    s_flameOn = !s_flameOn;
  }
  return s_flameOn ? (char)CH_FLAME_A : (char)CH_FLAME_B;
}

static uint32_t s_bulbAt = 0;
static bool s_bulbOn = false;
static char bulbGlyph() {
  uint32_t now = millis();
  if (now - s_bulbAt >= FLAME_FRAME_MS) {
    s_bulbAt = now;
    s_bulbOn = !s_bulbOn;
  }
  return s_bulbOn ? (char)CH_BULB_A : (char)CH_BULB_B;
}

// ------------------------------ položky menu --------------------------------
#define ACC(n, f, T) \
  static int g_##n() { return (int)cfg.f; } \
  static void s_##n(int v) { \
    Settings::lock(); \
    cfg.f = (T)v; \
    Settings::unlock(); \
    Settings::markDirty(); \
  }
ACC(target, targetTemp, uint8_t)
ACC(maxT, maxTemp, uint8_t)
ACC(tmo, manualTimeoutMin, uint16_t)
ACC(timerEn, timerEnabled, bool)
ACC(timerOn, timerOnMin, uint16_t)
ACC(timerOff, timerOffMin, uint16_t)
ACC(autoBan, autoStartBan, bool)
ACC(regMode, regMode, uint8_t)
ACC(hyst, hystX10, uint8_t)
ACC(st2, stage2Delta, uint8_t)
ACC(st3, stage3Delta, uint8_t)
ACC(holdPh, holdPhases, uint8_t)
ACC(rotate, phaseRotate, bool)
ACC(minOn, minOnSec, uint16_t)
ACC(minOff, minOffSec, uint16_t)
ACC(ready, readySignal, bool)
ACC(blTmo, blTimeoutMin, uint16_t)
ACC(blWake, blWakeMask, uint8_t)
ACC(blBlink, blBlinkMask, uint8_t)
ACC(wifiEn, wifiEnabled, bool)
ACC(mqttEn, mqttEnabled, bool)
ACC(sensType, sensorType, uint8_t)

static int g_calOff() { return (int)lroundf(cfg.calOffset * 10.0f); }
static void s_calOff(int v) {
  Settings::lock();
  cfg.calOffset = v / 10.0f;
  Settings::unlock();
  Settings::markDirty();
}

static const char* const N_REG[] = { "Vse zapnuto", "Postupne", "Udrzovaci" };
static const char* const N_SENS[] = { "NTC", "PT1000", "KTY81-110", "Vlastni" };
static const char* const N_BL_WAKE[] = {
  "Nic", "Otoceni", "Stisk", "Otoc+Stisk",
  "Web", "Web+Otoc", "Web+Stisk", "Web+Enc",
  "Topeni", "Top+Otoc", "Top+Stisk", "Top+Enc",
  "Web+Top", "Web+Top+Otoc", "Web+Top+Stisk", "Vse"
};
static const char* const N_BL_BLINK[] = {
  "Nic", "Chyba", "Nahrat", "Chyba+Nahrat",
  "Konec", "Chyba+Konec", "Nahrat+Konec", "Vse"
};

static void act_startStop() {
  if (controller.isRunning()) {
    controller.stop("Uzivatel");
    ui.goInfo();
  } else if (controller.startManual()) ui.goInfo();
  else ui.message("Nelze spustit", controller.state() == ST_FAULT ? "Je aktivni chyba" : "Cidlo neni OK");
}
static void act_light() { controller.toggleLight(); }
static void act_exit() { ui.goInfo(); }
static void act_ntp() {
  g_forceNtp = true;
  ui.message("NTP", "Odeslano");
}
static void act_backup() { ui.message("Zaloha", Settings::backup() ? "Ulozeno" : "Chyba"); }
static void act_restore() { ui.message("Obnova", Settings::restore() ? "Hotovo" : "Chybi zaloha"); }
static void act_reset() {
  Settings::reset();
  ui.message("Reset", "Hotovo");
}

#define I_INT(l, n, mn, mx, st, dv, u) \
  { l, K_INT, g_##n, s_##n, mn, mx, st, dv, u, nullptr, nullptr, nullptr }
#define I_BOOL(l, n) \
  { l, K_BOOL, g_##n, s_##n, 0, 1, 1, 1, "", nullptr, nullptr, nullptr }
#define I_ENUM(l, n, nm, cnt) \
  { l, K_ENUM, g_##n, s_##n, 0, cnt - 1, 1, 1, "", nm, nullptr, nullptr }
#define I_TIME(l, n) \
  { l, K_TIME, g_##n, s_##n, 0, 1439, 1, 1, "", nullptr, nullptr, nullptr }
#define I_ACT(l, fn) \
  { l, K_ACTION, nullptr, nullptr, 0, 0, 0, 1, "", nullptr, fn, nullptr }
#define I_CONF(l, fn) \
  { l, K_CONFIRM, nullptr, nullptr, 0, 0, 0, 1, "", nullptr, fn, nullptr }
#define I_TEXT(l, id) \
  { l, K_TEXT, nullptr, nullptr, id, 0, 0, 1, "", nullptr, nullptr, nullptr }
#define I_SUB(l, lvl) \
  { l, K_SWITCH, nullptr, nullptr, lvl, 0, 0, 1, "", nullptr, nullptr, nullptr }
#define I_SPEC(l, k) \
  { l, k, nullptr, nullptr, 0, 0, 0, 1, "", nullptr, nullptr, nullptr }

static const MenuItem MENU_BASIC[] = {
  I_ACT("Zpet", act_exit),
  I_ACT("Start / Stop", act_startStop),
  I_INT("Cilova teplota", target, TARGET_MIN_C, SOFT_MAX_TEMP_LIMIT, 1, 1, DEG "C"),
  I_INT("Rucni casovac", tmo, MANUAL_TIMEOUT_MIN_MIN, MANUAL_TIMEOUT_MAX_MIN, 10, 1, "min"),
  I_ACT("Svetlo", act_light),
  I_SUB("Automatika", 1),
  I_SUB("Pokrocile", 2),
};

static const MenuItem MENU_AUTO[] = {
  I_SUB("Zpet", 0),
  I_BOOL("Denni casovac", timerEn),
  I_TIME("Cas zapnuti", timerOn),
  I_TIME("Cas vypnuti", timerOff),
  I_BOOL("Zakaz auto. spin.", autoBan),
};

static const MenuItem MENU_ADV[] = {
  I_SUB("Zpet", 0),
  I_SPEC("Diagnostika", K_DIAG),
  I_BOOL("Zakaz auto. spin.", autoBan),
  I_INT("Max. teplota", maxT, MAXTEMP_MIN_C, SOFT_MAX_TEMP_LIMIT, 1, 1, DEG "C"),
  I_ENUM("Regulace", regMode, N_REG, 3),
  I_INT("Hystereze", hyst, 5, 100, 5, 10, DEG "C"),
  I_INT("Prah 2. faze", st2, 2, 30, 1, 1, DEG "C"),
  I_INT("Prah 3. faze", st3, 4, 40, 1, 1, DEG "C"),
  I_INT("Udrzovaci faze", holdPh, 1, 2, 1, 1, ""),
  I_BOOL("Rotace fazi", rotate),
  I_INT("Min. sepnuti", minOn, 5, 300, 5, 1, "s"),
  I_INT("Min. rozepnuti", minOff, 5, 300, 5, 1, "s"),
  I_BOOL("Signal nahrati", ready),
  I_ENUM("Typ cidla", sensType, N_SENS, 4),
  I_SPEC("Vlastni cidlo", K_CAL),
  I_INT("Offset cidla", calOff, -200, 200, 1, 10, DEG "C"),
  I_INT("LCD vypnuti", blTmo, BL_TIMEOUT_MIN_MIN, BL_TIMEOUT_MIN_MAX, 30, 1, "min"),
  I_ENUM("LCD zapnout pri", blWake, N_BL_WAKE, 16),
  I_ENUM("LCD blikat pri", blBlink, N_BL_BLINK, 8),
  I_BOOL("Wi-Fi", wifiEn),
  I_BOOL("MQTT", mqttEn),
  I_TEXT("Wi-Fi SSID", 0),
  I_TEXT("Wi-Fi heslo", 1),
  I_ACT("Vynutit NTP", act_ntp),
  I_CONF("Zalohovat cfg", act_backup),
  I_CONF("Obnovit cfg", act_restore),
  I_CONF("Reset cfg", act_reset),
};

#define COUNT(a) ((int)(sizeof(a) / sizeof((a)[0])))
static const MenuItem* items(uint8_t lvl) {
  if (lvl == 1) return MENU_AUTO;
  if (lvl == 2) return MENU_ADV;
  return MENU_BASIC;
}
static int itemCount(uint8_t lvl) {
  if (lvl == 1) return COUNT(MENU_AUTO);
  if (lvl == 2) return COUNT(MENU_ADV);
  return COUNT(MENU_BASIC);
}
#undef COUNT

static void formatValue(const MenuItem& it, int v, char* o, size_t n) {
  o[0] = 0;
  switch (it.kind) {
    case K_INT:
      if (it.div == 10) snprintf(o, n, "%s%d.%d %s", v < 0 ? "-" : "", abs(v) / 10, abs(v) % 10, it.unit);
      else snprintf(o, n, "%d %s", v, it.unit);
      break;
    case K_BOOL: strlcpy(o, v ? "ZAP" : "VYP", n); break;
    case K_ENUM: strlcpy(o, it.names[v], n); break;
    case K_TIME: snprintf(o, n, "%02d:%02d", v / 60, v % 60); break;
    default: break;
  }
}

void UI::openMenu(bool adv) {
  _menuLvl = adv ? 2 : 0;
  _adv = adv;
  _idx = 0;
  _menuTop = 0;
  _menuLastLvl = 255;
  _mode = M_MENU;
  _gateCount = 0;
}

void UI::goInfo() {
  _mode = M_INFO;
  _infoDialAcc = 0;
  lcd.invalidate();
}

void UI::activate() {
  const MenuItem& it = items(_menuLvl)[_idx];
  switch (it.kind) {
    case K_INT:
    case K_BOOL:
    case K_ENUM:
    case K_TIME:
      _val = it.get();
      _mode = M_EDIT;
      break;
    case K_ACTION: it.act(); break;
    case K_CONFIRM:
      _yes = false;
      _mode = M_CONFIRM;
      break;
    case K_TEXT: startText(it.mn); break;
    case K_DIAG:
      _diagPage = 0;
      _mode = M_DIAG;
      break;
    case K_CAL:
      _calIdx = 0;
      _calTop = 0;
      _mode = M_CAL;
      break;
    case K_SWITCH:
      _menuLvl = (uint8_t)it.mn;
      _adv = (_menuLvl == 2);
      _idx = 0;
      _menuTop = 0;
      break;
    default: break;
  }
}

void UI::handleMenu(const EncEvents& e) {
  int cnt = itemCount(_menuLvl);
  if (e.steps) { _idx = ((_idx + e.steps) % cnt + cnt) % cnt; }
  if (e.longPress) {
    if (_menuLvl != 0) {
      _menuLvl = 0;
      _adv = false;
      _idx = 0;
      _menuTop = 0;
    } else goInfo();
  } else if (e.click) activate();
}

void UI::handleEdit(const EncEvents& e) {
  const MenuItem& it = items(_menuLvl)[_idx];
  if (e.steps) {
    int delta = e.steps;
    int mult = e.fast ? 5 : 1;
    if (it.kind == K_BOOL) _val = !_val;
    else if (it.kind == K_ENUM) {
      int m = it.mx + 1;
      _val = ((_val + delta) % m + m) % m;
    } else if (it.kind == K_TIME) _val = ((_val + delta * mult * (e.fast ? 2 : 1)) % 1440 + 1440) % 1440;
    else {
      _val += delta * it.step * mult;
      if (_val < it.mn) _val = it.mn;
      if (_val > it.mx) _val = it.mx;
    }
  }
  if (e.click) {
    it.set(_val);
    _mode = M_MENU;
    if (it.set == s_sensType && _val == SENS_CUSTOM && Cal::count() < 2)
      message("Vlastni cidlo", "Pridej >=2 vzorky", 2500);
  } else if (e.longPress) _mode = M_MENU;
}

void UI::handleConfirm(const EncEvents& e) {
  if (e.steps) _yes = !_yes;
  if (e.click) {
    _mode = M_MENU;
    if (_yes) items(_menuLvl)[_idx].act();
  } else if (e.longPress) _mode = M_MENU;
}

void UI::drawMenu() {
  lcd.useCharset(1, GLYPHS_NORMAL, 8);
  const MenuItem* list = items(_menuLvl);
  int cnt = itemCount(_menuLvl);
  if (cnt <= 0) return;

  if (_menuLastLvl != _menuLvl) {
    _menuTop = 0;
    _menuLastLvl = _menuLvl;
  }

  if (_idx < _menuTop) _menuTop = _idx;
  if (_idx > _menuTop + 1) _menuTop = _idx - 1;
  if (_menuTop > cnt - 2) _menuTop = cnt > 2 ? cnt - 2 : 0;
  if (_menuTop < 0) _menuTop = 0;

  for (uint8_t row = 0; row < 2; row++) {
    int i = _menuTop + row;
    if (i >= cnt) break;
    lcd.putc(0, row, (i == _idx) ? '>' : ' ');
    if (list[i].act == act_light) {
      char buf[16];
      snprintf(buf, sizeof buf, "Svetlo: %s", relays.light() ? "ZAP" : "VYP");
      lcd.put(1, row, buf, 15);
    } else {
      lcd.put(1, row, list[i].label, 15);
    }
  }
}

void UI::drawEdit() {
  lcd.useCharset(1, GLYPHS_NORMAL, 8);
  const MenuItem& it = items(_menuLvl)[_idx];
  char v[17];
  formatValue(it, _val, v, sizeof v);

  lcd.put(0, 0, it.label, 16);
  lcd.put(1, 1, v, 15);
}

void UI::drawConfirm() {
  lcd.useCharset(1, GLYPHS_NORMAL, 8);
  const MenuItem& it = items(_menuLvl)[_idx];
  lcd.put(0, 0, it.label, 16);
  lcd.put(1, 1, _yes ? "ANO" : "NE", 15);
}

void UI::message(const char* l0, const char* l1, uint32_t ms) {
  strlcpy(_msg0, l0 ? l0 : "", sizeof _msg0);
  strlcpy(_msg1, l1 ? l1 : "", sizeof _msg1);
  if (_mode != M_MSG) _afterMsg = _mode;
  _msgUntil = millis() + ms;
  _mode = M_MSG;
  _lastDraw = 0;
}

// ------------------------------ textový editor (SSID / heslo) ----------------
static const char TEXT_CHARS[] =
  "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_@.#! ~";
static constexpr uint8_t TEXT_CHARS_LEN = sizeof(TEXT_CHARS) - 1;

void UI::startText(uint8_t id) {
  _tid = id;
  Settings::lock();
  if (id == 0) {
    _tmax = sizeof(cfg.ssid) - 1;
    strlcpy(_tbuf, cfg.ssid, sizeof _tbuf);
  } else {
    _tmax = sizeof(cfg.wifiPass) - 1;
    strlcpy(_tbuf, cfg.wifiPass, sizeof _tbuf);
  }
  Settings::unlock();
  _tlen = (uint8_t)strlen(_tbuf);
  _tpos = _tlen;
  _tidx = 0;
  _mode = M_TEXT;
}

void UI::finishText() {
  _tbuf[_tlen] = '\0';
  Settings::lock();
  if (_tid == 0) strlcpy(cfg.ssid, _tbuf, sizeof cfg.ssid);
  else strlcpy(cfg.wifiPass, _tbuf, sizeof cfg.wifiPass);
  Settings::unlock();
  Settings::markDirty();
  g_wifiChanged = true;
  _mode = M_MENU;
  message(_tid == 0 ? "SSID ulozeno" : "Heslo ulozeno", "Aplikuji Wi-Fi", 1500);
}

void UI::handleText(const EncEvents& e) {
  if (e.steps) {
    int n = (int)_tidx + e.steps;
    n = ((n % TEXT_CHARS_LEN) + TEXT_CHARS_LEN) % TEXT_CHARS_LEN;
    _tidx = (uint8_t)n;
  }
  if (e.click) {
    if (TEXT_CHARS[_tidx] == '~') {
      finishText();
      return;
    }
    if (_tpos < _tmax) {
      _tbuf[_tpos++] = TEXT_CHARS[_tidx];
      if (_tpos > _tlen) _tlen = _tpos;
      _tbuf[_tlen] = '\0';
    }
  }
  if (e.longPress) {
    if (_tlen > 0) {
      _tlen--;
      _tpos = _tlen;
      _tbuf[_tlen] = '\0';
    } else {
      _mode = M_MENU;
    }
  }
}

void UI::drawText() {
  lcd.useCharset(1, GLYPHS_NORMAL, 8);
  lcd.put(0, 0, _tid == 0 ? "SSID:" : "Heslo:", 7);
  char znak[10];
  char cur = TEXT_CHARS[_tidx];
  if (cur == '~') snprintf(znak, sizeof znak, "[ULOZ] %u", (unsigned)_tlen);
  else if (cur == ' ') snprintf(znak, sizeof znak, "[SPC] %u", (unsigned)_tlen);
  else snprintf(znak, sizeof znak, "[%c] %u", cur, (unsigned)_tlen);
  lcd.put(7, 0, znak, 9);

  int start = (int)_tlen > 16 ? (int)_tlen - 16 : 0;
  lcd.put(0, 1, _tbuf + start, 16);
}

// ------------------------------ vlastní čidlo: tabulka vzorků -----------------
// Seznam: 0 = Zpet, 1 = Pridat vzorek, 2 = Pridat z cidla (zmeri aktualni odpor),
//         3 = Smazat vse, 4.. = vzorky (podle teploty).
//   klik na vzorek = upravit, dlouhý stisk na vzorku = smazat (s potvrzením)
// Editor vzorku: otáčení mění hodnotu, klik = další pole / uložit,
//   dlouhý stisk = zpět na teplotu / zrušit.
static long ohmStep(long v) {
  long p = 1;
  while (v >= p * 1000L) p *= 10;  // cca 3 platné číslice
  return p;
}

static long liveOhm() {
  float o = sensor.ohm();
  return (isfinite(o) && o > 0) ? lroundf(o) : 0;
}

void UI::openCalPoint(int idx, bool live) {
  long lo = liveOhm();
  if (live && lo <= 0) {
    message("Cidlo neni OK", "Nelze zmerit", 1800);
    return;
  }
  _cpIdx = idx;
  _cpLive = live;
  _cpStage = 0;
  _cpTemp = 250;
  _cpOhm = lo > 0 ? lo : 10000;
  if (idx >= 0) {
    float t, r;
    if (Cal::get(idx, t, r)) {
      _cpTemp = (int)lroundf(t * 10.0f);
      _cpOhm = lroundf(r);
    }
  }
  _mode = M_CALPT;
}

void UI::saveCalPoint() {
  uint8_t rc = Cal::set(_cpIdx, _cpTemp / 10.0f, (float)_cpOhm);
  if (rc == CAL_OK) {
    float nt = _cpTemp / 10.0f;
    int n = Cal::count();
    _calIdx = 4;
    for (int i = 0; i < n; i++) {
      float t, r;
      if (Cal::get(i, t, r) && fabsf(t - nt) <= 0.06f) {
        _calIdx = 4 + i;
        break;
      }
    }
    _mode = M_CAL;
    message("Vzorek", "Ulozeno", 1000);
  } else if (rc == CAL_FULL) {
    message("Tabulka plna", "", 1800);
  } else if (rc == CAL_NONMONO) {
    message("Odpor nesedi", "musi rust/klesat", 2200);
  } else {
    message("Neplatna", "hodnota", 1800);
  }
}

void UI::handleCal(const EncEvents& e) {
  int cnt = 4 + Cal::count();
  if (_calIdx >= cnt) _calIdx = cnt - 1;
  if (e.steps) _calIdx = ((_calIdx + e.steps) % cnt + cnt) % cnt;

  if (e.longPress) {
    if (_calIdx >= 4) {
      _calDelAll = false;
      _yes = false;
      _mode = M_CALDEL;
    } else _mode = M_MENU;
  } else if (e.click) {
    if (_calIdx == 0) _mode = M_MENU;
    else if (_calIdx == 1) openCalPoint(-1, false);
    else if (_calIdx == 2) openCalPoint(-1, true);
    else if (_calIdx == 3) {
      if (Cal::count() == 0) message("Tabulka", "je prazdna", 1200);
      else {
        _calDelAll = true;
        _yes = false;
        _mode = M_CALDEL;
      }
    } else openCalPoint(_calIdx - 4, false);
  }
}

void UI::handleCalPt(const EncEvents& e) {
  if (e.steps) {
    if (_cpStage == 0) {
      _cpTemp += e.steps * (e.fast ? 50 : 5);  // 0,5 °C, rychle 5 °C
      if (_cpTemp < (int)(CAL_TEMP_MIN_C * 10)) _cpTemp = (int)(CAL_TEMP_MIN_C * 10);
      if (_cpTemp > (int)(CAL_TEMP_MAX_C * 10)) _cpTemp = (int)(CAL_TEMP_MAX_C * 10);
    } else {
      long st = ohmStep(_cpOhm);
      if (e.fast) st *= 10;
      _cpOhm += (long)e.steps * st;
      if (_cpOhm < (long)CAL_OHM_MIN) _cpOhm = (long)CAL_OHM_MIN;
      if (_cpOhm > (long)CAL_OHM_MAX) _cpOhm = (long)CAL_OHM_MAX;
    }
  }
  if (e.longPress) {
    if (_cpStage == 1) _cpStage = 0;
    else _mode = M_CAL;
  } else if (e.click) {
    if (_cpStage == 0) {
      if (_cpLive) {
        long lo = liveOhm();
        if (lo > 0) _cpOhm = lo;  // převzít aktuálně změřený odpor
      }
      _cpStage = 1;
    } else saveCalPoint();
  }
}

void UI::handleCalDel(const EncEvents& e) {
  if (e.steps) _yes = !_yes;
  if (e.click) {
    if (_yes) {
      if (_calDelAll) {
        Cal::clear();
        _calIdx = 0;
      } else {
        Cal::remove(_calIdx - 4);
        int cnt = 4 + Cal::count();
        if (_calIdx >= cnt) _calIdx = cnt - 1;
      }
    }
    _mode = M_CAL;
  } else if (e.longPress) _mode = M_CAL;
}

void UI::drawCal() {
  lcd.useCharset(1, GLYPHS_NORMAL, 8);
  int n = Cal::count();
  int cnt = 4 + n;
  if (_calIdx >= cnt) _calIdx = cnt - 1;

  if (_calIdx < _calTop) _calTop = _calIdx;
  if (_calIdx > _calTop + 1) _calTop = _calIdx - 1;
  if (_calTop > cnt - 2) _calTop = cnt > 2 ? cnt - 2 : 0;
  if (_calTop < 0) _calTop = 0;

  for (uint8_t row = 0; row < 2; row++) {
    int i = _calTop + row;
    if (i >= cnt) break;
    lcd.putc(0, row, (i == _calIdx) ? '>' : ' ');
    char buf[20];
    if (i == 0) snprintf(buf, sizeof buf, "Zpet (%d vz.)", n);
    else if (i == 1) strcpy(buf, "Pridat vzorek");
    else if (i == 2) strcpy(buf, "Pridat z cidla");
    else if (i == 3) strcpy(buf, "Smazat vse");
    else {
      float t = 0, r = 0;
      Cal::get(i - 4, t, r);
      snprintf(buf, sizeof buf, "%.1f" DEG "C %.0fR", t, r);
    }
    lcd.put(1, row, buf, 15);
  }
}

void UI::drawCalPt() {
  lcd.useCharset(1, GLYPHS_NORMAL, 8);
  char l0[24], l1[24];
  snprintf(l0, sizeof l0, "%cT: %s%d.%d" DEG "C", _cpStage == 0 ? '>' : ' ',
           _cpTemp < 0 ? "-" : "", abs(_cpTemp) / 10, abs(_cpTemp) % 10);
  long o = (_cpLive && _cpStage == 0) ? liveOhm() : _cpOhm;
  snprintf(l1, sizeof l1, "%cR: %ld Ohm", _cpStage == 1 ? '>' : ' ', o);
  lcd.put(0, 0, l0, 16);
  lcd.put(0, 1, l1, 16);
}

void UI::drawCalDel() {
  lcd.useCharset(1, GLYPHS_NORMAL, 8);
  lcd.put(0, 0, _calDelAll ? "Smazat vse?" : "Smazat vzorek?", 16);
  lcd.put(0, 1, _yes ? "> ANO" : "> NE", 16);
}

// ------------------------------ diagnostika ----------------------------------
constexpr uint8_t DIAG_PAGES = 6;

void UI::handleDiag(const EncEvents& e) {
  if (e.steps) _diagPage = (_diagPage + (e.steps > 0 ? 1 : -1) + DIAG_PAGES) % DIAG_PAGES;
  if (e.click || e.longPress) _mode = M_MENU;
}

void UI::drawDiag() {
  lcd.useCharset(1, GLYPHS_NORMAL, 8);
  char l0[17] = "", l1[17] = "";
  uint8_t pCnt = (_st.phase[0] ? 1 : 0) + (_st.phase[1] ? 1 : 0) + (_st.phase[2] ? 1 : 0);
  NetInfo ni;
  netRead(ni);

  if (_diagPage == 0) {
    snprintf(l0, sizeof l0, "[1/6] %s%s", stateText(_st.state), _st.tempValid ? "" : " ERR");
    if (_st.tempValid) {
      if (_st.temp >= 100.0f) snprintf(l1, sizeof l1, "T:%.0f" DEG "C Cil:%u" DEG "C", _st.temp, _st.target);
      else snprintf(l1, sizeof l1, "T:%.1f" DEG "C Cil:%u" DEG "C", _st.temp, _st.target);
    } else snprintf(l1, sizeof l1, "Chyba: %s", faultText(_st.fault));
  } else if (_diagPage == 1) {
    snprintf(l0, sizeof l0, "[2/6] %.0f mV", _st.mv);
    if (isinf(_st.ohm)) snprintf(l1, sizeof l1, "R: OPEN (inf)");
    else snprintf(l1, sizeof l1, "R: %.0f Ohm", _st.ohm);
  } else if (_diagPage == 2) {
    snprintf(l0, sizeof l0, "[3/6] F:%c%c%c (%u/3)",
             _st.phase[0] ? '1' : '.',
             _st.phase[1] ? '2' : '.',
             _st.phase[2] ? '3' : '.',
             (unsigned)pCnt);
    snprintf(l1, sizeof l1, "Sv:%s %s", _st.light ? "ZAP" : "VYP", _st.inhibit ? "LIMIT" : "OK");
  } else if (_diagPage == 3) {
    snprintf(l0, sizeof l0, "[4/6] %s", N_REG[cfg.regMode % 3]);
    snprintf(l1, sizeof l1, "Stop:%s", _st.lastStop[0] ? _st.lastStop : "-");
  } else if (_diagPage == 4) {
    snprintf(l0, sizeof l0, "[5/6] %s %d", ni.wifi ? "WiFi" : "NoWiFi", ni.rssi);
    snprintf(l1, sizeof l1, "IP:%s", ni.ip);
  } else {
    snprintf(l0, sizeof l0, "[6/6] M:%c NTP:%c", ni.mqtt ? 'Y' : 'N', ni.ntpSynced ? 'Y' : 'N');
    uint32_t upMin = _st.uptimeS / 60;
    snprintf(l1, sizeof l1, "Up:%lu:%02lu", (unsigned long)(upMin / 60), (unsigned long)(upMin % 60));
  }
  lcd.put(0, 0, l0, 16);
  lcd.put(0, 1, l1, 16);
}

// ------------------------------ info obrazovka -------------------------------
void UI::handleInfo(const EncEvents& e) {
  uint32_t now = millis();
  if (_infoDialAcc != 0 && now - _infoDialAt > 3000) {
    _infoDialAcc = 0;
  }

  if (e.steps) {
    _infoDialAt = now;
    int dir = e.steps;
    if (abs(_infoDialAcc) < 5) {
      _infoDialAcc += dir;
      int overflow = 0;
      if (_infoDialAcc >= 5) {
        overflow = _infoDialAcc - 5;
        _infoDialAcc = 5;
      } else if (_infoDialAcc <= -5) {
        overflow = _infoDialAcc + 5;
        _infoDialAcc = -5;
      }
      if (overflow != 0) {
        Settings::lock();
        int t = (int)cfg.targetTemp + overflow;
        if (t < TARGET_MIN_C) t = TARGET_MIN_C;
        if (t > SOFT_MAX_TEMP_LIMIT) t = SOFT_MAX_TEMP_LIMIT;
        cfg.targetTemp = (uint8_t)t;
        Settings::unlock();
        Settings::markDirty();
      }
    } else {
      Settings::lock();
      int t = (int)cfg.targetTemp + dir;
      if (t < TARGET_MIN_C) t = TARGET_MIN_C;
      if (t > SOFT_MAX_TEMP_LIMIT) t = SOFT_MAX_TEMP_LIMIT;
      cfg.targetTemp = (uint8_t)t;
      Settings::unlock();
      Settings::markDirty();
    }
  }

  if (e.longPress) controller.toggleLight();
  else if (e.click) {
    if (_st.state == ST_FAULT) {
      if (!controller.ackFault()) message(faultText(_st.fault), "pricina trva");
    } else openMenu(false);
  }
}

void UI::drawInfo() {
  lcd.useCharset(1, GLYPHS_NORMAL, 8);
  if (_st.state == ST_FAULT) {
    char l0[17];
    snprintf(l0, sizeof l0, "%c CHYBA klik=OK ", CH_WARN);
    lcd.put(0, 0, l0);
    char l1[17];
    snprintf(l1, sizeof l1, "%-16s", faultText(_st.fault));
    lcd.put(0, 1, l1);
    return;
  }

  static uint8_t s_lastTempStage = 255;
  uint8_t activePhases = (_st.phase[0] ? 1 : 0) + (_st.phase[1] ? 1 : 0) + (_st.phase[2] ? 1 : 0);
  if (activePhases > 3) activePhases = 3;
  if (s_lastTempStage != activePhases) {
    s_lastTempStage = activePhases;
    lcd.setChar(CH_TEMP, GLYPH_TEMP_STAGE[activePhases]);
  }

  lcd.putc(0, 0, (char)CH_TEMP);
  char temp[8];
  if (_st.tempValid) {
    if (_st.temp >= 99.95f) snprintf(temp, sizeof temp, "%3.0f " DEG "C", _st.temp);
    else snprintf(temp, sizeof temp, "%4.1f" DEG "C", _st.temp);
  } else strcpy(temp, "--.-" DEG "C");
  lcd.put(2, 0, temp, 6);

  char clk[6] = "--:--";
  struct tm tmv;
  if (timeNow(&tmv)) snprintf(clk, sizeof clk, "%02d:%02d", tmv.tm_hour, tmv.tm_min);
  lcd.put(9, 0, clk, 5);

  if (_st.light) lcd.putc(15, 0, bulbGlyph());

  lcd.putc(0, 1, (char)CH_TARGET);
  char targ[8];
  if (_st.target >= 100) snprintf(targ, sizeof targ, "%3u " DEG "C", _st.target);
  else snprintf(targ, sizeof targ, "%2u.0" DEG "C", _st.target);
  lcd.put(2, 1, targ, 6);

  char rem[6] = "--:--";
  if (_st.state == ST_HEATING || _st.state == ST_READY) {
    uint32_t sec = _st.remainSec;
    if (sec >= 3600UL) {
      uint32_t hh = (sec + 30) / 3600UL;
      uint32_t mm = ((sec + 30) % 3600UL) / 60UL;
      if (hh > 99) {
        hh = 99;
        mm = 59;
      }
      snprintf(rem, sizeof rem, "%02lu:%02lu", (unsigned long)hh, (unsigned long)mm);
    } else {
      uint32_t mm = sec / 60UL;
      uint32_t ss = sec % 60UL;
      snprintf(rem, sizeof rem, "%02lu:%02lu", (unsigned long)mm, (unsigned long)ss);
    }
  }
  lcd.put(9, 1, rem, 5);

  bool heating = (_st.state == ST_HEATING) && (_st.phase[0] || _st.phase[1] || _st.phase[2]);
  if (heating) lcd.putc(15, 1, flameGlyph());
}

bool UI::wakeBacklight(uint32_t now, bool absorbInput) {
  _lastInput = now;
  if (!_blAwake) {
    _blAwake = true;
    _blPhysOn = true;
    lcd.backlight(true);
    lcd.invalidate();
    return absorbInput;
  }
  return false;
}

void UI::triggerBacklightPulse(uint8_t toggles) {
  _blPulseLeft = toggles;
  _blNextMs = millis();
  _blPhysOn = true;
  lcd.backlight(true);
}

void UI::updateBacklight(uint32_t now) {
  SaunaState st = (SaunaState)_st.state;
  bool isFault = (st == ST_FAULT);
  bool isHeating = (st == ST_HEATING);

  uint8_t wakeMask = cfg.blWakeMask;
  uint8_t blinkMask = cfg.blBlinkMask;
  uint32_t tmoMs = (uint32_t)cfg.blTimeoutMin * 60000UL;

  // Události ze sítě / řízení
  uint32_t webHit = g_lastWebHitMs;
  if (webHit != _seenWebHitMs) {
    _seenWebHitMs = webHit;
    if (wakeMask & BL_WAKE_WEB) {
      _lastInput = now;
      _blAwake = true;
    }
  }

  uint8_t ev = g_uiEvents;
  if (ev) {
    g_uiEvents = 0;
    if ((ev & UI_EVT_RUN_END) && (blinkMask & BL_BLINK_END)) {
      triggerBacklightPulse(4);
    }
  }

  if (isHeating && (wakeMask & BL_WAKE_HEATING)) {
    _lastInput = now;
    _blAwake = true;
  }

  // Nová chyba vždy rozsvítí displej
  if (isFault && !_blPrevFault) {
    _blAwake = true;
    _blPulseLeft = 0;
    _blPhysOn = true;
    _blNextMs = now + BL_FAULT_PERIOD_MS;
    lcd.backlight(true);
    lcd.invalidate();
  } else if (!isFault && _blPrevFault) {
    _blPhysOn = _blAwake;
    lcd.backlight(_blPhysOn);
    lcd.invalidate();
  }
  _blPrevFault = isFault;

  if (st == ST_READY && _blPrevState != ST_READY && !isFault && (blinkMask & BL_BLINK_READY)) {
    triggerBacklightPulse(4);
  }
  _blPrevState = st;

  if (isFault && (blinkMask & BL_BLINK_FAULT)) {
    if ((int32_t)(now - _blNextMs) >= 0) {
      _blNextMs = now + BL_FAULT_PERIOD_MS;
      _blPhysOn = !_blPhysOn;
      lcd.backlight(_blPhysOn);
    }
    return;
  }

  if (_blPulseLeft > 0) {
    if ((int32_t)(now - _blNextMs) >= 0) {
      _blPulseLeft--;
      if (_blPulseLeft == 0) {
        _blPhysOn = _blAwake;
        lcd.backlight(_blPhysOn);
      } else {
        _blNextMs = now + BL_NOTIFY_PERIOD_MS;
        _blPhysOn = !_blPhysOn;
        lcd.backlight(_blPhysOn);
      }
    }
    return;
  }

  if (_blAwake && (uint32_t)(now - _lastInput) >= tmoMs) {
    _blAwake = false;
    _blPhysOn = false;
    lcd.backlight(false);
  } else if (_blAwake && !_blPhysOn) {
    _blPhysOn = true;
    lcd.backlight(true);
  } else if (!_blAwake && _blPhysOn) {
    _blPhysOn = false;
    lcd.backlight(false);
  }
}

void UI::begin() {
  lcd.useCharset(2, GLYPHS_BOOT, 8);

  constexpr uint8_t BAR_START = 0;
  constexpr uint8_t BAR_LEN = 12;

  for (uint8_t filled = 0; filled <= BAR_LEN; filled++) {
    lcd.clear();
    lcd.put(0, 0, "SimonKubik.cz ", 14);
    lcd.putc(14, 0, (char)BOOT_FACE);

    for (uint8_t i = 0; i < BAR_LEN; i++) {
      bool isFilled = (i < filled);
      char ch = (char)BOOT_EMPTY_M;
      if (i == 0) ch = isFilled ? (char)BOOT_FILL_L : (char)BOOT_EMPTY_L;
      else if (i == BAR_LEN - 1) ch = isFilled ? (char)BOOT_FILL_R : (char)BOOT_EMPTY_R;
      else ch = isFilled ? (char)BOOT_FILL_M : (char)BOOT_EMPTY_M;
      lcd.putc(BAR_START + i, 1, ch);
    }

    uint8_t pct = (filled == BAR_LEN) ? 100 : (uint8_t)(((uint16_t)filled * 100) / BAR_LEN);
    char pctBuf[5];
    snprintf(pctBuf, sizeof pctBuf, "%3u%%", (unsigned)pct);
    lcd.put(12, 1, pctBuf, 4);
    lcd.flush();
    delay(filled == 0 ? 500 : 350);
  }

  delay(800);
  goInfo();
  _lastInput = millis();
  _blAwake = true;
  _blPhysOn = true;
}

void UI::update() {
  EncEvents e = encoder.poll();
  uint32_t now = millis();
  controller.fillStatus(_st);

  bool turned = (e.steps != 0);
  bool pressed = (e.click || e.longPress);
  bool input = turned || pressed;

  if (input) {
    bool wakeAllowed = (turned && (cfg.blWakeMask & BL_WAKE_ENC_TURN)) ||
                       (pressed && (cfg.blWakeMask & BL_WAKE_ENC_PRESS));
    if (wakeAllowed) {
      bool absorbed = wakeBacklight(now, true);
      if (absorbed) {
        updateBacklight(now);
        _lastDraw = 0;
        return;
      }
    } else if (_blAwake) {
      _lastInput = now;
    }
  }

  if (_mode == M_MSG) {
    if (now >= _msgUntil || e.click || e.longPress) _mode = _afterMsg;
  } else {
    switch (_mode) {
      case M_INFO: handleInfo(e); break;
      case M_MENU: handleMenu(e); break;
      case M_EDIT: handleEdit(e); break;
      case M_TEXT: handleText(e); break;
      case M_DIAG: handleDiag(e); break;
      case M_CONFIRM: handleConfirm(e); break;
      case M_CAL: handleCal(e); break;
      case M_CALPT: handleCalPt(e); break;
      case M_CALDEL: handleCalDel(e); break;
      default: break;
    }
    if (_mode != M_INFO && _mode != M_MSG && now - _lastInput > MENU_TIMEOUT_MS) goInfo();
  }

  updateBacklight(now);

  bool animating = (_mode == M_INFO && (_st.state == ST_HEATING || _st.light)) ||
                   (_mode == M_MENU && items(_menuLvl)[_idx].act == act_startStop && controller.isRunning()) ||
                   (_mode == M_CALPT && _cpLive);
  if (input || animating || now - _lastDraw >= 120) {
    _lastDraw = now;
    controller.fillStatus(_st);
    lcd.clear();
    switch (_mode) {
      case M_INFO: drawInfo(); break;
      case M_MENU: drawMenu(); break;
      case M_EDIT: drawEdit(); break;
      case M_TEXT: drawText(); break;
      case M_DIAG: drawDiag(); break;
      case M_CONFIRM: drawConfirm(); break;
      case M_CAL: drawCal(); break;
      case M_CALPT: drawCalPt(); break;
      case M_CALDEL: drawCalDel(); break;
      case M_MSG:
        {
          char a[17], b[17];
          snprintf(a, sizeof a, "%-16s", _msg0);
          snprintf(b, sizeof b, "%-16s", _msg1);
          lcd.put(0, 0, a);
          lcd.put(0, 1, b);
        }
        break;
    }
    lcd.flush();
  }
}

// ===== WebPage – přehledné ovládání pro dědu + Pokročilé ==================
static const char WEB_PAGE[] PROGMEM = R"rawliteral(<!doctype html><html lang="cs"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Sauna</title>
<link rel="icon" type="image/svg+xml" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 64 64'%3E%3Crect x='6' y='24' width='52' height='32' rx='5' fill='%23854d27' stroke='%23f3d5b5' stroke-width='2.5'/%3E%3Cpath d='M4 26 L32 8 L60 26' fill='none' stroke='%23f3d5b5' stroke-width='3.5' stroke-linecap='round' stroke-linejoin='round'/%3E%3Crect x='14' y='34' width='22' height='22' rx='3' fill='%232b1d16' stroke='%23e7b887' stroke-width='2'/%3E%3Ccircle cx='21' cy='47' r='4' fill='%239ca3af'/%3E%3Ccircle cx='28' cy='47' r='4' fill='%236b7280'/%3E%3Ccircle cx='25' cy='42' r='4' fill='%23d1d5db'/%3E%3Cpath d='M25 36 C22 32 28 29 25 25' fill='none' stroke='%23ff8c3b' stroke-width='2.5' stroke-linecap='round'/%3E%3Cline x1='41' y1='31' x2='53' y2='31' stroke='%23e7b887' stroke-width='3' stroke-linecap='round'/%3E%3Cline x1='41' y1='39' x2='53' y2='39' stroke='%23e7b887' stroke-width='3' stroke-linecap='round'/%3E%3Cline x1='41' y1='47' x2='53' y2='47' stroke='%23e7b887' stroke-width='3' stroke-linecap='round'/%3E%3C/svg%3E">
<style>
:root{
  --bg:#101418;--card:#192028;--card2:#12171d;--fg:#f3f7fa;--mut:#9fb0be;
  --acc:#ff8c3b;--ok:#22c55e;--bad:#ef4444;--warn:#f59e0b;--bd:#2c3846;--in:#0d1116
}
*{box-sizing:border-box;touch-action:manipulation}
body{margin:0;font:18px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--fg)}
main{max-width:680px;margin:0 auto;padding:16px}
header{display:flex;justify-content:space-between;align-items:center;gap:10px;margin-bottom:14px;flex-wrap:wrap}
.brand{display:flex;align-items:center;gap:12px}
.sauna-ico{width:40px;height:40px;flex:0 0 auto;border-radius:10px;background:var(--card);border:1px solid var(--bd);padding:4px}
h1{margin:0;font-size:26px}
.top-meta{display:flex;align-items:center;gap:8px;flex-wrap:wrap}
.pill{font-size:15px;padding:6px 12px;border-radius:999px;background:var(--card);border:1px solid var(--bd);color:var(--mut);font-weight:600}
.card{background:var(--card);border:1px solid var(--bd);border-radius:20px;padding:18px;margin-bottom:16px}
.status-box{text-align:center;padding:8px 4px 14px}
.state-line{display:inline-flex;align-items:center;gap:10px;font-size:22px;font-weight:800;padding:8px 18px;border-radius:999px;background:var(--card2);border:2px solid var(--bd)}
.dot{width:14px;height:14px;border-radius:50%;background:var(--mut)}
.st-heat .state-line{border-color:var(--acc);color:#ffd0ad}
.st-heat .dot{background:var(--acc);box-shadow:0 0 12px var(--acc)}
.st-ready .state-line{border-color:var(--ok);color:#bbf7d0}
.st-ready .dot{background:var(--ok);box-shadow:0 0 12px var(--ok)}
.st-fault .state-line{border-color:var(--bad);color:#fecaca}
.st-fault .dot{background:var(--bad);box-shadow:0 0 12px var(--bad)}
.temp-now{font-size:76px;font-weight:900;line-height:1.05;margin:12px 0 6px;letter-spacing:-.02em}
.temp-now small{font-size:32px;font-weight:700;color:var(--mut)}
.sub-info{font-size:20px;color:var(--mut);font-weight:600}
.err-box{margin-top:12px;padding:14px;border-radius:14px;background:rgba(239,68,68,.16);border:2px solid var(--bad);color:#fecaca;font-weight:800;font-size:20px;text-align:center}
.big-actions{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-top:14px}
.btn-giant{min-height:74px;border:0;border-radius:16px;font:inherit;font-size:22px;font-weight:800;cursor:pointer;padding:14px 16px;transition:transform .06s,filter .1s}
.btn-giant:active{transform:scale(.98)}
.btn-giant:hover{filter:brightness(1.06)}
.btn-on{background:var(--ok);color:#06210f}
.btn-off{background:var(--bad);color:#fff}
.btn-light{grid-column:1/-1;background:#263241;color:var(--fg);border:2px solid #3c4d63;min-height:66px}
.btn-light.is-on{background:#f59e0b;color:#181103;border-color:#fbbf24}
.ctrl-row{display:flex;align-items:stretch;justify-content:space-between;gap:12px;margin-top:4px}
.ctrl-box{background:var(--card2);border:1px solid var(--bd);border-radius:16px;padding:14px;flex:1;display:flex;flex-direction:column;justify-content:space-between}
.ctrl-label{font-size:15px;color:var(--mut);font-weight:700;text-transform:uppercase;letter-spacing:.04em}
.ctrl-val{font-size:36px;font-weight:900;margin:4px 0 10px}
.pm-row{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.btn-pm{min-height:58px;border:1px solid var(--bd);border-radius:14px;background:var(--card);color:var(--fg);font:inherit;font-size:24px;font-weight:900;cursor:pointer}
.btn-pm:active{transform:scale(.97)}
.btn-pm:hover{border-color:var(--acc)}
.min-presets{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:10px}
.btn-min{min-height:48px;border:1px solid var(--bd);border-radius:12px;background:var(--card);color:var(--fg);font:inherit;font-size:17px;font-weight:700;cursor:pointer}
.btn-min:active{transform:scale(.97)}
.btn-min.active{background:var(--acc);color:#141414;border-color:var(--acc)}
.foot-bar{display:flex;justify-content:space-between;align-items:center;gap:10px;margin-top:8px;flex-wrap:wrap}
.link-btn{background:transparent;color:var(--mut);border:1px solid var(--bd);border-radius:12px;padding:10px 14px;font:inherit;font-size:16px;font-weight:700;cursor:pointer}
.link-btn:hover{color:var(--fg);border-color:var(--mut)}
h2{font-size:15px;margin:0 0 12px;color:var(--acc);text-transform:uppercase;letter-spacing:.06em}
label{display:flex;justify-content:space-between;align-items:center;gap:12px;padding:10px 0;border-bottom:1px solid var(--bd);font-size:16px}
label:last-child{border-bottom:0}
input,select{background:var(--in);color:var(--fg);border:1px solid var(--bd);border-radius:10px;padding:8px 10px;font:inherit;max-width:56%}
input[type=checkbox]{width:24px;height:24px;accent-color:var(--acc)}
.preset-strip{display:flex;flex-wrap:wrap;gap:6px;padding:8px 0 10px;border-bottom:1px solid var(--bd)}
.chip-btn{background:var(--card2);color:var(--fg);border:1px solid var(--bd);border-radius:9px;padding:6px 10px;font:inherit;font-size:14px;font-weight:700;cursor:pointer}
.chip-btn:hover{border-color:var(--acc)}
.adv-actions{display:flex;flex-wrap:wrap;gap:10px;margin-top:12px}
.btn-sm{background:var(--acc);color:#111;border:0;border-radius:12px;padding:12px 16px;font:inherit;font-size:16px;font-weight:800;cursor:pointer}
.btn-sm.sec{background:var(--card2);color:var(--fg);border:1px solid var(--bd)}
.btn-sm.dan{background:var(--bad);color:#fff}
.kv-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px}
.kv{background:var(--card2);border:1px solid var(--bd);border-radius:12px;padding:10px 12px}
.kv b{display:block;font-size:12px;color:var(--mut);text-transform:uppercase}
.kv span{font-weight:700}
.hint{font-size:14px;color:var(--mut);margin:0 0 12px}
.cal-tbl{width:100%;border-collapse:collapse;margin:12px 0;font-size:16px}
.cal-tbl th,.cal-tbl td{padding:6px 8px;border-bottom:1px solid var(--bd);text-align:left}
.cal-tbl th{font-size:12px;color:var(--mut);text-transform:uppercase}
.cal-wrap{max-height:320px;overflow:auto}
textarea{width:100%;background:var(--in);color:var(--fg);border:1px solid var(--bd);border-radius:10px;padding:8px 10px;font:14px/1.4 ui-monospace,Consolas,monospace}
.toast{position:fixed;left:50%;bottom:18px;transform:translate(-50%,12px);background:#222c37;border:2px solid var(--acc);color:#fff;padding:12px 18px;border-radius:14px;font-size:18px;font-weight:700;opacity:0;transition:.15s;pointer-events:none;z-index:20}
.toast.show{opacity:1;transform:translate(-50%,0)}
.hidden{display:none}
@media(max-width:540px){
  .ctrl-row{flex-direction:column}
  .temp-now{font-size:64px}
}
</style></head><body><main>
<header>
  <div class="brand">
    <svg class="sauna-ico" viewBox="0 0 64 64" aria-hidden="true">
      <rect x="6" y="24" width="52" height="32" rx="5" fill="#854d27" stroke="#f3d5b5" stroke-width="2.5"/>
      <path d="M4 26 L32 8 L60 26" fill="none" stroke="#f3d5b5" stroke-width="3.5" stroke-linecap="round" stroke-linejoin="round"/>
      <rect x="14" y="34" width="22" height="22" rx="3" fill="#2b1d16" stroke="#e7b887" stroke-width="2"/>
      <circle cx="21" cy="47" r="4" fill="#9ca3af"/>
      <circle cx="28" cy="47" r="4" fill="#6b7280"/>
      <circle cx="25" cy="42" r="4" fill="#d1d5db"/>
      <path d="M25 36 C22 32 28 29 25 25" fill="none" stroke="#ff8c3b" stroke-width="2.5" stroke-linecap="round"/>
      <line x1="41" y1="31" x2="53" y2="31" stroke="#e7b887" stroke-width="3" stroke-linecap="round"/>
      <line x1="41" y1="39" x2="53" y2="39" stroke="#e7b887" stroke-width="3" stroke-linecap="round"/>
      <line x1="41" y1="47" x2="53" y2="47" stroke="#e7b887" stroke-width="3" stroke-linecap="round"/>
    </svg>
    <h1>Sauna</h1>
  </div>
  <div class="top-meta">
    <span class="pill" id="clock">--:--</span>
    <span class="pill" id="wifi-pill">Připojuji…</span>
  </div>
</header>

<section id="simple-view">
  <div class="card" id="main-card">
    <div class="status-box">
      <div class="state-line" id="state-line"><span class="dot"></span><span id="state-txt">VYPNUTO</span></div>
      <div class="temp-now"><span id="temp-val">--.-</span><small> °C</small></div>
      <div class="sub-info" id="remain-txt">Zbývá: –</div>
      <div class="err-box hidden" id="err-box"></div>
    </div>

    <div class="big-actions">
      <button class="btn-giant btn-on" onclick="cmd('start')">ZAPNOUT</button>
      <button class="btn-giant btn-off" onclick="cmd('stop')">VYPNOUT</button>
      <button class="btn-giant btn-light" id="btn-light" onclick="cmd('light')">SVĚTLO: VYP</button>
    </div>
    <div class="big-actions hidden" id="ack-wrap" style="grid-template-columns:1fr">
      <button class="btn-giant btn-off" onclick="cmd('ack')">POTVRDIT CHYBU</button>
    </div>
  </div>

  <div class="card">
    <div class="ctrl-row">
      <div class="ctrl-box">
        <div class="ctrl-label">Cílová teplota</div>
        <div class="ctrl-val"><span id="target-val">--</span> °C</div>
        <div class="pm-row">
          <button class="btn-pm" onclick="stepTarget(-1)">−</button>
          <button class="btn-pm" onclick="stepTarget(1)">+</button>
        </div>
      </div>

      <div class="ctrl-box">
        <div class="ctrl-label">Doba topení</div>
        <div class="ctrl-val"><span id="timeout-val">--</span> min</div>
        <div class="pm-row">
          <button class="btn-pm" onclick="stepTimeout(-10)">−10</button>
          <button class="btn-pm" onclick="stepTimeout(10)">+10</button>
        </div>
        <div class="min-presets">
          <button class="btn-min" data-m="30" onclick="setTimeoutMin(30)">30 min</button>
          <button class="btn-min" data-m="60" onclick="setTimeoutMin(60)">60 min</button>
          <button class="btn-min" data-m="90" onclick="setTimeoutMin(90)">90 min</button>
        </div>
      </div>
    </div>
  </div>

  <div class="foot-bar">
    <span class="pill" id="last-stop-pill">Stav: –</span>
    <button class="link-btn" onclick="toggleAdv(true)">Pokročilé nastavení</button>
  </div>
</section>

<section id="adv-view" class="hidden">
  <div class="foot-bar" style="margin-bottom:14px">
    <button class="btn-sm" onclick="toggleAdv(false)">← Zpět na jednoduché ovládání</button>
    <span class="pill" id="ip-pill">IP: –</span>
  </div>

  <div class="card">
    <h2>Diagnostika</h2>
    <div class="kv-grid" id="kv-diag"></div>
  </div>

  <div id="adv-forms"></div>

  <div class="card" id="cal-card">
    <h2>Vlastní čidlo – tabulka vzorků</h2>
    <p class="hint">Použije se, když je Typ čidla nastaven na „Vlastní“. Vzorek = teplota a odpor čidla při této teplotě (např. 0 °C ledová voda, 100 °C vařící voda…). Potřeba aspoň 2 vzorky; odpor musí s teplotou stále růst, nebo stále klesat. Mezi vzorky se interpoluje, mimo tabulku se extrapoluje.</p>
    <div class="kv-grid">
      <div class="kv"><b>Vzorků</b><span id="cal-count">–</span></div>
      <div class="kv"><b>Aktuální odpor čidla</b><span id="cal-live">–</span></div>
    </div>
    <div class="cal-wrap">
      <table class="cal-tbl">
        <thead><tr><th>Teplota (°C)</th><th>Odpor (Ω)</th><th></th></tr></thead>
        <tbody id="cal-rows"></tbody>
      </table>
    </div>
    <label><span>Teplota (°C)</span><input id="cal-t" type="number" step="any"></label>
    <label><span>Odpor (Ω)</span><input id="cal-r" type="number" step="any" min="1"></label>
    <div class="adv-actions">
      <button class="btn-sm" id="cal-add-btn" onclick="calAdd()">Přidat vzorek</button>
      <button class="btn-sm sec" onclick="calUseLive()">Použít aktuální odpor</button>
      <button class="btn-sm sec" onclick="calCancelEdit()">Vyčistit</button>
    </div>
    <h2 style="margin-top:20px">Hromadná úprava</h2>
    <p class="hint">Jeden vzorek na řádek ve tvaru <b>teplota;odpor</b>. „Nahradit tabulku“ přepíše všechny vzorky tím, co je v poli.</p>
    <textarea id="cal-bulk" rows="8" placeholder="0;32650&#10;25;10000&#10;100;680"></textarea>
    <div class="adv-actions">
      <button class="btn-sm" onclick="calBulk()">Nahradit tabulku</button>
      <button class="btn-sm dan" onclick="calClear()">Smazat vše</button>
    </div>
  </div>

  <div class="card">
    <h2>Správa nastavení</h2>
    <div class="adv-actions">
      <button class="btn-sm" onclick="saveAdv()">Uložit vše</button>
      <button class="btn-sm sec" onclick="cmd('ntp')">Synchronizovat čas (NTP)</button>
      <button class="btn-sm sec" onclick="cmd('backup')">Zálohovat</button>
      <button class="btn-sm sec" onclick="if(confirm('Obnovit zálohu?'))cmd('restore')">Obnovit zálohu</button>
      <button class="btn-sm dan" onclick="if(confirm('Obnovit tovární nastavení?'))cmd('reset')">Tovární reset</button>
      <button class="btn-sm sec" onclick="if(confirm('Restartovat jednotku?'))cmd('reboot')">Restart</button>
    </div>
  </div>
</section>

<div class="toast" id="toast"></div>
</main><script>
const SEL={reg:['Vše zapnuto','Postupné spínání','Udržovací výkon'],sens:['NTC','PT1000','KTY81-110','Vlastní (tabulka)']};
const BL_PRESETS=[
  ['30 min',30],['1 hod',60],['4 hod',240],['1 den',1440],['2 dny',2880],['1 týden',10080]
];
const SECT=[
  ['Teplota, bezpečnost a časovač',[
    ['target','Cílová teplota (°C)','number',{min:40,max:110}],
    ['maxTemp','Maximální bezpečná teplota (°C)','number',{min:50,max:110}],
    ['autoStartBan','Zákaz automatického spínání (jen ruční)','checkbox'],
    ['manualTimeout','Délka ručního topení (min, max 180)','number',{min:10,max:180,step:10}],
    ['timerEnabled','Denní časovač zapnut','checkbox'],
    ['timerOn','Zapnout v','time'],
    ['timerOff','Vypnout v','time'],
    ['readySignal','Bliknutí světla po nahřátí','checkbox']
  ]],
  ['LCD',[
    ['blTimeoutMin','Vypnout podsvícení po nečinnosti (min)','number',{min:30,max:10080,step:30},true],
    ['blWakeTurn','Zapnout podsvícení při otočení enkodérem','checkbox'],
    ['blWakePress','Zapnout podsvícení při stisku enkodéru','checkbox'],
    ['blWakeWeb','Zapnout podsvícení při návštěvě webu','checkbox'],
    ['blWakeHeat','Zapnout podsvícení při nahřívání','checkbox'],
    ['blBlinkFault','Blikat podsvícením při chybě','checkbox'],
    ['blBlinkReady','Blikat podsvícením při nahřátí','checkbox'],
    ['blBlinkEnd','Blikat podsvícením při konci času','checkbox']
  ]],
  ['Regulace výkonu',[
    ['regMode','Režim regulace','select',SEL.reg],
    ['hyst','Hystereze (°C)','number',{min:0.5,max:10,step:0.5}],
    ['stage2','Práh 2. fáze (°C pod cílem)','number',{min:2,max:30}],
    ['stage3','Práh 3. fáze (°C pod cílem)','number',{min:4,max:40}],
    ['holdPhases','Počet fází při udržování','number',{min:1,max:2}],
    ['rotate','Střídání fází','checkbox'],
    ['minOn','Min. doba sepnutí (s)','number',{min:5,max:600}],
    ['minOff','Min. doba rozepnutí (s)','number',{min:5,max:600}],
    ['stageDelay','Prodleva mezi fázemi (s)','number',{min:1,max:60}]
  ]],
  ['Čidlo teploty',[
    ['sensorType','Typ čidla','select',SEL.sens],
    ['refOhm','Rezistor děliče (Ω)','number',{}],
    ['ntcR25','NTC R25 (Ω)','number',{}],
    ['ntcBeta','NTC beta','number',{}],
    ['calOffset','Kalibrace offset (°C)','number',{step:0.1}],
    ['calGain','Kalibrace zesílení','number',{step:0.001}]
  ]],
  ['Síť, MQTT a OTA',[
    ['wifiEnabled','Wi-Fi zapnuta','checkbox'],
    ['ssid','Název Wi-Fi (SSID)','text'],
    ['wifiPass','Heslo Wi-Fi (prázdné = neměnit)','password'],
    ['mqttEnabled','MQTT zapnuto','checkbox'],
    ['mqttHost','MQTT server','text'],
    ['mqttPort','MQTT port','number',{}],
    ['mqttUser','MQTT uživatel','text'],
    ['mqttPass','MQTT heslo (prázdné = neměnit)','password'],
    ['mqttBase','MQTT základ topicu','text'],
    ['haDiscovery','Home Assistant discovery','checkbox'],
    ['otaPass','Heslo ArduinoOTA (prázdné = neměnit)','password']
  ]]
];

const $=s=>document.querySelector(s);
let curTarget=80, curTimeout=120;
let lockTargetUntil=0, lockTimeoutUntil=0;
let pendingParams=new URLSearchParams(), saveTimer=null;
let calPts=[], calEditIdx=-1, liveOhm=0;

function toast(msg){
  const el=$('#toast');
  el.textContent=msg;
  el.classList.add('show');
  clearTimeout(toast._t);
  toast._t=setTimeout(()=>el.classList.remove('show'),1400);
}

function toggleAdv(adv){
  $('#simple-view').classList.toggle('hidden',adv);
  $('#adv-view').classList.toggle('hidden',!adv);
  if(adv){ loadCfg(); loadCal(); }
}

function setBlPreset(mins){
  const inp=document.querySelector('[data-k="blTimeoutMin"]');
  if(inp){ inp.value=mins; }
}

function buildAdv(){
  let html='';
  for(const[title,fields]of SECT){
    html+=`<div class="card"><h2>${title}</h2>`;
    for(const[k,lbl,ty,ext,hasBlPresets]of fields){
      html+=`<label><span>${lbl}</span>`;
      if(ty==='select'){
        html+=`<select data-k="${k}">${ext.map((o,i)=>`<option value="${i}">${o}</option>`).join('')}</select>`;
      }else{
        const attrs=ty==='number'?Object.entries(ext||{}).map(([a,b])=>`${a}="${b}"`).join(' ')+' step="any"':'';
        html+=`<input data-k="${k}" type="${ty}" ${attrs}>`;
      }
      html+='</label>';
      if(hasBlPresets){
        html+='<div class="preset-strip">'+BL_PRESETS.map(([t,m])=>`<button type="button" class="chip-btn" onclick="setBlPreset(${m})">${t}</button>`).join('')+'</div>';
      }
    }
    html+='</div>';
  }
  $('#adv-forms').innerHTML=html;
}

async function loadCfg(){
  try{
    const c=await(await fetch('/api/config',{cache:'no-store'})).json();
    const now=Date.now();
    if(now>lockTargetUntil && c.target!==undefined){
      curTarget=Number(c.target)||80;
      $('#target-val').textContent=curTarget;
    }
    if(now>lockTimeoutUntil && c.manualTimeout!==undefined){
      curTimeout=Number(c.manualTimeout)||120;
      $('#timeout-val').textContent=curTimeout;
      updatePresetButtons();
    }
    document.querySelectorAll('[data-k]').forEach(el=>{
      const v=c[el.dataset.k];
      if(v===undefined) return;
      if(el.type==='checkbox') el.checked=!!v;
      else el.value=v;
    });
  }catch(e){}
}

function updatePresetButtons(){
  document.querySelectorAll('.btn-min').forEach(b=>{
    b.classList.toggle('active',Number(b.dataset.m)===curTimeout);
  });
}

function queueCfg(entries, msg){
  for(const[k,v] of entries) pendingParams.set(k,String(v));
  toast(msg);
  clearTimeout(saveTimer);
  saveTimer=setTimeout(async()=>{
    const body=new URLSearchParams(pendingParams);
    pendingParams=new URLSearchParams();
    try{
      const r=await fetch('/api/config',{method:'POST',body});
      if(!r.ok) toast('Chyba při ukládání');
    }catch(e){
      toast('Chyba spojení');
    }
  },150);
}

function stepTarget(delta){
  const next=Math.max(40,Math.min(110,curTarget+delta));
  curTarget=next;
  lockTargetUntil=Date.now()+2500;
  $('#target-val').textContent=next;
  queueCfg([['target',next]],`Teplota: ${next} °C`);
}

function stepTimeout(delta){
  const next=Math.max(10,Math.min(180,curTimeout+delta));
  curTimeout=next;
  lockTimeoutUntil=Date.now()+2500;
  $('#timeout-val').textContent=next;
  updatePresetButtons();
  queueCfg([['manualTimeout',next]],`Čas: ${next} minut`);
}

function setTimeoutMin(mins){
  curTimeout=mins;
  lockTimeoutUntil=Date.now()+2500;
  $('#timeout-val').textContent=mins;
  updatePresetButtons();
  queueCfg([['manualTimeout',mins]],`Čas: ${mins} minut`);
}

async function saveAdv(){
  const p=new URLSearchParams();
  document.querySelectorAll('#adv-view [data-k]').forEach(el=>{
    if(el.type==='password'&&!el.value) return;
    p.append(el.dataset.k,el.type==='checkbox'?(el.checked?1:0):el.value);
  });
  const r=await fetch('/api/config',{method:'POST',body:p});
  toast(r.ok?'Nastavení uloženo':'Chyba při ukládání');
  setTimeout(loadCfg,300);
}

async function cmd(c){
  toast('Odesláno');
  try{
    const r=await fetch('/api/cmd',{method:'POST',body:new URLSearchParams({c})});
    if(!r.ok) toast('Chyba');
    setTimeout(poll,150);
  }catch(e){
    toast('Chyba spojení');
  }
}

/* ---------- Vlastní čidlo: tabulka vzorků ---------- */
async function loadCal(){
  try{
    const c=await(await fetch('/api/cal',{cache:'no-store'})).json();
    calPts=c.pts||[];
    $('#cal-count').textContent=c.n+' / '+c.max;
    let h='';
    calPts.forEach((p,i)=>{
      h+=`<tr><td>${p[0]}</td><td>${p[1]}</td><td style="white-space:nowrap"><button class="chip-btn" onclick="calEdit(${i})">Upravit</button> <button class="chip-btn" onclick="calDel(${i})">✕</button></td></tr>`;
    });
    $('#cal-rows').innerHTML=h||'<tr><td colspan="3">Zatím žádné vzorky</td></tr>';
    $('#cal-bulk').value=calPts.map(p=>p[0]+';'+p[1]).join('\n');
  }catch(e){}
}

async function calPost(params){
  let j={ok:0,err:'Chyba spojení'};
  try{
    const r=await fetch('/api/cal',{method:'POST',body:new URLSearchParams(params)});
    j=await r.json();
  }catch(e){}
  toast(j.ok?'Uloženo':(j.err||'Chyba'));
  loadCal();
  return j;
}

function calCancelEdit(){
  calEditIdx=-1;
  $('#cal-t').value='';
  $('#cal-r').value='';
  $('#cal-add-btn').textContent='Přidat vzorek';
}

async function calAdd(){
  const t=$('#cal-t').value, r=$('#cal-r').value;
  if(t===''||r===''){ toast('Vyplň teplotu i odpor'); return; }
  const j=await calPost({op:'set',t,r,i:calEditIdx});
  if(j.ok) calCancelEdit();
}

function calEdit(i){
  const p=calPts[i];
  if(!p) return;
  calEditIdx=i;
  $('#cal-t').value=p[0];
  $('#cal-r').value=p[1];
  $('#cal-add-btn').textContent='Uložit změnu';
  $('#cal-t').focus();
}

function calUseLive(){
  if(liveOhm>0) $('#cal-r').value=Math.round(liveOhm);
  else toast('Odpor čidla se nepodařilo změřit');
}

function calDel(i){
  if(!confirm('Smazat vzorek?')) return;
  if(calEditIdx===i) calCancelEdit();
  calPost({op:'del',i});
}

function calBulk(){
  if(!confirm('Nahradit celou tabulku obsahem pole?')) return;
  calCancelEdit();
  calPost({op:'all',data:$('#cal-bulk').value});
}

function calClear(){
  if(!confirm('Smazat všechny vzorky?')) return;
  calCancelEdit();
  calPost({op:'clear'});
}

function fmtRemain(sec){
  if(!sec || sec<=0) return '–';
  const h=Math.floor(sec/3600);
  const m=Math.floor((sec%3600)/60);
  if(h>0) return `${h} h ${m} min`;
  return `${m} min`;
}

function czState(s){
  if(s.stateId===3) return 'CHYBA';
  if(s.stateId===2) return 'PŘIPRAVENO';
  if(s.heating) return 'TOPÍ';
  return 'VYPNUTO';
}

async function poll(){
  try{
    const s=await(await fetch('/api/status',{cache:'no-store'})).json();
    $('#temp-val').textContent=s.tempValid?(s.temp>=100?s.temp.toFixed(0):s.temp.toFixed(1)):'--.-';
    if(Date.now()>lockTargetUntil && s.target!==undefined){
      curTarget=Number(s.target)||curTarget;
      $('#target-val').textContent=curTarget;
    }
    $('#clock').textContent=s.time||'--:--';
    $('#wifi-pill').textContent=s.wifi?'Wi-Fi OK':'Bez Wi-Fi';

    const card=$('#main-card');
    card.className='card '+(s.stateId===3?'st-fault':s.stateId===2?'st-ready':s.heating?'st-heat':'');
    $('#state-txt').textContent=czState(s);

    const isRunning=(s.stateId===1||s.stateId===2);
    $('#remain-txt').textContent=isRunning?`Zbývá: ${fmtRemain(s.remain)}`:'Sauna je vypnutá';

    const isFault=(s.stateId===3);
    $('#err-box').classList.toggle('hidden',!isFault);
    $('#err-box').textContent=isFault?`Chyba: ${s.fault}`:'';
    $('#ack-wrap').classList.toggle('hidden',!isFault);

    const lightBtn=$('#btn-light');
    lightBtn.textContent=s.light?'SVĚTLO: ZAPNUTO':'SVĚTLO: VYPNUTO';
    lightBtn.classList.toggle('is-on',!!s.light);

    $('#last-stop-pill').textContent='Poslední: '+(s.lastStop||'–');
    $('#ip-pill').textContent='IP: '+(s.ip||'–');

    const ohmTxt=s.ohm<0?'∞':`${s.ohm} Ω`;
    liveOhm=s.ohm;
    $('#cal-live').textContent=s.ohm<0?'∞ (rozpojeno)':`${s.ohm} Ω`;
    $('#kv-diag').innerHTML=[
      ['Fáze',(s.p1?'●':'○')+(s.p2?'●':'○')+(s.p3?'●':'○')+` (${s.phases}/3)`],
      ['Auto. spínání',s.autoBan?'ZAKÁZÁNO':'Povoleno'],
      ['Čidlo',['INIT','OK','Odpojeno','Zkrat','Mimo rozsah'][s.sensor]||'–'],
      ['ADC / Odpor',`${s.mv} mV / ${ohmTxt}`],
      ['Signál Wi-Fi',s.wifi?`${s.rssi} dBm`:'Odpojeno'],
      ['MQTT',s.mqtt?'Připojeno':'Odpojeno']
    ].map(([k,v])=>`<div class="kv"><b>${k}</b><span>${v}</span></div>`).join('');
  }catch(e){}
}

buildAdv();loadCfg();poll();setInterval(poll,2000);
</script></body></html>)rawliteral";

// ===== Net – Wi-Fi, NTP, web, MQTT, ArduinoOTA (jádro 0) ======================
static WebServer server(80);
static WiFiClient espClient;
static PubSubClient mqtt(espClient);

static bool s_wifiOn = false, s_up = false, s_started = false, s_routes = false;
static uint32_t s_wifiBeginAt = 0, s_mqttTry = 0, s_mqttPub = 0;
static char s_node[24];

static void noteWebHit() {
  g_lastWebHitMs = millis();
}

static void jsonEsc(String& o, const char* s) {
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') {
      o += '\\';
      o += *s;
    } else if ((uint8_t)*s >= 32) o += *s;
  }
}
static void hm(char* o, uint16_t m) {
  sprintf(o, "%02u:%02u", m / 60, m % 60);
}

static String statusJson() {
  Status s;
  statusRead(s);
  NetInfo ni;
  netRead(ni);
  struct tm tm;
  bool tv = timeNow(&tm);
  char tstr[12] = "--";
  if (tv) snprintf(tstr, sizeof tstr, "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);

  String stopEsc;
  stopEsc.reserve(32);
  jsonEsc(stopEsc, s.lastStop);

  String ipEsc;
  ipEsc.reserve(20);
  jsonEsc(ipEsc, ni.ip);

  char b[820];
  snprintf(b, sizeof b,
           "{\"temp\":%.1f,\"tempValid\":%d,\"sensor\":%u,\"mv\":%.0f,\"ohm\":%.0f,\"state\":\"%s\",\"stateId\":%u,"
           "\"fault\":\"%s\",\"fc\":%u,\"source\":%u,\"p1\":%d,\"p2\":%d,\"p3\":%d,\"phases\":%d,\"light\":%d,"
           "\"heating\":%d,\"autoBan\":%d,\"remain\":%lu,\"target\":%u,\"inhibit\":%d,\"time\":\"%s\",\"timeOk\":%d,"
           "\"wifi\":%d,\"mqtt\":%d,\"ntp\":%d,\"rssi\":%d,\"ip\":\"%s\",\"uptime\":%lu,\"lastStop\":\"%s\"}",
           s.tempValid ? s.temp : 0.0f, s.tempValid, s.sensor, s.mv, isinf(s.ohm) ? -1.0f : s.ohm,
           stateText(s.state), s.state, faultText(s.fault), s.fault, s.source,
           s.phase[0], s.phase[1], s.phase[2], s.phase[0] + s.phase[1] + s.phase[2], s.light,
           (s.state == ST_HEATING || s.state == ST_READY), s.autoStartBan, (unsigned long)s.remainSec,
           s.target, s.inhibit, tstr, tv, ni.wifi, ni.mqtt, ni.ntpSynced, ni.rssi, ipEsc.c_str(),
           (unsigned long)s.uptimeS, stopEsc.c_str());
  return String(b);
}

static String configJson() {
  String o;
  o.reserve(1400);
  char t[12];
  Settings::lock();
  o += "{\"target\":" + String(cfg.targetTemp) + ",\"maxTemp\":" + String(cfg.maxTemp);
  o += ",\"autoStartBan\":" + String(cfg.autoStartBan);
  o += ",\"manualTimeout\":" + String(cfg.manualTimeoutMin) + ",\"timerEnabled\":" + String(cfg.timerEnabled);
  hm(t, cfg.timerOnMin);
  o += ",\"timerOn\":\"";
  o += t;
  o += "\"";
  hm(t, cfg.timerOffMin);
  o += ",\"timerOff\":\"";
  o += t;
  o += "\"";
  o += ",\"blTimeoutMin\":" + String(cfg.blTimeoutMin);
  o += ",\"blWakeTurn\":" + String((cfg.blWakeMask & BL_WAKE_ENC_TURN) ? 1 : 0);
  o += ",\"blWakePress\":" + String((cfg.blWakeMask & BL_WAKE_ENC_PRESS) ? 1 : 0);
  o += ",\"blWakeWeb\":" + String((cfg.blWakeMask & BL_WAKE_WEB) ? 1 : 0);
  o += ",\"blWakeHeat\":" + String((cfg.blWakeMask & BL_WAKE_HEATING) ? 1 : 0);
  o += ",\"blBlinkFault\":" + String((cfg.blBlinkMask & BL_BLINK_FAULT) ? 1 : 0);
  o += ",\"blBlinkReady\":" + String((cfg.blBlinkMask & BL_BLINK_READY) ? 1 : 0);
  o += ",\"blBlinkEnd\":" + String((cfg.blBlinkMask & BL_BLINK_END) ? 1 : 0);
  o += ",\"regMode\":" + String(cfg.regMode) + ",\"hyst\":" + String(cfg.hystX10 / 10.0f, 1);
  o += ",\"stage2\":" + String(cfg.stage2Delta) + ",\"stage3\":" + String(cfg.stage3Delta);
  o += ",\"holdPhases\":" + String(cfg.holdPhases) + ",\"rotate\":" + String(cfg.phaseRotate);
  o += ",\"minOn\":" + String(cfg.minOnSec) + ",\"minOff\":" + String(cfg.minOffSec);
  o += ",\"stageDelay\":" + String(cfg.stageDelaySec) + ",\"readySignal\":" + String(cfg.readySignal);
  o += ",\"sensorType\":" + String(cfg.sensorType);
  o += ",\"refOhm\":" + String(cfg.refOhm, 0) + ",\"ntcR25\":" + String(cfg.ntcR25, 0);
  o += ",\"ntcBeta\":" + String(cfg.ntcBeta, 0) + ",\"calOffset\":" + String(cfg.calOffset, 1);
  o += ",\"calGain\":" + String(cfg.calGain, 3);
  o += ",\"wifiEnabled\":" + String(cfg.wifiEnabled) + ",\"ssid\":\"";
  jsonEsc(o, cfg.ssid);
  o += "\"";
  o += ",\"mqttEnabled\":" + String(cfg.mqttEnabled) + ",\"mqttHost\":\"";
  jsonEsc(o, cfg.mqttHost);
  o += "\"";
  o += ",\"mqttPort\":" + String(cfg.mqttPort) + ",\"mqttUser\":\"";
  jsonEsc(o, cfg.mqttUser);
  o += "\"";
  o += ",\"mqttBase\":\"";
  jsonEsc(o, cfg.mqttBase);
  o += "\",\"haDiscovery\":" + String(cfg.haDiscovery);
  o += "}";
  Settings::unlock();
  return o;
}

// ----- Vlastní čidlo: JSON + import -----------------------------------------
static void fmtNum(char* o, size_t n, float v, uint8_t dec) {
  snprintf(o, n, "%.*f", dec, v);
  if (strchr(o, '.')) {
    char* e = o + strlen(o) - 1;
    while (*e == '0') *e-- = 0;
    if (*e == '.') *e = 0;
  }
}

static String calJson() {
  Status s;
  statusRead(s);
  int n = Cal::count();
  String o;
  o.reserve(80 + (size_t)n * 22);
  o += "{\"n\":" + String(n) + ",\"max\":" + String((int)CUSTOM_MAX_POINTS) + ",\"live\":";
  if (isfinite(s.ohm) && s.ohm > 0) o += String((long)lroundf(s.ohm));
  else o += "-1";
  o += ",\"pts\":[";
  for (int i = 0; i < n; i++) {
    float t, r;
    if (!Cal::get(i, t, r)) break;
    char a[20], b[20];
    fmtNum(a, sizeof a, t, 2);
    fmtNum(b, sizeof b, r, 1);
    if (i) o += ',';
    o += '[';
    o += a;
    o += ',';
    o += b;
    o += ']';
  }
  o += "]}";
  return o;
}

static uint8_t importCal(const String& data) {
  CalPoint* arr = (CalPoint*)malloc(sizeof(CalPoint) * CUSTOM_MAX_POINTS);
  if (!arr) return CAL_BAD;
  int n = 0;
  uint8_t rc = CAL_OK;
  int pos = 0, len = data.length();
  while (pos < len && rc == CAL_OK) {
    int nl = data.indexOf('\n', pos);
    if (nl < 0) nl = len;
    String line = data.substring(pos, nl);
    pos = nl + 1;
    line.trim();
    line.replace(',', '.');  // desetinná čárka -> tečka
    if (!line.length() || line[0] == '#') continue;
    float t, r;
    if (sscanf(line.c_str(), "%f%*[; \t]%f", &t, &r) != 2) {
      rc = CAL_BAD;
      break;
    }
    if (n >= (int)CUSTOM_MAX_POINTS) {
      rc = CAL_FULL;
      break;
    }
    arr[n].temp = t;
    arr[n].ohm = r;
    n++;
  }
  if (rc == CAL_OK) rc = Cal::setAll(arr, n);
  free(arr);
  return rc;
}

static const char* calErrText(uint8_t rc) {
  switch (rc) {
    case CAL_FULL: return "Tabulka je plná";
    case CAL_NONMONO: return "Odpor musí s teplotou stále růst nebo stále klesat";
    default: return "Neplatná hodnota";
  }
}

static bool argI(const char* n, long& v) {
  if (!server.hasArg(n)) return false;
  v = server.arg(n).toInt();
  return true;
}
static bool argF(const char* n, float& v) {
  if (!server.hasArg(n)) return false;
  v = server.arg(n).toFloat();
  return true;
}
static bool argS(const char* n, char* d, size_t sz, bool skipEmpty) {
  if (!server.hasArg(n)) return false;
  String a = server.arg(n);
  if (skipEmpty && !a.length()) return false;
  strlcpy(d, a.c_str(), sz);
  return true;
}
static bool argS(const char* n, char* d, size_t sz) {
  return argS(n, d, sz, false);
}
static bool argHM(const char* n, uint16_t& out) {
  if (!server.hasArg(n)) return false;
  int h = 0, m = 0;
  if (sscanf(server.arg(n).c_str(), "%d:%d", &h, &m) != 2) return false;
  out = constrain(h, 0, 23) * 60 + constrain(m, 0, 59);
  return true;
}

static void applyFlag(uint8_t& mask, const char* name, uint8_t bit) {
  long v;
  if (argI(name, v)) {
    if (v) mask |= bit;
    else mask &= (uint8_t)~bit;
  }
}

static void applyConfig() {
  long v;
  float f;
  Settings::lock();
  if (argI("target", v)) cfg.targetTemp = constrain(v, 0, 255);
  if (argI("maxTemp", v)) cfg.maxTemp = constrain(v, 0, 255);
  if (argI("autoStartBan", v)) cfg.autoStartBan = v;
  if (argI("manualTimeout", v)) cfg.manualTimeoutMin = constrain(v, 0, 65535);
  if (argI("timerEnabled", v)) cfg.timerEnabled = v;
  argHM("timerOn", cfg.timerOnMin);
  argHM("timerOff", cfg.timerOffMin);
  if (argI("blTimeoutMin", v)) cfg.blTimeoutMin = constrain(v, 0, 65535);
  applyFlag(cfg.blWakeMask, "blWakeTurn", BL_WAKE_ENC_TURN);
  applyFlag(cfg.blWakeMask, "blWakePress", BL_WAKE_ENC_PRESS);
  applyFlag(cfg.blWakeMask, "blWakeWeb", BL_WAKE_WEB);
  applyFlag(cfg.blWakeMask, "blWakeHeat", BL_WAKE_HEATING);
  applyFlag(cfg.blBlinkMask, "blBlinkFault", BL_BLINK_FAULT);
  applyFlag(cfg.blBlinkMask, "blBlinkReady", BL_BLINK_READY);
  applyFlag(cfg.blBlinkMask, "blBlinkEnd", BL_BLINK_END);
  if (argI("regMode", v)) cfg.regMode = constrain(v, 0, 255);
  if (argF("hyst", f)) cfg.hystX10 = (uint8_t)constrain((int)lroundf(f * 10), 5, 100);
  if (argI("stage2", v)) cfg.stage2Delta = constrain(v, 0, 255);
  if (argI("stage3", v)) cfg.stage3Delta = constrain(v, 0, 255);
  if (argI("holdPhases", v)) cfg.holdPhases = constrain(v, 0, 255);
  if (argI("rotate", v)) cfg.phaseRotate = v;
  if (argI("minOn", v)) cfg.minOnSec = constrain(v, 0, 65535);
  if (argI("minOff", v)) cfg.minOffSec = constrain(v, 0, 65535);
  if (argI("stageDelay", v)) cfg.stageDelaySec = constrain(v, 0, 255);
  if (argI("readySignal", v)) cfg.readySignal = v;
  if (argI("sensorType", v)) cfg.sensorType = constrain(v, 0, 255);
  if (argF("refOhm", f)) cfg.refOhm = f;
  if (argF("ntcR25", f)) cfg.ntcR25 = f;
  if (argF("ntcBeta", f)) cfg.ntcBeta = f;
  if (argF("calOffset", f)) cfg.calOffset = f;
  if (argF("calGain", f)) cfg.calGain = f;
  if (argI("wifiEnabled", v)) cfg.wifiEnabled = v;
  bool wifiCh = argS("ssid", cfg.ssid, sizeof cfg.ssid);
  wifiCh |= argS("wifiPass", cfg.wifiPass, sizeof cfg.wifiPass, true);
  if (argI("mqttEnabled", v)) cfg.mqttEnabled = v;
  argS("mqttHost", cfg.mqttHost, sizeof cfg.mqttHost);
  if (argI("mqttPort", v)) cfg.mqttPort = constrain(v, 0, 65535);
  argS("mqttUser", cfg.mqttUser, sizeof cfg.mqttUser);
  argS("mqttPass", cfg.mqttPass, sizeof cfg.mqttPass, true);
  argS("mqttBase", cfg.mqttBase, sizeof cfg.mqttBase);
  if (argI("haDiscovery", v)) cfg.haDiscovery = v;
  argS("otaPass", cfg.otaPass, sizeof cfg.otaPass, true);
  Settings::unlock();
  Settings::sanitize();
  Settings::markDirty();
  if (wifiCh) g_wifiChanged = true;
}

static void setupRoutes() {
  server.on("/", HTTP_GET, []() {
    noteWebHit();
    server.send(200, "text/html", WEB_PAGE);
  });
  server.on("/api/status", HTTP_GET, []() {
    noteWebHit();
    server.send(200, "application/json", statusJson());
  });
  server.on("/api/config", HTTP_GET, []() {
    noteWebHit();
    server.send(200, "application/json", configJson());
  });
  server.on("/api/config", HTTP_POST, []() {
    noteWebHit();
    applyConfig();
    server.send(200, "application/json", "{\"ok\":1}");
  });
  server.on("/api/cal", HTTP_GET, []() {
    noteWebHit();
    server.send(200, "application/json", calJson());
  });
  server.on("/api/cal", HTTP_POST, []() {
    noteWebHit();
    String op = server.arg("op");
    uint8_t rc = CAL_OK;
    if (op == "set") {
      int i = server.hasArg("i") ? server.arg("i").toInt() : -1;
      rc = Cal::set(i, server.arg("t").toFloat(), server.arg("r").toFloat());
    } else if (op == "del") {
      rc = Cal::remove(server.arg("i").toInt()) ? CAL_OK : CAL_BAD;
    } else if (op == "clear") {
      Cal::clear();
    } else if (op == "all") {
      rc = importCal(server.arg("data"));
    } else {
      rc = CAL_BAD;
    }
    if (rc == CAL_OK) {
      server.send(200, "application/json", "{\"ok\":1}");
    } else {
      String o = "{\"ok\":0,\"err\":\"";
      o += calErrText(rc);
      o += "\"}";
      server.send(400, "application/json", o);
    }
  });
  server.on("/api/cmd", HTTP_POST, []() {
    noteWebHit();
    String c = server.arg("c");
    bool ok = true;
    if (c == "start") cmdSend(CMD_START);
    else if (c == "stop") cmdSend(CMD_STOP);
    else if (c == "light") cmdSend(CMD_LIGHT_TOGGLE);
    else if (c == "ack") cmdSend(CMD_ACK_FAULT);
    else if (c == "ntp") g_forceNtp = true;
    else if (c == "backup") ok = Settings::backup();
    else if (c == "restore") ok = Settings::restore();
    else if (c == "reset") Settings::reset();
    else if (c == "reboot") {
      server.send(200, "application/json", "{\"ok\":1}");
      delay(300);
      ESP.restart();
      return;
    } else ok = false;
    server.send(ok ? 200 : 400, "application/json", ok ? "{\"ok\":1}" : "{\"ok\":0}");
  });
  server.onNotFound([]() {
    server.send(404, "text/plain", "404");
  });
}

static void ntpCb(struct timeval*) {
  netSetNtp(true);
}
static void startNtp() {
  sntp_set_time_sync_notification_cb(ntpCb);
  configTzTime(TZ_PRAGUE, "pool.ntp.org", "time.google.com", "tik.cesnet.cz");
}

static void startServices() {
  if (s_started) {
    server.close();
    ArduinoOTA.end();
    MDNS.end();
  }
  startNtp();
  MDNS.begin("sauna");
  if (!s_routes) {
    setupRoutes();
    s_routes = true;
  }
  server.begin();
  ArduinoOTA.setHostname("sauna");
  Settings::lock();
  ArduinoOTA.setPassword(cfg.otaPass);
  Settings::unlock();
  ArduinoOTA.onStart([]() { g_otaActive = true; });
  ArduinoOTA.onEnd([]() { g_otaActive = false; });
  ArduinoOTA.onError([](ota_error_t) { g_otaActive = false; });
  ArduinoOTA.begin();
  s_started = true;
}

static void wifiManage() {
  uint32_t now = millis();
  char ssid[33];
  char pass[65];
  bool wifiEn;

  Settings::lock();
  wifiEn = cfg.wifiEnabled;
  strlcpy(ssid, cfg.ssid, sizeof(ssid));
  strlcpy(pass, cfg.wifiPass, sizeof(pass));
  Settings::unlock();

  bool want = wifiEn && ssid[0];
  if (!want) {
    if (s_wifiOn) {
      WiFi.disconnect(true);
      WiFi.mode(WIFI_OFF);
      s_wifiOn = false;
    }
    s_up = false;
    netSetWifi(false, 0, "-");
    netSetNtp(false);
    return;
  }
  if (!s_wifiOn || g_wifiChanged) {
    g_wifiChanged = false;
    WiFi.mode(WIFI_STA);
    WiFi.setHostname("sauna");
    WiFi.setAutoReconnect(true);
    WiFi.persistent(false);
    WiFi.begin(ssid, pass);
    s_wifiOn = true;
    s_wifiBeginAt = now;
  }
  bool up = WiFi.status() == WL_CONNECTED;
  if (up) {
    char ipBuf[16];
    strlcpy(ipBuf, WiFi.localIP().toString().c_str(), sizeof(ipBuf));
    netSetWifi(true, WiFi.RSSI(), ipBuf);
    if (!s_up) startServices();
  } else {
    netSetWifi(false, 0, "-");
  }
  s_up = up;

  if (!up && now - s_wifiBeginAt > 30000) {
    WiFi.disconnect();
    WiFi.begin(ssid, pass);
    s_wifiBeginAt = now;
  }
  if (up && g_forceNtp) {
    g_forceNtp = false;
    netSetNtp(false);
    startNtp();
  }
}

static String base() {
  Settings::lock();
  String b = String(cfg.mqttBase);
  Settings::unlock();
  return b;
}

static void mqttCallback(char* topic, byte* payload, unsigned int len) {
  char msg[24];
  size_t n = len < sizeof(msg) - 1 ? len : sizeof(msg) - 1;
  memcpy(msg, payload, n);
  msg[n] = 0;
  String pre = base() + "/cmd/";
  if (strncmp(topic, pre.c_str(), pre.length()) != 0) return;
  const char* c = topic + pre.length();
  bool on = !strcasecmp(msg, "ON") || !strcmp(msg, "1");
  if (!strcmp(c, "heat")) {
    if (on && cfg.autoStartBan) return;
    cmdSend(on ? CMD_START : CMD_STOP);
  } else if (!strcmp(c, "light")) cmdSend(on ? CMD_LIGHT_ON : CMD_LIGHT_OFF);
  else if (!strcmp(c, "ack")) cmdSend(CMD_ACK_FAULT);
  else if (!strcmp(c, "target")) {
    Settings::lock();
    cfg.targetTemp = constrain(atoi(msg), TARGET_MIN_C, SOFT_MAX_TEMP_LIMIT);
    Settings::unlock();
    Settings::sanitize();
    Settings::markDirty();
  }
}

static void haConfig(const char* comp, const char* id, const char* name, const String& extra) {
  String b = base();
  String t = String("homeassistant/") + comp + "/" + s_node + "_" + id + "/config";
  String p = "{\"name\":\"" + String(name) + "\",\"uniq_id\":\"" + s_node + "_" + id + "\",\"avty_t\":\"" + b + "/availability\",\"dev\":{\"ids\":[\"" + s_node + "\"],\"name\":\"Sauna\",\"mf\":\"DIY\",\"mdl\":\"ESP32-S3\"}," + extra + "}";
  mqtt.publish(t.c_str(), p.c_str(), true);
}

static void publishDiscovery() {
  String b = base(), st = "\"stat_t\":\"" + b + "/state\"", cmd = "\"cmd_t\":\"" + b + "/cmd/";
  haConfig("sensor", "temp", "Teplota", st + ",\"val_tpl\":\"{{ value_json.temp }}\",\"unit_of_meas\":\"°C\",\"dev_cla\":\"temperature\"");
  haConfig("sensor", "state", "Stav", st + ",\"val_tpl\":\"{{ value_json.state }}\"");
  haConfig("sensor", "phases", "Aktivní fáze", st + ",\"val_tpl\":\"{{ value_json.phases }}\"");
  haConfig("binary_sensor", "fault", "Chyba", st + ",\"val_tpl\":\"{{ 'ON' if value_json.fc > 0 else 'OFF' }}\",\"dev_cla\":\"problem\"");
  haConfig("switch", "heat", "Topení", st + ",\"val_tpl\":\"{{ 'ON' if value_json.heating == 1 else 'OFF' }}\"," + cmd + "heat\"");
  haConfig("switch", "light", "Světlo", st + ",\"val_tpl\":\"{{ 'ON' if value_json.light == 1 else 'OFF' }}\"," + cmd + "light\"");
  haConfig("number", "target", "Cílová teplota", st + ",\"val_tpl\":\"{{ value_json.target }}\"," + cmd + "target\",\"min\":40,\"max\":110,\"step\":1,\"unit_of_meas\":\"°C\"");
  haConfig("button", "ack", "Potvrdit chybu", cmd + "ack\",\"payload_press\":\"1\"");
}

static void mqttManage() {
  uint32_t now = millis();
  bool want = cfg.mqttEnabled && cfg.mqttHost[0] && s_up;
  if (!want) {
    if (mqtt.connected()) mqtt.disconnect();
    netSetMqtt(false);
    return;
  }
  if (!mqtt.connected()) {
    netSetMqtt(false);
    if (now - s_mqttTry < 10000 && s_mqttTry) return;
    s_mqttTry = now;
    mqtt.setServer(cfg.mqttHost, cfg.mqttPort);
    mqtt.setSocketTimeout(2);
    mqtt.setBufferSize(1280);
    mqtt.setCallback(mqttCallback);
    String av = base() + "/availability";
    bool ok = cfg.mqttUser[0]
                ? mqtt.connect(s_node, cfg.mqttUser, cfg.mqttPass, av.c_str(), 0, true, "offline")
                : mqtt.connect(s_node, nullptr, nullptr, av.c_str(), 0, true, "offline");
    if (!ok) return;
    mqtt.publish(av.c_str(), "online", true);
    mqtt.subscribe((base() + "/cmd/#").c_str());
    if (cfg.haDiscovery) publishDiscovery();
    s_mqttPub = 0;
  }
  netSetMqtt(true);
  mqtt.loop();
  if (now - s_mqttPub > 5000 || !s_mqttPub) {
    s_mqttPub = now;
    mqtt.publish((base() + "/state").c_str(), statusJson().c_str());
  }
}

static void netTask(void*) {
  for (;;) {
    wifiManage();
    if (s_up) {
      server.handleClient();
      ArduinoOTA.handle();
    }
    mqttManage();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void Net::begin() {
  uint64_t mac = ESP.getEfuseMac();
  snprintf(s_node, sizeof s_node, "sauna_%06lX", (unsigned long)(mac & 0xFFFFFF));
  xTaskCreatePinnedToCore(netTask, "net", 12288, nullptr, 1, nullptr, 0);
}

// =============================================================================
//  SETUP / LOOP
// =============================================================================
static void startWatchdog() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wc = { .timeout_ms = WDT_TIMEOUT_S * 1000, .idle_core_mask = 0, .trigger_panic = true };
  if (esp_task_wdt_reconfigure(&wc) != ESP_OK) esp_task_wdt_init(&wc);
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);
}

void setup() {
  relays.begin();
  Serial.begin(115200);
  sharedBegin();
  Settings::begin();
  setenv("TZ", TZ_PRAGUE, 1);
  tzset();

  lcd.begin(LCD_I2C_ADDR, PIN_I2C_SDA, PIN_I2C_SCL);
  sensor.begin();
  encoder.begin();
  controller.begin(&sensor, &relays);
  ui.begin();
  startWatchdog();
  Net::begin();
}

void loop() {
  esp_task_wdt_reset();
  controller.update();
  ui.update();
  Settings::loop();
  delay(2);
}