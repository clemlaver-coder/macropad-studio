/* ============================================================================
   MacroPad — 9 touches + encodeur rotatif + OLED SSD1306 128x32 (Version legere)
   ============================================================================ */

#include <HID-Project.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>
#include <EEPROM.h>
#include <string.h>
#include <stddef.h>

static const uint8_t KEY_COUNT = 9;
static const uint8_t KEY_PINS[KEY_COUNT] = {4, 5, 6, 7, 8, 9, 10, 14, 16};

#define ENC_A_PIN   A1
#define ENC_B_PIN   A0
#define ENC_SW_PIN  A2

#define ENC_DIRECTION 1
#define ENC_STEPS_PER_DETENT 4

#define FW_VERSION      "1.2"
#define PROTO_VERSION   1
#define CONFIG_VERSION  1
#define CONFIG_MAGIC    0x4D50  // "MP"

#define SLOT_COUNT      12
#define SLOT_ENC_CCW    9
#define SLOT_ENC_CW     10
#define SLOT_ENC_CLICK  11

#define LABEL_LEN       17
#define MAX_STEPS       16

#define DEBOUNCE_MS     6
#define MSG_DURATION_MS 1500
#define VOLUME_STEP     4

// ------------------------------------------------------------------- LED
// LED 1 = LED TX de la carte, LED 2 = LED RX. Pour piloter deux LED
// externes, remplacer -1 par le numero de broche (ex. 13).
#define LED1_PIN        -1
#define LED2_PIN        -1
#define LED_FLASH_MS    120
#define LED_BLINK_MS    2000
#define LED_BLINK_ON    90

enum LedMode : uint8_t {
  LED_OFF    = 0,
  LED_ON     = 1,
  LED_FLASH  = 2,
  LED_STATUS = 3,
  LED_ALT    = 4,
  LED_BLINK  = 5
};
#define LED_MODE_MAX 5

// Reglages ajoutes apres coup : stockes a part pour ne pas invalider les
// profils deja en EEPROM (le CRC de Config reste inchange).
#define EXTRA_ADDR   768
#define EXTRA_MAGIC  0x4C

enum ActionType : uint8_t {
  ACT_NONE     = 0,
  ACT_KEY      = 1,
  ACT_MEDIA    = 2,
  ACT_WHEEL    = 3,
  ACT_ZOOM     = 4,
  ACT_SEQUENCE = 5
};

#define MOD_CTRL   0x01
#define MOD_SHIFT  0x02
#define MOD_ALT    0x04
#define MOD_GUI    0x08
#define MOD_ALTGR  0x10

struct Action {
  uint8_t  type;
  uint8_t  mod;
  uint8_t  key;
  uint16_t consumer;
  uint8_t  len;
  uint8_t  seq[MAX_STEPS * 2];
};

struct Config {
  uint16_t magic;
  uint8_t  version;
  uint8_t  layout;
  uint8_t  brightness;
  uint16_t sleepSec;
  Action   actions[SLOT_COUNT];
  char     labels[SLOT_COUNT][LABEL_LEN];
  uint8_t  crc;
};

static Config cfg;

#define OLED_WIDTH   128
#define OLED_HEIGHT  32
#define OLED_ADDR    0x3C

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);

static char     message[LABEL_LEN];
static bool     calMode       = false;
static bool     msgActive     = false;
static bool     msgHasVolume  = false;
static uint32_t msgStart      = 0;
static bool     displayDirty  = true;
static bool     displayAsleep = false;
static uint32_t lastActivity  = 0;
static uint8_t  volumeLevel   = 50;
static uint8_t  ledMode       = LED_OFF;
static char     sleepText[LABEL_LEN];
static bool     ledAlt        = false;

static bool     keyRaw[KEY_COUNT];
static bool     keyStable[KEY_COUNT];
static uint32_t keyChangeAt[KEY_COUNT];

static uint8_t  encPrev  = 0;
static int8_t   encAccum = 0;

static bool     swRaw      = false;
static bool     swStable   = false;
static uint32_t swChangeAt = 0;

static void wakeScreen();
static void showMessage(const char *text, bool withVolume);

static uint8_t crc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0x00;
  while (len--) {
    crc ^= *data++;
    for (uint8_t i = 0; i < 8; i++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

static void copyLabel(char *dst, const char *src) {
  uint8_t j = 0;
  for (const char *p = src; *p && j < LABEL_LEN - 1; p++) {
    if (*p >= 0x20 && *p <= 0x7E && *p != '|') dst[j++] = *p;
  }
  while (j > 0 && dst[j - 1] == ' ') j--;
  dst[j] = '\0';
}

static void setSleepText(const char *src) {
  copyLabel(sleepText, src);
  // Fin de tableau remise a zero : l'EEPROM reste deterministe.
  for (uint8_t i = (uint8_t)strlen(sleepText); i < LABEL_LEN; i++) sleepText[i] = '\0';
}

static void saveExtras() {
  EEPROM.write(EXTRA_ADDR, EXTRA_MAGIC);
  EEPROM.write(EXTRA_ADDR + 1, ledMode);
  for (uint8_t i = 0; i < LABEL_LEN; i++)
    EEPROM.write(EXTRA_ADDR + 2 + i, (uint8_t)sleepText[i]);
  uint8_t crc = (uint8_t)(crc8((const uint8_t *)sleepText, LABEL_LEN) ^ ledMode ^ EXTRA_MAGIC);
  EEPROM.write(EXTRA_ADDR + 2 + LABEL_LEN, crc);
}

static void loadExtras() {
  ledMode = LED_OFF;
  setSleepText("");

  uint8_t magic = EEPROM.read(EXTRA_ADDR);
  uint8_t mode  = EEPROM.read(EXTRA_ADDR + 1);
  char    buf[LABEL_LEN];
  for (uint8_t i = 0; i < LABEL_LEN; i++) buf[i] = (char)EEPROM.read(EXTRA_ADDR + 2 + i);
  uint8_t crc = EEPROM.read(EXTRA_ADDR + 2 + LABEL_LEN);
  buf[LABEL_LEN - 1] = '\0';

  if (magic != EXTRA_MAGIC || mode > LED_MODE_MAX) return;
  if (crc != (uint8_t)(crc8((const uint8_t *)buf, LABEL_LEN) ^ mode ^ EXTRA_MAGIC)) return;

  ledMode = mode;
  setSleepText(buf);
}

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static int hexByte(const char *p) {
  int hi = hexVal(p[0]);
  int lo = hexVal(p[1]);
  if (hi < 0 || lo < 0) return -1;
  return (hi << 4) | lo;
}

static void printHex2(uint8_t v) {
  static const char digits[] = "0123456789abcdef";
  Serial.write(digits[(v >> 4) & 0x0F]);
  Serial.write(digits[v & 0x0F]);
}

static void sendOk(const __FlashStringHelper *what) {
  Serial.print(F("OK|"));
  Serial.println(what);
}

static void sendErr(const __FlashStringHelper *what) {
  Serial.print(F("ERR|"));
  Serial.println(what);
}

static void loadDefaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic      = CONFIG_MAGIC;
  cfg.version    = CONFIG_VERSION;
  cfg.layout     = 1;
  cfg.brightness = 200;
  cfg.sleepSec   = 60;

  for (uint8_t i = 0; i < KEY_COUNT; i++) {
    cfg.actions[i].type = ACT_KEY;
    cfg.actions[i].key  = (uint8_t)(0x68 + i); // F13..F21
    cfg.labels[i][0] = 'F';
    uint8_t num = 13 + i;
    if (num >= 20) {
      cfg.labels[i][1] = '2';
      cfg.labels[i][2] = (char)('0' + (num - 20));
      cfg.labels[i][3] = '\0';
    } else {
      cfg.labels[i][1] = '1';
      cfg.labels[i][2] = (char)('0' + (num - 10));
      cfg.labels[i][3] = '\0';
    }
  }

  cfg.actions[SLOT_ENC_CCW].type     = ACT_MEDIA;
  cfg.actions[SLOT_ENC_CCW].consumer = 0x00EA;
  copyLabel(cfg.labels[SLOT_ENC_CCW], "Volume -");

  cfg.actions[SLOT_ENC_CW].type     = ACT_MEDIA;
  cfg.actions[SLOT_ENC_CW].consumer = 0x00E9;
  copyLabel(cfg.labels[SLOT_ENC_CW], "Volume +");

  cfg.actions[SLOT_ENC_CLICK].type = ACT_KEY;
  cfg.actions[SLOT_ENC_CLICK].mod  = MOD_GUI;
  cfg.actions[SLOT_ENC_CLICK].key  = 0x0F; // L
  copyLabel(cfg.labels[SLOT_ENC_CLICK], "Verrouiller");

  setSleepText("");
  ledMode = LED_OFF;

  cfg.crc = 0;
}

static void saveConfig() {
  cfg.magic   = CONFIG_MAGIC;
  cfg.version = CONFIG_VERSION;
  cfg.crc     = crc8((const uint8_t *)&cfg, sizeof(Config) - 1);
  EEPROM.put(0, cfg);
  saveExtras();
}

static void loadConfig() {
  EEPROM.get(0, cfg);
  bool valid = (cfg.magic == CONFIG_MAGIC) &&
               (cfg.version == CONFIG_VERSION) &&
               (cfg.crc == crc8((const uint8_t *)&cfg, sizeof(Config) - 1));
  if (!valid) {
    loadDefaults();
  }
  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    cfg.labels[i][LABEL_LEN - 1] = '\0';
  }
}

static void pressChord(uint8_t mods, uint8_t key) {
  if (mods & MOD_CTRL)  BootKeyboard.press(KEY_LEFT_CTRL);
  if (mods & MOD_SHIFT) BootKeyboard.press(KEY_LEFT_SHIFT);
  if (mods & MOD_ALT)   BootKeyboard.press(KEY_LEFT_ALT);
  if (mods & MOD_GUI)   BootKeyboard.press(KEY_LEFT_GUI);
  if (mods & MOD_ALTGR) BootKeyboard.press(KEY_RIGHT_ALT);

  if (key) {
    BootKeyboard.press((KeyboardKeycode)key);
    delay(6);
  }
  delay(6);
  BootKeyboard.releaseAll();
  delay(4);
}

static void updateVolumeEstimate(uint16_t usage) {
  if (usage == 0x00E9)      volumeLevel = (uint8_t)constrain((int)volumeLevel + VOLUME_STEP, 0, 100);
  else if (usage == 0x00EA) volumeLevel = (uint8_t)constrain((int)volumeLevel - VOLUME_STEP, 0, 100);
}

static void executeAction(uint8_t slot) {
  if (slot >= SLOT_COUNT) return;

  ledAlt = !ledAlt;

  // Mode etalonnage : on signale le slot sans envoyer la moindre frappe a Windows.
  if (calMode) {
    wakeScreen();
    showMessage(cfg.labels[slot][0] ? cfg.labels[slot] : "-", false);
    Serial.print(F("EVT|"));
    Serial.println(slot);
    return;
  }

  const Action &a = cfg.actions[slot];
  bool volumeAction = (a.type == ACT_MEDIA) &&
                      (a.consumer == 0x00E9 || a.consumer == 0x00EA || a.consumer == 0x00E2);

  wakeScreen();
  if (volumeAction) updateVolumeEstimate(a.consumer);
  showMessage(cfg.labels[slot], volumeAction);

  // Toujours signaler l'appui : l'application peut ainsi allumer la touche
  // virtuelle et lancer un programme, meme sans action HID associee.
  Serial.print(F("EVT|"));
  Serial.println(slot);

  switch (a.type) {
    case ACT_KEY:
      pressChord(a.mod, a.key);
      break;

    case ACT_MEDIA:
      Consumer.write((ConsumerKeycode)a.consumer);
      break;

    case ACT_WHEEL:
      Mouse.move(0, 0, (int8_t)a.key);
      break;

    case ACT_ZOOM:
      BootKeyboard.press(KEY_LEFT_CTRL);
      delay(8);
      Mouse.move(0, 0, (int8_t)a.key);
      delay(8);
      BootKeyboard.releaseAll();
      break;

    case ACT_SEQUENCE:
      for (uint8_t i = 0; i < a.len && i < MAX_STEPS; i++) {
        pressChord(a.seq[i * 2], a.seq[i * 2 + 1]);
      }
      break;

    default:
      break;
  }
}

static void oledCommand(uint8_t cmd) {
  Wire.beginTransmission(OLED_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.write(cmd);
  Wire.endTransmission();
}

static void setContrast(uint8_t value) {
  Wire.beginTransmission(OLED_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.write((uint8_t)SSD1306_SETCONTRAST);
  Wire.write(value);
  Wire.endTransmission();
}

static void applyDisplaySettings() {
  setContrast(cfg.brightness);
}

static void wakeScreen() {
  lastActivity = millis();
  if (displayAsleep) {
    displayAsleep = false;
    oledCommand(SSD1306_DISPLAYON);
    applyDisplaySettings();
    displayDirty = true;
  }
}

static void setLeds(bool on1, bool on2) {
#if LED1_PIN >= 0
  digitalWrite(LED1_PIN, on1 ? HIGH : LOW);
#elif defined(TXLED1)
  if (on1) { TXLED1; } else { TXLED0; }
#else
  (void)on1;
#endif

#if LED2_PIN >= 0
  digitalWrite(LED2_PIN, on2 ? HIGH : LOW);
#elif defined(RXLED1)
  if (on2) { RXLED1; } else { RXLED0; }
#else
  (void)on2;
#endif
}

static void updateLeds() {
  bool on1 = false, on2 = false;
  uint32_t now = millis();

  switch (ledMode) {
    case LED_ON:
      on1 = on2 = true;
      break;

    case LED_FLASH:
      on1 = on2 = (uint32_t)(now - lastActivity) < LED_FLASH_MS;
      break;

    case LED_STATUS:
      on1 = on2 = !displayAsleep;
      break;

    case LED_BLINK:
      if (!displayAsleep) on1 = on2 = true;
      else on1 = on2 = (now % LED_BLINK_MS) < LED_BLINK_ON;
      break;

    case LED_ALT:
      if ((uint32_t)(now - lastActivity) < LED_FLASH_MS) {
        on1 = ledAlt;
        on2 = !ledAlt;
      }
      break;

    default:
      break;
  }

  setLeds(on1, on2);
}

static void showMessage(const char *text, bool withVolume) {
  copyLabel(message, text && *text ? text : "-");
  msgActive    = true;
  msgHasVolume = withVolume;
  msgStart     = millis();
  displayDirty = true;
  wakeScreen();
}

static void drawScreen() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);
  display.setFont(nullptr);

  if (displayAsleep) {
    // Texte de veille : ecran allume, contraste deja reduit.
    display.setTextSize(1);
    uint8_t len = (uint8_t)strlen(sleepText);
    int16_t x = (OLED_WIDTH - (int16_t)(len * 6)) / 2;
    if (x < 0) x = 0;
    display.setCursor(x, 12);
    display.println(sleepText);
  } else if (!msgActive) {
    display.setTextSize(2);
    display.setCursor(10, 4);
    display.println(F("MACROPAD"));
    display.setTextSize(1);
    display.setCursor(18, 23);
    display.print(F("9 keys  v"));
    display.println(F(FW_VERSION));
  } else if (msgHasVolume) {
    display.setTextSize(1);
    display.setCursor(0, 2);
    display.print(message);
    display.setCursor(98, 2);
    display.print(volumeLevel);
    display.print('%');

    display.drawRect(0, 15, OLED_WIDTH, 14, SSD1306_WHITE);
    uint8_t fill = (uint8_t)((uint16_t)volumeLevel * 120UL / 100UL);
    if (fill > 0) display.fillRect(4, 18, fill, 8, SSD1306_WHITE);
  } else {
    uint8_t len = strlen(message);
    uint8_t size = (len <= 8) ? 2 : 1;
    display.setTextSize(size);
    int16_t x = (OLED_WIDTH - (int16_t)(len * 6 * size)) / 2;
    int16_t y = (size == 2) ? 8 : 12;
    if (x < 0) x = 0;
    display.setCursor(x, y);
    display.println(message);
  }

  display.display();
}

static void updateDisplay() {
  uint32_t now = millis();

  if (msgActive && (now - msgStart) >= MSG_DURATION_MS) {
    msgActive    = false;
    displayDirty = true;
  }

  if (cfg.sleepSec > 0 && !displayAsleep &&
      (uint32_t)(now - lastActivity) > (uint32_t)cfg.sleepSec * 1000UL) {
    displayAsleep = true;
    msgActive     = false;

    if (sleepText[0]) {
      // Texte de veille : l'ecran reste allume mais tres attenue.
      oledCommand(SSD1306_DISPLAYON);
      setContrast((uint8_t)(cfg.brightness / 4 + 1));
      displayDirty = true;
    } else {
      // Champ vide : ecran completement eteint.
      oledCommand(SSD1306_DISPLAYOFF);
      display.clearDisplay();
      display.display();
    }
  }

  if (displayDirty) {
    drawScreen();
    displayDirty = false;
  }
}

static void scanKeys() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < KEY_COUNT; i++) {
    bool raw = (digitalRead(KEY_PINS[i]) == LOW);
    if (raw != keyRaw[i]) {
      keyRaw[i]      = raw;
      keyChangeAt[i] = now;
    } else if (raw != keyStable[i] && (now - keyChangeAt[i]) >= DEBOUNCE_MS) {
      keyStable[i] = raw;
      if (raw) executeAction(i);
    }
  }
}

static void scanEncoder() {
  static const int8_t QUAD[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

  uint8_t state = (uint8_t)((digitalRead(ENC_A_PIN) ? 1 : 0) << 1) |
                  (uint8_t)(digitalRead(ENC_B_PIN) ? 1 : 0);
  if (state == encPrev) return;

  int8_t delta = QUAD[(encPrev << 2) | state];
  encPrev = state;
  if (delta == 0) return;

  encAccum += (int8_t)(delta * ENC_DIRECTION);

  if (encAccum >= ENC_STEPS_PER_DETENT) {
    encAccum = 0;
    executeAction(SLOT_ENC_CW);
  } else if (encAccum <= -ENC_STEPS_PER_DETENT) {
    encAccum = 0;
    executeAction(SLOT_ENC_CCW);
  }
}

static void scanEncoderButton() {
  uint32_t now = millis();
  bool raw = (digitalRead(ENC_SW_PIN) == LOW);

  if (raw != swRaw) {
    swRaw      = raw;
    swChangeAt = now;
  } else if (raw != swStable && (now - swChangeAt) >= DEBOUNCE_MS) {
    swStable = raw;
    if (raw) executeAction(SLOT_ENC_CLICK);
  }
}

static uint8_t splitFields(char *s, char **out, uint8_t maxFields) {
  uint8_t count = 1;
  out[0] = s;
  while (*s) {
    if (*s == '|' && count < maxFields) {
      *s = '\0';
      out[count++] = s + 1;
    }
    s++;
  }
  return count;
}

static void dumpConfig() {
  Serial.print(F("CFG|"));
  Serial.print(cfg.layout);
  Serial.print('|');
  Serial.print(cfg.brightness);
  Serial.print('|');
  Serial.print(cfg.sleepSec);
  Serial.print('|');
  Serial.print(ledMode);
  Serial.print('|');
  Serial.println(sleepText);

  for (uint8_t i = 0; i < SLOT_COUNT; i++) {
    const Action &a = cfg.actions[i];
    Serial.print(F("A|"));
    Serial.print(i);
    Serial.print('|');
    Serial.print(a.type);
    Serial.print('|');
    Serial.print(a.mod);
    Serial.print('|');
    Serial.print(a.key);
    Serial.print('|');
    Serial.print(a.consumer);
    Serial.print('|');
    for (uint8_t s = 0; s < a.len && s < MAX_STEPS; s++) {
      printHex2(a.seq[s * 2]);
      printHex2(a.seq[s * 2 + 1]);
    }
    Serial.print('|');
    Serial.println(cfg.labels[i]);
  }

  Serial.println(F("END"));
}

static void handleSet(char **f, uint8_t n) {
  if (n < 8) { sendErr(F("FIELDS")); return; }

  long slot = atol(f[1]);
  if (slot < 0 || slot >= SLOT_COUNT) { sendErr(F("SLOT")); return; }

  Action a;
  memset(&a, 0, sizeof(a));
  a.type     = (uint8_t)constrain(atol(f[2]), 0L, 255L);
  a.mod      = (uint8_t)constrain(atol(f[3]), 0L, 255L);
  a.key      = (uint8_t)constrain(atol(f[4]), 0L, 255L);
  a.consumer = (uint16_t)constrain(atol(f[5]), 0L, 65535L);

  const char *hex = f[6];
  uint8_t steps = 0;
  while (steps < MAX_STEPS && strlen(hex) >= 4) {
    int mod = hexByte(hex);
    int key = hexByte(hex + 2);
    if (mod < 0 || key < 0) break;
    a.seq[steps * 2]     = (uint8_t)mod;
    a.seq[steps * 2 + 1] = (uint8_t)key;
    steps++;
    hex += 4;
  }
  a.len = steps;

  cfg.actions[(uint8_t)slot] = a;
  copyLabel(cfg.labels[(uint8_t)slot], f[7]);

  Serial.print(F("OK|SET|"));
  Serial.println(slot);
}

static void handleCfg(char **f, uint8_t n) {
  if (n < 4) { sendErr(F("FIELDS")); return; }
  cfg.layout     = (uint8_t)constrain(atol(f[1]), 0L, 1L);
  cfg.brightness = (uint8_t)constrain(atol(f[2]), 0L, 255L);
  cfg.sleepSec   = (uint16_t)constrain(atol(f[3]), 0L, 65535L);
  if (n >= 5) ledMode = (uint8_t)constrain(atol(f[4]), 0L, LED_MODE_MAX);
  if (n >= 6) setSleepText(f[5]);

  if (displayAsleep) {
    displayAsleep = false;
    oledCommand(SSD1306_DISPLAYON);
  }
  applyDisplaySettings();
  wakeScreen();
  displayDirty = true;
  sendOk(F("CFG"));
}

static void processLine(char *line) {
  char *f[8];
  uint8_t n = splitFields(line, f, 8);

  if (strcmp(f[0], "PING") == 0) {
    Serial.print(F("PONG|"));
    Serial.print(PROTO_VERSION);
    Serial.print('|');
    Serial.println(F(FW_VERSION));
  } else if (strcmp(f[0], "GET") == 0) {
    dumpConfig();
  } else if (strcmp(f[0], "SET") == 0) {
    handleSet(f, n);
  } else if (strcmp(f[0], "CFG") == 0) {
    handleCfg(f, n);
  } else if (strcmp(f[0], "SAVE") == 0) {
    saveConfig();
    sendOk(F("SAVE"));
  } else if (strcmp(f[0], "RESET") == 0) {
    loadDefaults();
    saveConfig();
    applyDisplaySettings();
    wakeScreen();
    displayDirty = true;
    sendOk(F("RESET"));
  } else if (strcmp(f[0], "SHOW") == 0) {
    showMessage(n > 1 ? f[1] : "TEST", false);
    sendOk(F("SHOW"));
  } else if (strcmp(f[0], "CAL") == 0) {
    calMode = (n > 1 && atol(f[1]) != 0);
    wakeScreen();
    displayDirty = true;
    sendOk(F("CAL"));
  } else {
    sendErr(F("CMD"));
  }
}

static void handleSerial() {
  static char lineBuf[128];
  static uint8_t lineLen = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      if (lineLen > 0) processLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }
}

static_assert(sizeof(Config) <= 1024, "Config plus grande que l'EEPROM (1 Ko)");
static_assert(offsetof(Config, crc) == sizeof(Config) - 1, "Le CRC doit rester le dernier champ");
static_assert(EXTRA_ADDR + 2 + LABEL_LEN + 1 <= 1024, "Reglages LED/veille hors EEPROM");

void setup() {
  for (uint8_t i = 0; i < KEY_COUNT; i++) {
    pinMode(KEY_PINS[i], INPUT_PULLUP);
    keyRaw[i] = keyStable[i] = (digitalRead(KEY_PINS[i]) == LOW);
    keyChangeAt[i] = 0;
  }

  pinMode(ENC_A_PIN, INPUT_PULLUP);
  pinMode(ENC_B_PIN, INPUT_PULLUP);
  pinMode(ENC_SW_PIN, INPUT_PULLUP);

  encPrev = (uint8_t)((digitalRead(ENC_A_PIN) ? 1 : 0) << 1) |
            (uint8_t)(digitalRead(ENC_B_PIN) ? 1 : 0);
  swRaw = swStable = (digitalRead(ENC_SW_PIN) == LOW);

  Serial.begin(115200);
  BootKeyboard.begin();
  Consumer.begin();
  Mouse.begin();

  loadConfig();
  loadExtras();

#if LED1_PIN >= 0
  pinMode(LED1_PIN, OUTPUT);
  digitalWrite(LED1_PIN, LOW);
#endif
#if LED2_PIN >= 0
  pinMode(LED2_PIN, OUTPUT);
  digitalWrite(LED2_PIN, LOW);
#endif

  Wire.begin();
  Wire.setClock(400000);
  display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  display.clearDisplay();
  display.display();
  applyDisplaySettings();

  message[0]   = '\0';
  lastActivity = millis();
  displayDirty = true;

  Serial.print(F("MACROPAD|"));
  Serial.print(PROTO_VERSION);
  Serial.print('|');
  Serial.print(F(FW_VERSION));
  Serial.println(F("|READY"));
}

void loop() {
  handleSerial();
  scanKeys();
  scanEncoder();
  scanEncoderButton();
  updateDisplay();
  updateLeds();
}