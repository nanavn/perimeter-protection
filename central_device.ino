/*
 * Time_Indicator_NTP_Fallback_E32_RX.ino
 *
 * ESP8266 NodeMCU + OLED SSD1306 (I2C) + E32-TTL-100 / E32-433T20D.
 * 4 последних сообщения на OLED, время приёма + BTN 0xNN.
 */

#include <Wire.h>
#include <ESP8266WiFi.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <time.h>
#include "Arduino.h"
#include "LoRa_E32.h"

// ─── OLED ───
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1
#define SCREEN_ADDRESS 0x3C
#define OLED_SDA 14 // D5
#define OLED_SCL 12 // D6
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ─── WiFi ───
const char* ssid     = "AP1";
const char* password = "12345678";

// ─── NTP ───
const char* ntpServer          = "pool.ntp.org";
const long  gmtOffset_sec      = 10800;
const int   daylightOffset_sec = 0;

// ─── Fallback ───
const int FALLBACK_YEAR   = 2026;
const int FALLBACK_MONTH  = 12;
const int FALLBACK_DAY    = 31;
const int FALLBACK_HOUR   = 10;
const int FALLBACK_MINUTE = 24;
const int FALLBACK_SECOND = 0;

const time_t MIN_VALID_TIME = 8 * 3600;
const int NTP_MAX_ATTEMPTS  = 10;

// ─── E32 ───
LoRa_E32 e32ttl(5, 4, 13, 16, 15);
const int PIN_AUX = 13;
const int PIN_M0  = 16;
const int PIN_M1  = 15;

// ─── Диагностика ───
const unsigned long DIAG_INTERVAL_MS         = 5000;
const unsigned long CONFIG_CHECK_INTERVAL_MS = 30000;
unsigned long lastDiagPrint   = 0;
unsigned long lastConfigCheck = 0;
unsigned long lastMessageTime = 0;
unsigned long messageCount    = 0;

// ─── Приём ───
const unsigned long RX_TIMEOUT_MS = 3000;
const unsigned long RX_BUFFER_MAX = 200;
String rxBuffer    = "";
unsigned long lastRxTime = 0;

// ─── Слоты сообщений на OLED ───
const int MAX_MSG_LINES = 4;
String msgText[MAX_MSG_LINES];
String msgTime[MAX_MSG_LINES];

// ─── Прототипы ───
void configureE32();
void connectToWiFi();
void printDiagnostics();
void handleMessage(int avail);

void setup() {
  Serial.begin(115200);
  Wire.begin(OLED_SDA, OLED_SCL);

  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println(F("OLED init failed"));
    for (;;);
  }

  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Starting...");
  display.display();

  Serial.println(F("=== E32 INIT ==="));
  e32ttl.begin();
  Serial.println(F("E32 init OK"));
  configureE32();

  Serial.println(F("=== WIFI + NTP ==="));
  connectToWiFi();

  if (time(nullptr) < MIN_VALID_TIME) {
    Serial.println(F("NTP unavailable -> fallback time"));
    struct tm tm_fb = {0};
    tm_fb.tm_year = FALLBACK_YEAR - 1900;
    tm_fb.tm_mon  = FALLBACK_MONTH - 1;
    tm_fb.tm_mday = FALLBACK_DAY;
    tm_fb.tm_hour = FALLBACK_HOUR;
    tm_fb.tm_min  = FALLBACK_MINUTE;
    tm_fb.tm_sec  = FALLBACK_SECOND;
    time_t epoch = mktime(&tm_fb);
    struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
    settimeofday(&tv, NULL);
  }

  Serial.println(F("=== LISTENING FOR E32 MESSAGES ==="));
}

void configureE32() {
  ResponseStructContainer c = e32ttl.getConfiguration();
  if (c.status.code != 1) {
    Serial.print(F("E32 getConfiguration FAILED code="));
    Serial.println(c.status.code);
    c.close();
    return;
  }
  Configuration cfg = *(Configuration*)c.data;
  c.close();

  Serial.println(F("--- E32 CONFIG ---"));
  Serial.print(F("  ADDH:ADDL = 0x")); Serial.print(cfg.ADDH, HEX);
  Serial.print(F(":"));               Serial.println(cfg.ADDL, HEX);
  Serial.print(F("  CHAN      = "));  Serial.println(cfg.CHAN);
  Serial.print(F("  AirRate   = "));  Serial.println(cfg.SPED.getAirDataRate());
  Serial.print(F("  UARTBaud  = "));  Serial.println(cfg.SPED.getUARTBaudRate());
  Serial.print(F("  Parity    = "));  Serial.println(cfg.SPED.getUARTParityDescription());
  Serial.print(F("  Mode      = "));  Serial.println(cfg.OPTION.getFixedTransmissionDescription());
  Serial.print(F("  FEC       = "));  Serial.println(cfg.OPTION.getFECDescription());
  Serial.print(F("  Power     = "));  Serial.println(cfg.OPTION.getTransmissionPowerDescription());
  Serial.println(F("------------------"));

  bool needsWrite =
    cfg.ADDH != 0x01 || cfg.ADDL != 0x00 || cfg.CHAN != 0x19 ||
    cfg.OPTION.fec != FEC_0_OFF ||
    cfg.OPTION.fixedTransmission != FT_TRANSPARENT_TRANSMISSION ||
    cfg.OPTION.ioDriveMode != IO_D_MODE_PUSH_PULLS_PULL_UPS ||
    cfg.OPTION.transmissionPower != POWER_17 ||
    cfg.OPTION.wirelessWakeupTime != WAKE_UP_1250 ||
    cfg.SPED.airDataRate != AIR_DATA_RATE_011_48 ||
    cfg.SPED.uartBaudRate != UART_BPS_9600 ||
    cfg.SPED.uartParity != MODE_00_8N1;

  if (!needsWrite) {
    Serial.println(F("E32 config OK, no write needed"));
    return;
  }

  cfg.ADDH = 0x01;  cfg.ADDL = 0x00;  cfg.CHAN = 0x19;
  cfg.OPTION.fec = FEC_0_OFF;
  cfg.OPTION.fixedTransmission = FT_TRANSPARENT_TRANSMISSION;
  cfg.OPTION.ioDriveMode = IO_D_MODE_PUSH_PULLS_PULL_UPS;
  cfg.OPTION.transmissionPower = POWER_17;
  cfg.OPTION.wirelessWakeupTime = WAKE_UP_1250;
  cfg.SPED.airDataRate = AIR_DATA_RATE_011_48;
  cfg.SPED.uartBaudRate = UART_BPS_9600;
  cfg.SPED.uartParity = MODE_00_8N1;

  ResponseStatus rs = e32ttl.setConfiguration(cfg, WRITE_CFG_PWR_DWN_SAVE);
  Serial.print(F("E32 config write: "));
  Serial.println(rs.getResponseDescription());
}

void connectToWiFi() {
  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);

  int count = 0;
  Serial.print(F("WiFi connect"));
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("Connecting WiFi..."));
  display.display();

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    display.print("."); display.display();
    count++;
    if (count > 40) { Serial.println(F(" NOT CONNECTED")); return; }
  }
  Serial.println(F(" CONNECTED"));
  display.println(F("Connected"));
  display.display();
  delay(1000);

  bool synced = false;
  for (int i = 0; i < NTP_MAX_ATTEMPTS && !synced; i++) {
    delay(1000);
    if (time(nullptr) >= MIN_VALID_TIME) synced = true;
    else {
      Serial.print(F("NTP wait ")); Serial.print(i + 1);
      Serial.print(F("/")); Serial.println(NTP_MAX_ATTEMPTS);
    }
  }
  Serial.println(synced ? F("NTP synced") : F("NTP failed"));
}

void loop() {
  if (millis() - lastDiagPrint >= DIAG_INTERVAL_MS) {
    lastDiagPrint = millis();
    printDiagnostics();
  }

  if (millis() - lastConfigCheck >= CONFIG_CHECK_INTERVAL_MS) {
    lastConfigCheck = millis();
    ResponseStructContainer c = e32ttl.getConfiguration();
    Serial.print(F("[DIAG] config check code="));
    Serial.println(c.status.code);
    c.close();
  }

  int avail = e32ttl.available();
  if (avail > 0) handleMessage(avail);

  if (rxBuffer.length() > 0 && (millis() - lastRxTime) > RX_TIMEOUT_MS) {
    Serial.print(F("[RX] timeout: discarding "));
    Serial.print(rxBuffer.length());
    Serial.println(F(" bytes of partial data"));
    rxBuffer = "";
  }

  time_t now = time(nullptr);
  if (now < MIN_VALID_TIME) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(10, 25);
    display.println(F("No time source"));
    display.display();
    delay(1000);
    return;
  }

  struct tm *tm = localtime(&now);
  char dateBuf[20], timeBuf[20];
  snprintf(dateBuf, sizeof(dateBuf), "%02u/%02u/%04u",
           tm->tm_mday, tm->tm_mon + 1, tm->tm_year + 1900);
  snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u:%02u",
           tm->tm_hour, tm->tm_min, tm->tm_sec);

  Serial.print(dateBuf); Serial.print(" "); Serial.println(timeBuf);

  // ─── Отрисовка OLED ───
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // Верхняя строка: дата + текущее время (мелко)
  display.setCursor(0, 0);
  display.print(dateBuf);
  display.print(F(" "));
  display.print(timeBuf);

  // Разделитель
  display.drawLine(0, 10, SCREEN_WIDTH - 1, 10, SSD1306_WHITE);

  // 4 слота сообщений: 0 — новое, дальше — старые
  for (int i = 0; i < MAX_MSG_LINES; i++) {
    if (msgTime[i].length() == 0) break;
    int y = 18 + i * 12;              // 18, 30, 42, 54
    display.setCursor(0, y);
    display.print(msgTime[i]);
    display.print(F(" BTN 0x"));
    int pos = msgText[i].indexOf("0x");
    if (pos >= 0 && pos + 4 <= (int)msgText[i].length()) {
      display.print(msgText[i].substring(pos + 2, pos + 4));
    } else {
      display.print(F("??"));
    }
  }

  display.display();
  delay(1000);
}

void printDiagnostics() {
  Serial.print(F("[DIAG] avail="));
  Serial.print(e32ttl.available());
  Serial.print(F(" AUX=")); Serial.print(digitalRead(PIN_AUX));
  Serial.print(F(" M0="));  Serial.print(digitalRead(PIN_M0));
  Serial.print(F(" M1="));  Serial.print(digitalRead(PIN_M1));
  Serial.print(F(" msgs=")); Serial.print(messageCount);
  Serial.print(F(" buf=")); Serial.print(rxBuffer.length());
  if (lastMessageTime) {
    Serial.print(F(" silent="));
    Serial.print((millis() - lastMessageTime) / 1000);
    Serial.print(F("s"));
  }
  Serial.println();
}

void handleMessage(int avail) {
  Serial.print(F("[RX] avail="));
  Serial.println(avail);

  ResponseContainer rs = e32ttl.receiveMessage();

  Serial.print(F("[RX] code="));
  Serial.print(rs.status.code);
  Serial.print(F(" desc="));
  Serial.println(rs.status.getResponseDescription());

  if (rs.status.code != 1) return;

  rxBuffer += rs.data;
  lastRxTime = millis();

  while (true) {
    int endIdx = rxBuffer.indexOf(']');
    if (endIdx < 0) break;

    int startIdx = -1;
    for (int i = endIdx - 1; i >= 0; i--) {
      if (rxBuffer.charAt(i) == '[') { startIdx = i; break; }
    }

    if (startIdx < 0) {
      Serial.print(F("[RX] no '[' before ']', discarding "));
      Serial.print(endIdx + 1);
      Serial.println(F(" bytes"));
      rxBuffer.remove(0, endIdx + 1);
      continue;
    }

    String msg = rxBuffer.substring(startIdx + 1, endIdx);

    int cut = endIdx + 1;
    if (cut < (int)rxBuffer.length() && rxBuffer.charAt(cut) == '\n') cut++;
    rxBuffer.remove(0, cut);

    while (msg.length() > 0 && (msg.charAt(0) == ' ' || msg.charAt(0) == '\r' || msg.charAt(0) == '\n')) {
      msg.remove(0, 1);
    }
    while (msg.length() > 0 && (msg.charAt(msg.length() - 1) == ' ' || msg.charAt(msg.length() - 1) == '\r' || msg.charAt(msg.length() - 1) == '\n')) {
      msg.remove(msg.length() - 1);
    }

    if (msg.length() == 0) continue;

    // ─── Сдвиг всех слотов вниз, новый — в слот 0 ───
    for (int i = MAX_MSG_LINES - 1; i > 0; i--) {
      msgText[i] = msgText[i - 1];
      msgTime[i] = msgTime[i - 1];
    }
    msgText[0] = msg;

    time_t now = time(nullptr);
    struct tm *tm = localtime(&now);
    char tbuf[16];
    snprintf(tbuf, sizeof(tbuf), "%02u:%02u:%02u",
             tm->tm_hour, tm->tm_min, tm->tm_sec);
    msgTime[0] = String(tbuf);

    lastMessageTime = millis();
    messageCount++;

    Serial.print(F("[RX] msg #"));
    Serial.print(messageCount);
    Serial.print(F(" len="));
    Serial.print(msg.length());
    Serial.print(F(" t="));
    Serial.print(msgTime[0]);
    Serial.print(F(" data='"));
    Serial.print(msg);
    Serial.println(F("'"));

    Serial.print(F("[RX] hex="));
    for (unsigned int i = 0; i < msg.length(); i++) {
      uint8_t b = (uint8_t)msg[i];
      if (b < 0x10) Serial.print('0');
      Serial.print(b, HEX);
      Serial.print(' ');
    }
    Serial.println();
  }

  if (rxBuffer.length() > RX_BUFFER_MAX) {
    Serial.print(F("[RX] buffer overflow, discarding "));
    Serial.print(rxBuffer.length());
    Serial.println(F(" bytes"));
    rxBuffer = "";
  }
}