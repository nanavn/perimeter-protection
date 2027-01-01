/*

 * E32_ConfigCheck_Button
 * LoRa E32-TTL-100: самопроверка конфигурации при старте,
 * отправка сообщения по кнопке (D7), heartbeat на LED_BUILTIN.

 * LoRa E32-TTL-100 — проверка/запись конфигурации + кнопка на D7 + heartbeat
 *
 * E32-TTL-100 ----- Arduino Nano
 * M0         ----- D4 (через делитель)
 * M1         ----- D5 (через делитель)
 * TX         ----- PIN 2
 * RX         ----- PIN 3 (через делитель)
 * AUX        ----- D6 (опционально)
 * VCC        ----- 5V
 * GND        ----- GND
 *
 * Кнопка: D7 --- GND (INPUT_PULLUP)
 * LED_BUILTIN — «сердцебиение» 1 с HIGH / 1 с LOW
 */

#include "Arduino.h"
#include "LoRa_E32.h"

// ─── Байтовая константа адреса устройства ───
const byte DEVICE_ADDRESS = 0x42;

// ─── Кнопка на D7, замыкание на землю ───
const uint8_t BUTTON_PIN = 7;

// ─── Антидребезг ───
const unsigned long DEBOUNCE_DELAY = 50;
bool lastButtonState = HIGH;
unsigned long lastDebounceTime = 0;

// ─── «Сердцебиение» ───
const unsigned long HEARTBEAT_INTERVAL = 1000;
unsigned long lastHeartbeatTime = 0;
bool ledState = LOW;

//LoRa_E32 e32ttl100(2, 3); // e32 TX e32 RX
// стало (RX=2, TX=3, AUX=6, M0=4, M1=5)
LoRa_E32 e32ttl100(2, 3, 6, 4, 5);

void printParameters(struct Configuration configuration);
void printModuleInformation(struct ModuleInformation moduleInformation);
void sendButtonMessage();
void buildDesiredConfiguration(Configuration &cfg);
bool isConfigurationEqual(const Configuration &a, const Configuration &b);

void setup() {
  Serial.begin(9600);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
  delay(500);

  // Startup all pins and UART
  e32ttl100.begin();

  // ─── ЧТЕНИЕ КОНФИГУРАЦИИ ───
  ResponseStructContainer c;
  c = e32ttl100.getConfiguration();
  // It's important get configuration pointer before all other operation
  Configuration readConfig = *(Configuration*) c.data;
  Serial.println(c.status.getResponseDescription());
  Serial.println(c.status.code);
  printParameters(readConfig);

  // ─── ФОРМИРОВАНИЕ ЖЕЛАЕМОЙ КОНФИГУРАЦИИ ───
  Configuration desiredConfig = readConfig;
  buildDesiredConfiguration(desiredConfig);

  // ─── СРАВНЕНИЕ И ЗАПИСЬ ПРИ НЕОБХОДИМОСТИ ───
  if (isConfigurationEqual(readConfig, desiredConfig)) {
    Serial.println(F("Конфигурация соответствует заданной - запись не требуется."));
  } else {
    Serial.println(F("Конфигурация отличается - записываю новую..."));
    ResponseStatus rs = e32ttl100.setConfiguration(desiredConfig, WRITE_CFG_PWR_DWN_SAVE);
    Serial.println(rs.getResponseDescription());
    Serial.println(rs.code);
    printParameters(desiredConfig);
  }

  c.close();

  Serial.print(F("Готов. Адрес кнопки: 0x"));
  Serial.println(DEVICE_ADDRESS, HEX);
}

void loop() {
  // ─── «Сердцебиение» (не блокирует опрос кнопки) ───
  if (millis() - lastHeartbeatTime >= HEARTBEAT_INTERVAL) {
    lastHeartbeatTime = millis();
    ledState = !ledState;
    digitalWrite(LED_BUILTIN, ledState);
  }

  // ─── Кнопка на D7 ───
  int reading = digitalRead(BUTTON_PIN);

  // Переход HIGH -> LOW = нажатие, с антидребезгом
  if (reading == LOW && lastButtonState == HIGH &&
      (millis() - lastDebounceTime) > DEBOUNCE_DELAY) {
    lastDebounceTime = millis();
    sendButtonMessage();
  }

  lastButtonState = reading;
}

// ─── Формирование желаемых параметров ───
void buildDesiredConfiguration(Configuration &configuration) {
  configuration.ADDL = 0x0;
  configuration.ADDH = 0x1;
  configuration.CHAN = 0x19;

  configuration.OPTION.fec = FEC_0_OFF;
  configuration.OPTION.fixedTransmission = FT_TRANSPARENT_TRANSMISSION;
  configuration.OPTION.ioDriveMode = IO_D_MODE_PUSH_PULLS_PULL_UPS;
  configuration.OPTION.transmissionPower = POWER_17;
  configuration.OPTION.wirelessWakeupTime = WAKE_UP_1250;

  configuration.SPED.airDataRate = AIR_DATA_RATE_011_48;
  // configuration.SPED.uartBaudRate = UART_BPS_115200;
  configuration.SPED.uartBaudRate = UART_BPS_9600;   // было UART_BPS_115200

  configuration.SPED.uartParity = MODE_00_8N1;
}

// ─── Побайтовое сравнение значимых полей ───
bool isConfigurationEqual(const Configuration &a, const Configuration &b) {
  return a.ADDH == b.ADDH &&
         a.ADDL == b.ADDL &&
         a.CHAN == b.CHAN &&
         a.OPTION.fec == b.OPTION.fec &&
         a.OPTION.fixedTransmission == b.OPTION.fixedTransmission &&
         a.OPTION.ioDriveMode == b.OPTION.ioDriveMode &&
         a.OPTION.transmissionPower == b.OPTION.transmissionPower &&
         a.OPTION.wirelessWakeupTime == b.OPTION.wirelessWakeupTime &&
         a.SPED.airDataRate == b.SPED.airDataRate &&
         a.SPED.uartBaudRate == b.SPED.uartBaudRate &&
         a.SPED.uartParity == b.SPED.uartParity;
}

void sendButtonMessage() {


 // String msg = F("нажата кнопка с адресом - 0x");
 // msg += String(DEVICE_ADDRESS, HEX);
 //msg += '\n';          // ← маркер конца сообщения


  String msg = F("[нажата кнопка с адресом - 0x");
   msg += String(DEVICE_ADDRESS, HEX);
   msg += "]\n";

  Serial.print(F("Отправка: "));
  Serial.println(msg);

  ResponseStatus rs = e32ttl100.sendMessage(msg);
  Serial.print(F("Статус: "));
  Serial.println(rs.getResponseDescription());
}

void printParameters(struct Configuration configuration) {
  Serial.println("----------------------------------------");

  Serial.print(F("HEAD : "));  Serial.print(configuration.HEAD, BIN);Serial.print(" ");Serial.print(configuration.HEAD, DEC);Serial.print(" ");Serial.println(configuration.HEAD, HEX);
  Serial.println(F(" "));
  Serial.print(F("AddH : "));  Serial.println(configuration.ADDH, BIN);
  Serial.print(F("AddL : "));  Serial.println(configuration.ADDL, BIN);
  Serial.print(F("Chan : "));  Serial.print(configuration.CHAN, DEC); Serial.print(" -> "); Serial.println(configuration.getChannelDescription());
  Serial.println(F(" "));
  Serial.print(F("SpeedParityBit     : "));  Serial.print(configuration.SPED.uartParity, BIN);Serial.print(" -> "); Serial.println(configuration.SPED.getUARTParityDescription());
  Serial.print(F("SpeedUARTDatte  : "));  Serial.print(configuration.SPED.uartBaudRate, BIN);Serial.print(" -> "); Serial.println(configuration.SPED.getUARTBaudRate());
  Serial.print(F("SpeedAirDataRate   : "));  Serial.print(configuration.SPED.airDataRate, BIN);Serial.print(" -> "); Serial.println(configuration.SPED.getAirDataRate());

  Serial.print(F("OptionTrans        : "));  Serial.print(configuration.OPTION.fixedTransmission, BIN);Serial.print(" -> "); Serial.println(configuration.OPTION.getFixedTransmissionDescription());
  Serial.print(F("OptionPullup       : "));  Serial.print(configuration.OPTION.ioDriveMode, BIN);Serial.print(" -> "); Serial.println(configuration.OPTION.getIODroveModeDescription());
  Serial.print(F("OptionWakeup       : "));  Serial.print(configuration.OPTION.wirelessWakeupTime, BIN);Serial.print(" -> "); Serial.println(configuration.OPTION.getWirelessWakeUPTimeDescription());
  Serial.print(F("OptionFEC          : "));  Serial.print(configuration.OPTION.fec, BIN);Serial.print(" -> "); Serial.println(configuration.OPTION.getFECDescription());
  Serial.print(F("OptionPower        : "));  Serial.print(configuration.OPTION.transmissionPower, BIN);Serial.print(" -> "); Serial.println(configuration.OPTION.getTransmissionPowerDescription());

  Serial.println("----------------------------------------");
}
