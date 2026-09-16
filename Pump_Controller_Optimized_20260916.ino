/*
  Pump_Controller_Optimized_20260916.ino
  Target: Arduino UNO

  Production-oriented pump controller for HC-12 link with Tank Controller.
  Commands handled: 411, 412, 777, 499, 505, 513, 515
*/

#include <SoftwareSerial.h>
#include <EEPROM.h>
#include <avr/wdt.h>

// ===================== Hardware Configuration =====================
const byte HC12_RX_PIN = 10;  // UNO receives from HC-12 TX
const byte HC12_TX_PIN = 11;  // UNO transmits to HC-12 RX
SoftwareSerial HC12(HC12_RX_PIN, HC12_TX_PIN);

const byte PUMP_RELAY_PIN = 7;      // MOSFET/relay pump drive output
const bool RELAY_ACTIVE_HIGH = true;

const byte PUMP_SUPPLY_SENSE_PIN = A0;  // pump supply voltage divider input
const float ADC_REFERENCE_V = 5.0f;
const float DIVIDER_RATIO = 3.0f;       // (Rtop + Rbottom) / Rbottom
const float MIN_SUPPLY_VOLTAGE = 10.5f; // FS2 threshold

// ===================== Runtime/Fault Configuration =====================
const unsigned long MAX_PUMP_RUNTIME_MS = 45UL * 60UL * 1000UL;  // FS1 threshold
const unsigned long VOLTAGE_SAMPLE_MS = 1000UL;
const unsigned long STATUS_BROADCAST_MS = 15000UL;
const unsigned long COMMAND_GAP_MS = 25UL;

// ===================== State =====================
bool pumpOn = false;
bool FS1Pump = false;  // running too long
bool FS2Pump = false;  // supply voltage too low

unsigned long pumpStartedMs = 0;
unsigned long lastVoltageSampleMs = 0;
unsigned long lastStatusBroadcastMs = 0;

String rxBuffer = "";
unsigned long lastRxByteMs = 0;

// ===================== Helpers =====================
void setPumpOutput(bool on) {
  int active = RELAY_ACTIVE_HIGH ? HIGH : LOW;
  int inactive = RELAY_ACTIVE_HIGH ? LOW : HIGH;
  digitalWrite(PUMP_RELAY_PIN, on ? active : inactive);
}

float readPumpSupplyVoltage() {
  int raw = analogRead(PUMP_SUPPLY_SENSE_PIN);
  float atPin = (raw * ADC_REFERENCE_V) / 1023.0f;
  return atPin * DIVIDER_RATIO;
}

void sendHC12(const String &message) {
  HC12.println(message);
  Serial.print(F("HC12 TX -> "));
  Serial.println(message);
}

String faultSummary() {
  if (!FS1Pump && !FS2Pump) return "No PUMP Faults Found";

  String out = "PUMP Faults:";
  if (FS1Pump) out += " FS1Pump";
  if (FS2Pump) out += " FS2Pump";
  return out;
}

void pumpOff(const char *reason) {
  if (pumpOn) {
    Serial.print(F("Pump OFF: "));
    Serial.println(reason);
  }
  pumpOn = false;
  setPumpOutput(false);
}

void pumpOnCommanded() {
  if (FS1Pump || FS2Pump) {
    sendHC12(faultSummary());
    return;
  }

  if (!pumpOn) {
    pumpOn = true;
    pumpStartedMs = millis();
    setPumpOutput(true);
    Serial.println(F("Pump ON command accepted"));
  }
  sendHC12("Pump is ON");
}

void pumpOffCommanded() {
  pumpOff("remote/local command");
  sendHC12("Pump is OFF");
}

void sendStatusReport() {
  String status = "Pump status: ";
  status += (pumpOn ? "ON" : "OFF");
  status += ", V=";
  status += String(readPumpSupplyVoltage(), 2);
  status += "V";
  if (FS1Pump || FS2Pump) {
    status += ", ";
    status += faultSummary();
  }
  sendHC12(status);
}

void resetFaultsAndEeprom() {
  FS1Pump = false;
  FS2Pump = false;
  for (int i = 0; i < 16; i++) EEPROM.update(i, 0);
  pumpStartedMs = pumpOn ? millis() : 0;
  sendHC12("Pump EEPROM reset complete");
}

void softwareReset() {
  sendHC12("Pump software reset");
  Serial.println(F("Software reset requested"));
  wdt_enable(WDTO_15MS);
  while (true) {}
}

void handleCommand(const String &cmdRaw) {
  String cmd = cmdRaw;
  cmd.trim();
  if (cmd.length() == 0) return;

  Serial.print(F("HC12 RX <- "));
  Serial.println(cmd);

  if (cmd == "411") {
    pumpOnCommanded();
  } else if (cmd == "412") {
    pumpOffCommanded();
  } else if (cmd == "777") {
    sendHC12(faultSummary());
  } else if (cmd == "499") {
    sendStatusReport();
  } else if (cmd == "505") {
    sendHC12(pumpOn ? "Pump is ON" : "Pump is OFF");
  } else if (cmd == "513") {
    resetFaultsAndEeprom();
  } else if (cmd == "515") {
    softwareReset();
  } else {
    sendHC12(String("Unknown command: ") + cmd);
  }
}

void pollHC12Commands() {
  while (HC12.available() > 0) {
    char c = (char)HC12.read();
    rxBuffer += c;
    lastRxByteMs = millis();
  }

  if (rxBuffer.length() > 0 && millis() - lastRxByteMs >= COMMAND_GAP_MS) {
    handleCommand(rxBuffer);
    rxBuffer = "";
  }
}

void monitorFaultsNonBlocking() {
  unsigned long now = millis();

  if (pumpOn && !FS1Pump && (now - pumpStartedMs >= MAX_PUMP_RUNTIME_MS)) {
    FS1Pump = true;
    pumpOff("FS1Pump runtime exceeded");
    sendHC12("FS1Pump");
  }

  if (now - lastVoltageSampleMs >= VOLTAGE_SAMPLE_MS) {
    lastVoltageSampleMs = now;
    float vPump = readPumpSupplyVoltage();
    Serial.print(F("Pump supply: "));
    Serial.print(vPump, 2);
    Serial.println(F(" V"));

    if (!FS2Pump && vPump < MIN_SUPPLY_VOLTAGE) {
      FS2Pump = true;
      pumpOff("FS2Pump low supply voltage");
      sendHC12("FS2Pump");
    }
  }

  if (now - lastStatusBroadcastMs >= STATUS_BROADCAST_MS) {
    lastStatusBroadcastMs = now;
    sendHC12(pumpOn ? "Pump is ON" : "Pump is OFF");
  }
}

void setup() {
  MCUSR = 0;
  wdt_disable();

  pinMode(PUMP_RELAY_PIN, OUTPUT);
  setPumpOutput(false);

  Serial.begin(9600);
  HC12.begin(1200);

  Serial.println(F("Pump_Controller_Optimized_20260916 starting"));
  sendHC12("Pump controller boot complete");
}

void loop() {
  pollHC12Commands();
  monitorFaultsNonBlocking();

  // Optional serial console command passthrough for bench testing.
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    handleCommand(cmd);
  }
}
