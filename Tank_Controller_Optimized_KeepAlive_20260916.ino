/* Saved as   Tank_Controller_With__Pin6_Pin7_LoopTiming_20260810      Reset_hysteresis_Pin6_Pin7_LoopTiming_20260810 
20260815 fixed the random command 414 

 Strong recovery → non-blocking state machine (startRecovery() / runRecoveryStateMachine())

receiveSMS() → takes the message text as a parameter, so the state machine can replay a captured SMS through it

displaydetectors(bool verbose = false) → now owns all pump actuation (pin 7 on / pin 6 off / pin 22 critical / pin 30 overflow) and runs every loop pass; the verbose report print only happens on the once-a-minute keep-alive call

waterdetectors() → stripped down to reporting-only (SMS status + percent-full text), 
since actuation now lives solely in displaydetectors() — this also removes the flip-flop 
bug and the pin-22 PumpOn() issue, since that logic no longer exists in two places that could disagree 
*/

// moved the displaydeters to the keep alive function to run every minute rather than every 3 seconds.


#define SERIAL_RX_BUFFER_SIZE 256  // Add this as the very first line

#include <SPI.h>  
#include <SoftwareSerial.h>
#include <EEPROM.h>            // Library needed to access EEPROM
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include <Adafruit_LIS3DH.h>
#include <avr/wdt.h>           // <<< ADDED FOR WATCHDOG RESET

Adafruit_LIS3DH lis = Adafruit_LIS3DH();

// @@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@
// ##########   FUNCTION PROTOTYPES  ###################
// @@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@
void setup(); //
void loop();   //
void receiveSMS(String input);  // <<< CHANGED - now takes the raw modem text as a parameter
void sendSMS(); //
void readinput();  //
void tonedetector();  //
void acc();  //
void thp();  //
void PumpOn();  //
void PumpOff();  //
void evalfaults();   //
void resetfaults();  //
void sendSMSFaultReport();  //
void deleteAllSMS();  //
void printStringNumberList();  //
void addStringNumber();  //
void text2speech();  //
void waitforspeech();  //
void waterdetectors();  //
void displaydetectors(bool verbose = false);  // <<< CHANGED - now runs pump control every call; verbose=true also prints the report
void StatusLoop();  //
void FaultStatus();  //
void resetmillistimer();  //
void weather();  //
bool checkPhoneNumberMatch();  //
void quake();   // 
void wakeModem();

// New reset function
void softwareReset();  // <<< ADDED

// NEW: pump trigger debounce / settle helpers
bool pin7ConfirmedLow(int pin7Value);    // <<< ADDED
bool pin6ConfirmedHigh(int pin6Value);   // <<< ADDED
bool pin22ConfirmedLow(int pin22Value);  // <<< ADDED
bool pin30ConfirmedHigh(int pin30Value); // <<< ADDED
bool pumpSettling();                     // <<< ADDED

// NEW: non-blocking strong-recovery state machine
void startRecovery();                    // <<< ADDED
void runRecoveryStateMachine();          // <<< ADDED
void captureOrDiscardSerial1();          // <<< ADDED
void startKeepAliveCycle();               // <<< NEW 20260916
void runKeepAliveStateMachine();          // <<< NEW 20260916

// millis function
unsigned long TimerMillis = 0;  // Keeping track of timer to run fault check
extern volatile unsigned long timer0_millis;

// Read Analog pins
#define ANALOG_IN_PIN_5V A9
#define ANALOG_IN_PIN_12V A8
float PS5_value = 0;   //
float PS12_value = 0;  //

/*
 Define pins for SIM7000A communication
 Uses Arduino MEGA hardware serial port Serial1 pins 18 and 19
  SIM7000A TX pin connects to Mega RX1 pin 18
  SIM7000A RX pin connects to Mega TX1 pin 19
*/

// VARIABLES FOR RUN TIME
// limits X, Y, and Z    tank      home   home vertical
int QXa = 17500; //      17500     600       17500
int QYb = 1800; //       1800      600        1200
int QZc = 0;  //       0         15800       0
int QZd = 750;  //      750      17500       1000
int FaultReportTimer = 525;// SMS external text messages if fault detected  IN SECONDS
int FaultCheckTimer = 180; // How ofter to check for faults  180  minutes 3 hours
int FaultTimer = 0; // set to same as fault report timer to initiate text when a fault is first detected IN SECONDS
int FRSTimerMute = 525; // time until the FRS is muted in seconds  300 x 1.75  or 5 minutes
int FRSTimer = 0; 
int SMSTimerMute = 525;  // time until the SMS is muted in seconds 300 x 1.75 or 5 minnutes
int SMSTimer = 0;
// Keep-alive timing now uses millis() (non-blocking, 10-minute cadence)
const unsigned long KEEP_ALIVE_INTERVAL_MS = 600000UL;     // <<< NEW 20260916 - 10 minutes
const unsigned long SOFT_REATTACH_TIMEOUT_MS = 60000UL;    // <<< NEW 20260916 - 60 seconds
const unsigned long KEEP_ALIVE_RESPONSE_WAIT_MS = 1000UL;  // <<< NEW 20260916
const unsigned long KEEP_ALIVE_RECHECK_MS = 5000UL;        // <<< NEW 20260916
unsigned long keepAliveLastRunMs = 0;                      // <<< NEW 20260916
unsigned long keepAliveStateStart = 0;                     // <<< NEW 20260916
unsigned long keepAliveSoftStart = 0;                      // <<< NEW 20260916
unsigned long keepAliveLastRecheckMs = 0;                  // <<< NEW 20260916
String keepAliveBuffer = "";                              // <<< NEW 20260916

int lastRecovery = 0;
int lastRecoveryTime = 2100; // retained for compatibility with existing keypad trigger path
bool recoveryInProgress = false;
bool faultReportSent = false;  // add to globals


// VARIABLES FOR SIM7000 SMS
String number = "4259412339";  // Variable to store phone number
String textMsg = "";             // Variable to store message body
bool newMessage = false;         // Flag to indicate new message received
#define PWRKEY 40       // Pin to pulse for power on/off

// Define a list of 10 phone numbers as strings
String phoneNumbers[10] = {
  "4259412339", // My Phone
  "4252205331", // Dave Ingebright
  "2069476399", // Rik Adams
  "3608134147", // Annastasia
  "4259412339", // My Phone
  "4252205331", // Dave
  "4256815963", // Jill's Phone
  "8887776666",
  "7776665555",
  "6665554444"
};

// Define the maximum size for the list of String numbers for fault notification
// See list see setup SMS
const int maxSize = 10;
String stringNumberList[maxSize];  // Array to hold string numbers
int listSize = 0;                  // Current number of elements in the list

// pump control variable
String pumpStat = ("OFF");
String inchesTEXT;
String waterprecentTEXT;

// ---- NEW: Pump trigger debounce state (pin 7 = on, pin 6 = off) ----   // <<< ADDED
unsigned long pin7LowSince = 0;                                          // <<< ADDED
unsigned long pin6HighSince = 0;                                         // <<< ADDED
const unsigned long PUMP_ON_OFF_DEBOUNCE_MS = 3000;  // pin7 / pin6 must be stable this long  // <<< ADDED

// ---- NEW: Critical-level debounce state (pin 22 = too low, pin 30 = overflow) ----  // <<< ADDED
unsigned long pin22LowSince = 0;                                         // <<< ADDED
unsigned long pin30HighSince = 0;                                        // <<< ADDED
const unsigned long CRITICAL_DEBOUNCE_MS = 1500;  // shorter - these are safety cutoffs  // <<< ADDED

// ---- NEW: Pump settle window - suppress pin7/pin6 re-trigger right after a pump state change ----  // <<< ADDED
unsigned long pumpSettleUntil = 0;                                       // <<< ADDED
const unsigned long PUMP_SETTLE_MS = 8000;  // tune to how long turbulence lasts in your tank  // <<< ADDED

// ---- NEW: Non-blocking Strong Recovery state machine ----  // <<< ADDED
enum RecoveryState {                                                     // <<< ADDED
  REC_IDLE, REC_START, REC_PWR_LOW1, REC_PWR_HIGH2, REC_PWR_LOW2, REC_PWR_HIGH3,
  REC_WAIT_SMS_READY, REC_SEND_CFUN, REC_WAIT_CFUN, REC_WAIT_CPSMS, REC_WAIT_CEDRXS,
  REC_WAIT_CSCLK, REC_WAIT_CNMI, REC_WAIT_CMGF, REC_WAIT_CPMS,
  REC_SEND_CEREG, REC_WAIT_CEREG, REC_DONE
};
RecoveryState recoveryState = REC_IDLE;                                  // <<< ADDED
unsigned long recoveryStateStart = 0;                                    // <<< ADDED
unsigned long recoveryRegStart = 0;                                      // <<< ADDED
String recoveryBootBuffer = "";                                         // <<< ADDED
bool recoverySmsReady = false;                                          // <<< ADDED
String pendingRecoverySMS = "";  // captures any +CMT: text seen mid-recovery so it isn't lost  // <<< ADDED

// ---- NEW: Non-blocking Keep-Alive state machine (10-minute interval + soft re-attach) ----  // <<< NEW 20260916
enum KeepAliveState {
  KA_IDLE,
  KA_QUERY_CEREG,
  KA_WAIT_CEREG,
  KA_CHECK_CEREG,
  KA_SEND_CFUN,
  KA_WAIT_CFUN,
  KA_SEND_COPS,
  KA_WAIT_COPS,
  KA_SEND_CGATT,
  KA_WAIT_CGATT,
  KA_RECHECK_CEREG,
  KA_WAIT_RECHECK_CEREG,
  KA_LOG_CSQ,
  KA_WAIT_CSQ,
  KA_DONE
};
KeepAliveState keepAliveState = KA_IDLE;  // <<< NEW 20260916

// Faults
int FaultFlag = 0;
int FS1Main = 0; // Earthquake
int FS2Main = 0; // Water Level is too Low
int FS3Main = 0; // Water Level is too High
int FS4Main = 0; // Main Supply Voltage is too Low
int FS5Main = 0; // Temperature is too Low
int FS1Pump = 0; // The pump is running too long
int FS2Pump = 0; // The pump control supply voltage is too low
int FS3Pump = 0; // Communication Timeout - Pump Control Unreachable
int FaultFlagMain = 0; // Indication of a Admin forced System Fault


//  HC12 Transceiver   
const byte HC12RxdPin = 11;  //  "RXD" Pin on HC12
const byte HC12TxdPin = 10;  // "TXD" Pin on HC12
SoftwareSerial HC12(HC12TxdPin, HC12RxdPin);
String inputText;
String input;
String inputFSPump;

// HC12 Timeout Detection
unsigned long HC12TimerMillis = 0;      // Tracks when HC12 message was sent
int HC12TimerFlag = 0;                  // Flag: 1 = waiting for response, 0 = idle
unsigned long HC12TimeoutMax = 10000;   // Maximum wait time in milliseconds (10 seconds)
int HC12TimeoutCount = 0;               // Count consecutive timeouts
int HC12MaxTimeouts = 3;                // Trigger fault after 3 consecutive timeouts
unsigned long elapsedTime = 0;

// SR4M-2 DISTANCE TO WATER
const int triggerPin = 5;  // Trigger Pin of Ultrasonic Sensor  5   3
const int echoPin = 4;     // Echo Pin of Ultrasonic Sensor  4   2
double duration, inches, cm, feet, waterprecent;

// THP
#define SEALEVELPRESSURE_HPA (1013.8)    // 1013.25
Adafruit_BME680 bme;                     // I2C
// Define the BME680 I2C address (0x76 or 0x77)
#define BME680_I2C_ADDRESS 0x77
float TTT;
float PPP;
float HHH;

// QUAKE
int QX;
int QY;
int QZ;
bool Earthquake = false;

// TTS
#include <SoftwareSerial.h>
SoftwareSerial ss(9, 8);
float TTS_status = analogRead(A0);
String msg;
String msg2;

// ++++  DUAL TONE DECODER  +++++++
int tonedetect = 0;  // if a 1 a tonedetect is detected on pin 49
int action = 0;
int mykeypad = 0;
String KeyEntry = ("");
String finalKeyEntry = ("");

int decimalNumber;

// Set up for DTMF
int ones = 0;
int twos = 0;
int fours = 0;
int eights = 0;

// ++++++ Set up A2 to turn on the transmitter
const int analogPin = A2;  // Define the analog pin A2 to turn on the transmitter




// |||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||
// |||||||||||||||||||||| START OF FUNCTIONS |||||||||||||||||||||||||||||||||||||||
// |||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||

// ################# VOID READINPUT Touch Tone ===========================
void readinput() {
  // read the input on keypad inputs;
  ones = digitalRead(53) * 1;
  twos = digitalRead(52) * 2;
  fours = digitalRead(51) * 4;
  eights = digitalRead(50) * 8;  //   
  mykeypad = ones + twos + fours + eights;
  if (mykeypad == 10) { mykeypad = 0; }  // the key pad 0 returns a 10.

  // Serial.print ("Key Pressed ++++++++++++++++++++++ ");  
  // Serial.println (mykeypad);
  delay(200);
  return;
}
// ================== END void readinput ===========================

// #################  void tonedetect ===========================
void tonedetector() {
  tonedetect = digitalRead(49);  // A  "1" or a "0"

  return;
}
// ==================  END void tonedetect ===========================

// #################  void accumulate ===========================
void acc() {
  if (mykeypad == 11) {
    finalKeyEntry = (KeyEntry);

    Serial.print(F("finalKeyEntry  ???????? "));  // Serial.println (finalKeyEntry);

    String DescText;

    if (finalKeyEntry == "1") { DescText = "Water Level status"; }
    if (finalKeyEntry == "3") { DescText = "Weather Report"; }
    if (finalKeyEntry == "411") { DescText = "Turning On the Pump"; }
    if (finalKeyEntry == "412") { DescText = "Turning Off the Pump"; }
    if (finalKeyEntry == "413") { DescText = "Resetting Stored Fault Conditions"; }
    if (finalKeyEntry == "414") { DescText = "Fault Flag set by System Manager "; }
    if (finalKeyEntry == "513") { DescText = "Reset Pump EEProm "; }
    if (finalKeyEntry == "505") { DescText = "Pump  ON  OFF status from the pump"; }
    if (finalKeyEntry == "515") { DescText = "Pump Controller software Reset"; }
    if (finalKeyEntry == "2") { DescText = "Run Strong Recovery"; }
    if (finalKeyEntry == "4") { DescText = "Main System Control Status"; }
    if (finalKeyEntry == "5") { DescText = "Pump House Control Status"; }
    if (finalKeyEntry == "7") { DescText = "Check For Pump House Control Faults"; }
    if (finalKeyEntry == "8") { DescText = "Check For Control System Faults"; }
    if (finalKeyEntry == "9") { DescText = "Evaluate Fault Conditions"; }

    String finalKeyEntryTEXT = String(finalKeyEntry);

    msg = (("[p500]You have requested command   ") + (finalKeyEntryTEXT) + (",,") + (DescText));
    text2speech();  // send message to TTS
    waitforspeech();


    KeyEntry = "";
    return;
  }
  KeyEntry = KeyEntry + mykeypad;
  Serial.print(F("KeyEntry = "));  // Serial.println (KeyEntry);
  delay(200);
  return;
}
// ==================  END void accumulate ===========================


// #################  VOID thp  Temperature Pressure Humidity  =====================
void thp() {  

  unsigned long endTime = bme.beginReading();
  delay(500);
  if (endTime == 0) {
    Serial.println(F("Failed to begin reading :("));
    return;
  }

  if (!bme.endReading()) {
    Serial.println(F("Failed to complete reading :("));
    return;
  }

  Serial.println(F("Subroutine values"));
  // Serial.println((bme.temperature * 1.8) + 32 - 2.25);
  TTT = ((bme.temperature * 1.8) + 32 - 5);
  // Serial.println((bme.pressure / 100.0)/33.86389);
  PPP = ((bme.pressure / 100.0) / 33.86389);
  // Serial.println(bme.humidity);
  HHH = (bme.humidity - 5);
  // Serial.println(" ");
}

//============= END VOID thp  Temperature Pressure Humidity=======

// #################   VOID QUAKE  ================================

void quake() {

  lis.read();  //get X Y and Z data at once
 
  QX = lis.x;  // Serial.print(QX);
  QY = lis.y;  // Serial.print("  " + (QY));
  QZ = lis.z;  // Serial.println("  " + (QZ));

//  Serial.println("print quake data");
  Earthquake = false;
  Serial.println(QX);
  Serial.println(QY);
  Serial.println(QZ);

Serial.println(QXa);
  Serial.println(QYb);
  Serial.println(QZc);
    Serial.println(QZd);

 
if ((abs(QX) > QXa) || (abs(QY) > QYb) || (abs(QZ) < QZc) || (abs(QZ) > QZd)) { 

    Earthquake = true; FS1Main = 1; 
    Serial.println(Earthquake);
    Serial.println(F("There is an earthquake"));
    msg = ("Warning, There is an active earthquake, Warning");
    text2speech();
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);delay(200);deleteAllSMS();
      msg2 = (QX);
      sendSMS(number, msg2);deleteAllSMS();
      msg2 = (QY);
      sendSMS(number, msg2);deleteAllSMS();
      msg2 = (QZ);
      sendSMS(number, msg2);deleteAllSMS();
 delay (200);
 } 
 else {
  FS1Main = 0; 
 msg = ("No Earthquake Detected");
 deleteAllSMS();
sendSMS(number, msg);delay(200);
msg = ("[p500]" + msg);
text2speech();
    waitforspeech();
}
     }

// =================== END VOID QUAKE  ================================

// ################# VOID TEXT2SPEECH ============================

void text2speech() {
  Serial.print(F("FRSTimer   "));     Serial.println(FRSTimer);
  
  //   Do not transmit if FRSTimer is >= FRSTimerMute
  if (FRSTimer >= FRSTimerMute) {
   digitalWrite(analogPin, LOW);  // Set the output low 
    return;}

  // TURN ON THE TRANSMITTER
 
  digitalWrite(analogPin, HIGH);  // Set the output high

  Serial.println(F("TTS should be speaking    "));
  ss.write((byte)0xFD);                // header
  ss.write((byte)0x00);                // data len: higher order byte
  ss.write((byte)(2 + msg.length()));  // data len: lower order byte
  ss.write((byte)0x01);                // command -- synthesize
  ss.write((byte)0x00);                // text encoding; for ASCII, simply use 0x00      
  ss.print(msg);                       // data -- text to synthesize
  Serial.println(msg);

  return;
}
// ================= END VOID TEXT2SPEECH ============================

// ################# void wait for speech ============================
void waitforspeech() {
  unsigned long startTime = millis();
  TTS_status = analogRead(A0);
  while (TTS_status > 200) {
    if (millis() - startTime > 10000) {  // 10 second max wait
      Serial.println(F("*** waitforspeech TIMEOUT - continuing ***"));
      break;
    }
    TTS_status = analogRead(A0);
  }
  digitalWrite(analogPin, LOW);
}
// ====== END void wait for speech ===


// ################  void water detectors =============================
// On-demand FULL status report: SMS text + spoken percent-full summary,
// called from user commands (keypad 1, SMS 101/102) or FaultStatus()/
// StatusLoop(). Distinct from the per-loop control check below - this
// is meant to be invoked occasionally, not every loop pass, since it
// sends multiple SMS messages and does several waitforspeech() calls.

void waterdetectors() {

    // Read the digital values of pins 6, 7, 22, 24, 26, 28, 30
  int pin6Value = digitalRead(6); // Turn pump off
  int pin7Value = digitalRead(7);  // Turn pump on
  int pin22Value = digitalRead(22);  // Critical TOO LOW
  int pin24Value = digitalRead(24);  //  > 25%
  int pin26Value = digitalRead(26);  // > 50%
  int pin28Value = digitalRead(28);  // > 75%
  int pin30Value = digitalRead(30);  // Criitical OVERFLOW

   // Print the results
  Serial.print(F("Pin 6 value: "));
  Serial.println(pin6Value);
  Serial.print(F("Pin 7 value: "));
  Serial.println(pin7Value);
   Serial.print(F("Pin 22 value: "));
  Serial.println(pin22Value);
 Serial.print(F("Pin 24 value: "));
  Serial.println(pin24Value);
   Serial.print(F("Pin 26 value: "));
  Serial.println(pin26Value);
  Serial.print(F("Pin 28 value: "));
  Serial.println(pin28Value);
   Serial.print(F("Pin 30 value: "));
  Serial.println(pin30Value);

    Serial.println(" ");

  if (pin24Value == HIGH && pin26Value == HIGH && pin28Value == HIGH) {
    msg = " Water level is equal to or greater than 75 percent full";
} else if (pin24Value == HIGH && pin26Value == HIGH) {
    msg = " Water level is equal to or greater than 50 percent full";
} else if (pin24Value == HIGH) {
    msg = " Water level is equal to or greater than 25 percent full";
} else if (pin7Value == HIGH && pin24Value == LOW && pin26Value == LOW && pin28Value == LOW) {
     msg = " Water level is equal to or greater than the reserve level.";
} else {
    msg = " Water level is BELOW reserve level - all sensors LOW";
}

deleteAllSMS();
sendSMS(number, msg);
msg = ("[p500]" + msg);
text2speech();
waitforspeech();

deleteAllSMS();
msg = "[p500] The status of the pump is " + pumpStat;
text2speech();
waitforspeech();
msg = " The status of the pump is " + pumpStat;
sendSMS(number, msg);


}

// =============== END Water Detector Code ============================

// #################################################################
// ----------------  displaydetectors(): pump control + optional report ----   // <<< CHANGED
// This is the function that actually runs the pump. It is called EVERY
// loop() pass with verbose=false (cheap: 4 digitalRead()s + debounce
// checks, no Serial printing, only speaks/messages on an actual state
// transition). The keep-alive block calls it once a minute with
// verbose=true, which additionally prints the full 7-pin status report -
// kept throttled since that block of Serial.print() calls at 9600 baud
// is the part that's too slow to run every cycle, not the control logic.
// ######################################################################
void displaydetectors(bool verbose) {
  int pin6Value = digitalRead(6);   // Turn pump off
  int pin7Value = digitalRead(7);   // Turn pump on
  int pin22Value = digitalRead(22); // Critical TOO LOW
  int pin30Value = digitalRead(30); // Critical OVERFLOW

  if (verbose) {
    int pin24Value = digitalRead(24);  //  > 25%
    int pin26Value = digitalRead(26);  // > 50%
    int pin28Value = digitalRead(28);  // > 75%

    Serial.print(F("Pin 22 value on 0 Critical TOO LOW: "));
    Serial.println(pin22Value);
    Serial.print(F("Pin 7 value      On 0 Turn on Pump: "));
    Serial.println(pin7Value);
    Serial.print(F("Pin 24 value                >= 25%: "));
    Serial.println(pin24Value);
    Serial.print(F("Pin 26 value                >= 50%: "));
    Serial.println(pin26Value);
    Serial.print(F("Pin 28 value                >= 75%: "));
    Serial.println(pin28Value);
    Serial.print(F("Pin 6 value          Turn OFF Pump: "));
    Serial.println(pin6Value);
    Serial.print(F("Pin 30 value     Critical OVERFLOW: "));
    Serial.println(pin30Value);
    Serial.println(" ");
  }

  // ---- Pump control - runs every call, every loop pass ----
  if (pumpStat == "OFF") {
    if (!pumpSettling() && pin7ConfirmedLow(pin7Value)) {
      PumpOn();
      msg = ("The pump is now turned on and running");
      text2speech();
      waitforspeech();
    }
  }

  if (pumpStat == "ON") {
    if (!pumpSettling() && pin6ConfirmedHigh(pin6Value)) {
      sendHC12Message("412");
      pumpStat = "OFF";
      msg = ("The Water level is full and the pump is not running");
      text2speech();
      waitforspeech();
      msg = (" The status of the pump is " + pumpStat);
      text2speech();
      waitforspeech();
    }
  }

  // Edge-triggered: announce once on the transition into fault, latch
  // while it holds, clear only once the condition actually resolves.
  if (pin22ConfirmedLow(pin22Value)) {
    if (FS2Main == 0) {
      msg = ("The water level critical,, too low");
      text2speech();
      waitforspeech();
    }
    FS2Main = 1;
  } else {
    FS2Main = 0;
  }

  if (pin30ConfirmedHigh(pin30Value)) {
    if (FS3Main == 0) {
      msg = ("The water level is at overflow");
      text2speech();
      waitforspeech();
    }
    FS3Main = 1;
  } else {
    FS3Main = 0;
  }
}
// @@@@@@@@@@@@@@@@@@@@  end displaydetectors() @@@@@@@@@@@@@@@@@@@@@@@@@


// ######################################################################
// ===============  VOID WEATHER =============
// ######################################################################
void weather() {

    thp();  // send to subroutine for measurements

  //  =======  END BME Measurements  ===========

  //  =======  GET QUAKE DATA  ========
  quake();  // get quake data  
 
 
  // =======================  SEND MSG TO TTS  ================================
  String TTTtext = String(TTT, 1);
  String HHHtext = String(HHH, 1);
  String PPPtext = String(PPP, 1);
  String QXtext = String(QX);
  String QYtext = String(QY);
  String QZtext = String(QZ);

  msg = (("The Temperature is  ") + (TTTtext) + " Degrees  " + " The humidity is " + (HHHtext) + " Percent");
  text2speech();  // send message to TTS
  waitforspeech();
  deleteAllSMS();
  sendSMS(number, msg);deleteAllSMS();
  delay(500);
  msg = "End of Weather Report";
  sendSMS(number, msg);deleteAllSMS();

  // msg = (("The barometric pressure is,") +  (PPPtext) + "inches of murcury");
  //  text2speech(); // send message to TTS
  //waitforspeech();

  KeyEntry = ("");
}
// ===============  END VOID WEATHER =============
// ######################################################################


// #################################################################
// $$$$$$$$$$$$$$$$$$$$$  VOID RECEIVE SMS MESSAGE   $$$$$$$$$$$$$$$$$$$$$$
// ######################################################################


void receiveSMS(String input) {   // <<< CHANGED - input now comes from the caller, not read here
  finalKeyEntry = "";
  newMessage = false;

  // ADD THIS GUARD - if input is empty or has no CMT, exit immediately
  if (input.length() == 0) {
    Serial.println(F("receiveSMS: empty input, returning"));
    return;
  }

  // ADD THIS - if no CMT header and newMessage is false, nothing to process
  if (input.indexOf("+CMT:") == -1 && input.indexOf("+CMTI:") == -1) {
    Serial.println(F("receiveSMS: no CMT found, returning"));
    // Flush any leftover AT responses
    while (Serial1.available()) { Serial1.read(); }
    return;
  }


  Serial.print(F("@@@@@@@@@@@@@@@@@@@@ incoming message @@@@@@@@@@@@@@@@@@@@@"));
  Serial.println(input);

  if (input.indexOf("+CMT:") != -1) {
    newMessage = true;
    deleteAllSMS();

    int first_quote = input.indexOf("\"") + 1;
    int second_quote = input.indexOf("\"", first_quote);
    String extractedNumber = input.substring(first_quote, second_quote);

    Serial.print(F("Raw extracted number: "));
    Serial.println(extractedNumber);

    // Remove leading + if present
    if (extractedNumber.startsWith("+")) {
        extractedNumber = extractedNumber.substring(1);
    }

    // Remove leading country code 1 only if result would still be 10 digits
    if (extractedNumber.startsWith("1") && extractedNumber.length() == 11) {
        extractedNumber = extractedNumber.substring(1);
    }

    // Validate we have a 10 digit number before checking list
    if (extractedNumber.length() != 10) {
        Serial.print(F("Invalid number length after stripping: "));
        Serial.println(extractedNumber.length());
        return;
    }

    number = extractedNumber;

    Serial.print(F("Cleaned phone number: "));
    Serial.println(number);

    bool isMatch = checkPhoneNumberMatch(number);

    if (isMatch) {
        Serial.println(F("Phone number found in the list!"));
        SMSTimer = 0;
    } else {
        Serial.println(F("PHONE NUMBER NOT FOUND."));
        return;
    }
   
    int firstNewline = input.indexOf("\n");
    int secondNewline = input.indexOf("\n", firstNewline + 1);

    if (secondNewline != -1) {
      textMsg = input.substring(secondNewline + 1);
      textMsg.trim();
    }

    Serial.print(F("This is the text message: '"));
    Serial.print(textMsg);
    Serial.println(F("'"));
  }

 

  // Process the message if received
  if (newMessage) {
    Serial.println(F("New message received!"));
    Serial.print(F("Phone number: "));
    Serial.println(number);
    Serial.print(F("Message: "));
    Serial.println(textMsg);

    newMessage = false;

    String textMsgstr = textMsg;
    String finalKeyEntry = "";
    if (textMsgstr.length() >= 3) {
      finalKeyEntry = textMsgstr.substring(0, 3);
    }
    Serial.println("The result is: " + finalKeyEntry);

    // Process Commands
    if (finalKeyEntry == "101") {
      
      deleteAllSMS();  msg = "Welcome to the Twin Falls Domestic Water Supply System";
      sendSMS(number, msg);
      msg = "Water level Status Report ";
       deleteAllSMS(); sendSMS(number, msg); 
      waterdetectors();
      delay(500);
      deleteAllSMS(); msg = "End Water level Report";
      sendSMS(number, msg); deleteAllSMS(); 
    }


if (finalKeyEntry == "102") {
    deleteAllSMS();  msg = "Pump Status Report";
    sendSMS(number, msg);
    waterdetectors();

    

    // Read all 7 detector pins and send status in one SMS
String detStat = "Det 22:" + String(digitalRead(22)) +
                 " 7:"  + String(digitalRead(7))  +
                 " 24:" + String(digitalRead(24)) +
                 " 26:" + String(digitalRead(26)) +
                 " 28:" + String(digitalRead(28)) +
                 " 6:"  + String(digitalRead(6))  +
                 " 30:" + String(digitalRead(30));

deleteAllSMS();
delay(500);              // give the module more time to finish the delete
sendSMS(number, detStat);
delay(500);              // let this send complete before the next deleteAllSMS()

    deleteAllSMS(); delay(500); msg = "End Pump Report";
    sendSMS(number, msg);
}
    


    if (finalKeyEntry == "103") {
      deleteAllSMS(); 
      msg = "Weather Report";
      sendSMS(number, msg);
      weather();
    }
    if (finalKeyEntry == "104") {

deleteAllSMS();       msg = "Main Control System Status Report";
      sendSMS(number, msg); deleteAllSMS(); 
      StatusLoop();
       deleteAllSMS();  msg = "End Main Control Status Report";
      sendSMS(number, msg);
    }
    if (finalKeyEntry == "105") {
    deleteAllSMS();   msg = "Getting Pump Control Status";
      sendSMS(number, msg); deleteAllSMS(); 
      sendHC12Message("499");
    }
    if (finalKeyEntry == "107") {
      deleteAllSMS(); msg = "Getting Pump Control Fault Status ";
      sendSMS(number, msg);deleteAllSMS(); 
      sendHC12Message("777");
    }
    if (finalKeyEntry == "108") {
      deleteAllSMS();
      msg = "All System Fault Status ";
      sendSMS(number, msg);deleteAllSMS(); 
      FaultStatus();

deleteAllSMS();
      msg = ("[p500]Checking for pump systems faults");
      text2speech();
      waitforspeech();
      deleteAllSMS();   msg = ("Checking for pump systems faults");
      sendSMS(number, msg);
     sendHC12Message("777");
    }

    if (finalKeyEntry == "109") { evalfaults(); }
    if (finalKeyEntry == "411") { PumpOn(); }
    if (finalKeyEntry == "412") { PumpOff(); }
    if (finalKeyEntry == "413") {
      Serial.print(F("resetting stored fault conditions"));
     deleteAllSMS();  msg = " Resetting stored fault conditions";
      sendSMS(number, msg); deleteAllSMS(); 
      resetfaults();
    }

 //  System HOLD set by System Manager
    if (finalKeyEntry == "414") {
      Serial.println(F("System HOLD set by System Manager "));
   deleteAllSMS();    msg = " System HOLD set by System Manager ";
      sendSMS(number, msg); deleteAllSMS(); 
      FaultFlagMain = 1;
          }

    if (finalKeyEntry == "513") {
    deleteAllSMS();     msg = " Reset Pump EEProm"; 
      sendSMS(number, msg);  deleteAllSMS(); 
      sendHC12Message("513");
    }
    if (finalKeyEntry == "505") {
      deleteAllSMS();  msg = " Pump  ON   OFF  Status"; 
      sendSMS(number, msg);
      sendHC12Message("505");
    }

 // Main system RESETTING System HOLD
    if (finalKeyEntry == "415"){ //} || textMsgstr.indexOf("RESET") != -1) {
      Serial.println(F("RESETTING System HOLD and Fault Flags"));
      deleteAllSMS();
      msg = "Resetting System HOLD";
      sendSMS(number, msg);
       resetfaults();
        FaultFlagMain = 0;
    //  softwareReset();
    }

     // NEW: Hard Reset Command
    if (finalKeyEntry == "416" || textMsgstr.indexOf("RESET") != -1) {
      Serial.println(F("HARD RESET COMMAND RECEIVED VIA SMS"));
      deleteAllSMS();
      msg = "Hard Resetting Arduino MEGA now...";
      sendSMS(number, msg);
      delay(1500);
      softwareReset();
    }

      // Delete the message from SIM storage
    Serial1.println("AT+CMGD=1,4");  // Delete all read messages
    delay(150);
    }
}

//    $$$$$$$$$$$$$$$$$$$$$  END receiveSMS  $$$$$$$$$$$$$$$$$$$$$$$
// %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


// #################################################################
// -----------------------  NEW: Debounce / Settle Helpers ----------------------------   // <<< ADDED
// ######################################################################
// pin7 (turn pump ON) must read LOW continuously for PUMP_ON_OFF_DEBOUNCE_MS before it counts
bool pin7ConfirmedLow(int pin7Value) {
  if (pin7Value != LOW) { pin7LowSince = 0; return false; }
  if (pin7LowSince == 0) pin7LowSince = millis();
  return (millis() - pin7LowSince >= PUMP_ON_OFF_DEBOUNCE_MS);
}

// pin6 (turn pump OFF) must read HIGH continuously for PUMP_ON_OFF_DEBOUNCE_MS before it counts
bool pin6ConfirmedHigh(int pin6Value) {
  if (pin6Value != HIGH) { pin6HighSince = 0; return false; }
  if (pin6HighSince == 0) pin6HighSince = millis();
  return (millis() - pin6HighSince >= PUMP_ON_OFF_DEBOUNCE_MS);
}

// pin22 (critical too low) must read LOW continuously for CRITICAL_DEBOUNCE_MS before it counts
bool pin22ConfirmedLow(int pin22Value) {
  if (pin22Value != LOW) { pin22LowSince = 0; return false; }
  if (pin22LowSince == 0) pin22LowSince = millis();
  return (millis() - pin22LowSince >= CRITICAL_DEBOUNCE_MS);
}

// pin30 (critical overflow) must read HIGH continuously for CRITICAL_DEBOUNCE_MS before it counts
bool pin30ConfirmedHigh(int pin30Value) {
  if (pin30Value != HIGH) { pin30HighSince = 0; return false; }
  if (pin30HighSince == 0) pin30HighSince = millis();
  return (millis() - pin30HighSince >= CRITICAL_DEBOUNCE_MS);
}

// True while we're inside the post-pump-transition settle window (water still turbulent)
bool pumpSettling() {
  return millis() < pumpSettleUntil;
}
// -----------------------  END NEW Debounce / Settle Helpers ----------------------------   // <<< ADDED
// ######################################################################


// #################################################################
// -----------------------  PumpOn() ----------------------------
// ######################################################################
void PumpOn() {
  if (FaultFlagMain == 0) {
    msg = ("Turning ON the pump");
    deleteAllSMS();
    sendSMS(number, msg);
    Serial.println("411");
    sendHC12Message("411");
    pumpStat = "ON";
    mykeypad = (" ");
    pumpSettleUntil = millis() + PUMP_SETTLE_MS;  // <<< ADDED - suppress re-trigger while water settles
    pin7LowSince = 0;                             // <<< ADDED - clear debounce timers on transition
    pin6HighSince = 0;                            // <<< ADDED
  } else {
    msg = ("DO NOT turn on the pump with a Fault Condition");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
    PumpOff();
  }
}
// -----------------------  END PumpOn() ----------------------------
// ######################################################################


// #################################################################
// -----------------------  PumpOff() ----------------------------
// ######################################################################
void PumpOff() {
  deleteAllSMS();
  msg = ("Turning OFF the pump");
  sendSMS(number, msg);
  Serial.println("412");
  sendHC12Message("412");
  pumpStat = "OFF";
  mykeypad = (" ");
  pumpSettleUntil = millis() + PUMP_SETTLE_MS;  // <<< ADDED - suppress re-trigger while water settles
  pin7LowSince = 0;                             // <<< ADDED - clear debounce timers on transition
  pin6HighSince = 0;                            // <<< ADDED
}
// -----------------------  PumpOff() ----------------------------
// ######################################################################


// #################################################################
// $$$$$$$$$$$$$$$$$$$$$  VOID SEND SMS MESSAGE $$$$$$$$$$$$$$$$$$$$$$$$
// ######################################################################
void sendSMS(String number, String textMsg) {
  if (SMSTimer >= SMSTimerMute ) {return;}
  Serial1.println("AT+CMGS=\"" + number + "\"");  // sim7000.println("AT+CMGS=\"" + number + "\"");
  delay(150);
  Serial1.println(textMsg);
  Serial.print("AT+CMGS=\"" + number + "\"");
  Serial.print("  ");
  Serial.println(textMsg);
  delay(500);
  Serial1.write(26);  // ASCII code of CTRL+Z to send the message
  delay(150);

}

// Function to delete all SMS from SIM memory
void deleteAllSMS() {
  Serial.println("Deleting all SMS from SIM memory...");
  Serial1.println("AT+CMGD=1,4");  // Delete all messages from memory
  delay(150);
  //  showSerialData();
}

// ********* END VOID SEND SMS **************************************
// %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%



// %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// ********** bool checkPhoneNumberMatch *********************
// %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// Function to compare a phone number with the list of phone numbers

bool checkPhoneNumberMatch(String number) {
    int listCount = sizeof(phoneNumbers) / sizeof(phoneNumbers[0]);
    for (int i = 0; i < listCount; i++) {
        if (phoneNumbers[i] == number) {
            Serial.print(F("Match found for: "));
            Serial.println(number);
            return true;
        }
    }
    Serial.print(F("No match for: "));
    Serial.println(number);
    return false;
}
// ********** END checkPhoneNumberMatch *********************
// %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%



// #################################################################
// $$$$$$$$$$$$$$$$$$$$$  void resetfaults  $$$$$$$$$$$$$$$$$$$$$$$$
// ######################################################################
void resetfaults() {
  ;
  Serial.println(F("resetting fault flags"));
  delay(150);
  
  // FaultFlagMain = 0; only reset by command 415
  FaultFlag = 0;
  FS1Main = 0;
  FS2Main = 0;
  FS3Main = 0;
  FS4Main = 0;
  FS5Main = 0;
  FS1Pump = 0;
  FS2Pump = 0;
  FS3Pump = 0;
  FaultTimer = 0; //FaultReportTimer;
 //  FaultTimer = 0;
  // FRSTimer = 0;
  // SMSTimer = 0;.
  // resetmillistimer();

  msg = ("[p500]The Fault Flags and Fault Timer have been reset");
  text2speech();  // send message to TTS
  waitforspeech();
  deleteAllSMS();
  msg = ("The Fault Flags and Fault Timer have been reset");
  sendSMS(number, msg);

  Serial.print(FS1Main);
  Serial.print("  ");
  Serial.print(FS2Main);
  Serial.print("  ");
  Serial.print(FS3Main);
  Serial.print("  ");
  Serial.print(FS4Main);
  Serial.print("  ");
  Serial.print(FS5Main);
  Serial.print("  ");
  Serial.print(FS1Pump);
  Serial.print("  ");
  Serial.print(FS2Pump);
  Serial.print("  ");
   Serial.print(FS3Pump);
  Serial.print("  ");
  Serial.println(FaultTimer);

  // *********************************************************************************
// Flush the HC-12 serial buffer completely
while (HC12.available()) {
    HC12.read();  // Read and discard every byte
}
// ********************************************************************************
  deleteAllSMS();
  finalKeyEntry = ("");
  mykeypad = ("");
}
// $$$$$$$$$$$$$$$$$$$$$  END void resetfaults  $$$$$$$$$$$$$$$$$$$$$$$$
// ######################################################################

// #################################################################
// $$$$$$$$$$$$$$$$$$$$$  void evalfaults $$$$$$$$$$$$$$$$$$$$$$$$
// ######################################################################
void evalfaults() {
  deleteAllSMS();
  msg = ("Reporting Fault Conditions");
  sendSMS(number, msg);

if ((FaultFlagMain == 0) && (FS1Main == 0) && (FS2Main == 0) && (FS3Main == 0) && (FS4Main == 0) 
    && (FS5Main == 0) && (FS1Pump == 0) && (FS2Pump == 0) 
    && (FS3Pump == 0) && (FaultFlag == 0)) { 
    Serial.println(F("No Systems Faults at this time"));
    msg = ("[p500]There are no system faults at this time");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    msg = ("There are no system faults at this time");
    sendSMS(number, msg);
  } 

  if (FaultFlagMain == 1) { 
     Serial.println(F(" REPORT System on Standby set by System Manager  "));
msg = "[p500]System on HOLD/Standby set by System Manager ";
    text2speech();  // send message to TTS
    waitforspeech();
    msg = "System on HOLD/Standby set by System Manager ";
    deleteAllSMS();
    sendSMS(number, msg);
  } 



  if (FS1Main > 0) {
    Serial.println(F("Earthquake"));
    msg = ("Warning, there is an active Earthquake, Warning");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);  delay(500);
          msg2 = (QX);
      sendSMS(number, msg2); delay(500);
      msg2 = (QY);
      sendSMS(number, msg2); delay(500);
      msg2 = (QZ);
      sendSMS(number, msg2); delay(500);

  }

  if (FS2Main > 0) {
    Serial.println(F("Water Level is too Low"));
    msg = ("The Water Level is too Low");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  }

  if (FS3Main > 0) {
    Serial.println(F("Water Level is too High"));
    msg = ("The Water Level is too High");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  }

  if (FS4Main > 0) {
    Serial.println(F("Main Supply Voltage is too Low"));
    msg = ("Main Supply Voltage is too Low");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  }

  if (FS5Main > 0) {
    Serial.println(F("Temperature is below 30 Degrees"));
    msg = ("Temperature is too Low");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  } 

  if (FS1Pump > 0) {
    Serial.println(F("The pump is running too long"));
    msg = ("The pump has been running too long");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  }

  if (FS2Pump > 0) {
    Serial.println(F("The pump control supply voltage is too low"));
    msg = ("The pump control supply voltage is too low");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  }

 if (FS3Pump > 0) {
    Serial.println(F("Communication Timeout - Pump Control Unreachable"));
    msg = (" Communication Timeout - Pump Control Unreachable");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  }

  if (FaultFlag == 1) { 
     Serial.println(F(" REPORT Fault Flag set by Control System  "));
msg = "[p500]Fault Flag set by System Control System ";
    text2speech();  // send message to TTS
    waitforspeech();
    msg = "Fault Flag set by System Control System ";
    deleteAllSMS();
    sendSMS(number, msg);
  } 

  msg = "[p500]End of Fault Report";
   text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    msg = "End of Fault Report";
  sendSMS(number, msg);
}
// $$$$$$$$$$$$$$$$$$$$$  END void evalfaults $$$$$$$$$$$$$$$$$$$$$$$$
// ######################################################################

// #################################################################
// -----------------------  VOID resetmillistimer ----------------------------
// ######################################################################
void resetmillistimer() {
  // Millis function RESET to 0 *****************
  noInterrupts();
  timer0_millis = 0;
  interrupts();
  // END Millis function RESET to 0  *******************
}
// -----------------------  END VOID resetmillistimer ----------------------------
// ######################################################################

/* $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
=============================== void StatusLoop ====================
$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
*/
void StatusLoop() {
  // read water level
waterdetectors(); delay(1000);

  //  =======  GET QUAKE DATA  ========
  quake();  // get quake data  
  delay(150);

  // Read Tank controller system voltage s/b 12.0 and 5.0 volts
  PS5_value = 0;
  PS5_value = analogRead(ANALOG_IN_PIN_5V);
  Serial.println(PS5_value);
  PS5_value = ((PS5_value * 5) / 1023.0) / .090;
  Serial.print(F(" PS5_value = "));
  Serial.println(PS5_value, 1);

  PS12_value = 0;
  PS12_value = analogRead(ANALOG_IN_PIN_12V);
  Serial.println(PS12_value);
  PS12_value = (((PS12_value * 5) / 1023.0) / .085);
  Serial.print(F(" PS12_fanal value = "));
  Serial.println(PS12_value, 1);

  String PS5_valuetext = String(PS5_value, 1);
  Serial.println(PS5_valuetext);
  String PS12_valuetext = String(PS12_value, 1);
  Serial.println(PS12_valuetext);

  msg = (("Main System Power ") + (PS12_valuetext) + " volts, " + " and " + (PS5_valuetext) + " volts");
  text2speech();
  waitforspeech();
  deleteAllSMS();
  sendSMS(number, msg);


// Read temperature ============================================//
  thp();  // send to subroutine for measurements
  Serial.println(TTT);
  String TTTtext = String(TTT, 1);

msg = (("The Temperature is  ") + (TTTtext) + " Degrees  " );
text2speech();  // send message to TTS
waitforspeech();
deleteAllSMS();
 sendSMS(number, msg);

 msg = ("End Main Control Status Report  ");
text2speech();  // send message to TTS
waitforspeech();
deleteAllSMS();
 sendSMS(number, msg);

}
// =============================== END void StatusLoop ====================
//  $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$


// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
// ==================== VOID FAULT STATUS ===========================
// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
void FaultStatus() {
 

  msg = ("[p500]Main control system fault checks");
  text2speech();
  waitforspeech();
  deleteAllSMS();
  msg = ("Main control system fault checks");
  sendSMS(number, msg);

   Earthquake = false;
  quake();  // get quake data  

  
  // read water level
  waterdetectors();
  
  //== WATER LEVEL TOO LOW ===============================
  if (FS2Main == 1) {
    Serial.println(F("water Level is Critically low"));
    msg = ("water Level is Critically low");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  }

  //== WATER LEVEL TOO HIGH ===============================
  if (FS3Main == 1) {
    Serial.println(F("water Level is Overflowing"));
        msg = ("Water Level is Overflowing");
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  }

  // Read Supply Voltage  =======================================
  PS12_value = 0;
  PS12_value = analogRead(ANALOG_IN_PIN_12V);
  // PS12_value = analogRead(A7);
  Serial.println(PS12_value);
  PS12_value = (((PS12_value * 5) / 1023.0) / .087);
  Serial.print(F(" PS12_fInal value = "));
  Serial.println(PS12_value, 1);

  if (PS12_value < 11.00) {
    FS4Main = 1;  // ////////////////////////////////////////
    msg = ("Main System 12 Volt Power is too low");
    text2speech();
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  } else { FS4Main = 0; }


  // Read temperature ============================================//
  thp();  // send to subroutine for measurements
  Serial.println(TTT);
  String TTTtext = String(TTT, 1);



msg = (("The Temperature is  ") + (TTTtext) + " Degrees  " );
text2speech();  // send message to TTS
waitforspeech();
deleteAllSMS();
sendSMS(number, msg);

  if (TTT < 30.0) {
    FS5Main = 1;  // /////////////////////////////////////
    msg = ("The Temperature is below 30 Degrees");
    text2speech();
    waitforspeech();
    deleteAllSMS();
sendSMS(number, msg);
   } else { FS5Main = 0; } 
  

  Serial.print(FS1Main);
  Serial.print("  ");
  Serial.print(FS2Main);
  Serial.print("  ");
  Serial.print(FS3Main);
  Serial.print("  ");
  Serial.print(FS4Main);
  Serial.print("  ");
  Serial.println(FS5Main);

  if (FS1Main > 0 || FS2Main > 0 || FS3Main > 0 || FS4Main > 0 || FS5Main > 0) {
    FaultTimer = FaultReportTimer;
    if (pumpStat == "ON") { PumpOff(); }  // only turn off if there is a REAL fault

    msg = ("Check For Main System Fault");
    text2speech();
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
  } else {
    msg = ("No Main System Faults Found");
    text2speech();
    waitforspeech();
    deleteAllSMS();
    sendSMS(number, msg);
    
  }
}
// ==================== END FAULT STATUS ===========================
// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$


/////////////////////////////////// Sub Routines to Send SMS Fault Notification  ////////////////////////////////////
// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
// ==================== VOID addStringNumber ===========================
// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
void addStringNumber(String strNumber) {
  if (listSize < maxSize) {
    stringNumberList[listSize] = strNumber;
    listSize++;
  } else {
    Serial.println(F("List is full!"));
  }
}
// ==================== END addStringNumber ===========================
// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$



// Subroutine to print each string number in the list to the serial monitor

// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
// ==================== VOID printStringNumberList ===========================
// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
void printStringNumberList() {
  Serial.println(F("List of String numbers:"));
  for (int i = 0; i < listSize; i++) {
    Serial.println(stringNumberList[i]);
  }
}
// ==================== END printStringNumberList ===========================
// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$


// Send fault notification report to list of phone numbers

// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
// ==================== VOID sendSMSFaultReport ===========================
// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$


void sendSMSFaultReport() {
  if (listSize == 0) {
    Serial.println(F("sendSMSFaultReport: no numbers in list"));
    return;
  }
   
  Serial.println(F("Sending fault report to all numbers in list"));
  
  String savedNumber = number;  // save current number
  int savedSMSTimer = SMSTimer; // save current timer
  SMSTimer = 0;                 // bypass mute for fault reports

  for (int i = 0; i < listSize; i++) {
    Serial.println(stringNumberList[i]);
    number = stringNumberList[i];
    deleteAllSMS();
    msg = ("Emergency Notification Fault Report for the Twin Falls Water System");
    sendSMS(number, msg);
    delay(1000);    // <-- ADD - give SIM7000 time to send before evalfaults
    deleteAllSMS();
    evalfaults();
    deleteAllSMS();
      delay(2000);    // <-- ADD - settle time between numbers
  }

  number = savedNumber;       // restore original number
  SMSTimer = savedSMSTimer;   // restore timer
  Serial.println(F("Fault report complete"));
}
// ==================== END sendSMSFaultReport ===========================
// $$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$
/////////////////////////////////// END Sub Routines to Send SMD Fault Notification  ////////////////////////////////////


// #################################################################
// -----------------------  sendHC12Message ----------------------------
// #################################################################
void sendHC12Message(String message) {
  // Record the time and set the timeout flag
  HC12TimerMillis = millis();
  HC12TimerFlag = 1;
  
  // Send the message
  HC12.print(message);
  
  Serial.println(F("HC12 SENT: SSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSSs "));
  Serial.print(message);
  Serial.print(F(" at millis: "));
  Serial.println(HC12TimerMillis);
}
// -----------------------  END sendHC12Message ----------------------------
// #################################################################


// #################################################################
// -----------  NEW: Non-blocking Strong Recovery state machine --------   // <<< ADDED
// Replaces the old blocking ~60-90s sequence. startRecovery() arms it;
// runRecoveryStateMachine() is called every loop() pass and advances
// one step at a time using millis() comparisons - never delay(), never
// a blocking while(). Each AT command send/wait pair became two states.
// ######################################################################

// Reads whatever is currently sitting in Serial1 without blocking, and
// instead of throwing it away, checks for an embedded SMS notification
// so an incoming SMS that lands mid-recovery doesn't just vanish - it
// gets queued in pendingRecoverySMS and replayed through receiveSMS()
// once recovery finishes (see REC_DONE below).
void captureOrDiscardSerial1() {
  while (Serial1.available()) {
    char c = Serial1.read();
    recoveryBootBuffer += c;
  }
  if (recoveryBootBuffer.indexOf("+CMT:") != -1 || recoveryBootBuffer.indexOf("+CMTI:") != -1) {
    pendingRecoverySMS += recoveryBootBuffer;
    recoveryBootBuffer = "";
  }
  if (recoveryBootBuffer.length() > 400) {
    recoveryBootBuffer = recoveryBootBuffer.substring(200);  // keep it bounded
  }
}

void startRecovery() {
  if (recoveryState != REC_IDLE) return;  // already running - don't re-enter
  recoveryInProgress = true;
  deleteAllSMS();
  msg = ("Keep Alive Recovery in Progress");
  sendSMS(number, msg);
  Serial.println(F("=== STRONG RECOVERY (non-blocking) STARTED ==="));
  recoveryBootBuffer = "";
  pendingRecoverySMS = "";
  recoveryState = REC_START;
  recoveryStateStart = millis();
}

void runRecoveryStateMachine() {
  if (recoveryState == REC_IDLE) return;

  unsigned long now = millis();

  switch (recoveryState) {

    case REC_START:
      // Safe to blindly flush here - the modem is about to be power-cycled,
      // so nothing arriving right now can be a message worth keeping.
      while (Serial1.available()) { Serial1.read(); }
      Serial.println(F("Resetting via PWRKEY - turning OFF..."));
      digitalWrite(PWRKEY, HIGH);
      recoveryStateStart = now;
      recoveryState = REC_PWR_LOW1;
      break;

    case REC_PWR_LOW1:
      if (now - recoveryStateStart >= 200) {
        digitalWrite(PWRKEY, LOW);
        recoveryStateStart = now;
        recoveryState = REC_PWR_HIGH2;
      }
      break;

    case REC_PWR_HIGH2:
      if (now - recoveryStateStart >= 1500) {
        digitalWrite(PWRKEY, HIGH);
        recoveryStateStart = now;
        recoveryState = REC_PWR_LOW2;
      }
      break;

    case REC_PWR_LOW2:
      if (now - recoveryStateStart >= 3000) {
        Serial.println(F("Turning module back ON..."));
        digitalWrite(PWRKEY, LOW);
        recoveryStateStart = now;
        recoveryState = REC_PWR_HIGH3;
      }
      break;

    case REC_PWR_HIGH3:
      if (now - recoveryStateStart >= 200) {
        digitalWrite(PWRKEY, HIGH);
        while (Serial1.available()) { Serial1.read(); }  // still safe - mid power-cycle
        Serial.println(F("Watching for SMS Ready..."));
        recoveryBootBuffer = "";
        recoverySmsReady = false;
        recoveryStateStart = now;  // bootStart
        recoveryState = REC_WAIT_SMS_READY;
      }
      break;

    case REC_WAIT_SMS_READY:
      if (Serial1.available()) {
        char c = Serial1.read();
        recoveryBootBuffer += c;
        Serial.write(c);
        String checkBuf = recoveryBootBuffer;
        checkBuf.toLowerCase();
        if (checkBuf.indexOf("sms ready") >= 0) {
          recoverySmsReady = true;
          Serial.println(F("\n>>> SMS Ready detected"));
        }
        if (recoveryBootBuffer.length() > 300) {
          recoveryBootBuffer = recoveryBootBuffer.substring(150);
        }
      }
      if (recoverySmsReady || (now - recoveryStateStart >= 20000)) {
        if (!recoverySmsReady) Serial.println(F("WARNING: SMS Ready not detected - continuing anyway"));
        recoveryBootBuffer = "";
        Serial.print(F("Set full functionality = "));
        Serial1.println("AT+CFUN=1");
        recoveryStateStart = now;
        recoveryState = REC_WAIT_CFUN;
      }
      break;

    case REC_WAIT_CFUN:
      if (now - recoveryStateStart >= 200) {
        captureOrDiscardSerial1();
        Serial1.println("AT+CPSMS=0");
        recoveryStateStart = now;
        recoveryState = REC_WAIT_CPSMS;
      }
      break;

    case REC_WAIT_CPSMS:
      if (now - recoveryStateStart >= 150) {
        captureOrDiscardSerial1();
        Serial1.println("AT+CEDRXS=0");
        recoveryStateStart = now;
        recoveryState = REC_WAIT_CEDRXS;
      }
      break;

    case REC_WAIT_CEDRXS:
      if (now - recoveryStateStart >= 150) {
        captureOrDiscardSerial1();
        Serial1.println("AT+CSCLK=0");
        recoveryStateStart = now;
        recoveryState = REC_WAIT_CSCLK;
      }
      break;

    case REC_WAIT_CSCLK:
      if (now - recoveryStateStart >= 150) {
        captureOrDiscardSerial1();
        Serial1.println("AT+CNMI=2,2,0,0,0");
        recoveryStateStart = now;
        recoveryState = REC_WAIT_CNMI;
      }
      break;

    case REC_WAIT_CNMI:
      if (now - recoveryStateStart >= 150) {
        captureOrDiscardSerial1();
        Serial1.println("AT+CMGF=1");
        recoveryStateStart = now;
        recoveryState = REC_WAIT_CMGF;
      }
      break;

    case REC_WAIT_CMGF:
      if (now - recoveryStateStart >= 150) {
        captureOrDiscardSerial1();
        Serial1.println("AT+CPMS=\"SM\",\"SM\",\"SM\"");
        recoveryStateStart = now;
        recoveryState = REC_WAIT_CPMS;
      }
      break;

    case REC_WAIT_CPMS:
      if (now - recoveryStateStart >= 150) {
        captureOrDiscardSerial1();
        Serial.println(F("Waiting for network registration..."));
        recoveryRegStart = now;
        recoveryStateStart = 0;  // forces an immediate first CEREG query below
        recoveryState = REC_SEND_CEREG;
      }
      break;

    case REC_SEND_CEREG:
      if (now - recoveryRegStart >= 30000) {
        Serial.println(F("WARNING: Could not register within 30s"));
        recoveryState = REC_DONE;
        break;
      }
      if (recoveryStateStart == 0 || now - recoveryStateStart >= 500) {
        Serial1.println("AT+CEREG?");
        recoveryStateStart = now;
        recoveryState = REC_WAIT_CEREG;
      }
      break;

    case REC_WAIT_CEREG:
      if (now - recoveryStateStart >= 500) {
        String regResponse = "";
        while (Serial1.available()) { regResponse += (char)Serial1.read(); }
        regResponse.trim();
        if (regResponse.length() > 0) Serial.println(regResponse);
        if (regResponse.indexOf("+CMT:") != -1) {
          pendingRecoverySMS += regResponse;  // don't lose an SMS that lands here either
        }
        if (regResponse.indexOf("+CEREG: 0,1") >= 0 || regResponse.indexOf("+CEREG: 0,5") >= 0) {
          Serial.println(F("=== Network Registered ==="));
          recoveryState = REC_DONE;
        } else if (regResponse.indexOf("+CEREG: 0,0") >= 0) {
          Serial.println(F("Not registered, not searching - forcing reattach"));
          Serial1.println("AT+COPS=0");
          recoveryStateStart = now;
          recoveryState = REC_SEND_CEREG;
        } else {
          // "0,2" (searching) or no response yet - keep polling
          recoveryState = REC_SEND_CEREG;
        }
      }
      break;

    case REC_DONE:
      while (Serial1.available()) { Serial1.read(); }  // sequence is complete - safe to flush
      lastRecovery = 0;
      recoveryInProgress = false;
      Serial.println(F("=== RECOVERY COMPLETE ==="));
      deleteAllSMS();
      msg = ("Keep Alive Recovery Complete");
      sendSMS(number, msg);

      if (pendingRecoverySMS.length() > 0) {
        Serial.println(F("Processing SMS captured during recovery..."));
        receiveSMS(pendingRecoverySMS);
        pendingRecoverySMS = "";
      }

      recoveryState = REC_IDLE;
      break;

    default:
      recoveryState = REC_IDLE;
      break;
  }
}
// -----------  END NEW Non-blocking Strong Recovery state machine -----   // <<< ADDED
// ######################################################################


// -----------  NEW: Non-blocking Keep-Alive state machine (10 min) -----   // <<< NEW 20260916
void startKeepAliveCycle() {
  keepAliveLastRunMs = millis();
  keepAliveBuffer = "";
  keepAliveSoftStart = 0;
  keepAliveLastRecheckMs = 0;

  Serial.println(F("\n========== KEEP-ALIVE CYCLE START =========="));
  displaydetectors(true);  // keep existing verbose once-per-cycle detector report

  // Start state machine immediately; no blocking delay()
  keepAliveState = KA_QUERY_CEREG;
  keepAliveStateStart = millis();
}

void runKeepAliveStateMachine() {
  if (keepAliveState == KA_IDLE || recoveryState != REC_IDLE) return;

  unsigned long now = millis();

  switch (keepAliveState) {
    case KA_QUERY_CEREG:
      captureOrDiscardSerial1();
      Serial.println(F("[KA] Query registration: AT+CEREG?"));
      Serial1.println("AT+CEREG?");
      keepAliveBuffer = "";
      keepAliveStateStart = now;
      keepAliveState = KA_WAIT_CEREG;
      break;

    case KA_WAIT_CEREG:
      while (Serial1.available()) { keepAliveBuffer += (char)Serial1.read(); }
      if (now - keepAliveStateStart >= KEEP_ALIVE_RESPONSE_WAIT_MS) {
        keepAliveState = KA_CHECK_CEREG;
      }
      break;

    case KA_CHECK_CEREG: {
      bool regOk = (keepAliveBuffer.indexOf("+CEREG: 0,1") >= 0 || keepAliveBuffer.indexOf("+CEREG: 0,5") >= 0);
      Serial.print(F("[KA] CEREG response: "));
      Serial.println(keepAliveBuffer);

      if (regOk) {
        Serial.println(F("[KA] Network registered"));
        keepAliveState = KA_LOG_CSQ;
      } else {
        Serial.println(F("[KA] Network not registered -> soft re-attach sequence"));
        keepAliveSoftStart = now;
        keepAliveState = KA_SEND_CFUN;
      }
      keepAliveStateStart = now;
      break;
    }

    case KA_SEND_CFUN:
      captureOrDiscardSerial1();
      Serial.println(F("[KA] Soft re-attach step 1: AT+CFUN=1"));
      Serial1.println("AT+CFUN=1");
      keepAliveStateStart = now;
      keepAliveState = KA_WAIT_CFUN;
      break;

    case KA_WAIT_CFUN:
      if (now - keepAliveStateStart >= 250) {
        keepAliveState = KA_SEND_COPS;
      }
      break;

    case KA_SEND_COPS:
      captureOrDiscardSerial1();
      Serial.println(F("[KA] Soft re-attach step 2: AT+COPS=0,0"));
      Serial1.println("AT+COPS=0,0");
      keepAliveStateStart = now;
      keepAliveState = KA_WAIT_COPS;
      break;

    case KA_WAIT_COPS:
      if (now - keepAliveStateStart >= 250) {
        keepAliveState = KA_SEND_CGATT;
      }
      break;

    case KA_SEND_CGATT:
      captureOrDiscardSerial1();
      Serial.println(F("[KA] Soft re-attach step 3: AT+CGATT=1"));
      Serial1.println("AT+CGATT=1");
      keepAliveStateStart = now;
      keepAliveLastRecheckMs = 0;  // force immediate first recheck
      keepAliveState = KA_WAIT_CGATT;
      break;

    case KA_WAIT_CGATT:
      if (now - keepAliveStateStart >= 250) {
        keepAliveState = KA_RECHECK_CEREG;
      }
      break;

    case KA_RECHECK_CEREG:
      if (now - keepAliveSoftStart >= SOFT_REATTACH_TIMEOUT_MS) {
        Serial.println(F("[KA] Soft re-attach timed out (60s) -> trigger strong recovery"));
        startRecovery();  // only escalate to PWRKEY cycle after soft re-attach failure
        keepAliveState = KA_DONE;
        break;
      }

      if (keepAliveLastRecheckMs == 0 || now - keepAliveLastRecheckMs >= KEEP_ALIVE_RECHECK_MS) {
        captureOrDiscardSerial1();
        Serial.println(F("[KA] Re-check registration: AT+CEREG?"));
        Serial1.println("AT+CEREG?");
        keepAliveBuffer = "";
        keepAliveStateStart = now;
        keepAliveLastRecheckMs = now;
        keepAliveState = KA_WAIT_RECHECK_CEREG;
      }
      break;

    case KA_WAIT_RECHECK_CEREG:
      while (Serial1.available()) { keepAliveBuffer += (char)Serial1.read(); }
      if (now - keepAliveStateStart >= KEEP_ALIVE_RESPONSE_WAIT_MS) {
        bool regOk = (keepAliveBuffer.indexOf("+CEREG: 0,1") >= 0 || keepAliveBuffer.indexOf("+CEREG: 0,5") >= 0);
        if (regOk) {
          Serial.println(F("[KA] Soft re-attach succeeded"));
          keepAliveState = KA_LOG_CSQ;
        } else {
          keepAliveState = KA_RECHECK_CEREG;
        }
      }
      break;

    case KA_LOG_CSQ:
      captureOrDiscardSerial1();
      Serial.println(F("[KA] Signal quality query: AT+CSQ"));
      Serial1.println("AT+CSQ");
      keepAliveBuffer = "";
      keepAliveStateStart = now;
      keepAliveState = KA_WAIT_CSQ;
      break;

    case KA_WAIT_CSQ:
      while (Serial1.available()) { keepAliveBuffer += (char)Serial1.read(); }
      if (now - keepAliveStateStart >= 500) {
        if (keepAliveBuffer.length() > 0) {
          Serial.print(F("[KA] CSQ response: "));
          Serial.println(keepAliveBuffer);
        }
        keepAliveState = KA_DONE;
      }
      break;

    case KA_DONE:
      Serial.println(F("========== KEEP-ALIVE CYCLE COMPLETE =========="));
      keepAliveState = KA_IDLE;
      break;

    default:
      keepAliveState = KA_IDLE;
      break;
  }
}
// -----------  END NEW Keep-Alive state machine ------------------------


// %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
//  @@@@@@@@@@   VOID SETUP    VOID SETUP VOID SETUP    @@@@@@@@@@@@@@@@@@@@@@@@@@@
// %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
void setup() {  //  |||||||| VOID SETUP =======***********+++++|||||||||


  Serial.begin(9600);  // computer Monitor baud rate
  HC12.begin(1200);    // baud rate for HC12
  Wire.begin();        // Initialize I2C communications using wire library


// *********************************************************************************
// Flush the HC-12 serial buffer completely
while (HC12.available()) {
    HC12.read();  // Read and discard every byte
}
// ********************************************************************************

  // Serial.println(F("System SET UP time 45 Seconds"));

   // Set PWRKEY pin as output
  pinMode(PWRKEY, OUTPUT); delay(500);
  digitalWrite(PWRKEY, HIGH);
  Serial.println("");
  Serial.println(F("PWRKEY start HIGH, wait 1s"));
  delay(500);

  digitalWrite(PWRKEY, LOW);
  Serial.println(F("PWRKEY LOW for 0.1s"));
  delay(100);

  digitalWrite(PWRKEY, HIGH);
  Serial.println(F("PWRKEY back HIGH - waiting 20 sec for Botletics module boot up")); Serial.println(" ");
  delay(18000);  // Give SIM7000 time to fully start (PWR LED should be on)

  // Start hardware Serial1 for SIM7000 (pins 19 RX, 18 TX)


  Serial1.begin(9600);
  Serial1.setTimeout(500);  // wait up to 1/2 seconds for complete message
delay(2000);


// SIM7000 setup
 Serial.println(F("Initializing SIM7000E...")); 

 Serial.print(F(" AT Basic test = "));   Serial1.println(F("AT"));  
delay(200);
 if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A     
  Serial.println(input); 
}

// ===============================================================================
//  reset module purposely at minimum/full functionality mode
Serial1.println(F("AT+CFUN=1"));   
delay(500);  // Increase from 5000 — give the reboot more time
 if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A
  delay(200); 
  Serial.println(input); 
}

// ==============================================================================
Serial.print(F("disable PSM completely = "));   Serial1.println(F("AT+CPSMS=0"));   
delay(150);
 if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A     
  Serial.println(input); 
}

 Serial.print(F("disable eDRX = "));   Serial1.println(F("AT+CEDRXS=0"));  
delay(150);
 if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A     
  Serial.println(input); 
}

Serial.print(F("DISABLE SLOW CLOCK / DEEP SLEEP  "));  Serial1.println("AT+CSCLK=0"); 
delay(150);
if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A
  Serial.println(input);
}

Serial.print(F("Save Settings  "));  Serial1.println("AT&W"); 
delay(200);
if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A
  Serial.println(input);
}
// ================================================================================


Serial.print(F(" Set to CAT-M1 only =  "));   Serial1.println("AT+CMNB=1");   
delay(150);
 if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A     AT+CPIN?
  Serial.println(input); 
}


Serial.print(F(" CPIN STATUS test = "));  Serial1.println("AT+CPIN?");  
delay(150);
 if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A     AT+CPIN?
  Serial.println(input); 
}

Serial.print(F(" TEXT MODE =   "));  Serial1.println("AT+CMGF=1");   
delay(150);
if (Serial1.available()) {
  String   input = Serial1.readString();  // Read incoming data from SIM7000A
  Serial.println(input);
}


Serial.print(F(" Use SIM Storage = "));  
Serial1.println("AT+CPMS=\"SM\",\"SM\",\"SM\"");   
delay(150);
if (Serial1.available()) {
  String input = Serial1.readString();
  Serial.println(input);
}



// Serial.print(F("  enable new message notification =   "));  
Serial.print(F("  enable new message notification =   "));  
Serial1.println("AT+CNMI=2,2,0,0");  //
delay(150);
if (Serial1.available()) {
    String input = Serial1.readString();
    input.trim();
    Serial.println(input);
}


Serial.print(F("  mode (LTE only) =   "));  Serial1.println("AT+CNMP=38");  
delay(150);
if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A
  Serial.println(input);
}

 Serial.print(F(" representing an operator present in the network =  "));  
 Serial1.println("AT+COPS?"); 
delay(150);
if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A
  Serial.println(input);
}

Serial.print(F("  Define PDP Context =   "));   Serial1.println("AT+CGDCONT?");   
delay(150);
if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A
  Serial.println(input); Serial.println(" ");
}

Serial.print(F("   network has currently indicated  =   "));
Serial1.println("AT+CEREG?");   
delay(150);
if (Serial1.available()) {
    String input = Serial1.readString();  // Read all incoming data
    Serial.println(input);
       // Remove whitespace and line endings
    input.trim();
       // Check if the response contains the registered status
    if (input.indexOf("+CEREG: 0,1") >= 0) {
        Serial.println("================= Yea Registered====================");
    } else if (input.indexOf("+CEREG: 0,0") >= 0) {
        Serial.println("================= NOT Registered====================");
    } else {
        Serial.println("================= Unknown Response====================");
    }
 }

Serial.print(F("  AT+CSQ Signal Quality Report =   "));  Serial1.println("AT+CSQ");  
delay(150);
if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A
  Serial.println(input); Serial.println(" ");
}

// Force re-register with network to re-negotiate no power saving
Serial1.println("AT+COPS=0");   // Automatic operator selection (forces re-attach)
delay(200);
if (Serial1.available()) {
    String input = Serial1.readString();  // Read incoming data from SIM7000A
  Serial.println(input); Serial.println(" ");
}


  Serial.println(F("End setup for the SIM7000 =================="));
  
  // Add some string numbers to the list for testing
  addStringNumber("4259412339");
 //  addStringNumber("4256815963");
  //  addStringNumber("4252205331");
 // Call the subroutine to print the list to the serial monitor
  printStringNumberList();

  resetfaults();  // resets stored fault conditions at code startup

  msg = ("[g2][h2][m51][n2][s6][t5][v1][x0][p500]  Resetting the TTS Module");
  text2speech();  // send message to TTS
  waitforspeech();

  Serial.println("sending 412 to pump control");
  sendHC12Message("412");  // Make sure the pump is off at tank control code start up;

  // ++++++++++++++++++ SET UP FOR WATER DETECTORS +++++++
  // Set all seven detector pins with internal pull-ups enabled.
  pinMode(6, INPUT_PULLUP);
  pinMode(7, INPUT_PULLUP);
  pinMode(22, INPUT_PULLUP);
  pinMode(24, INPUT_PULLUP);
  pinMode(26, INPUT_PULLUP);
  pinMode(28, INPUT_PULLUP);
  pinMode(30, INPUT_PULLUP);

  // +++++++++  SET UP FOR DECODER  +++++++++++++++++
  // set up variables
  pinMode(49, INPUT);  // from the dualtone detector
  String mykeypad = String(0);
  String action = String(0);

  // Set up for DTMF
  // set pins 50 - 53 to inputs:
  for (int j = 50; j <= 53; j++) {  // get data from pins 50-53
    pinMode(j, INPUT);
  }
  int ones = 0;
  int twos = 0;
  int fours = 0;
  int eights = 0;

  // +++++++++++  SET UP TO TRANSMITT  +++++++++++++++++++++
  pinMode(analogPin, OUTPUT);  // Set A2 as an output TO TURN ON THE TRANSMITTER

 
  //========  setup TTS  =====================
  ss.begin(115200);  // TTS DATA
  while (!Serial)
    ;
  delay(100);
  msg = ("[g2][h2][m51][n2][s6][t5][v1][x0][p500]  S M S Messaging setup complete");
  text2speech();
  waitforspeech();
  delay(250);

  // ====  Temp Humidity Pressure setup  =====
  Serial.println(F("BME680 async test"));

  // ===========================================================================

  if (!bme.begin(BME680_I2C_ADDRESS)) {
    Serial.println(F("Could not find a valid BME680 sensor, check wiring!"));
    while (1)
      ;
  }

  // ============================================================================

  // Set up oversampling and filter initialization
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150);  // 320*C for 150 ms
  //================  End Temp Humidity Pressure setup ========

  //=======  QUAKE setup ========
  // Serial.println("LIS3DH test!");

  if (!lis.begin(0x18)) {  // change this to 0x19 for alternative i2c address
    Serial.println(F("The LIS3DH Couldnt start"));
    while (1) yield();
  }
  // Serial.println("LIS3DH found!");

  lis.setRange(LIS3DH_RANGE_2_G);  // 2, 4, 8 or 16 G!

  lis.setDataRate(LIS3DH_DATARATE_400_HZ);
  //  Serial.print("Data rate set to: ");
  switch (lis.getDataRate()) {
    case LIS3DH_DATARATE_1_HZ: Serial.println("1 Hz"); break;
    case LIS3DH_DATARATE_10_HZ: Serial.println("10 Hz"); break;
    case LIS3DH_DATARATE_25_HZ: Serial.println("25 Hz"); break;
    case LIS3DH_DATARATE_50_HZ: Serial.println("50 Hz"); break;
    case LIS3DH_DATARATE_100_HZ: Serial.println("100 Hz"); break;
    case LIS3DH_DATARATE_200_HZ: Serial.println("200 Hz"); break;
    case LIS3DH_DATARATE_400_HZ: Serial.println("400 Hz"); break;

    case LIS3DH_DATARATE_POWERDOWN: Serial.println("Powered Down"); break;
    case LIS3DH_DATARATE_LOWPOWER_5KHZ: Serial.println("5 Khz Low Power"); break;
    case LIS3DH_DATARATE_LOWPOWER_1K6HZ: Serial.println("16 Khz Low Power"); break;
  }

  // <<< ADDED: Disable watchdog at start of setup to prevent loops
  MCUSR = 0;
  wdt_disable();
}

// %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
// =================  END VOID SETUP
// %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


//  ******#############################################################################
// ============================ VOID LOOP =========================
// #####################################################################################

void loop() {  

  displaydetectors();  // <<< CHANGED - pump control runs every pass now (verbose=false: no printing)

  Serial.print(F("   I am alive  "));
  Serial.print(F(" Pump Status is   "));
  Serial.println(pumpStat);
  Serial.print(FS1Main);
  Serial.print("  ");
  Serial.print(FS2Main);
  Serial.print("  ");
  Serial.print(FS3Main);
  Serial.print("  ");
  Serial.print(FS4Main);
  Serial.print("  ");
  Serial.print(FS5Main);
  Serial.print("  ");
  Serial.print(FS1Pump);
  Serial.print("  ");
  Serial.print(FS2Pump);
  Serial.print("  ");
  Serial.print(FS3Pump);
  Serial.print("  ");
  Serial.print(FaultFlag);
   Serial.print("  ");
  Serial.println(FaultFlagMain);

/* if ((FaultFlagMain == 1) && (FS1Main == 0) && (FS2Main == 0) && (FS3Main == 0) && (FS4Main == 0) 
    && (FS5Main == 0) && (FS1Pump == 0) && (FS2Pump == 0) 
    && (FS3Pump == 0) && (FaultFlag == 0)) {FaultFlag = 1;}
*/

// Set FaultFlagMain if any fault flag is active
if (FS1Main == 1 || FS2Main == 1 || FS3Main == 1 || FS4Main == 1
    || FS5Main == 1 || FS1Pump == 1 || FS2Pump == 1
    || FS3Pump == 1 || FaultFlag == 1) {
    FaultFlagMain = 1;
} else {
       faultReportSent = false;  // <-- reset when all faults clear
}

// Only turn pump off and report if fault is active
if (FaultFlagMain == 1) {
    if (pumpStat == "ON") {
        PumpOff();
        pumpStat = "OFF";  // ensure it only fires once
    }

    if (FaultTimer >= FaultReportTimer && !faultReportSent) {
        faultReportSent = true;   // prevent repeat firing
        sendSMSFaultReport();
        FaultTimer = 0;
    }
}

  //  automated check for faults  *************========****
  TimerMillis = millis();
   TimerMillis = ((TimerMillis / 1000) / 60);  Serial.print(F("Check for Faults at ")); Serial.print(FaultCheckTimer); Serial.print(F(" Min.  ")); Serial.println(TimerMillis);
  if (TimerMillis >= FaultCheckTimer) {
    // deleteAllSMS();
    FaultStatus();
    msg = ("Checking for pump systems faults");
    text2speech();  // send message to TTS
    waitforspeech();
    sendHC12Message("777");  // run fault status at the pump
    resetmillistimer();
  }

// RRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRR
   // Received data from Pump Control (Non-Blocking Version)
  
 
  if (HC12.available() > 0) {
    
    // Read available bytes into a buffer
    String input = "";
    while (HC12.available() > 0) {
      char c = HC12.read();
      input += c;
      delay(1); // Small delay to allow buffer to fill
    }
    
    input.trim();
    
// *********************************************************************************
// Flush the HC-12 serial buffer completely
while (HC12.available()) {
    HC12.read();  // Read and discard every byte
}
// *********************************************************************************


    // Clear the HC12 timeout flag - we got a response!
    elapsedTime = 0;
    HC12TimerFlag = 0;
    HC12TimeoutCount = 0;  // Reset timeout counter on successful reception
    
    unsigned long responseTime = millis() - HC12TimerMillis;
    Serial.print(F("HC12 RECEIVED: "));
    Serial.print(input);
    Serial.print(F(" Response time: "));
    Serial.print(responseTime);
    Serial.println(F(" ms"));
    
    msg = ("From the Pump " + (input));
    sendSMS(number, input);

    if(input == "Pump is ON"){pumpStat = "ON";}
    if(input == "Pump is OFF"){pumpStat = "OFF";}

    // received faults from Pump Control
    if (input.indexOf("FS1Pump") != -1) {
      FS1Pump = 1; 
      //  sendSMSFaultReport();
      if (pumpStat == "ON") { PumpOff(); }
    }


    if (input.indexOf("FS2Pump") != -1) {
      FS2Pump = 1;
    //      sendSMSFaultReport();
      if (pumpStat == "ON") { PumpOff(); }
    }

if (input.indexOf("No PUMP Faults Found") != -1) {
  FS1Pump = 0;  FS2Pump = 0;  FS3Pump = 0;
}
  }


    Serial.print(FS1Pump);
    Serial.print("  ");
    Serial.print(FS2Pump);
    Serial.print("  ");
    Serial.println(FS3Pump);

    if (input == "412") {  // { PumpOff(); }
      pumpStat = ("OFF");
    msg = (("[g2] [h2] [m51] [n2] [s6] [t5] [v1] [x0] [p500]") + (input));
    text2speech();
    waitforspeech();

    finalKeyEntry = ("0");
  }
// RRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRR



  //    *************************  Send SMS Keyboard entry  *******************
  // Send an SMS by typing in the Serial Monitor
  if (Serial.available()) {
    String input = Serial.readString();
    Serial1.println(input);
  sendSMS(number, input);  // Replace with recipient phone number
  }
  //    *************************  END Send SMS Keyboard entry  *******************

  if (keepAliveState == KA_IDLE && recoveryState == REC_IDLE) {
    static String smsRxBuffer = "";
    static unsigned long smsRxLastByteMs = 0;

    while (Serial1.available()) {
      smsRxBuffer += (char)Serial1.read();
      smsRxLastByteMs = millis();
      if (smsRxBuffer.length() > 500) {
        smsRxBuffer = smsRxBuffer.substring(250);  // bound memory usage
      }
    }

    if (smsRxBuffer.length() > 0 && (millis() - smsRxLastByteMs >= 60)) {
      receiveSMS(smsRxBuffer);
      smsRxBuffer = "";
    }
  }

  tonedetector();
  if (tonedetect == 1) {
    FRSTimer = 0;
        readinput();
    acc();
    Serial.print(F("KeyEntry = "));
    Serial.println(KeyEntry);
    Serial.print(F("check for finalKeyEntry  encoder info   "));
    Serial.println(finalKeyEntry);
      }

  if (finalKeyEntry == "3") { weather(); }

  if (finalKeyEntry == "1") { waterdetectors(); }

   if (finalKeyEntry == "7") { sendHC12Message("777"); }  // Get Fault Status from Pump

  if (finalKeyEntry == "8") {  // Get All Fault Status from Control System
    FaultStatus();
    msg = ("Checking for pump systems faults");
    text2speech();  // send message to TTS
    waitforspeech();
    sendHC12Message("777");  // run fault status at the pump
  }

  if (finalKeyEntry == "9") { evalfaults(); }  // Describe the faults

  String finalKey = String(finalKeyEntry);
  if (finalKey == "4") { StatusLoop(); }  // Main controller status
  if (finalKey == "411") { PumpOn(); }    // sendHC12Message("411");pumpStat = "ON"; Serial.println(pumpStat); }
  if (finalKey == "412") { PumpOff(); }   // pumpStat = "OFF";   //////////////*!!!!!!!!!
  if (finalKey == "414") { PumpOff(); FaultFlagMain = 1; FaultTimer = FaultReportTimer; Serial.println(F(" Main Fault Flag set by System Manager ")); } 
   if (finalKey == "415") { PumpOff(); FaultFlagMain = 0; FaultTimer = FaultReportTimer; Serial.println(F(" Main Fault Flag Rset by System Manager ")); } 

// ==================== SOFTWARE RESET FUNCTION ====================
  if (finalKey == "416")  { softwareReset(); }
  if (finalKey == "515") { sendHC12Message("515"); }  // Reset Pump Controller Software


  if (finalKey == "2") {
  startRecovery();
  msg = "[p500]Running Strong Recovery";
    text2speech();  // send message to TTS
    waitforspeech();
    deleteAllSMS();  msg = "Running Strong Recovery";
    sendSMS(number, msg); deleteAllSMS();
  }

  if (finalKey == "5") { sendHC12Message("499"); }  // Get Pump Control Status

  if (finalKey == "413") {
    Serial.print(F("resetting stored fault conditions"));
    resetfaults();
  }

if (finalKey == "505") { sendHC12Message("505"); }  // Get Pump ON OFF  Status
if (finalKey == "513") { sendHC12Message("513"); }  // Reset Pump EEProm

  //  =============================   
  finalKeyEntry = ("");
  mykeypad = ("");



if (FaultFlagMain == 1) {
       FaultTimer = (FaultTimer + 1);
  }  else {
    FaultTimer = 0;  // always reset when no fault active
}
    Serial.print(F("FaultTimer   "));  Serial.println(FaultTimer);


  if (SMSTimer <= SMSTimerMute) {
    SMSTimer = (SMSTimer + 1);}
  Serial.print(F("SMSTimer   "));
  Serial.println(SMSTimer);


 if (FRSTimer <= FRSTimerMute) {
    FRSTimer = (FRSTimer + 1);}
  Serial.print(F("FRSTimer   "));
  Serial.println(FRSTimer);


      Serial.print(F("HC12 TIMEOUT Time Elapsed: "));
      Serial.print(elapsedTime); 
      Serial.print(F("   HC12 TIMEOUT Time Max ")); Serial.println(HC12TimeoutMax);

      Serial.print(F("milli sec, Count: "));
      Serial.print(HC12TimeoutCount);
      Serial.print(F("   Max Timeouts ")); Serial.println(HC12MaxTimeouts);


// BBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBB
Serial.print(F("KeepAlive state: "));
Serial.print((int)keepAliveState);
Serial.print(F("  elapsed(ms): "));
Serial.println(millis() - keepAliveLastRunMs);

// 10-minute non-blocking keep-alive trigger
if (keepAliveState == KA_IDLE && (millis() - keepAliveLastRunMs >= KEEP_ALIVE_INTERVAL_MS)) {
  startKeepAliveCycle();
}
runKeepAliveStateMachine();
// BBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBB

// DDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDD
// ============= STRONG RECOVERY (non-blocking state machine) =================
// Only entered by explicit trigger paths (manual command or keep-alive soft re-attach failure).
runRecoveryStateMachine();

  // DDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDD

// HHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHH
  // ===== HC12 Timeout Detection =====
 
 if (HC12TimerFlag == 1) {
    elapsedTime = millis() - HC12TimerMillis;
    
    if (elapsedTime > HC12TimeoutMax) {
        HC12TimeoutCount++;
        
        Serial.print(F("HC12 TIMEOUT! Elapsed: "));
        Serial.print(elapsedTime);
        Serial.print(F(" ms, Count: "));
        Serial.println(HC12TimeoutCount);
        
        // Reset timer to check again after another HC12TimeoutMax period
        // Do NOT clear HC12TimerFlag - keep checking!
        HC12TimerMillis = millis();  // restart the timeout window
        
        if (HC12TimeoutCount >= HC12MaxTimeouts) {
            Serial.println(F("HC12 COMMUNICATION FAILURE - Multiple Timeouts!"));
            
            FS3Pump = 1;
            // SMSTimer = 0; FRSTimer=0;
            // FaultTimer = FaultReportTimer;
            
            msg = "HC12 Communication Timeout - Pump Control Unreachable";
            deleteAllSMS();
            sendSMS(number, msg);
            msg = "[p500]HC12 Communication Timeout - Pump Control Unreachable";
            text2speech();
            waitforspeech();
            
            // Reset counter AND flag after reporting fault
            HC12TimeoutCount = 0;
            HC12TimerFlag = 0;  // stop checking until next sendHC12Message()
        }
    }
}
 

// HHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHH

 delay(1);
}

// ######################################################################
// ==========================  End VOID LOOP  =======================
// ######################################################################



// ==================== SOFTWARE RESET FUNCTION ====================
void softwareReset() {
  Serial.println(F("Performing hard reset via Watchdog Timer..."));
  wdt_enable(WDTO_15MS);  // Short timeout
  while (true) {}         // Hang and let watchdog reset the board
}
