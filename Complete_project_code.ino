#include <MFRC522.h>
#include <MFRC522Extended.h>
#include <deprecated.h>
#include <require_cpp11.h>

/*
  =========================================================
  SMART PARKING WITH BILLING SYSTEM  (LCD-ONLY VERSION)
  =========================================================
  Modules used:
   - RFID  (MFRC522)   : RST=D9, SDA/SS=D10, MOSI=11, MISO=12, SCK=13
   - RTC   (DS3231)    : I2C  A4=SDA, A5=SCL
   - Servo (Gate)      : Signal = D7   (0 deg = closed, 90 deg = open)
   - LCD 16x2 (I2C)    : I2C  A4=SDA, A5=SCL   (addr 0x27)
   - IR1 (Outer sensor): OUT = D5
   - IR2 (Inner sensor): OUT = D4

  LOGIC SUMMARY
  ---------------------------------------------------------
  GATE (flag1 / flag2 logic — whichever sensor triggers FIRST sets direction):
   - IR1 triggers first  -> ENTRY: gate opens immediately (if a slot is free)
   - IR2 triggers first  -> EXIT : gate opens ONLY if a card was already
                                   scanned for exit ("authorized"); otherwise
                                   shows "Scan Card To Exit" and stays shut
   - Once BOTH sensors have been crossed (flag1==1 && flag2==1) -> gate closes

  RFID / BILLING (all shown on the 16x2 LCD, one screen at a time):
   1. Driver scans RFID card (new UID)      -> store entry time, slot count++
   2. Same card scanned again (already in)  -> calculate duration & charge,
      shows Entry Time, then Exit Time, then Duration, then Charge
      (each held for a couple seconds), slot count--,
      marks exit as "authorized" so IR2 will open the gate next
   3. Parking full (3 slots)                -> LCD "Parking Full!" on IR1 trigger
  ---------------------------------------------------------
*/

#include <SPI.h>
#include <MFRC522.h>
#include <Wire.h>
#include <RTClib.h>
#include <Servo.h>
#include <LiquidCrystal_I2C.h>

// ---------------- PIN DEFINITIONS ----------------
#define RST_PIN   9
#define SS_PIN    10
#define SERVO_PIN 7
#define IR1_PIN   5     // outer sensor
#define IR2_PIN   4     // inner sensor
#define RED_LED_PIN  3  // ON during entry
#define BLUE_LED_PIN 2  // ON during exit

// ---------------- IR SENSOR LOGIC ----------------
// Most IR obstacle modules output LOW when they detect an object.
// Some (especially cheap/generic ones) output HIGH instead.
// If your gate isn't responding to IR1/IR2, flip this to false and re-upload.
#define IR_ACTIVE_LOW true

// Turn this on to see raw IR pin readings in Serial Monitor (9600 baud)
// while testing. Turn off (false) once everything works correctly.
#define DEBUG_IR true

// ---------------- OBJECTS ----------------
MFRC522 mfrc522(SS_PIN, RST_PIN);
RTC_DS3231 rtc;
Servo gateServo;

#define LCD_ADDR 0x27
LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);

// ---------------- PARKING CONFIG ----------------
#define MAX_SLOTS      3
#define RATE_PER_MIN   2      // currency units charged per minute

struct ParkedVehicle {
  byte uid[4];
  byte uidSize;
  DateTime entryTime;
  bool occupied;
};

ParkedVehicle slots[MAX_SLOTS];
int parkedCount = 0;

// ---------------- GATE LOGIC (flag-based) ----------------
// flag1 = a vehicle has triggered IR1 (outer sensor) in the current gate cycle
// flag2 = a vehicle has triggered IR2 (inner sensor) in the current gate cycle
// Whichever sensor triggers FIRST decides the direction:
//   IR1 first -> ENTRY   (gate opens immediately, if a slot is free)
//   IR2 first -> EXIT    (gate opens only if a card was already scanned = "authorized")
// Gate closes once BOTH flags become 1 (vehicle has fully crossed through).
int flag1 = 0;
int flag2 = 0;
bool waitMsgShown = false; // prevents spamming the "please wait" message every loop

enum ExitPhase { EXIT_NONE, EXIT_AUTHORIZED };
ExitPhase exitPhase = EXIT_NONE;
bool gateOpen = false;

// UID of the vehicle currently doing the exit-authorized flow (for reference/logging)
byte exitUID[4];
byte exitUIDSize = 0;

// Set to true right after a car has physically driven through the entry gate
// (flag1 && flag2 completed as an ENTRY cycle). Only while this is true will
// an unmatched card scan be accepted as a new registration. Any other
// unmatched card scan (e.g. a random/unregistered card) will be rejected
// with an error instead of silently creating a phantom entry.
bool awaitingEntryCardScan = false;

bool irTriggered(int pin) {
  int raw = digitalRead(pin);
  return IR_ACTIVE_LOW ? (raw == LOW) : (raw == HIGH);
}

// Previous-state tracking so we react only to a FRESH sensor trigger
// (not-triggered -> triggered), not to the sensor staying triggered while
// the same vehicle is still physically sitting across the beam.
bool ir1Prev = false;
bool ir2Prev = false;

// =========================================================
void setup() {
  Serial.begin(9600);

  // ---- I2C bus ----
  Wire.begin();
  delay(250);

  // ---- LCD ----
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("Starting Up...");
  delay(1000);

  // ---- SPI / RFID ----
  SPI.begin();
  mfrc522.PCD_Init();

  // ---- RTC ----
  if (!rtc.begin()) {
    Serial.println("RTC not found! Check A4/A5 wiring.");
  }
  if (rtc.lostPower()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    Serial.println("RTC had lost power -- time reset to compile time.");
  }

  // Print current RTC time so you can verify accuracy every boot
  DateTime bootTime = rtc.now();
  Serial.print("RTC current time: ");
  Serial.print(bootTime.year());  Serial.print('-');
  Serial.print(bootTime.month()); Serial.print('-');
  Serial.print(bootTime.day());   Serial.print(' ');
  Serial.print(bootTime.hour());  Serial.print(':');
  Serial.print(bootTime.minute());Serial.print(':');
  Serial.println(bootTime.second());

  // ---- Servo ----
  gateServo.attach(SERVO_PIN);
  closeGate();

  // ---- IR sensors ----
  pinMode(IR1_PIN, INPUT);
  pinMode(IR2_PIN, INPUT);

  // ---- LEDs ----
  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(BLUE_LED_PIN, OUTPUT);
  digitalWrite(RED_LED_PIN, LOW);
  digitalWrite(BLUE_LED_PIN, LOW);

  showIdleLCD();

  Serial.println("Smart Parking System Ready.");
}

// =========================================================
void loop() {
  handleGate();
  handleRFID();
}

// ---------------- Gate handler (flag1 / flag2 logic) ----------------
void handleGate() {

#if DEBUG_IR
  static int lastR1 = -1, lastR2 = -1;
  int r1 = digitalRead(IR1_PIN);
  int r2 = digitalRead(IR2_PIN);
  if (r1 != lastR1) { Serial.print("IR1 raw = "); Serial.println(r1); lastR1 = r1; }
  if (r2 != lastR2) { Serial.print("IR2 raw = "); Serial.println(r2); lastR2 = r2; }
#endif

  bool ir1Now = irTriggered(IR1_PIN);
  bool ir2Now = irTriggered(IR2_PIN);
  bool ir1Edge = (ir1Now && !ir1Prev);   // fresh trigger only, not held-state
  bool ir2Edge = (ir2Now && !ir2Prev);

  // ---- IR1 (outer sensor) ----
  if (ir1Edge) {
    if (flag1 == 0) {
      if (flag2 == 1) {
        // An exit is already in progress (IR2 fired first) -- this IR1 trigger
        // is that same car finishing its exit, NOT a new entry. Always allow it.
        flag1 = 1;
        waitMsgShown = false;
      } else if (exitPhase == EXIT_AUTHORIZED) {
        // An exit is authorized and waiting to begin, but IR1 fired instead
        // of IR2. The gate for an authorized exit must ONLY be opened by
        // IR2 (the inner sensor) -- so this IR1 trigger is ignored entirely.
        // (No entry logic runs here, and the gate stays closed.)
      } else if (parkedCount < MAX_SLOTS) {
        // Genuine new entry attempt
        flag1 = 1;
        waitMsgShown = false;
        openGate();
        digitalWrite(RED_LED_PIN, HIGH);
        lcdMessage("Gate Open", "Car Entering...", 0);
      } else {
        lcdMessage("Parking Full!", "Try again later", 2000);
        showIdleLCD();
      }
    } else if (flag2 == 0) {
      // flag1 already claimed by the current cycle, and no exit is closing out
      // yet -> this is a DIFFERENT vehicle also at IR1 while the gate is busy.
      if (!waitMsgShown) {
        lcdMessage("Other Vehicle", "Entering, Wait..", 2000);
        waitMsgShown = true;
      }
    }
  }

  // ---- IR2 (inner sensor) ----
  if (ir2Edge) {
    if (flag2 == 0) {
      flag2 = 1;

      if (flag1 == 1) {
        // An entry is already in progress (IR1 fired first) -- this IR2 trigger
        // is that same car finishing its entry, NOT a new exit. Always allow it.
        waitMsgShown = false;
      } else {
        // IR2 triggered first -> this is an EXIT attempt
        if (exitPhase == EXIT_AUTHORIZED) {
          openGate();
          digitalWrite(BLUE_LED_PIN, HIGH);
          lcdMessage("Gate Open", "Car Exiting...", 0);
          waitMsgShown = false;
        } else if (parkedCount == 0) {
          // Nothing is parked at all -- there's no vehicle that could be exiting
          flag2 = 0;
          lcdMessage("Parking is", "Empty", 2000);
          showIdleLCD();
        } else {
          // No card scanned yet -> not allowed to exit, cancel this trigger
          flag2 = 0;
          lcdMessage("Scan Card", "To Exit", 2000);
          showIdleLCD();
        }
      }
    } else if (flag1 == 0) {
      // flag2 already claimed by the current cycle, and no entry is closing out
      // yet -> this is a DIFFERENT vehicle also at IR2 while the gate is busy.
      if (!waitMsgShown) {
        lcdMessage("Other Vehicle", "Exiting, Wait..", 2000);
        waitMsgShown = true;
      }
    }
  }

  // ---- Vehicle has crossed BOTH sensors -> close the gate ----
  if (flag1 == 1 && flag2 == 1) {
    delay(1000);
    closeGate();

    if (exitPhase == EXIT_AUTHORIZED) {
      exitPhase = EXIT_NONE;
      digitalWrite(BLUE_LED_PIN, LOW);
      lcdMessage("Car Exited", "Thank You!", 2000);
      flag1 = 0;
      flag2 = 0;
      showIdleLCD();
    } else {
      digitalWrite(RED_LED_PIN, LOW);
      lcdMessage("Car Entered", "", 2000);
      awaitingEntryCardScan = true; // car just entered, expects a card scan next
      lcdMessage("Scan Card", "For Entry Time", 0); // stays until card is scanned
      flag1 = 0;
      flag2 = 0;
      // NOTE: no showIdleLCD() here on purpose -- the "Scan Card" message
      // must stay on screen until handleRFID() overwrites it after a scan.
    }
  }

  // Remember this loop's sensor states so next loop can detect fresh edges only.
  ir1Prev = ir1Now;
  ir2Prev = ir2Now;
}

// ---------------- RFID handling ----------------
void handleRFID() {
  if (!mfrc522.PICC_IsNewCardPresent()) return;
  if (!mfrc522.PICC_ReadCardSerial()) return;

  // ---- System busy: a gate cycle is actively in progress for another
  // vehicle (waiting for the paired IR sensor to finish it). Reject this
  // scan so it can't interfere with the vehicle currently crossing.
  if (flag1 == 1 || flag2 == 1) {
    lcdMessage("Line Busy", "Please Wait...", 2000);
    showIdleLCD();
    mfrc522.PICC_HaltA();
    mfrc522.PCD_StopCrypto1();
    return;
  }

  byte uid[4];
  byte uidSize = mfrc522.uid.size > 4 ? 4 : mfrc522.uid.size;
  for (byte i = 0; i < uidSize; i++) uid[i] = mfrc522.uid.uidByte[i];

  int idx = findVehicle(uid, uidSize);

  // ---- Card already in use by a currently-parked vehicle, but the system
  // is expecting a NEW entry scan right now (a different car just crossed
  // the gate). One card can only be tied to one vehicle at a time, so this
  // is rejected -- the previous vehicle must exit with this card first.
  if (idx != -1 && awaitingEntryCardScan) {
    lcdMessage("Card Already", "Scanned!", 2000);
    lcdMessage("Use Another", "Card", 2500);
    showIdleLCD();
    mfrc522.PICC_HaltA();
    mfrc522.PCD_StopCrypto1();
    return;
  }

  if (idx == -1) {
    // ---- Unmatched card: only valid as a NEW ENTRY if a car just
    // physically drove through the entry gate and is awaiting its scan.
    // Otherwise this is an unrecognized/wrong card -> reject with an error.
    if (!awaitingEntryCardScan) {
      if (parkedCount == 0) {
        lcdMessage("Parking is", "Empty", 2000);
      } else {
        lcdMessage("Invalid Card!", "Not Registered", 2500);
      }
      showIdleLCD();
      mfrc522.PICC_HaltA();
      mfrc522.PCD_StopCrypto1();
      return;
    }

    int freeIdx = findFreeSlot();
    if (freeIdx == -1) {
      lcdMessage("Parking Full!", "Cannot Register", 2000);
      showIdleLCD();
    } else {
      memcpy(slots[freeIdx].uid, uid, uidSize);
      slots[freeIdx].uidSize = uidSize;
      slots[freeIdx].entryTime = rtc.now();
      slots[freeIdx].occupied = true;
      parkedCount++;
      awaitingEntryCardScan = false; // this car is now registered

      char buf[17];
      sprintf(buf, "Slot %d Booked", freeIdx + 1);
      lcdMessage("Entry Recorded", buf, 2000);

      sprintf(buf, "%02d:%02d:%02d", slots[freeIdx].entryTime.hour(),
                                      slots[freeIdx].entryTime.minute(),
                                      slots[freeIdx].entryTime.second());
      lcdMessage("Entry Time:", buf, 2000);
      showIdleLCD();
    }
  } else {
    // ---- EXIT: same card scanned again ----
    DateTime entryT = slots[idx].entryTime;
    DateTime exitT  = rtc.now();

    long durationSec = exitT.unixtime() - entryT.unixtime();
    if (durationSec < 0) durationSec = 0;
    long minutes = durationSec / 60;
    if (durationSec % 60 != 0) minutes++;   // round up partial minute
    if (minutes == 0) minutes = 1;          // minimum 1 minute charge
    long charge = minutes * RATE_PER_MIN;

    showBillOnLCD(entryT, exitT, minutes, charge);

    // free the slot
    slots[idx].occupied = false;
    parkedCount--;

    // remember UID + authorize exit gate
    memcpy(exitUID, uid, uidSize);
    exitUIDSize = uidSize;
    exitPhase = EXIT_AUTHORIZED;

    lcdMessage("Exit Approved", "Proceed to Gate", 2000);
    showIdleLCD();
  }

  mfrc522.PICC_HaltA();
  mfrc522.PCD_StopCrypto1();
}

// =========================================================
// ---------------- Helper: slot search ----------------
int findVehicle(byte* uid, byte size) {
  for (int i = 0; i < MAX_SLOTS; i++) {
    if (slots[i].occupied && slots[i].uidSize == size) {
      bool match = true;
      for (byte j = 0; j < size; j++) {
        if (slots[i].uid[j] != uid[j]) { match = false; break; }
      }
      if (match) return i;
    }
  }
  return -1;
}

int findFreeSlot() {
  for (int i = 0; i < MAX_SLOTS; i++) {
    if (!slots[i].occupied) return i;
  }
  return -1;
}

// ---------------- Gate control ----------------
void openGate() {
  gateServo.write(90);
  gateOpen = true;
}

void closeGate() {
  gateServo.write(0);
  gateOpen = false;
}

// ---------------- LCD helpers ----------------
void lcdMessage(String line1, String line2, unsigned long holdMs) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);
  if (holdMs > 0) delay(holdMs);
}

void showIdleLCD() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Smart Parking");
  lcd.setCursor(0, 1);
  lcd.print("Slots Free: ");
  lcd.print(MAX_SLOTS - parkedCount);
}

// Shows entry time, exit time, duration, and charge all together on the
// 16x2 LCD in one compact screen:
//   Line 1: "In14:32 Out14:47"   (8 + 8 = 16 chars, fits exactly)
//   Line 2: "T:15m Rs:30"        (duration in minutes + charge)
void showBillOnLCD(DateTime entryT, DateTime exitT, long minutes, long charge) {
  char line1[17];
  char line2[17];

  sprintf(line1, "In%02d:%02d Out%02d:%02d",
          entryT.hour(), entryT.minute(),
          exitT.hour(), exitT.minute());

  sprintf(line2, "T:%ldm Rs:%ld", minutes, charge);

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(line1);
  lcd.setCursor(0, 1);
  lcd.print(line2);
  delay(4000);   // hold long enough for the driver to read it
}
