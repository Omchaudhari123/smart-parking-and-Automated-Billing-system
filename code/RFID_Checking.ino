#include <SPI.h>
#include <MFRC522.h>

#define RST_PIN 9
#define SS_PIN  10

MFRC522 mfrc522(SS_PIN, RST_PIN);

void setup() {
  
  Serial.begin(9600);
  while (!Serial);      // wait for Serial Monitor (needed on some boards)
  SPI.begin();          // init SPI bus
  mfrc522.PCD_Init();   // init MFRC522
  delay(4);
  mfrc522.PCD_DumpVersionToSerial(); // show reader firmware version
  Serial.println("Scan a card/tag...");
}

void loop() {
  // Look for new card
  if (!mfrc522.PICC_IsNewCardPresent()) {
    return;
  }

  // Select the card
  if (!mfrc522.PICC_ReadCardSerial()) {
    return;
  }

  // Print UID
  Serial.print("Card UID: ");
  String uidStr = "";
  for (byte i = 0; i < mfrc522.uid.size; i++) {
    uidStr += (mfrc522.uid.uidByte[i] < 0x10 ? "0" : "");
    uidStr += String(mfrc522.uid.uidByte[i], HEX);
    if (i != mfrc522.uid.size - 1) uidStr += ":";
  }
  uidStr.toUpperCase();
  Serial.println(uidStr);

  // Print card type
  MFRC522::PICC_Type piccType = mfrc522.PICC_GetType(mfrc522.uid.sak);
  Serial.print("Card type: ");
  Serial.println(mfrc522.PICC_GetTypeName(piccType));

  // Halt PICC and stop encryption
  mfrc522.PICC_HaltA();
  mfrc522.PCD_StopCrypto1();

  delay(500);
}
