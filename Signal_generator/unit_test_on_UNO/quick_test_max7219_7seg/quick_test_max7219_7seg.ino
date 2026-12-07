#include <SPI.h>

#define CS 10

void sendData(byte address, byte data) {
  digitalWrite(CS, LOW);
  SPI.transfer(address);
  SPI.transfer(data);
  digitalWrite(CS, HIGH);
}

void setup() {
  pinMode(CS, OUTPUT);
  SPI.begin();

  // MAX7219 setup
  sendData(0x09, 0xFF);  // Decode mode
  sendData(0x0A, 0x08);  // Brightness
  sendData(0x0B, 0x07);  // Scan limit: DIG0-DIG7
  sendData(0x0C, 0x01);  // Normal operation
  sendData(0x0F, 0x00);  // Display test OFF

  // Initially blank
  for (byte i = 1; i <= 8; i++)
    sendData(i, 0x0F);
}

void loop() {

  // Test DIG0: display 1 to 8
  for (byte n = 1; n <= 8; n++) {
    sendData(1, n);       // Register 1 = DIG0
    delay(1000);
  }

  // Turn DIG0 OFF
  sendData(1, 0x0F);
  delay(3000);

  // Test digit selection:
  // Put different numbers on DIG0-DIG7
  for (byte digit = 1; digit <= 8; digit++) {
    sendData(digit, digit);
  }

  delay(3000);

  // Clear all digits before repeating
  for (byte i = 1; i <= 8; i++)
    sendData(i, 0x0F);

  delay(500);
}
