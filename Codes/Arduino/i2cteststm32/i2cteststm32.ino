#include <SPI.h>

// MAX7219 SPI Pins
#define MAX_MOSI PB5
#define MAX_SCK  PB3
#define MAX_LOAD PB4

// MCP23017 Bit-Banged I2C Pins
#define SCL_PIN PB6
#define SDA_PIN PB7

inline void I2C_Delay() { delayMicroseconds(10); }

void max7219Write(uint8_t reg, uint8_t data) {
  digitalWrite(MAX_LOAD, LOW);
  SPI.transfer(reg);
  SPI.transfer(data);
  digitalWrite(MAX_LOAD, HIGH);
}

void showCode(int num) {
  max7219Write(0x01, (num / 100) % 10);
  max7219Write(0x02, (num / 10) % 10);
  max7219Write(0x03, num % 10);
}

void I2C_Start() {
  digitalWrite(SDA_PIN, HIGH); I2C_Delay();
  digitalWrite(SCL_PIN, HIGH); I2C_Delay();
  digitalWrite(SDA_PIN, LOW);  I2C_Delay();
  digitalWrite(SCL_PIN, LOW);  I2C_Delay();
}

void I2C_Stop() {
  digitalWrite(SDA_PIN, LOW);  I2C_Delay();
  digitalWrite(SCL_PIN, HIGH); I2C_Delay();
  digitalWrite(SDA_PIN, HIGH); I2C_Delay();
}

bool I2C_WriteByte(uint8_t data) {
  for (int i = 7; i >= 0; i--) {
    digitalWrite(SDA_PIN, (data & (1U << i)) ? HIGH : LOW);
    I2C_Delay(); digitalWrite(SCL_PIN, HIGH);
    I2C_Delay(); digitalWrite(SCL_PIN, LOW);
    I2C_Delay();
  }
  digitalWrite(SDA_PIN, HIGH); I2C_Delay();
  digitalWrite(SCL_PIN, HIGH); I2C_Delay();
  bool ack = (digitalRead(SDA_PIN) == LOW);
  digitalWrite(SCL_PIN, LOW);  I2C_Delay();
  return ack;
}

uint8_t I2C_ReadByte() {
  uint8_t data = 0;
  digitalWrite(SDA_PIN, HIGH);
  for (int i = 7; i >= 0; i--) {
    I2C_Delay(); digitalWrite(SCL_PIN, HIGH);
    I2C_Delay();
    if (digitalRead(SDA_PIN) == HIGH) data |= (1U << i);
    digitalWrite(SCL_PIN, LOW);
  }
  digitalWrite(SDA_PIN, HIGH); I2C_Delay();
  digitalWrite(SCL_PIN, HIGH); I2C_Delay();
  digitalWrite(SCL_PIN, LOW);  I2C_Delay();
  return data;
}

void setup() {
  // Init MAX7219
  pinMode(MAX_LOAD, OUTPUT);
  digitalWrite(MAX_LOAD, HIGH);
  SPI.setMOSI(MAX_MOSI);
  SPI.setSCLK(MAX_SCK);
  SPI.begin();
  max7219Write(0x0F, 0x00);
  max7219Write(0x0C, 0x01);
  max7219Write(0x0B, 0x02);
  max7219Write(0x09, 0x07);
  max7219Write(0x0A, 0x08);
  showCode(0);

  // Init Bit-Banged I2C
  pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
  pinMode(SDA_PIN, OUTPUT_OPEN_DRAIN);
  GPIOB->PUPDR &= ~((3U << (6 * 2)) | (3U << (7 * 2)));
  GPIOB->PUPDR |=  ((1U << (6 * 2)) | (1U << (7 * 2)));
  digitalWrite(SCL_PIN, HIGH);
  digitalWrite(SDA_PIN, HIGH);
}

void loop() {
  int statusCode = 0;

  for (uint8_t addr = 0x20; addr <= 0x27; addr++) {
    I2C_Start();
    bool ack = I2C_WriteByte((addr << 1) | 0);
    I2C_Stop();

    if (ack) {
      // Configure outputs & turn ON
      I2C_Start(); I2C_WriteByte(addr << 1); I2C_WriteByte(0x00); I2C_WriteByte(0x00); I2C_Stop();
      I2C_Start(); I2C_WriteByte(addr << 1); I2C_WriteByte(0x01); I2C_WriteByte(0x00); I2C_Stop();
      I2C_Start(); I2C_WriteByte(addr << 1); I2C_WriteByte(0x12); I2C_WriteByte(0xFF); I2C_Stop();
      I2C_Start(); I2C_WriteByte(addr << 1); I2C_WriteByte(0x13); I2C_WriteByte(0xFF); I2C_Stop();

      // Read back IODIRB (0x01)
      I2C_Start(); I2C_WriteByte(addr << 1); I2C_WriteByte(0x01);
      I2C_Start(); I2C_WriteByte((addr << 1) | 1);
      uint8_t dirB = I2C_ReadByte();
      I2C_Stop();

      // Code: [2][addr offset 0..7][1 if IODIRB==0x00, else 9 if reset]
      statusCode = 200 + ((addr - 0x20) * 10) + ((dirB == 0x00) ? 1 : 9);
      break;
    }
  }

  showCode(statusCode);
  delay(200);
}
