#define DIN   11
#define CLK   13
#define LOAD  4

void maxWrite(byte reg, byte data)
{
  digitalWrite(LOAD, LOW);

  shiftOut(DIN, CLK, MSBFIRST, reg);
  shiftOut(DIN, CLK, MSBFIRST, data);

  digitalWrite(LOAD, HIGH);
}

void setup()
{
  pinMode(DIN, OUTPUT);
  pinMode(CLK, OUTPUT);
  pinMode(LOAD, OUTPUT);

  digitalWrite(LOAD, HIGH);
  digitalWrite(CLK, LOW);
  digitalWrite(DIN, LOW);

  // Display test OFF
  maxWrite(0x0F, 0x00);

  // Shutdown OFF
  maxWrite(0x0C, 0x01);

  // Decode DIG0
  maxWrite(0x09, 0x01);

  // Only DIG0
  maxWrite(0x0B, 0x00);

  // Brightness
  maxWrite(0x0A, 0x08);

  // Display 0
  maxWrite(0x01, 0);
}

void loop()
{
  for (byte i = 0; i <= 9; i++)
  {
    maxWrite(0x01, i);
    delay(1000);
  }
}
