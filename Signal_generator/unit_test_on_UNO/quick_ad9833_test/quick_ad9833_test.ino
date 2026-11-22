#include <AD9833.h>

AD9833 gen(10);

void setup() {
  gen.Begin();
  gen.ApplySignal(SQUARE_WAVE, REG0, 100000);
  gen.EnableOutput(true);
}

void loop() {
  // put your main code here, to run repeatedly:

}
