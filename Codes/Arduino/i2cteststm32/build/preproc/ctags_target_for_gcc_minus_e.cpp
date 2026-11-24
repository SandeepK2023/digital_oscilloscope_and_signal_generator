# 1 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
/**
 * ============================================================================
 * DSO (Digital Storage Oscilloscope) + DDS Signal Generator
 * Target Board: STM32G0B1KET6 Custom Board
 * Target Core : STMicroelectronics:stm32:GenG0:pnum=GENERIC_G0B1KETX
 * ============================================================================
 * 
 * Hardware Architecture & Pin Map:
 *   - UART Console & DSO Stream: USART1 on PB7 (RX) and PB6 (TX) @ 115200 baud
 *   - DSO Analog Input         : PA3 (ADC1_IN3) via Analog Front End (AFE)
 *   - DSO AFE Range/Gain MUX   : U12 (CD4051) -> MUX0 (PB2), MUX1 (PB1)
 *   - Signal Gen Amplitude MUX : U14 (CD4051) -> MUX2 (PB0), MUX3 (PA7), MUX4 (PA6)
 *   - Signal Gen DDS (AD9833)  : PB8 (FSYNC), PB3 (SCK), PB5 (MOSI)
 *   - 3-Digit 7-Seg (MAX7219)  : PB4 (LOAD/CS), PB3 (SCK), PB5 (MOSI)
 *   - DC Offset Bias DAC       : PA5 (DAC1_OUT2) -> sets mid-rail bias (1.65V)
 *   - (MCP23017, buttons, and 17-seg displays are completely excluded per request)
 * ============================================================================
 */

# 21 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino" 2

/* ========================================================================= */
/* --- Hardware Pin Definitions ---                                          */
/* ========================================================================= */

// UART on PB6 / PB7 (USART1)
// Connect PB6 (STM32 TX) -> USB-UART Adapter RX
// Connect PB7 (STM32 RX) -> USB-UART Adapter TX




// Analog Front End (AFE) Multiplexers







// DSO ADC Input & DC Offset Bias



// Shared SPI1 Pins for AD9833 DDS and MAX7219 Display



// Independent Chip Selects



/* ========================================================================= */
/* --- UART Instance (Maps to USART1 on PB7 RX / PB6 TX) ---                 */
/* ========================================================================= */





// HardwareSerial Name(RX_Pin, TX_Pin);
// Maps to USART1 on PB7 (RX) and PB6 (TX)
Uart Serial1_Custom(23, 22);

/* ========================================================================= */
/* --- Waveform Types & State Variables ---                                  */
/* ========================================================================= */

enum WaveformType {
  WAVE_SINE = 0,
  WAVE_TRIANGLE = 1,
  WAVE_SQUARE = 2
};

// Signal Generator Settings
WaveformType current_wave = WAVE_SINE;
uint32_t current_freq_hz = 1000; // Default 1.00 kHz
uint8_t current_sg_amp = 7; // Full amplitude (tap 7 of U14)

// DSO Settings
uint8_t current_dso_gain = 0; // DSO input range (tap 0 of U12)
bool dso_streaming = true; // Continuous streaming enabled by default
bool dso_output_volts = false; // true = 0.00-3.30V, false = raw 0-4095
uint32_t last_sample_us = 0;
uint16_t sample_interval_us = 100; // ~10 kHz sample rate for stream

// 7-Segment Display Tracking
int custom_disp_val = -1; // -1 = show frequency automatically

// Buffer for Oscilloscope Frame Capture

uint16_t dso_buffer[128];

/* ========================================================================= */
/* --- Forward Declarations ---                                              */
/* ========================================================================= */

void ad9833Init();
void ad9833Update();
void setSignalGenAmplitude(uint8_t amp);
void setDsoGain(uint8_t gain);
void max7219Init();
void max7219Write(uint8_t reg, uint8_t data);
void showFrequencyOn7Seg(uint32_t freq_hz);
void showNumberOn7Seg(int num, uint8_t dp_mask);
void processSerialInput();
void executeCommand(char *cmd);
void printHelp();
void printStatus();
void captureAndPlotFrame();

/* ========================================================================= */
/* --- AD9833 DDS Signal Generator Driver (Shared SPI) ---                   */
/* ========================================================================= */

void ad9833Write(uint16_t data) {
  // Ensure MAX7219 is unselected
  digitalWrite(20 /* MAX7219 Latch / Chip Select (Active-LOW)*/, HIGH);

  // AD9833 requires FSYNC LOW during 16-bit transmission (CPOL=1, CPHA=0)
  digitalWrite(24 /* AD9833 Chip Select (Active-LOW)*/, LOW);
  delayMicroseconds(1);

  for (int i = 15; i >= 0; i--) {
    digitalWrite(19 /* SPI1 SCK (Shared)*/, HIGH);
    digitalWrite(21 /* SPI1 MOSI (Shared)*/, (data & (1U << i)) ? HIGH : LOW);
    delayMicroseconds(1);
    digitalWrite(19 /* SPI1 SCK (Shared)*/, LOW);
    delayMicroseconds(1);
  }

  digitalWrite(19 /* SPI1 SCK (Shared)*/, HIGH);
  digitalWrite(24 /* AD9833 Chip Select (Active-LOW)*/, HIGH);
  delayMicroseconds(1);
}

void ad9833Update() {
  // AD9833 Master Clock = 25 MHz
  // Formula: FREG = (freq_hz * 2^28) / 25,000,000 = freq_hz * 10.73741824
  if (current_freq_hz > 12500000) current_freq_hz = 12500000;
  uint32_t f_word = (uint32_t)(((double)current_freq_hz * 268435456.0) / 25000000.0);

  uint16_t lsb = 0x4000 | (uint16_t)(f_word & 0x3FFF);
  uint16_t msb = 0x4000 | (uint16_t)((f_word >> 14) & 0x3FFF);

  ad9833Write(0x2100); // B28=1, RESET=1
  ad9833Write(lsb); // Write lower 14 bits
  ad9833Write(msb); // Write upper 14 bits

  uint16_t ctrl = 0x2000; // Normal run
  if (current_wave == WAVE_SINE) {
    ctrl = 0x2000; // SINE
  } else if (current_wave == WAVE_TRIANGLE) {
    ctrl = 0x2002; // MODE=1 TRIANGLE
  } else if (current_wave == WAVE_SQUARE) {
    ctrl = 0x2028; // OPBITEN=1, DIV2=1 SQUARE
  }
  ad9833Write(ctrl);
}

void ad9833Init() {
  pinMode(24 /* AD9833 Chip Select (Active-LOW)*/, OUTPUT);
  digitalWrite(24 /* AD9833 Chip Select (Active-LOW)*/, HIGH);
  ad9833Update();
}

/* ========================================================================= */
/* --- MAX7219 3-Digit 7-Segment Display Driver ---                          */
/* ========================================================================= */

void max7219Write(uint8_t reg, uint8_t data) {
  // Ensure AD9833 is unselected
  digitalWrite(24 /* AD9833 Chip Select (Active-LOW)*/, HIGH);

  digitalWrite(20 /* MAX7219 Latch / Chip Select (Active-LOW)*/, LOW);
  delayMicroseconds(1);

  uint16_t packet = ((uint16_t)reg << 8) | data;
  for (int i = 15; i >= 0; i--) {
    digitalWrite(19 /* SPI1 SCK (Shared)*/, LOW);
    digitalWrite(21 /* SPI1 MOSI (Shared)*/, (packet & (1U << i)) ? HIGH : LOW);
    delayMicroseconds(1);
    digitalWrite(19 /* SPI1 SCK (Shared)*/, HIGH);
    delayMicroseconds(1);
  }

  digitalWrite(20 /* MAX7219 Latch / Chip Select (Active-LOW)*/, HIGH);
  digitalWrite(19 /* SPI1 SCK (Shared)*/, HIGH); // Idle HIGH for AD9833 compatibility
  delayMicroseconds(1);
}

void max7219Init() {
  pinMode(20 /* MAX7219 Latch / Chip Select (Active-LOW)*/, OUTPUT);
  digitalWrite(20 /* MAX7219 Latch / Chip Select (Active-LOW)*/, HIGH);

  max7219Write(0x0F, 0x00); // Normal operation (no display test)
  max7219Write(0x0C, 0x01); // Normal operation (shutdown off)
  max7219Write(0x0B, 0x02); // Scan limit: 3 digits (Digit 0..2)
  max7219Write(0x09, 0x07); // Code B decode for digits 0, 1, 2
  max7219Write(0x0A, 0x08); // Medium brightness
}

void showNumberOn7Seg(int num, uint8_t dp_mask) {
  if (num < 0) num = 0;
  if (num > 999) num = 999;

  uint8_t d1 = (num / 100) % 10;
  uint8_t d2 = (num / 10) % 10;
  uint8_t d3 = num % 10;

  if (dp_mask & (1 << 0)) d1 |= 0x80;
  if (dp_mask & (1 << 1)) d2 |= 0x80;
  if (dp_mask & (1 << 2)) d3 |= 0x80;

  max7219Write(0x01, d1);
  max7219Write(0x02, d2);
  max7219Write(0x03, d3);
}

void showFrequencyOn7Seg(uint32_t freq_hz) {
  if (custom_disp_val >= 0) {
    showNumberOn7Seg(custom_disp_val, 0);
    return;
  }

  if (freq_hz < 1000) {
    // Under 1 kHz: show directly in Hz (e.g. 500 Hz -> "500")
    showNumberOn7Seg((int)freq_hz, 0x00);
  } else if (freq_hz < 10000) {
    // 1.00 kHz to 9.99 kHz: show in kHz with DP on digit 1 (e.g. 1500 Hz -> "1.50")
    int val = (int)(freq_hz / 10);
    showNumberOn7Seg(val, 0x01); // DP on digit 1
  } else if (freq_hz < 100000) {
    // 10.0 kHz to 99.9 kHz: show in kHz with DP on digit 2 (e.g. 25000 Hz -> "25.0")
    int val = (int)(freq_hz / 100);
    showNumberOn7Seg(val, 0x02); // DP on digit 2
  } else if (freq_hz < 1000000) {
    // 100 kHz to 999 kHz: show in kHz (e.g. 450 kHz -> "450")
    int val = (int)(freq_hz / 1000);
    showNumberOn7Seg(val, 0x00);
  } else {
    // >= 1 MHz: show in MHz with DP on digit 1 (e.g. 1.25 MHz -> "1.25")
    int val = (int)(freq_hz / 10000);
    showNumberOn7Seg(val, 0x01);
  }
}

/* ========================================================================= */
/* --- Analog Front End (AFE) Control ---                                    */
/* ========================================================================= */

void setDsoGain(uint8_t gain) {
  // U12 (CD4051): Controls input attenuator / gain taps
  gain &= 0x03;
  current_dso_gain = gain;
  digitalWrite(((((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U12 Channel Select Bit 0 (DSO Range)*/, (gain & 0x01) ? HIGH : LOW);
  digitalWrite((((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U12 Channel Select Bit 1 (DSO Range)*/, (gain & 0x02) ? HIGH : LOW);
}

void setSignalGenAmplitude(uint8_t amp) {
  // U14 (CD4051): Controls AD9833 output resistor ladder attenuation
  amp &= 0x07;
  current_sg_amp = amp;
  digitalWrite(((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 0 (SigGen Amplitude)*/, (amp & 0x01) ? HIGH : LOW);
  digitalWrite((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 1 (SigGen Amplitude)*/, (amp & 0x02) ? HIGH : LOW);
  digitalWrite(((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 2 (SigGen Amplitude)*/, (amp & 0x04) ? HIGH : LOW);
}

void afeInit() {
  pinMode(((((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U12 Channel Select Bit 0 (DSO Range)*/, OUTPUT);
  pinMode((((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U12 Channel Select Bit 1 (DSO Range)*/, OUTPUT);
  pinMode(((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 0 (SigGen Amplitude)*/, OUTPUT);
  pinMode((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 1 (SigGen Amplitude)*/, OUTPUT);
  pinMode(((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 2 (SigGen Amplitude)*/, OUTPUT);

  setDsoGain(current_dso_gain);
  setSignalGenAmplitude(current_sg_amp);

  // Configure ADC pin PA3
  pinMode((((0xC0 + 1) + 1) + 1) /* Analog Front End Output -> STM32 ADC1 Channel 3*/, INPUT_ANALOG);
  analogReadResolution(12); // 12-bit ADC (0..4095)

  // Configure DC Offset Bias DAC (PA5) to mid-rail (~1.65V)
  pinMode((((((0xC0 + 1) + 1) + 1) + 1) + 1) /* DC Offset Bias DAC (DAC1_OUT2)*/, OUTPUT);
  analogWriteResolution(12);
  analogWrite((((((0xC0 + 1) + 1) + 1) + 1) + 1) /* DC Offset Bias DAC (DAC1_OUT2)*/, 2048); // 1.65V DC Bias
}

/* ========================================================================= */
/* --- Oscilloscope Frame Capture & ASCII Terminal Graph ---                 */
/* ========================================================================= */

void captureAndPlotFrame() {
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("\r\n--- DSO Triggered Frame Capture ---"))));

  // 1. Wait for rising-edge trigger across mid-point
  uint32_t trigger_start = millis();
  bool triggered = false;
  uint16_t prev_sample = analogRead((((0xC0 + 1) + 1) + 1) /* Analog Front End Output -> STM32 ADC1 Channel 3*/);

  while (millis() - trigger_start < 50) {
    uint16_t s = analogRead((((0xC0 + 1) + 1) + 1) /* Analog Front End Output -> STM32 ADC1 Channel 3*/);
    if (prev_sample < 2048 && s >= 2048) {
      triggered = true;
      break;
    }
    prev_sample = s;
  }

  // 2. High-speed burst acquisition of DSO_BUF_SIZE samples
  uint32_t t_start = micros();
  for (int i = 0; i < 128; i++) {
    dso_buffer[i] = analogRead((((0xC0 + 1) + 1) + 1) /* Analog Front End Output -> STM32 ADC1 Channel 3*/);
    delayMicroseconds(10); // ~50 kHz acquisition
  }
  uint32_t t_elapsed = micros() - t_start;

  // 3. Compute waveform metrics
  uint16_t v_min = 4095;
  uint16_t v_max = 0;
  uint32_t sum = 0;
  int zero_crossings = 0;

  for (int i = 0; i < 128; i++) {
    uint16_t v = dso_buffer[i];
    if (v < v_min) v_min = v;
    if (v > v_max) v_max = v;
    sum += v;
    if (i > 0 && dso_buffer[i-1] < 2048 && v >= 2048) {
      zero_crossings++;
    }
  }

  float v_avg_v = (sum / (float)128) * 3.3f / 4095.0f;
  float v_pp_v = (v_max - v_min) * 3.3f / 4095.0f;
  float f_est_hz = (zero_crossings > 1) ? ((float)(zero_crossings - 1) / (t_elapsed / 1000000.0f)) : 0.0f;

  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("Status    : ")))); Serial1_Custom.println(triggered ? (reinterpret_cast<const __FlashStringHelper *>(("TRIGGERED (Rising Edge)"))) : (reinterpret_cast<const __FlashStringHelper *>(("AUTO / FREE-RUN"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("Span Time : ")))); Serial1_Custom.print(t_elapsed); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" us"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("Vmin      : ")))); Serial1_Custom.print(v_min * 3.3f / 4095.0f, 2); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" V"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("Vmax      : ")))); Serial1_Custom.print(v_max * 3.3f / 4095.0f, 2); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" V"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("Vpp       : ")))); Serial1_Custom.print(v_pp_v, 2); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" V"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("Vavg      : ")))); Serial1_Custom.print(v_avg_v, 2); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" V"))));
  if (f_est_hz > 0) {
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("Est. Freq : ")))); Serial1_Custom.print(f_est_hz, 1); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Hz"))));
  }

  // 4. Render ASCII Oscilloscope Waveform (16 rows x 64 columns)
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("\r\n+---[ ASCII Waveform Plot ]------------------------------------+"))));
  for (int row = 15; row >= 0; row--) {
    uint16_t row_level = (uint16_t)(row * (4095 / 15));
    if (row == 15) Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("3.3V|"))));
    else if (row == 8) Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("1.6V|"))));
    else if (row == 0) Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("0.0V|"))));
    else Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("    |"))));

    for (int col = 0; col < 64; col++) {
      uint16_t sample = dso_buffer[col * 2]; // 128 samples decimated to 64 cols
      int sample_row = (sample * 15) / 4095;
      if (sample_row == row) {
        Serial1_Custom.print('*');
      } else if (row == 8) {
        Serial1_Custom.print('-'); // Center line
      } else {
        Serial1_Custom.print(' ');
      }
    }
    Serial1_Custom.println('|');
  }
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("+---+----------------------------------------------------------------+"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("    0 us                                                     Total Span\r\n"))));
}

/* ========================================================================= */
/* --- UART Help & Status Menus ---                                          */
/* ========================================================================= */

void printHelp() {
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("\r\n=============================================================="))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("       STM32G0B1 DSO & DDS SIGNAL GENERATOR CONSOLE           "))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("       UART on PB6 (TX) | PB7 (RX) @ 115200 baud              "))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("=============================================================="))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" SIGNAL GENERATOR COMMANDS:"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   <number>       : Set frequency in Hz (e.g. '1000', '50000')"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   f <number>     : Set frequency in Hz (e.g. 'f 2500')"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   s / sine       : Select SINE wave"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   t / tri        : Select TRIANGLE wave"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   q / sq         : Select SQUARE wave"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   w              : Cycle waveform"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   + / -          : Step frequency up / down"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   * / /          : Multiply / Divide frequency by 10"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   amp <0-7>      : Set output amplitude tap via U14 MUX"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((""))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" DSO OSCILLOSCOPE COMMANDS:"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   start / run    : Resume continuous ADC stream (Serial Plotter)"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   stop / pause   : Stop stream and enter command mode"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   gain <0-3>     : Select AFE input attenuation/range via U12"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   volt           : Toggle stream between Raw (0-4095) & Volts"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   snap / frame   : Capture & render ASCII waveform + statistics"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   rate <us>      : Set sample interval in microseconds"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((""))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" 7-SEGMENT DISPLAY:"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   disp <num>     : Show fixed number on MAX7219"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   disp freq      : Automatically track SigGen frequency"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((""))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" SYSTEM:"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   status         : Print full system configuration"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   ? / help       : Show this help menu"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("==============================================================\r\n"))));
}

void printStatus() {
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("\r\n--- Current System Configuration ---"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  SigGen Waveform  : "))));
  if (current_wave == WAVE_SINE) Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("SINE"))));
  else if (current_wave == WAVE_TRIANGLE) Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("TRIANGLE"))));
  else Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("SQUARE"))));

  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  SigGen Frequency : ")))); Serial1_Custom.print(current_freq_hz); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Hz"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  SigGen Amplitude : Tap ")))); Serial1_Custom.print(current_sg_amp); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" of 7 (U14 MUX4..2)"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  DSO Gain / Range : Range ")))); Serial1_Custom.print(current_dso_gain); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" of 3 (U12 MUX1..0)"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  DSO Streaming    : ")))); Serial1_Custom.println(dso_streaming ? (reinterpret_cast<const __FlashStringHelper *>(("ACTIVE (Streaming to Laptop)"))) : (reinterpret_cast<const __FlashStringHelper *>(("STOPPED (Console Mode)"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  Stream Units     : ")))); Serial1_Custom.println(dso_output_volts ? (reinterpret_cast<const __FlashStringHelper *>(("Volts (0.00-3.30V)"))) : (reinterpret_cast<const __FlashStringHelper *>(("Raw ADC (0-4095)"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  Sample Interval  : ")))); Serial1_Custom.print(sample_interval_us); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" us"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  ADC Input Pin    : PA3 (ADC1_IN3)")))); Serial1_Custom.println();
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("------------------------------------\r\n"))));
}

/* ========================================================================= */
/* --- UART Command Parser ---                                               */
/* ========================================================================= */

void executeCommand(char *cmd) {
  while (*cmd == ' ' || *cmd == '\t') cmd++;
  if (*cmd == '\0') return;

  char lower[32];
  uint8_t i = 0;
  for (; cmd[i] && i < sizeof(lower) - 1; i++) {
    lower[i] = (char)tolower(cmd[i]);
  }
  lower[i] = '\0';

  // Help
  if (strcmp(lower, "?") == 0 || strcmp(lower, "h") == 0 || strcmp(lower, "help") == 0) {
    printHelp();
    return;
  }

  // Status
  if (strcmp(lower, "status") == 0) {
    printStatus();
    return;
  }

  // Waveform Commands
  if (strcmp(lower, "s") == 0 || strcmp(lower, "sine") == 0) {
    current_wave = WAVE_SINE;
    ad9833Update();
    Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("[SigGen] Waveform set to: SINE"))));
    return;
  }
  if (strcmp(lower, "t") == 0 || strcmp(lower, "tri") == 0 || strcmp(lower, "triangle") == 0) {
    current_wave = WAVE_TRIANGLE;
    ad9833Update();
    Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("[SigGen] Waveform set to: TRIANGLE"))));
    return;
  }
  if (strcmp(lower, "q") == 0 || strcmp(lower, "sq") == 0 || strcmp(lower, "square") == 0) {
    current_wave = WAVE_SQUARE;
    ad9833Update();
    Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("[SigGen] Waveform set to: SQUARE"))));
    return;
  }
  if (strcmp(lower, "w") == 0) {
    current_wave = (WaveformType)((current_wave + 1) % 3);
    ad9833Update();
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[SigGen] Waveform cycled to: "))));
    if (current_wave == WAVE_SINE) Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("SINE"))));
    else if (current_wave == WAVE_TRIANGLE) Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("TRIANGLE"))));
    else Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("SQUARE"))));
    return;
  }

  // Frequency Adjustment Shortcuts
  if (strcmp(lower, "+") == 0) {
    uint32_t step = (current_freq_hz < 1000) ? 50 : (current_freq_hz < 10000) ? 500 : 5000;
    current_freq_hz += step;
    ad9833Update();
    showFrequencyOn7Seg(current_freq_hz);
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[SigGen] Frequency: ")))); Serial1_Custom.print(current_freq_hz); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Hz"))));
    return;
  }
  if (strcmp(lower, "-") == 0) {
    uint32_t step = (current_freq_hz <= 1000) ? 50 : (current_freq_hz <= 10000) ? 500 : 5000;
    if (current_freq_hz > step) current_freq_hz -= step;
    ad9833Update();
    showFrequencyOn7Seg(current_freq_hz);
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[SigGen] Frequency: ")))); Serial1_Custom.print(current_freq_hz); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Hz"))));
    return;
  }
  if (strcmp(lower, "*") == 0) {
    if (current_freq_hz <= 1000000) current_freq_hz *= 10;
    ad9833Update();
    showFrequencyOn7Seg(current_freq_hz);
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[SigGen] Frequency: ")))); Serial1_Custom.print(current_freq_hz); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Hz"))));
    return;
  }
  if (strcmp(lower, "/") == 0) {
    if (current_freq_hz >= 10) current_freq_hz /= 10;
    ad9833Update();
    showFrequencyOn7Seg(current_freq_hz);
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[SigGen] Frequency: ")))); Serial1_Custom.print(current_freq_hz); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Hz"))));
    return;
  }

  // DSO Streaming Commands
  if (strcmp(lower, "start") == 0 || strcmp(lower, "run") == 0) {
    dso_streaming = true;
    Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("[DSO] Continuous Stream RESUMED (Plotter Mode)"))));
    return;
  }
  if (strcmp(lower, "stop") == 0 || strcmp(lower, "pause") == 0) {
    dso_streaming = false;
    Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("[DSO] Stream STOPPED. Console Command Mode Ready."))));
    return;
  }
  if (strcmp(lower, "volt") == 0) {
    dso_output_volts = !dso_output_volts;
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[DSO] Output format: "))));
    Serial1_Custom.println(dso_output_volts ? (reinterpret_cast<const __FlashStringHelper *>(("Volts (0.00-3.30V)"))) : (reinterpret_cast<const __FlashStringHelper *>(("Raw ADC (0-4095)"))));
    return;
  }
  if (strcmp(lower, "snap") == 0 || strcmp(lower, "frame") == 0) {
    captureAndPlotFrame();
    return;
  }

  // Amplitude (U14 MUX)
  if (strncmp(lower, "amp ", 4) == 0 || strncmp(lower, "a ", 2) == 0) {
    const char *p = (lower[0] == 'a' && lower[1] == 'm') ? lower + 4 : lower + 2;
    int amp = atoi(p);
    if (amp >= 0 && amp <= 7) {
      setSignalGenAmplitude(amp);
      Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[SigGen] Amplitude Tap set to: ")))); Serial1_Custom.println(amp);
      return;
    }
  }

  // DSO Gain / Attenuation (U12 MUX)
  if (strncmp(lower, "gain ", 5) == 0 || strncmp(lower, "g ", 2) == 0) {
    const char *p = (lower[0] == 'g' && lower[1] == 'a') ? lower + 5 : lower + 2;
    int gain = atoi(p);
    if (gain >= 0 && gain <= 3) {
      setDsoGain(gain);
      Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[DSO] AFE Input Range / Gain Tap set to: ")))); Serial1_Custom.println(gain);
      return;
    }
  }

  // Sample Rate
  if (strncmp(lower, "rate ", 5) == 0) {
    int r = atoi(lower + 5);
    if (r >= 20 && r <= 100000) {
      sample_interval_us = r;
      Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[DSO] Sample Interval set to: ")))); Serial1_Custom.print(r); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" us"))));
      return;
    }
  }

  // 7-Segment Display Control
  if (strncmp(lower, "disp ", 5) == 0) {
    if (strcmp(lower + 5, "freq") == 0) {
      custom_disp_val = -1;
      showFrequencyOn7Seg(current_freq_hz);
      Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("[7-Seg] Tracking SigGen Frequency automatically"))));
      return;
    } else {
      int val = atoi(lower + 5);
      custom_disp_val = val;
      showNumberOn7Seg(val, 0);
      Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[7-Seg] Display set to: ")))); Serial1_Custom.println(val);
      return;
    }
  }

  // Frequency Parsing: "f <num>" or direct "<num>"
  const char *p = lower;
  if (strncmp(p, "f ", 2) == 0) p += 2;
  else if (strncmp(p, "freq ", 5) == 0) p += 5;

  bool is_num = true;
  for (int j = 0; p[j]; j++) {
    if (!isdigit(p[j])) { is_num = false; break; }
  }

  if (is_num && strlen(p) > 0) {
    uint32_t f = atol(p);
    if (f >= 1 && f <= 12500000) {
      current_freq_hz = f;
      ad9833Update();
      showFrequencyOn7Seg(current_freq_hz);
      Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[SigGen] Frequency set to: "))));
      Serial1_Custom.print(current_freq_hz);
      Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Hz"))));
      return;
    }
  }

  // Unrecognized
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("Unknown command: '"))));
  Serial1_Custom.print(cmd);
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("'. Send '?' for help."))));
}

void processSerialInput() {
  static char cmd_buf[32];
  static uint8_t cmd_idx = 0;
  static uint32_t last_char_time = 0;

  while (Serial1_Custom.available() > 0) {
    char c = (char)Serial1_Custom.read();
    last_char_time = millis();

    // Echo character back if stream is paused
    if (!dso_streaming && c != '\r' && c != '\n') {
      Serial1_Custom.print(c);
    }

    if (c == '\r' || c == '\n') {
      if (cmd_idx > 0) {
        if (!dso_streaming) Serial1_Custom.println();
        cmd_buf[cmd_idx] = '\0';
        executeCommand(cmd_buf);
        cmd_idx = 0;
      }
    } else if (c == 0x08 || c == 0x7F) { // Backspace
      if (cmd_idx > 0) {
        cmd_idx--;
        if (!dso_streaming) Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("\b \b"))));
      }
    } else {
      if (cmd_idx < sizeof(cmd_buf) - 1) {
        cmd_buf[cmd_idx++] = c;
        cmd_buf[cmd_idx] = '\0';
      }

      // Fast single-character commands (execute immediately)
      if (cmd_idx == 1) {
        if (c == '?' || c == 'h' || c == 'H' || c == 's' || c == 'S' ||
            c == 't' || c == 'T' || c == 'q' || c == 'Q' || c == 'w' ||
            c == '+' || c == '-' || c == '*' || c == '/') {
          if (!dso_streaming) Serial1_Custom.println();
          executeCommand(cmd_buf);
          cmd_idx = 0;
        }
      }
    }
  }

  // Auto-execute pending single character or number after pause
  if (cmd_idx > 0 && (millis() - last_char_time >= 300)) {
    if (!dso_streaming) Serial1_Custom.println();
    cmd_buf[cmd_idx] = '\0';
    executeCommand(cmd_buf);
    cmd_idx = 0;
  }
}

/* ========================================================================= */
/* --- Main Setup & Loop ---                                                 */
/* ========================================================================= */

void setup() {
  // 1. Initialize Shared SPI Bus lines
  pinMode(19 /* SPI1 SCK (Shared)*/, OUTPUT);
  pinMode(21 /* SPI1 MOSI (Shared)*/, OUTPUT);
  digitalWrite(19 /* SPI1 SCK (Shared)*/, HIGH);
  digitalWrite(21 /* SPI1 MOSI (Shared)*/, LOW);

  // 2. Initialize MAX7219 7-Segment Display
  max7219Init();

  // 3. Initialize AD9833 DDS Signal Generator
  ad9833Init();

  // 4. Initialize Analog Front End (AFE) Muxes, ADC, and DAC Offset
  afeInit();

  // 5. Initialize UART Console & Stream on PB6 (TX) / PB7 (RX)
  Serial1_Custom.begin(115200);
  delay(150);

  // 6. Display initial frequency on 7-Segment Display
  showFrequencyOn7Seg(current_freq_hz);

  // 7. Print startup banner and commands to laptop
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("\r\n=============================================================="))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" STM32G0B1 DSO & DDS SIGNAL GENERATOR SYSTEM READY"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" UART Active on PB6 (TX) and PB7 (RX) @ 115200 baud"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Default: 1.00 kHz SINE | Continuous DSO Stream Active"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Type 'stop' to pause stream, '?' for full command menu"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("==============================================================\r\n"))));
}

void loop() {
  // 1. Handle Laptop UART Input (Commands, Waveform, Frequency, Range)
  processSerialInput();

  // 2. Continuous DSO Sampling & Streaming
  if (dso_streaming) {
    uint32_t now_us = micros();
    if (now_us - last_sample_us >= sample_interval_us) {
      last_sample_us = now_us;

      uint16_t sample = analogRead((((0xC0 + 1) + 1) + 1) /* Analog Front End Output -> STM32 ADC1 Channel 3*/);

      if (dso_output_volts) {
        float volts = (sample * 3.3f) / 4095.0f;
        Serial1_Custom.println(volts, 3);
      } else {
        Serial1_Custom.println(sample); // Compatible with Arduino Serial Plotter
      }
    }
  }
}
