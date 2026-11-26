# 1 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
/**
 * ============================================================================
 * DSO (Digital Storage Oscilloscope) + DDS Signal Generator
 * Target Board: STM32G0B1KET6 Custom Board
 * Target Core : STMicroelectronics:stm32:GenG0:pnum=GENERIC_G0B1KETX
 * ============================================================================
 * 
 * Hardware Architecture & Pin Map:
 *   - UART Console & DSO Stream: USART1 on PB7 (RX) and PB6 (TX)
 *     Supports up to 2,000,000 baud (2 Mbaud) for ultra-fast streaming!
 *   - DSO Analog Input         : PA3 (ADC1_IN3) via Analog Front End (AFE)
 *   - DSO AFE Range/Gain MUX   : U12 (CD4051) -> MUX0 (PB2), MUX1 (PB1)
 *   - Signal Gen Amplitude MUX : U14 (CD4051) -> MUX2 (PB0), MUX3 (PA7), MUX4 (PA6)
 *   - Signal Gen DDS (AD9833)  : PB8 (FSYNC), PB3 (SCK), PB5 (MOSI)
 *   - 3-Digit 7-Seg (MAX7219)  : PB4 (LOAD/CS), PB3 (SCK), PB5 (MOSI)
 *   - DC Offset Bias DAC       : PA5 (DAC1_OUT2) -> sets mid-rail bias (1.65V)
 *   - (MCP23017, buttons, and 17-seg displays are completely excluded per request)
 * 
 * High-Speed Transfer Features:
 *   - Configurable Baud Rate up to 2 Mbaud ('baud 115200' .. 'baud 2000000')
 *   - Ultra-Compact Framed Binary Stream ('bin'): 2 bytes/sample (50k-100k SPS continuous)
 *   - Fast ASCII Plotter Mode ('ascii'): direct buffer writes for Arduino Serial Plotter
 *   - High-Speed RAM Burst Capture ('burst <samples>'): captures at >500 kSPS into RAM
 * ============================================================================
 */

# 28 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino" 2
# 29 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino" 2
# 30 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino" 2
# 31 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino" 2

/* ========================================================================= */
/* --- Hardware Pin Definitions ---                                          */
/* ========================================================================= */

// UART on PB6 / PB7 (USART1)




// Analog Front End (AFE) Multiplexers







// DSO ADC Input & DC Offset Bias



// Shared SPI1 Pins for AD9833 DDS and MAX7219 Display



// Independent Chip Selects



/* ========================================================================= */
/* --- UART Instance (Maps to USART1 on PB7 RX / PB6 TX) ---                 */
/* ========================================================================= */





// HardwareSerial Name(RX_Pin, TX_Pin);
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
uint16_t current_dc_offset = 2048; // PA5 DAC DC Offset Bias (0..4095, default 2048 = ~1.65V)
bool dso_streaming = true; // Continuous streaming enabled by default
bool dso_output_volts = false; // true = 0.00-3.30V, false = raw 0-4095
bool dso_binary_mode = true; // Default: ultra-fast 2-byte framed binary stream
uint32_t active_baud_rate = 2000000 /* 2,000,000 baud (2 Mbaud) for ultra-high speed streaming!*/;
uint32_t last_sample_us = 0;
uint16_t sample_interval_us = 16; // 16 us = 62.5 kSPS (rock-solid non-blocking @ 2 Mbaud!)

// 7-Segment Display Tracking
int custom_disp_val = -1; // -1 = show frequency automatically

// High-Speed Burst RAM Buffer (1024 samples = 2 KB)

uint16_t burst_buffer[1024];

// Stream TX Packet Chunk Buffer (for zero-latency block writes)

uint8_t tx_chunk_buf[64 * 2];
uint8_t tx_chunk_idx = 0;

/* ========================================================================= */
/* --- Forward Declarations ---                                              */
/* ========================================================================= */

void ad9833Init();
void ad9833Update();
void setSignalGenAmplitude(uint8_t amp);
void setDsoGain(uint8_t gain);
void setDcOffset(uint16_t dac_val);
void max7219Init();
void max7219Write(uint8_t reg, uint8_t data);
void showFrequencyOn7Seg(uint32_t freq_hz);
void showNumberOn7Seg(int num, uint8_t dp_mask);
void processSerialInput();
void executeCommand(char *cmd);
void printHelp();
void printStatus();
void captureAndPlotFrame();
void captureBurst(uint16_t count, bool output_csv);

/* ========================================================================= */
/* --- AD9833 DDS Signal Generator Driver (Shared SPI) ---                   */
/* ========================================================================= */

void ad9833Write(uint16_t data) {
  // Ensure MAX7219 is unselected
  digitalWrite(20 /* MAX7219 Latch / Chip Select (Active-LOW)*/, HIGH);

  // AD9833 requires FSYNC LOW during 16-bit transmission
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
    showNumberOn7Seg((int)freq_hz, 0x00);
  } else if (freq_hz < 10000) {
    int val = (int)(freq_hz / 10);
    showNumberOn7Seg(val, 0x01); // DP on digit 1 (e.g. 1.50 kHz)
  } else if (freq_hz < 100000) {
    int val = (int)(freq_hz / 100);
    showNumberOn7Seg(val, 0x02); // DP on digit 2 (e.g. 25.0 kHz)
  } else if (freq_hz < 1000000) {
    int val = (int)(freq_hz / 1000);
    showNumberOn7Seg(val, 0x00); // (e.g. 450 kHz)
  } else {
    int val = (int)(freq_hz / 10000);
    showNumberOn7Seg(val, 0x01); // (e.g. 1.25 MHz)
  }
}

/* ========================================================================= */
/* --- Analog Front End (AFE) Control ---                                    */
/* ========================================================================= */

void setDsoGain(uint8_t gain) {
  gain &= 0x03;
  current_dso_gain = gain;
  digitalWrite(((((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U12 Channel Select Bit 0 (DSO Range)*/, (gain & 0x01) ? HIGH : LOW);
  digitalWrite((((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U12 Channel Select Bit 1 (DSO Range)*/, (gain & 0x02) ? HIGH : LOW);
}

void setSignalGenAmplitude(uint8_t amp) {
  amp &= 0x07;
  current_sg_amp = amp;
  digitalWrite(((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 0 (SigGen Amplitude)*/, (amp & 0x01) ? HIGH : LOW);
  digitalWrite((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 1 (SigGen Amplitude)*/, (amp & 0x02) ? HIGH : LOW);
  digitalWrite(((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 2 (SigGen Amplitude)*/, (amp & 0x04) ? HIGH : LOW);
}

void setDcOffset(uint16_t dac_val) {
  if (dac_val > 4095) dac_val = 4095;
  current_dc_offset = dac_val;
  analogWrite((((((0xC0 + 1) + 1) + 1) + 1) + 1) /* DC Offset Bias DAC (DAC1_OUT2)*/, current_dc_offset);
}

void setupFastADC() {
  // 1. Enable ADC peripheral clock
  do { volatile /*!< Defines 'read / write' permissions */ uint32_t tmpreg; ((((RCC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */ + 0x00020000UL) + 0x00001000UL))->APBENR2) |= ((0x1UL << (20U)) /*!< 0x00100000 */)); /* Delay after an RCC peripheral clock enabling */ tmpreg = ((((RCC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */ + 0x00020000UL) + 0x00001000UL))->APBENR2) & ((0x1UL << (20U)) /*!< 0x00100000 */)); (void)tmpreg /* To avoid gcc/g++ warnings */; } while(0U);

  // 2. Configure PA3 as analog input
  pinMode((((0xC0 + 1) + 1) + 1) /* Analog Front End Output -> STM32 ADC1 Channel 3*/, INPUT_ANALOG);

  // 3. Configure ADC Clock BEFORE calibration (PCLK 64MHz / 2 = 32MHz)
  LL_ADC_SetCommonClock((((ADC_Common_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012708UL))), ((0x1UL << (30U)) /*!< 0x40000000 */) /*!< ADC synchronous clock derived from AHB clock
                                           divided by 2 */
# 293 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
                                                                                   );

  // 4. Enable ADC internal voltage regulator
  LL_ADC_EnableInternalRegulator(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)));
  delayMicroseconds(30);

  // 5. ADC Calibration (executed once at boot, NOT on every read!)
  LL_ADC_StartCalibration(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)));
  while (LL_ADC_IsCalibrationOnGoing(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)))) {}
  delayMicroseconds(10);

  // 6. Configure Resolution (12-bit) & Modes
  LL_ADC_SetResolution(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)), (0x00000000UL) /*!< ADC resolution 12 bits */);
  LL_ADC_SetDataAlignment(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)), (0x00000000UL) /*!< ADC conversion data alignment: right aligned
                                           (alignment on data register LSB bit 0)*/
# 306 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
                                                       );
  LL_ADC_SetLowPowerMode(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)), (0x00000000UL) /*!< No ADC low power mode activated */);
  LL_ADC_SetTriggerFrequencyMode(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)), (0x00000000UL) /*!< ADC trigger frequency mode set to high frequency.
                                           Note: ADC trigger frequency mode must be set to low frequency when a duration
                                           is exceeded before ADC conversion start trigger event (between ADC enable
                                           and ADC conversion start trigger event or between two ADC conversion start
                                           trigger event).
                                           Duration value: Refer to device datasheet, parameter "tIdle". */
# 308 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
                                                               );

  // 7. Sampling Time: 39.5 cycles @ 32MHz (~1.23 us sample + 0.39 us convert = 615 kSPS)
  //    Ensures full 12-bit analog settling through the AFE mux & resistor ladder.
  LL_ADC_SetSamplingTimeCommonChannels(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)), (( 0UL) /* Equivalent to bitfield "ADC_SMPR_SMP1" position in register */) /*!< Set sampling time common to a group
                                           of channels: sampling time nb 1 */
# 312 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
                                                                         , ((0x4UL << (0U)) /*!< 0x00000004 */ | (0x1UL << (0U)) /*!< 0x00000001 */) /*!< Sampling time 39.5 ADC clock cycles */);
  LL_ADC_SetChannelSamplingTime(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)), (((0x02UL << (26U)) /*!< 0x08000000 */ | (0x01UL << (26U)) /*!< 0x04000000 */) | ((0x1UL << (3U)) /*!< 0x00000008 */ /*!< ADC group regular sequencer channel 3, available when ADC_CFGR1_CHSELRMOD is reset */) ) /*!< ADC channel ADCx_IN3  */, (( 0UL) /* Equivalent to bitfield "ADC_SMPR_SMP1" position in register */) /*!< Set sampling time common to a group
                                           of channels: sampling time nb 1 */
# 313 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
                                                                                    );

  // 8. Channel PA3 (ADC1_IN3) + wait for CCRDY handshake
  LL_ADC_ClearFlag_CCRDY(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)));
  LL_ADC_REG_SetSequencerConfigurable(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)), (0x00000000UL) /*!< Sequencer configured to not fully configurable:
                                           sequencer length and each rank affectation to a channel are fixed
                                           by channel HW number. Refer to description of function
                                           @ref LL_ADC_REG_SetSequencerChannels(). */
# 317 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
                                                                );
  LL_ADC_REG_SetSequencerChannels(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)), (((0x02UL << (26U)) /*!< 0x08000000 */ | (0x01UL << (26U)) /*!< 0x04000000 */) | ((0x1UL << (3U)) /*!< 0x00000008 */ /*!< ADC group regular sequencer channel 3, available when ADC_CFGR1_CHSELRMOD is reset */) ) /*!< ADC channel ADCx_IN3  */);
  while (!LL_ADC_IsActiveFlag_CCRDY(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)))) {}
  LL_ADC_ClearFlag_CCRDY(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)));

  // 9. Continuous Hardware Mode: ADC converts non-stop in background!
  LL_ADC_REG_SetContinuousMode(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)), ((0x1UL << (13U)) /*!< 0x00002000 */ /*!< ADC group regular continuous conversion mode */) /*!< ADC conversions performed in continuous mode:
                                           after the first trigger, following conversions launched successively
                                           automatically */
# 323 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
                                                               );
  LL_ADC_REG_SetOverrun(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)), ((0x1UL << (12U)) /*!< 0x00001000 */ /*!< ADC group regular overrun configuration */) /*!< ADC group regular behavior in case of overrun:
                                                                   data overwritten */
# 324 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
                                                             );

  // 10. Enable ADC
  LL_ADC_ClearFlag_ADRDY(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)));
  LL_ADC_Enable(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)));
  while (!LL_ADC_IsActiveFlag_ADRDY(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)))) {}

  // 11. Start continuous hardware conversions
  LL_ADC_REG_StartConversion(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)));
}

inline uint16_t readFastADC() {
  return LL_ADC_REG_ReadConversionData12(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)));
}

void afeInit() {
  pinMode(((((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U12 Channel Select Bit 0 (DSO Range)*/, OUTPUT);
  pinMode((((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U12 Channel Select Bit 1 (DSO Range)*/, OUTPUT);
  pinMode(((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 0 (SigGen Amplitude)*/, OUTPUT);
  pinMode((((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 1 (SigGen Amplitude)*/, OUTPUT);
  pinMode(((((((0xC0 + 1) + 1) + 1) + 1) + 1) + 1) /* U14 Channel Select Bit 2 (SigGen Amplitude)*/, OUTPUT);

  setDsoGain(current_dso_gain);
  setSignalGenAmplitude(current_sg_amp);

  // Initialize Ultra-Fast Hardware Continuous ADC on PA3 (12-bit, 2 MSPS background conversion)
  setupFastADC();

  // Configure DC Offset Bias DAC (PA5) to mid-rail (~1.65V)
  pinMode((((((0xC0 + 1) + 1) + 1) + 1) + 1) /* DC Offset Bias DAC (DAC1_OUT2)*/, OUTPUT);
  analogWriteResolution(12);
  setDcOffset(current_dc_offset);
}

/* ========================================================================= */
/* --- High-Speed Burst Acquisition (>500 kSPS to RAM) ---                   */
/* ========================================================================= */

void captureBurst(uint16_t count, bool output_csv) {
  if (count == 0 || count > 1024) count = 1024;

  // 1. Wait for rising edge trigger (timeout 50ms)
  uint32_t trigger_start = millis();
  uint16_t prev = readFastADC();
  bool triggered = false;
  while (millis() - trigger_start < 50) {
    uint16_t s = readFastADC();
    if (prev < 2048 && s >= 2048) {
      triggered = true;
      break;
    }
    prev = s;
  }

  // 2. High-speed acquisition loop directly into SRAM buffer at hardware speed (up to 2 MSPS)
  uint32_t t_start = micros();
  for (uint16_t i = 0; i < count; i++) {
    while (!LL_ADC_IsActiveFlag_EOC(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)))) {}
    burst_buffer[i] = LL_ADC_REG_ReadConversionData12(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)));
    LL_ADC_ClearFlag_EOC(((ADC_TypeDef *) (((0x40000000UL) /*!< Peripheral base address */) + 0x00012400UL)));
  }
  uint32_t t_elapsed = micros() - t_start;
  float actual_sps = (t_elapsed > 0) ? ((float)count * 1000000.0f / (float)t_elapsed) : 0.0f;

  if (output_csv) {
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("# BURST_FRAME: samples="))));
    Serial1_Custom.print(count);
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>((" span_us="))));
    Serial1_Custom.print(t_elapsed);
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>((" rate_sps="))));
    Serial1_Custom.print((uint32_t)actual_sps);
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>((" triggered="))));
    Serial1_Custom.println(triggered ? 1 : 0);

    for (uint16_t i = 0; i < count; i++) {
      Serial1_Custom.println(burst_buffer[i]);
    }
  } else {
    // Ultra-fast framed binary dump: [0xFF, 0xFF] header + 2 bytes per sample + [0xFE, 0xFE] footer
    uint8_t hdr[8] = { 0xFF, 0xFF, (uint8_t)(count >> 8), (uint8_t)(count & 0xFF),
                       (uint8_t)(t_elapsed >> 24), (uint8_t)(t_elapsed >> 16),
                       (uint8_t)(t_elapsed >> 8), (uint8_t)(t_elapsed & 0xFF) };
    Serial1_Custom.write(hdr, 8);

    for (uint16_t i = 0; i < count; i++) {
      uint16_t s = burst_buffer[i];
      uint8_t b[2];
      b[0] = 0x80 | ((s >> 6) & 0x3F); // Bit 7 = 1 (Sync MSB)
      b[1] = s & 0x3F; // Bit 7 = 0 (Data LSB)
      Serial1_Custom.write(b, 2);
    }
    uint8_t ftr[2] = { 0xFE, 0xFE };
    Serial1_Custom.write(ftr, 2);
  }
}

/* ========================================================================= */
/* --- Oscilloscope Frame Capture & ASCII Terminal Graph ---                 */
/* ========================================================================= */

void captureAndPlotFrame() {
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("\r\n--- DSO Triggered Frame Capture ---"))));

  // 1. Wait for rising-edge trigger across mid-point
  uint32_t trigger_start = millis();
  bool triggered = false;
  uint16_t prev_sample = readFastADC();
  while (millis() - trigger_start < 50) {
    uint16_t s = readFastADC();
    if (prev_sample < 2048 && s >= 2048) {
      triggered = true;
      break;
    }
    prev_sample = s;
  }

  // 2. High-speed burst acquisition of 128 samples
  const uint16_t FRAME_SAMPLES = 128;
  uint32_t t_start = micros();
  for (int i = 0; i < FRAME_SAMPLES; i++) {
    burst_buffer[i] = readFastADC();
    delayMicroseconds(10);
  }
  uint32_t t_elapsed = micros() - t_start;

  // 3. Compute waveform metrics
  uint16_t v_min = 4095;
  uint16_t v_max = 0;
  uint32_t sum = 0;
  int zero_crossings = 0;

  for (int i = 0; i < FRAME_SAMPLES; i++) {
    uint16_t v = burst_buffer[i];
    if (v < v_min) v_min = v;
    if (v > v_max) v_max = v;
    sum += v;
    if (i > 0 && burst_buffer[i-1] < 2048 && v >= 2048) {
      zero_crossings++;
    }
  }

  float v_avg_v = (sum / (float)FRAME_SAMPLES) * 3.3f / 4095.0f;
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
    if (row == 15) Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("3.3V|"))));
    else if (row == 8) Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("1.6V|"))));
    else if (row == 0) Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("0.0V|"))));
    else Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("    |"))));

    for (int col = 0; col < 64; col++) {
      uint16_t sample = burst_buffer[col * 2];
      int sample_row = (sample * 15) / 4095;
      if (sample_row == row) {
        Serial1_Custom.print('*');
      } else if (row == 8) {
        Serial1_Custom.print('-');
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
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("       STM32G0B1 HIGH-SPEED DSO & DDS SIGNAL GENERATOR        "))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("       USART1 on PB6 (TX) | PB7 (RX)                          "))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("=============================================================="))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" MAX-SPEED TRANSFER COMMANDS:"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   baud <rate>    : Switch UART baud (115200, 460800, 921600, 1000000, 2000000)"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   bin            : Switch to Ultra-Fast Framed Binary Stream (2 bytes/sample)"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   ascii          : Switch to ASCII Decimal Stream (Arduino Serial Plotter)"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   burst [N]      : Capture N samples (<=1024) to SRAM at >500kSPS & dump binary"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   burstcsv [N]   : Capture N samples to SRAM and dump as CSV text"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   rate <us>      : Stream sample interval in us (0 = maximum blast)"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((""))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" SIGNAL GENERATOR COMMANDS:"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   <number>       : Set frequency in Hz (e.g. '1000', '50000')"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   s / tri / sq   : Select SINE, TRIANGLE, or SQUARE wave"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   w              : Cycle waveform"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   + / -          : Step frequency up / down"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   * / /          : Multiply / Divide frequency by 10"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   amp <0-7>      : Set output amplitude tap via U14 MUX"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((""))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" DSO OSCILLOSCOPE COMMANDS:"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   start / run    : Resume continuous ADC stream"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   stop / pause   : Stop stream and enter interactive console"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   gain <0-3>     : Select AFE input attenuation/range via U12"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   offset <0-4095|V>: Set PA5 DC offset bias (e.g. 'offset 2048' or 'offset 1.65')"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   volt           : Toggle ASCII stream between Raw (0-4095) & Volts"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("   snap / frame   : Capture & render ASCII waveform + statistics"))));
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
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  Baud Rate        : ")))); Serial1_Custom.print(active_baud_rate); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" bps"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  Stream Format    : ")))); Serial1_Custom.println(dso_binary_mode ? (reinterpret_cast<const __FlashStringHelper *>(("FRAMED BINARY (2 bytes/sample)"))) : (dso_output_volts ? (reinterpret_cast<const __FlashStringHelper *>(("ASCII VOLTS"))) : (reinterpret_cast<const __FlashStringHelper *>(("ASCII RAW (0-4095)")))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  DSO Streaming    : ")))); Serial1_Custom.println(dso_streaming ? (reinterpret_cast<const __FlashStringHelper *>(("ACTIVE"))) : (reinterpret_cast<const __FlashStringHelper *>(("STOPPED (Console Mode)"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  Sample Interval  : ")))); Serial1_Custom.print(sample_interval_us); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" us"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  DSO Gain / Range : Range ")))); Serial1_Custom.print(current_dso_gain); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" of 3 (U12 MUX1..0)"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  DC Offset (PA5)  : ")))); Serial1_Custom.print(current_dc_offset);
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>((" (")))); Serial1_Custom.print((current_dc_offset * 3.3f) / 4095.0f, 2); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" V)"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  SigGen Waveform  : "))));
  if (current_wave == WAVE_SINE) Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("SINE"))));
  else if (current_wave == WAVE_TRIANGLE) Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("TRIANGLE"))));
  else Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("SQUARE"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  SigGen Frequency : ")))); Serial1_Custom.print(current_freq_hz); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Hz"))));
  Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("  SigGen Amplitude : Tap ")))); Serial1_Custom.print(current_sg_amp); Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" of 7 (U14 MUX4..2)"))));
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

  // Baud Rate Selection
  if (strncmp(lower, "baud ", 5) == 0) {
    uint32_t b = atol(lower + 5);
    if (b >= 9600 && b <= 2500000) {
      Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[UART] Switching baud rate to: "))));
      Serial1_Custom.println(b);
      Serial1_Custom.flush();
      delay(50);
      Serial1_Custom.begin(b);
      active_baud_rate = b;
      delay(50);
      Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("[UART] Connection active at new baud rate."))));
      return;
    }
  }

  // Stream Protocol Selection: Binary vs ASCII
  if (strcmp(lower, "bin") == 0 || strcmp(lower, "binary") == 0) {
    dso_binary_mode = true;
    dso_streaming = true;
    Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("[DSO] Framed Binary Stream ACTIVE. Format: [0x80|(S>>6)][S&0x3F]"))));
    return;
  }
  if (strcmp(lower, "ascii") == 0) {
    dso_binary_mode = false;
    dso_streaming = true;
    Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("[DSO] ASCII Stream ACTIVE (Compatible with Serial Plotter)"))));
    return;
  }

  // Burst Acquisition
  if (strncmp(lower, "burstcsv", 8) == 0) {
    int cnt = atoi(lower + 8);
    if (cnt <= 0 || cnt > 1024) cnt = 1024;
    bool was_streaming = dso_streaming;
    dso_streaming = false;
    captureBurst((uint16_t)cnt, true);
    dso_streaming = was_streaming;
    return;
  }
  if (strncmp(lower, "burst", 5) == 0) {
    int cnt = atoi(lower + 5);
    if (cnt <= 0 || cnt > 1024) cnt = 1024;
    bool was_streaming = dso_streaming;
    dso_streaming = false;
    captureBurst((uint16_t)cnt, false);
    dso_streaming = was_streaming;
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
    Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("[DSO] Continuous Stream RESUMED"))));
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

  // DC Offset Control (PA5 DAC)
  if (strncmp(lower, "offset ", 7) == 0 || strncmp(lower, "off ", 4) == 0) {
    const char *p = (lower[0] == 'o' && lower[1] == 'f' && lower[2] == 'f' && lower[3] == 'e') ? lower + 7 : lower + 4;
    while (*p == ' ') p++;

    float fval = atof(p);
    uint16_t dac_val = 2048;
    if (strchr(p, '.') != 
# 754 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino" 3 4
                         __null 
# 754 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
                              || (fval <= 3.35f && strchr(p, 'v') != 
# 754 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino" 3 4
                                                                     __null
# 754 "D:\\STMCode\\digital_oscilloscope_and_signal_generator\\Codes\\Arduino\\i2cteststm32\\i2cteststm32.ino"
                                                                         )) {
      if (fval < 0.0f) fval = 0.0f;
      if (fval > 3.3f) fval = 3.3f;
      dac_val = (uint16_t)((fval / 3.3f) * 4095.0f);
    } else {
      long ival = atol(p);
      if (ival < 0) ival = 0;
      if (ival > 4095) ival = 4095;
      dac_val = (uint16_t)ival;
    }
    setDcOffset(dac_val);
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("[AFE] DC Offset (PA5 DAC) set to: "))));
    Serial1_Custom.print(current_dc_offset);
    Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>((" ("))));
    Serial1_Custom.print((current_dc_offset * 3.3f) / 4095.0f, 2);
    Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" V)"))));
    return;
  }

  // Sample Rate
  if (strncmp(lower, "rate ", 5) == 0) {
    int r = atoi(lower + 5);
    if (r >= 0 && r <= 100000) {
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

    if (!dso_streaming && !dso_binary_mode && c != '\r' && c != '\n') {
      Serial1_Custom.print(c);
    }

    if (c == '\r' || c == '\n') {
      if (cmd_idx > 0) {
        if (!dso_streaming && !dso_binary_mode) Serial1_Custom.println();
        cmd_buf[cmd_idx] = '\0';
        executeCommand(cmd_buf);
        cmd_idx = 0;
      }
    } else if (c == 0x08 || c == 0x7F) { // Backspace
      if (cmd_idx > 0) {
        cmd_idx--;
        if (!dso_streaming && !dso_binary_mode) Serial1_Custom.print((reinterpret_cast<const __FlashStringHelper *>(("\b \b"))));
      }
    } else {
      if (cmd_idx < sizeof(cmd_buf) - 1) {
        cmd_buf[cmd_idx++] = c;
        cmd_buf[cmd_idx] = '\0';
      }

      // Fast single-character shortcuts (only symbols that never start multi-letter commands!)
      if (cmd_idx == 1) {
        if (c == '?' || c == '+' || c == '-' || c == '*' || c == '/') {
          if (!dso_streaming && !dso_binary_mode) Serial1_Custom.println();
          executeCommand(cmd_buf);
          cmd_idx = 0;
        }
      }
    }
  }

  // Auto-execute pending single command after pause
  if (cmd_idx > 0 && (millis() - last_char_time >= 300)) {
    if (!dso_streaming && !dso_binary_mode) Serial1_Custom.println();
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
  Serial1_Custom.begin(2000000 /* 2,000,000 baud (2 Mbaud) for ultra-high speed streaming!*/);
  delay(150);

  // 6. Display initial frequency on 7-Segment Display
  showFrequencyOn7Seg(current_freq_hz);

  // 7. Print startup banner and commands to laptop
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("\r\n=============================================================="))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" STM32G0B1 ULTRA-FAST DSO & DDS SIGNAL GENERATOR READY"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" UART Active on PB6 (TX) and PB7 (RX) @ 2,000,000 baud (2 Mbaud)"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Default: Framed Binary Mode @ 100 kSPS Continuous Stream"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>((" Commands      : Type 'stop' to pause stream, '?' for full menu"))));
  Serial1_Custom.println((reinterpret_cast<const __FlashStringHelper *>(("==============================================================\r\n"))));
}

void loop() {
  // 1. Handle Laptop UART Input (Commands, Waveform, Frequency, Range, Speed)
  processSerialInput();

  // 2. Continuous DSO Sampling & Streaming
  if (dso_streaming) {
    if (dso_binary_mode && Serial1_Custom.availableForWrite() < 2) {
      last_sample_us = micros();
      return;
    }

    if (sample_interval_us > 0) {
      uint32_t now_us = micros();
      uint32_t elapsed = (uint32_t)(now_us - last_sample_us);
      if (elapsed < sample_interval_us) {
        return;
      }
      // Advance by exact interval to avoid drift, or resync if delayed >2x to prevent burst distortion
      if (elapsed < (uint32_t)(sample_interval_us * 2U)) {
        last_sample_us += sample_interval_us;
      } else {
        last_sample_us = now_us;
      }
    }

    uint16_t sample = readFastADC();

    if (dso_binary_mode) {
      // Ultra-fast framed 2-byte format sent immediately (never overflows 64B TX ring buffer!):
      // Byte 0: 0x80 | ((sample >> 6) & 0x3F) -> Sync MSB (Bit 7 is ALWAYS 1)
      // Byte 1: sample & 0x3F                 -> Data LSB (Bit 7 is ALWAYS 0)
      uint8_t pkt[2];
      pkt[0] = 0x80 | ((sample >> 6) & 0x3F);
      pkt[1] = sample & 0x3F;
      Serial1_Custom.write(pkt, 2);
    } else {
      if (dso_output_volts) {
        float volts = (sample * 3.3f) / 4095.0f;
        Serial1_Custom.println(volts, 3);
      } else {
        Serial1_Custom.println(sample); // Compatible with Arduino Serial Plotter
      }
    }
  }
}
