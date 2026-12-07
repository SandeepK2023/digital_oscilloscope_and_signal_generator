/* ========================================================================= */
/* Test 10: Fully Integrated Signal Generator PCB Application                */
/* Hardware Target: STM32G0B1KET6 + AD9833 + MAX7219 + Dual MCP23017 + CD4051 */
/* ========================================================================= */

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* --- Pin Definitions (From Schematic & HW_connections.txt) --- */
#define I2C_PORT            GPIOB
#define I2C_SCL_PIN         GPIO_PIN_6   /* Pin 30 PB6 */
#define I2C_SDA_PIN         GPIO_PIN_7   /* Pin 31 PB7 */

#define SPI_PORT            GPIOB
#define SPI_SCK_PIN         GPIO_PIN_3   /* Pin 27 PB3 */
#define SPI_MOSI_PIN        GPIO_PIN_5   /* Pin 29 PB5 */
#define MAX_LOAD_PIN        GPIO_PIN_4   /* Pin 28 PB4 */
#define AD9833_FSYNC_PIN    GPIO_PIN_8   /* Pin 32 PB8 */

#define MUX2_PORT           GPIOB
#define MUX2_PIN            GPIO_PIN_0   /* Pin 15 PB0 (CD4051 #2 Bit A / S0) */
#define MUX3_PORT           GPIOA
#define MUX3_PIN            GPIO_PIN_7   /* Pin 14 PA7 (CD4051 #2 Bit B / S1) */
#define MUX4_PORT           GPIOA
#define MUX4_PIN            GPIO_PIN_6   /* Pin 13 PA6 (CD4051 #2 Bit C / S2) */

#define MUX0_PORT           GPIOB
#define MUX0_PIN            GPIO_PIN_2   /* Pin 17 PB2 (CD4051 #1 Bit A / S0) */
#define MUX1_PORT           GPIOB
#define MUX1_PIN            GPIO_PIN_1   /* Pin 16 PB1 (CD4051 #1 Bit B / S1) */

/* I2C 7-bit Addresses */
#define MCP1_ADDR           0x20  /* U7: Buttons (GPA0-5), DP (GPA6), Anode (GPA7), LEDs (GPB0-3) */
#define MCP2_ADDR           0x21  /* U5: 17-Segment Cathodes (GPA0-7, GPB0-7) */

/* MCP23017 Registers (IOCON.BANK = 0) */
#define MCP_IODIRA          0x00
#define MCP_IODIRB          0x01
#define MCP_GPPUA           0x0C
#define MCP_GPPUB           0x0D
#define MCP_GPIOA           0x12
#define MCP_GPIOB           0x13
#define MCP_OLATA           0x14
#define MCP_OLATB           0x15

/* Button Masks on MCP1 Port A (Active-LOW) */
#define BTN_UP              (1U << 0)  /* GPA0: SW1 */
#define BTN_DOWN            (1U << 1)  /* GPA1: SW2 */
#define BTN_SW3             (1U << 2)  /* GPA2: SW3 (Command Mode Toggle) */
#define BTN_MODE            (1U << 3)  /* GPA3: SW4 (Mode Cycle & Commit) */
#define BTN_RIGHT           (1U << 4)  /* GPA4: SW5 (Shift Right / Unit Step) */
#define BTN_LEFT            (1U << 5)  /* GPA5: SW6 (Shift Left / Unit Step) */

/* Status LED Masks on MCP1 Port B (Active-HIGH) */
#define LED_D1_ACTIVE       (1U << 0)  /* GPB0: Green - Signal Generation Active */
#define LED_D2_CMD          (1U << 1)  /* GPB1: Yellow - Command / Edit Mode */
#define LED_D3_POWER        (1U << 2)  /* GPB2: Blue - System Power ON (Always Lit) */
#define LED_D6_CLIP         (1U << 3)  /* GPB3: Red - Clip Warning */

/* MAX7219 Registers (Physical layout: DIG0=U1 Left, DIG1=U2 Middle, DIG2=U3 Right) */
#define MAX7219_REG_DIG0    0x01  /* U1: Leftmost digit */
#define MAX7219_REG_DIG1    0x02  /* U2: Middle digit */
#define MAX7219_REG_DIG2    0x03  /* U3: Rightmost digit */
#define MAX7219_REG_DECODE  0x09
#define MAX7219_REG_INTENS  0x0A
#define MAX7219_REG_SCAN    0x0B
#define MAX7219_REG_SHUTDN  0x0C
#define MAX7219_REG_TEST    0x0F

/* System Modes */
typedef enum {
    MODE_FREQ = 0,
    MODE_SHAPE,
    MODE_OFFSET,
    MODE_SCALE,
    MODE_COUNT
} SystemMode_t;

typedef enum {
    WAVE_SINE = 0,
    WAVE_TRIANGLE,
    WAVE_SQUARE
} Waveform_t;

/* Active & Staged System Configurations */
typedef struct {
    uint16_t   freq_raw;        /* 100 to 999 (e.g. 100 with unit kHz = 1.00 kHz) */
    uint8_t    freq_unit;       /* 0: Hz ('H'), 1: kHz ('K'), 2: MHz ('M') */
    Waveform_t shape;           /* SINE, TRIANGLE, SQUARE */
    int16_t    offset_decivolt; /* -30 to +30 (-3.0V to +3.0V) */
    uint8_t    scale_idx;       /* 0 to 7 (CD4051 channel) */
} GeneratorSettings_t;

static GeneratorSettings_t active_cfg = {
    .freq_raw = 100,
    .freq_unit = 1,
    .shape = WAVE_TRIANGLE,     /* Default TRIANGLE waveform */
    .offset_decivolt = 0,
    .scale_idx = 4              /* x1 scale */
};

static GeneratorSettings_t staged_cfg;
static bool command_mode_active = false;
static SystemMode_t current_mode = MODE_FREQ;

/* Forward Declarations */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void Hardware_Init(void);
static void ApplyHardwareSettings(void);
static void UpdateDisplays(void);
static void ShowModeBanner(char banner);
static void Set17Seg(char c, bool dp);
static void MAX7219_Write(uint8_t reg, uint8_t data);
static void AD9833_SetOutput(uint32_t freq_hz, Waveform_t shape);

/* ========================================================================= */
/* --- Bit-Banged Software I2C for MCP23017 #1 & #2 on PB6/PB7 ---           */
/* ========================================================================= */

static inline void I2C_Delay(void)
{
    for (volatile int i = 0; i < 40; i++)
    {
        __NOP();
    }
}

static void I2C_Start(void)
{
    GPIOB->BSRR = I2C_SDA_PIN; /* SDA High */
    I2C_Delay();
    GPIOB->BSRR = I2C_SCL_PIN; /* SCL High */
    I2C_Delay();
    GPIOB->BRR  = I2C_SDA_PIN; /* SDA Low */
    I2C_Delay();
    GPIOB->BRR  = I2C_SCL_PIN; /* SCL Low */
    I2C_Delay();
}

static void I2C_Stop(void)
{
    GPIOB->BRR  = I2C_SDA_PIN; /* SDA Low */
    I2C_Delay();
    GPIOB->BSRR = I2C_SCL_PIN; /* SCL High */
    I2C_Delay();
    GPIOB->BSRR = I2C_SDA_PIN; /* SDA High */
    I2C_Delay();
}

static bool I2C_WriteByte(uint8_t data)
{
    for (int i = 7; i >= 0; i--)
    {
        if (data & (1U << i))
        {
            GPIOB->BSRR = I2C_SDA_PIN;
        }
        else
        {
            GPIOB->BRR  = I2C_SDA_PIN;
        }
        I2C_Delay();
        GPIOB->BSRR = I2C_SCL_PIN;
        I2C_Delay();
        GPIOB->BRR  = I2C_SCL_PIN;
        I2C_Delay();
    }

    /* 9th Clock: Sample ACK */
    GPIOB->BSRR = I2C_SDA_PIN; /* Release SDA */
    I2C_Delay();
    GPIOB->BSRR = I2C_SCL_PIN;
    I2C_Delay();
    bool ack = ((GPIOB->IDR & I2C_SDA_PIN) == 0);
    GPIOB->BRR  = I2C_SCL_PIN;
    I2C_Delay();

    return ack;
}

static uint8_t I2C_ReadByte(bool ack)
{
    uint8_t data = 0;
    GPIOB->BSRR = I2C_SDA_PIN; /* Release SDA */

    for (int i = 7; i >= 0; i--)
    {
        GPIOB->BSRR = I2C_SCL_PIN;
        I2C_Delay();
        if (GPIOB->IDR & I2C_SDA_PIN)
        {
            data |= (1U << i);
        }
        GPIOB->BRR = I2C_SCL_PIN;
        I2C_Delay();
    }

    if (ack)
    {
        GPIOB->BRR = I2C_SDA_PIN;  /* ACK (drive low) */
    }
    else
    {
        GPIOB->BSRR = I2C_SDA_PIN; /* NACK (leave high) */
    }
    I2C_Delay();
    GPIOB->BSRR = I2C_SCL_PIN;
    I2C_Delay();
    GPIOB->BRR = I2C_SCL_PIN;
    GPIOB->BSRR = I2C_SDA_PIN;
    I2C_Delay();

    return data;
}

static void I2C_BusReset(void)
{
    /* 9 clock pulses on SCL with SDA high to clear any hung slave */
    GPIOB->BSRR = I2C_SDA_PIN;
    for (int i = 0; i < 9; i++)
    {
        GPIOB->BSRR = I2C_SCL_PIN;
        I2C_Delay();
        GPIOB->BRR  = I2C_SCL_PIN;
        I2C_Delay();
    }
    I2C_Start();
    I2C_Stop();
}

static bool MCP_WriteReg(uint8_t addr_7bit, uint8_t reg, uint8_t val)
{
    for (int retry = 0; retry < 3; retry++)
    {
        I2C_Start();
        if (!I2C_WriteByte((addr_7bit << 1) | 0x00)) { I2C_Stop(); continue; }
        if (!I2C_WriteByte(reg))                      { I2C_Stop(); continue; }
        if (!I2C_WriteByte(val))                      { I2C_Stop(); continue; }
        I2C_Stop();
        return true;
    }
    return false;
}

static bool MCP_ReadReg(uint8_t addr_7bit, uint8_t reg, uint8_t *val)
{
    for (int retry = 0; retry < 3; retry++)
    {
        I2C_Start();
        if (!I2C_WriteByte((addr_7bit << 1) | 0x00)) { I2C_Stop(); continue; }
        if (!I2C_WriteByte(reg))                      { I2C_Stop(); continue; }
        I2C_Stop();

        I2C_Start();
        if (!I2C_WriteByte((addr_7bit << 1) | 0x01)) { I2C_Stop(); continue; }
        *val = I2C_ReadByte(false); /* NACK */
        I2C_Stop();
        return true;
    }
    return false;
}

/* ========================================================================= */
/* --- 17-Segment Display Driver (DS1: 17SEG_CUSTOM_CA - Common Anode)       */
/* ========================================================================= */

/**
  * @brief Update 17-segment display on U5 (Cathodes) & U7 (Anode / DP)
  * @param c: Character ('H', 'K', 'M', 'S', 'T', 'Q', ' ', or '8' for test)
  * @param dp: true = DP ON, false = DP OFF
  */
static void Set17Seg(char c, bool dp)
{
    /*
     * U5 (MCP23017 #2 at 0x21) Cathode Mapping (from Schematic):
     * Port A:
     *   bit 0: Pin 1 (Seg A)
     *   bit 1: Pin 2 (Seg M)
     *   bit 2: Pin 3 (Seg K)
     *   bit 3: Pin 4 (Seg H)
     *   bit 4: Pin 5 (Seg U)
     *   bit 5: Pin 6 (Seg S)
     *   bit 6: Pin 7 (Seg T)
     *   bit 7: Pin 8 (Seg G)
     * Port B:
     *   bit 0: Pin 9  (Seg F)
     *   bit 1: Pin 10 (Seg E)
     *   bit 2: Pin 13 (Seg D)
     *   bit 3: Pin 14 (Seg R)
     *   bit 4: Pin 15 (Seg P)
     *   bit 5: Pin 16 (Seg C)
     *   bit 6: Pin 17 (Seg N)
     *   bit 7: Pin 18 (Seg B)
     *
     * Cathodes are Active-LOW (0 = Lit, 1 = OFF).
     */
    uint8_t a = 0xFF;
    uint8_t b = 0xFF;

    switch (c)
    {
        case 'H': /* F, E, B, C, G, H */
            a = 0x77; /* G (bit 7), H (bit 3) */
            b = 0x5C; /* F (bit 0), E (bit 1), C (bit 5), B (bit 7) */
            break;

        case 'K': /* F, E, G, N, R */
            a = 0x7F; /* G (bit 7) */
            b = 0xB4; /* F (bit 0), E (bit 1), R (bit 3), N (bit 6) */
            break;

        case 'M': /* F, E, B, C, K, N */
            a = 0xFB; /* K (bit 2) */
            b = 0x1C; /* F (bit 0), E (bit 1), C (bit 5), N (bit 6), B (bit 7) */
            break;

        case 'T': /* A, M, S */
            a = 0xDC; /* A (bit 0), M (bit 1), S (bit 5) */
            b = 0xFF;
            break;

        case 'S': /* A, F, G, H, C, D */
            a = 0x76; /* A (bit 0), H (bit 3), G (bit 7) */
            b = 0xDA; /* F (bit 0), D (bit 2), C (bit 5) */
            break;

        case 'Q': /* A, B, C, D, E, F, R */
            a = 0xFE; /* A (bit 0) */
            b = 0x50; /* F (bit 0), E (bit 1), D (bit 2), R (bit 3), C (bit 5), B (bit 7) */
            break;

        case '8': /* ALL SEGMENTS ON (Self-Test) */
            a = 0x00;
            b = 0x00;
            break;

        default: /* Blank / OFF */
            a = 0xFF;
            b = 0xFF;
            break;
    }

    /* 1. Drive Cathodes on U5 (0x21) */
    MCP_WriteReg(MCP2_ADDR, MCP_GPIOA, a);
    MCP_WriteReg(MCP2_ADDR, MCP_GPIOB, b);

    /*
     * 2. Drive Anode & DP on U7 (MCP23017 #1 at 0x20):
     *    GPA7: BC557 PNP Transistor Base.
     *          GPA7 = 0 pulls base LOW through R9 (1k) -> BC557 turns ON -> Pin 11 gets +3.3V!
     *          GPA7 = 1 turns BC557 OFF.
     *    GPA6: Decimal Point (DP) Cathode via R10 (1k) to Pin 12.
     *          GPA6 = 0 turns DP ON.
     *          GPA6 = 1 turns DP OFF.
     *    GPA0-5: Inputs with pullups (maintain 1s in latch)
     */
    uint8_t olata;
    if (c == ' ')
    {
        olata = 0xBF; /* BC557 OFF (GPA7=1), DP OFF (GPA6=1), inputs high */
    }
    else
    {
        /* BC557 ON (GPA7=0); GPA6: 0 for DP ON, 1 for DP OFF */
        olata = dp ? 0x3F : 0x7F;
    }

    MCP_WriteReg(MCP1_ADDR, MCP_GPIOA, olata);
}

/* ========================================================================= */
/* --- MAX7219 3-Digit 7-Segment Display Driver (PB3/PB4/PB5) ---            */
/* ========================================================================= */

static void MAX7219_Write(uint8_t reg, uint8_t data)
{
    HAL_GPIO_WritePin(GPIOB, MAX_LOAD_PIN, GPIO_PIN_RESET); /* LOAD low */

    uint16_t word = ((uint16_t)reg << 8) | data;
    for (int i = 15; i >= 0; i--)
    {
        HAL_GPIO_WritePin(GPIOB, SPI_SCK_PIN, GPIO_PIN_RESET);
        if (word & (1U << i))
        {
            HAL_GPIO_WritePin(GPIOB, SPI_MOSI_PIN, GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(GPIOB, SPI_MOSI_PIN, GPIO_PIN_RESET);
        }

        for (volatile int d = 0; d < 4; d++) { __NOP(); }
        HAL_GPIO_WritePin(GPIOB, SPI_SCK_PIN, GPIO_PIN_SET);
        for (volatile int d = 0; d < 4; d++) { __NOP(); }
    }

    HAL_GPIO_WritePin(GPIOB, SPI_SCK_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, MAX_LOAD_PIN, GPIO_PIN_SET);   /* LOAD high (latch) */
}

static void MAX7219_Init(void)
{
    MAX7219_Write(MAX7219_REG_SHUTDN, 0x01); /* Normal Operation */
    MAX7219_Write(MAX7219_REG_SCAN,   0x02); /* Scan Digits 0, 1, 2 */
    MAX7219_Write(MAX7219_REG_INTENS, 0x0A); /* Brightness 10/15 */
    MAX7219_Write(MAX7219_REG_DECODE, 0x07); /* BCD Decode on Digits 0, 1, 2 */
    MAX7219_Write(MAX7219_REG_TEST,   0x00); /* Normal Display Mode */
}

/* ========================================================================= */
/* --- AD9833 DDS Signal Generator Driver (PB3/PB5/PB8) ---                  */
/* ========================================================================= */

static void AD9833_WriteWord(uint16_t word)
{
    HAL_GPIO_WritePin(GPIOB, AD9833_FSYNC_PIN, GPIO_PIN_RESET); /* FSYNC low */
    HAL_GPIO_WritePin(GPIOB, SPI_SCK_PIN, GPIO_PIN_SET);        /* SCLK idle high (Mode 2) */

    for (int i = 15; i >= 0; i--)
    {
        if (word & (1U << i))
        {
            HAL_GPIO_WritePin(GPIOB, SPI_MOSI_PIN, GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(GPIOB, SPI_MOSI_PIN, GPIO_PIN_RESET);
        }

        HAL_GPIO_WritePin(GPIOB, SPI_SCK_PIN, GPIO_PIN_RESET); /* Falling edge */
        for (volatile int d = 0; d < 4; d++) { __NOP(); }
        HAL_GPIO_WritePin(GPIOB, SPI_SCK_PIN, GPIO_PIN_SET);   /* Rising edge */
        for (volatile int d = 0; d < 4; d++) { __NOP(); }
    }

    HAL_GPIO_WritePin(GPIOB, AD9833_FSYNC_PIN, GPIO_PIN_SET);   /* FSYNC high */
}

static void AD9833_SetOutput(uint32_t freq_hz, Waveform_t shape)
{
    /* FreqWord = (freq_hz * 2^28) / 25,000,000 */
    uint64_t f_val = ((uint64_t)freq_hz * 268435456ULL) / 25000000ULL;
    uint16_t lsb = (uint16_t)(f_val & 0x3FFFU) | 0x4000U;
    uint16_t msb = (uint16_t)((f_val >> 14) & 0x3FFFU) | 0x4000U;

    uint16_t wave_cmd = 0x2000; /* SINE */
    if (shape == WAVE_TRIANGLE)     wave_cmd = 0x2002;
    else if (shape == WAVE_SQUARE)  wave_cmd = 0x2028;

    AD9833_WriteWord(0x2100);   /* Reset DDS */
    AD9833_WriteWord(lsb);      /* Set LSB */
    AD9833_WriteWord(msb);      /* Set MSB */
    AD9833_WriteWord(0xC000);   /* Phase 0 */
    AD9833_WriteWord(wave_cmd); /* Enable selected waveform output */
}

/* ========================================================================= */
/* --- Hardware Actuation: DAC Offset & CD4051 Scale MUX ---                 */
/* ========================================================================= */

static void SetDCOffset(int16_t decivolts)
{
    /* Range: -30 to +30 (-3.0V to +3.0V) */
    if (decivolts < -30) decivolts = -30;
    if (decivolts > 30)  decivolts = 30;

    int32_t code = ((int32_t)(decivolts + 30) * 4095) / 60;
    if (code < 0)    code = 0;
    if (code > 4095) code = 4095;

    DAC1->DHR12R2 = (uint32_t)code;
}

static void SetAmplitudeScale(uint8_t ch)
{
    ch &= 0x07;
    HAL_GPIO_WritePin(MUX2_PORT, MUX2_PIN, (ch & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MUX3_PORT, MUX3_PIN, (ch & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MUX4_PORT, MUX4_PIN, (ch & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void ApplyHardwareSettings(void)
{
    /* 1. Calculate actual frequency in Hz */
    uint32_t freq_hz = active_cfg.freq_raw;
    if (active_cfg.freq_unit == 1)      freq_hz = active_cfg.freq_raw * 10UL;    /* e.g. 100 -> 1000 Hz = 1.00 kHz */
    else if (active_cfg.freq_unit == 2) freq_hz = active_cfg.freq_raw * 10000UL; /* e.g. 100 -> 1,000,000 Hz = 1.00 MHz */

    /* 2. Output to AD9833 DDS */
    AD9833_SetOutput(freq_hz, active_cfg.shape);

    /* 3. Output DC Offset via DAC1 Channel 2 (PA5) */
    SetDCOffset(active_cfg.offset_decivolt);

    /* 4. Output Amplitude Scaling via CD4051 #2 (PB0, PA7, PA6) */
    SetAmplitudeScale(active_cfg.scale_idx);

    /* 5. Update Status LEDs on MCP1 Port B */
    uint8_t leds = LED_D3_POWER; /* Blue Power LED is ALWAYS ON */
    if (command_mode_active)
    {
        leds |= LED_D2_CMD;    /* Yellow Command Mode LED */
    }
    else
    {
        leds |= LED_D1_ACTIVE; /* Green Signal Active LED */
    }

    if (active_cfg.offset_decivolt > 25 || active_cfg.offset_decivolt < -25 || active_cfg.scale_idx >= 6)
    {
        leds |= LED_D6_CLIP;   /* Red Clip Warning LED */
    }

    MCP_WriteReg(MCP1_ADDR, MCP_GPIOB, leds);
}

/* ========================================================================= */
/* --- Display Rendering (7-Segment & 17-Segment) ---                        */
/* ========================================================================= */

static void ShowModeBanner(char banner)
{
    /* Physical: DIG0=U1 Left, DIG1=U2 Middle, DIG2=U3 Right */
    MAX7219_Write(MAX7219_REG_DECODE, 0x00); /* Raw segment mode */
    if (banner == 'F')
    {
        MAX7219_Write(MAX7219_REG_DIG0, 0x47); /* 'F' on DIG_0 (U1 Left) */
        MAX7219_Write(MAX7219_REG_DIG1, 0x00);
        MAX7219_Write(MAX7219_REG_DIG2, 0x00);
    }
    else if (banner == 'S')
    {
        MAX7219_Write(MAX7219_REG_DIG0, 0x5B); /* 'S' */
        MAX7219_Write(MAX7219_REG_DIG1, 0x00);
        MAX7219_Write(MAX7219_REG_DIG2, 0x00);
    }
    else if (banner == 'O')
    {
        MAX7219_Write(MAX7219_REG_DIG0, 0x7E); /* 'O' */
        MAX7219_Write(MAX7219_REG_DIG1, 0x00);
        MAX7219_Write(MAX7219_REG_DIG2, 0x00);
    }
    else if (banner == 'X')
    {
        MAX7219_Write(MAX7219_REG_DIG0, 0x49); /* 'X' */
        MAX7219_Write(MAX7219_REG_DIG1, 0x00);
        MAX7219_Write(MAX7219_REG_DIG2, 0x00);
    }

    Set17Seg(' ', false);
    HAL_Delay(400); /* Show banner briefly for 400ms */
}

static void UpdateDisplays(void)
{
    GeneratorSettings_t *cfg = command_mode_active ? &staged_cfg : &active_cfg;

    switch (current_mode)
    {
        case MODE_FREQ: {
            MAX7219_Write(MAX7219_REG_DECODE, 0x07); /* BCD Decode on digits 0, 1, 2 */
            uint8_t d0 = cfg->freq_raw % 10;
            uint8_t d1 = (cfg->freq_raw / 10) % 10;
            uint8_t d2 = (cfg->freq_raw / 100) % 10;

            if (cfg->freq_unit == 1 || cfg->freq_unit == 2)
            {
                /* In kHz and MHz, light DP on middle digit (e.g. 1.00 K or 1.00 M) */
                d1 |= 0x80;
            }

            /* Physical: DIG0=U1 Left (d2), DIG1=U2 Middle (d1), DIG2=U3 Right (d0) */
            MAX7219_Write(MAX7219_REG_DIG0, d2);
            MAX7219_Write(MAX7219_REG_DIG1, d1);
            MAX7219_Write(MAX7219_REG_DIG2, d0);

            if (cfg->freq_unit == 0)      Set17Seg('H', false);
            else if (cfg->freq_unit == 1) Set17Seg('K', true);
            else                          Set17Seg('M', false);
            break;
        }

        case MODE_SHAPE: {
            MAX7219_Write(MAX7219_REG_DECODE, 0x00); /* Raw segment mode */
            if (cfg->shape == WAVE_SINE)
            {
                MAX7219_Write(MAX7219_REG_DIG0, 0x5B); /* 'S' on U1 */
                MAX7219_Write(MAX7219_REG_DIG1, 0x30); /* 'I' on U2 */
                MAX7219_Write(MAX7219_REG_DIG2, 0x15); /* 'n' on U3 */
                Set17Seg('S', false);
            }
            else if (cfg->shape == WAVE_TRIANGLE)
            {
                MAX7219_Write(MAX7219_REG_DIG0, 0x07); /* 't' on U1 */
                MAX7219_Write(MAX7219_REG_DIG1, 0x05); /* 'r' on U2 */
                MAX7219_Write(MAX7219_REG_DIG2, 0x30); /* 'I' on U3 */
                Set17Seg('T', false);
            }
            else
            {
                MAX7219_Write(MAX7219_REG_DIG0, 0x5B); /* 'S' on U1 */
                MAX7219_Write(MAX7219_REG_DIG1, 0x67); /* 'q' on U2 */
                MAX7219_Write(MAX7219_REG_DIG2, 0x05); /* 'r' on U3 */
                Set17Seg('Q', false);
            }
            break;
        }

        case MODE_OFFSET: {
            MAX7219_Write(MAX7219_REG_DECODE, 0x06); /* DIG1 & DIG2 decoded; DIG0 raw for sign */
            int16_t v = cfg->offset_decivolt;
            uint8_t sign_seg = (v < 0) ? 0x01 : 0x00; /* Segment G (dash '-') */
            if (v < 0) v = -v;

            MAX7219_Write(MAX7219_REG_DIG0, sign_seg);
            MAX7219_Write(MAX7219_REG_DIG1, ((v / 10) % 10) | 0x80); /* DP enabled */
            MAX7219_Write(MAX7219_REG_DIG2, v % 10);
            Set17Seg(' ', false);
            break;
        }

        case MODE_SCALE: {
            MAX7219_Write(MAX7219_REG_DECODE, 0x07); /* Decode mode */
            static const uint16_t scale_disp[8] = {7, 14, 28, 50, 100, 200, 400, 700};
            uint16_t val = scale_disp[cfg->scale_idx];

            MAX7219_Write(MAX7219_REG_DIG0, ((val / 100) % 10) | 0x80);
            MAX7219_Write(MAX7219_REG_DIG1, (val / 10) % 10);
            MAX7219_Write(MAX7219_REG_DIG2, val % 10);
            Set17Seg(' ', false);
            break;
        }

        default:
            break;
    }
}

/* ========================================================================= */
/* --- Button Input & Hardware Initialization ---                            */
/* ========================================================================= */

static uint8_t ReadButtons(void)
{
    uint8_t val = 0xFF;
    if (!MCP_ReadReg(MCP1_ADDR, MCP_GPIOA, &val))
    {
        return 0;
    }
    /* Buttons are active-LOW on GPA0-5: 0 = Pressed, 1 = Unpressed */
    return (~val) & 0x3FU;
}

static void Hardware_Init(void)
{
    /* 1. Configure I2C Pins (PB6, PB7) as Open-Drain Output */
    GPIOB->BSRR = I2C_SCL_PIN | I2C_SDA_PIN;
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = I2C_SCL_PIN | I2C_SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Reset I2C bus in case any slave was holding SDA low */
    I2C_BusReset();

    /* 2. Configure SPI / Control Pins for MAX7219 & AD9833 (PB3, PB4, PB5, PB8) */
    GPIO_InitStruct.Pin = SPI_SCK_PIN | MAX_LOAD_PIN | SPI_MOSI_PIN | AD9833_FSYNC_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    HAL_GPIO_WritePin(GPIOB, MAX_LOAD_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, AD9833_FSYNC_PIN, GPIO_PIN_SET);

    /* 3. Configure CD4051 #2 (PB0, PA7, PA6) and #1 (PB2, PB1) */
    GPIO_InitStruct.Pin = MUX2_PIN | MUX0_PIN | MUX1_PIN;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = MUX3_PIN | MUX4_PIN;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Auxiliary MUX CD4051 #1: channel 0 */
    HAL_GPIO_WritePin(MUX0_PORT, MUX0_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MUX1_PORT, MUX1_PIN, GPIO_PIN_RESET);

    /* 4. Configure DAC1 Channel 2 on PA5 */
    __HAL_RCC_DAC1_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    DAC1->CR |= DAC_CR_EN2;

    /* 5. Initialize MCP23017 #1 (0x20) and #2 (0x21) */
    MCP_WriteReg(MCP1_ADDR, 0x0A, 0x00); /* Force BANK=0 */
    MCP_WriteReg(MCP1_ADDR, 0x05, 0x00);
    MCP_WriteReg(MCP2_ADDR, 0x0A, 0x00);
    MCP_WriteReg(MCP2_ADDR, 0x05, 0x00);

    /* MCP1 (0x20): GPA0-5 inputs with pullups, GPA6-7 outputs. GPB0-7 all outputs */
    MCP_WriteReg(MCP1_ADDR, MCP_IODIRA, 0x3F);
    MCP_WriteReg(MCP1_ADDR, MCP_GPPUA,  0x3F);
    MCP_WriteReg(MCP1_ADDR, MCP_IODIRB, 0x00);

    /* GPA7=0 (BC557 PNP Anode ON), GPA6=1 (DP OFF) */
    MCP_WriteReg(MCP1_ADDR, MCP_GPIOA,  0x40);

    /* MCP2 (0x21): GPA0-7 and GPB0-7 all outputs (16 cathodes) */
    MCP_WriteReg(MCP2_ADDR, MCP_IODIRA, 0x00);
    MCP_WriteReg(MCP2_ADDR, MCP_IODIRB, 0x00);
    MCP_WriteReg(MCP2_ADDR, MCP_GPIOA,  0xFF); /* All OFF */
    MCP_WriteReg(MCP2_ADDR, MCP_GPIOB,  0xFF); /* All OFF */

    /* 6. Initialize MAX7219 */
    MAX7219_Init();
}

/* ========================================================================= */
/* --- Main Application & State Machine ---                                  */
/* ========================================================================= */

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    Hardware_Init();

    /* --- Power-On Self-Test: Turn on all LEDs & Displays for 500ms --- */
    MCP_WriteReg(MCP1_ADDR, MCP_GPIOB, 0x0F); /* All 4 Status LEDs ON */
    MAX7219_Write(MAX7219_REG_DECODE, 0x00);  /* Raw segment mode */
    MAX7219_Write(MAX7219_REG_DIG0, 0xFF);    /* Digit 0 all segments ON */
    MAX7219_Write(MAX7219_REG_DIG1, 0xFF);    /* Digit 1 all segments ON */
    MAX7219_Write(MAX7219_REG_DIG2, 0xFF);    /* Digit 2 all segments ON */
    Set17Seg('8', true);                      /* All 17 segments + DP ON! */
    HAL_Delay(500);

    /* Apply initial active settings: 1.00 kHz Triangle Wave */
    ApplyHardwareSettings();
    UpdateDisplays();

    uint8_t last_buttons = 0;

    /* Infinite State Machine Loop */
    while (1)
    {
        uint8_t raw = ReadButtons();
        uint8_t pressed = raw & (~last_buttons); /* Detect rising edge of press */
        last_buttons = raw;

        /* SW3 (GPA2): Toggles Command Mode */
        if (pressed & BTN_SW3)
        {
            command_mode_active = !command_mode_active;
            if (command_mode_active)
            {
                /* Enter Command Mode: copy active settings to staging buffer */
                staged_cfg = active_cfg;
                current_mode = MODE_FREQ;
                ShowModeBanner('F');
            }
            else
            {
                /* Exit Command Mode: COMMIT staged changes to active hardware */
                active_cfg = staged_cfg;
                ApplyHardwareSettings();
            }
            ApplyHardwareSettings();
            UpdateDisplays();
        }

        /* --- Editing inside Command / Edit Mode --- */
        if (command_mode_active)
        {
            /* SW4 (GPA3): Mode Cycle & Value Commit */
            if (pressed & BTN_MODE)
            {
                /* Commit staged configuration to active hardware configuration */
                active_cfg = staged_cfg;
                ApplyHardwareSettings();

                /* Switch to next mode */
                current_mode = (SystemMode_t)((current_mode + 1) % MODE_COUNT);
                if (current_mode == MODE_FREQ)        ShowModeBanner('F');
                else if (current_mode == MODE_SHAPE)  ShowModeBanner('S');
                else if (current_mode == MODE_OFFSET) ShowModeBanner('O');
                else if (current_mode == MODE_SCALE)  ShowModeBanner('X');

                UpdateDisplays();
            }

            /* SW1 (GPA0): UP Button */
            if (pressed & BTN_UP)
            {
                switch (current_mode)
                {
                    case MODE_FREQ:
                        if (staged_cfg.freq_raw < 999)
                        {
                            staged_cfg.freq_raw++;
                        }
                        else
                        {
                            staged_cfg.freq_raw = 100;
                            staged_cfg.freq_unit = (staged_cfg.freq_unit + 1) % 3;
                        }
                        break;

                    case MODE_SHAPE:
                        staged_cfg.shape = (Waveform_t)((staged_cfg.shape + 1) % 3);
                        break;

                    case MODE_OFFSET:
                        if (staged_cfg.offset_decivolt < 30) staged_cfg.offset_decivolt++;
                        break;

                    case MODE_SCALE:
                        if (staged_cfg.scale_idx < 7) staged_cfg.scale_idx++;
                        break;

                    default:
                        break;
                }
                UpdateDisplays();
            }

            /* SW2 (GPA1): DOWN Button */
            if (pressed & BTN_DOWN)
            {
                switch (current_mode)
                {
                    case MODE_FREQ:
                        if (staged_cfg.freq_raw > 100)
                        {
                            staged_cfg.freq_raw--;
                        }
                        else
                        {
                            staged_cfg.freq_raw = 999;
                            staged_cfg.freq_unit = (staged_cfg.freq_unit == 0) ? 2 : (staged_cfg.freq_unit - 1);
                        }
                        break;

                    case MODE_SHAPE:
                        staged_cfg.shape = (staged_cfg.shape == 0) ? 2 : (Waveform_t)(staged_cfg.shape - 1);
                        break;

                    case MODE_OFFSET:
                        if (staged_cfg.offset_decivolt > -30) staged_cfg.offset_decivolt--;
                        break;

                    case MODE_SCALE:
                        if (staged_cfg.scale_idx > 0) staged_cfg.scale_idx--;
                        break;

                    default:
                        break;
                }
                UpdateDisplays();
            }

            /* SW5 (GPA4): Shift Right / Unit Step Up */
            if (pressed & BTN_RIGHT)
            {
                switch (current_mode)
                {
                    case MODE_FREQ:
                        /* Switch unit: Hz -> kHz -> MHz */
                        staged_cfg.freq_unit = (staged_cfg.freq_unit + 1) % 3;
                        break;

                    case MODE_SHAPE:
                        staged_cfg.shape = (Waveform_t)((staged_cfg.shape + 1) % 3);
                        break;

                    case MODE_OFFSET:
                        staged_cfg.offset_decivolt += 5;
                        if (staged_cfg.offset_decivolt > 30) staged_cfg.offset_decivolt = 30;
                        break;

                    case MODE_SCALE:
                        if (staged_cfg.scale_idx < 7) staged_cfg.scale_idx++;
                        break;

                    default:
                        break;
                }
                UpdateDisplays();
            }

            /* SW6 (GPA5): Shift Left / Unit Step Down */
            if (pressed & BTN_LEFT)
            {
                switch (current_mode)
                {
                    case MODE_FREQ:
                        /* Switch unit backwards: MHz -> kHz -> Hz */
                        staged_cfg.freq_unit = (staged_cfg.freq_unit == 0) ? 2 : (staged_cfg.freq_unit - 1);
                        break;

                    case MODE_SHAPE:
                        staged_cfg.shape = (staged_cfg.shape == 0) ? 2 : (Waveform_t)(staged_cfg.shape - 1);
                        break;

                    case MODE_OFFSET:
                        staged_cfg.offset_decivolt -= 5;
                        if (staged_cfg.offset_decivolt < -30) staged_cfg.offset_decivolt = -30;
                        break;

                    case MODE_SCALE:
                        if (staged_cfg.scale_idx > 0) staged_cfg.scale_idx--;
                        break;

                    default:
                        break;
                }
                UpdateDisplays();
            }
        }
        else
        {
            /* --- Direct Controls in Normal RUN Mode --- */
            /* SW1 (GPA0): Frequency UP (+10) */
            if (pressed & BTN_UP)
            {
                if (active_cfg.freq_raw < 990)
                {
                    active_cfg.freq_raw += 10;
                }
                else
                {
                    active_cfg.freq_raw = 100;
                    active_cfg.freq_unit = (active_cfg.freq_unit + 1) % 3;
                }
                ApplyHardwareSettings();
                UpdateDisplays();
            }

            /* SW2 (GPA1): Frequency DOWN (-10) */
            if (pressed & BTN_DOWN)
            {
                if (active_cfg.freq_raw > 109)
                {
                    active_cfg.freq_raw -= 10;
                }
                else
                {
                    active_cfg.freq_raw = 990;
                    active_cfg.freq_unit = (active_cfg.freq_unit == 0) ? 2 : (active_cfg.freq_unit - 1);
                }
                ApplyHardwareSettings();
                UpdateDisplays();
            }

            /* SW4 (GPA3): Direct Waveform Toggle in RUN Mode */
            if (pressed & BTN_MODE)
            {
                active_cfg.shape = (Waveform_t)((active_cfg.shape + 1) % 3);
                ApplyHardwareSettings();
                UpdateDisplays();
            }

            /* SW5 (GPA4): Unit UP in RUN Mode (Hz -> kHz -> MHz) */
            if (pressed & BTN_RIGHT)
            {
                active_cfg.freq_unit = (active_cfg.freq_unit + 1) % 3;
                ApplyHardwareSettings();
                UpdateDisplays();
            }

            /* SW6 (GPA5): Unit DOWN in RUN Mode (MHz -> kHz -> Hz) */
            if (pressed & BTN_LEFT)
            {
                active_cfg.freq_unit = (active_cfg.freq_unit == 0) ? 2 : (active_cfg.freq_unit - 1);
                ApplyHardwareSettings();
                UpdateDisplays();
            }
        }

        HAL_Delay(30); /* 30ms polling rate / button debounce */
    }
}

/* ========================================================================= */
/* --- System Clock Configuration (16 MHz HSI) ---                           */
/* ========================================================================= */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK |
                                  RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
    {
        Error_Handler();
    }
}

static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif
