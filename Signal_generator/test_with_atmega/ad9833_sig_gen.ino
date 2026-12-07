#define F_CPU 8000000UL

#include <avr/io.h>
#include <stdint.h>

// ============================================================
// AD9833 configuration
// ============================================================

#define AD9833_FSYNC   PB2
#define AD9833_MCLK    25000000UL

// ============================================================
// SPI initialization
// ============================================================

void SPI_Init(void)
{
    // ATmega328P:
    //
    // PB3 = MOSI
    // PB5 = SCK
    // PB2 = FSYNC / SS
    //
    // Make all three outputs.

    DDRB |= (1 << PB3) |
            (1 << PB5) |
            (1 << AD9833_FSYNC);

    // FSYNC inactive HIGH
    PORTB |= (1 << AD9833_FSYNC);

    // SPI:
    // SPE  = SPI enable
    // MSTR = Master mode
    // SPR0 = clock divider
    //
    // F_CPU = 8 MHz
    // SPI clock = 8 MHz / 16 = 500 kHz

    SPCR = (1 << SPE) |
           (1 << MSTR) |
           (1 << SPR0);

    SPSR = 0;
}

// ============================================================
// Send one byte through SPI
// ============================================================

void SPI_SendByte(uint8_t data)
{
    SPDR = data;

    // Wait until transmission is complete
    while (!(SPSR & (1 << SPIF)))
    {
        ;
    }
}

// ============================================================
// Send one 16-bit command to AD9833
// ============================================================

void AD9833_Write(uint16_t data)
{
    // FSYNC LOW = begin transmission
    PORTB &= ~(1 << AD9833_FSYNC);

    // AD9833 expects MSB first
    SPI_SendByte((uint8_t)(data >> 8));
    SPI_SendByte((uint8_t)(data & 0xFF));

    // FSYNC HIGH = end transmission
    PORTB |= (1 << AD9833_FSYNC);
}

// ============================================================
// Set AD9833 frequency
// ============================================================

void AD9833_SetFrequency(uint32_t frequency)
{
    uint32_t freq_word;

    /*
       AD9833 frequency equation:

       FREQWORD = frequency × 2^28 / MCLK

       MCLK = 25 MHz
    */

    freq_word =
        ((uint64_t)frequency * 268435456ULL)
        / AD9833_MCLK;

    // --------------------------------------------------------
    // Put AD9833 into RESET
    // B28 = 1
    // --------------------------------------------------------

    AD9833_Write(0x2100);

    // --------------------------------------------------------
    // Send lower 14 bits
    // --------------------------------------------------------

    AD9833_Write(
        0x4000 |
        (freq_word & 0x3FFF)
    );

    // --------------------------------------------------------
    // Send upper 14 bits
    // --------------------------------------------------------

    AD9833_Write(
        0x4000 |
        ((freq_word >> 14) & 0x3FFF)
    );

    // --------------------------------------------------------
    // Release RESET
    // Sine wave
    // --------------------------------------------------------

    AD9833_Write(0x2000);
}

// ============================================================
// Select SINE waveform
// ============================================================

void AD9833_Sine(void)
{
    AD9833_Write(0x2000);
}

// ============================================================
// Select TRIANGLE waveform
// ============================================================

void AD9833_Triangle(void)
{
    AD9833_Write(0x2002);
}

// ============================================================
// Select SQUARE waveform
// ============================================================

void AD9833_Square(void)
{
    AD9833_Write(0x2028);
}

// ============================================================
// MAIN SETUP
// ============================================================

void setup(void)
{
    // Initialize hardware SPI
    SPI_Init();

    // --------------------------------------------------------
    // TEST FREQUENCY
    // --------------------------------------------------------
    // Change this to:
    //
    // 1000    = 1 kHz
    // 10000   = 10 kHz
    // 100000  = 100 kHz
    //
    // --------------------------------------------------------

    AD9833_SetFrequency(1000);

    // --------------------------------------------------------
    // SELECT WAVEFORM
    // --------------------------------------------------------
    //
    // Test these one at a time:
    //
    // AD9833_Sine();
    // AD9833_Triangle();
    // AD9833_Square();
    //
    // --------------------------------------------------------

    AD9833_Square();
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop(void)
{
    /*
       Nothing needs to happen here.

       The AD9833 continuously generates the waveform
       after being configured.

       This is exactly what we want for the final design:
       the MCU is free to handle buttons, display, DSO,
       communication, etc.
    */
}
