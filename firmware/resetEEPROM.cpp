/*
 * eeprom_factory_reset.ino
 * ========================
 * Standalone sketch for ATtiny404.
 * Flash this ONCE to wipe all EEPROM to 0xFF, then reflash number.c.
 *
 * What it resets:
 *   Bytes 0–3  : filter_mins           → 0xFFFFFFFF (treated as 0 on boot)
 *   Bytes 4–7  : filter_replacements   → 0xFFFFFFFF (treated as 0 on boot)
 *   Byte  8    : fan_mode              → 0xFF       (treated as AUTO on boot)
 *   Bytes 9–10 : cal_factor            → 0xFFFF     (triggers CAL mode on boot)
 *
 * After erasing, the display shows "---" and holds there permanently.
 * You can verify success over serial (PB2, 9600 8N1): prints "OK\n" when done.
 *
 * USAGE
 * -----
 *   1. Open this sketch in Arduino IDE with DxCore / ATtiny404 selected.
 *   2. Set Tools > Clock: 16 MHz internal.
 *   3. Flash via UPDI programmer.
 *   4. Wait ~1 second (display shows "---").
 *   5. Reflash number.c — device will now boot into CAL mode.
 *
 * NOTE: eeprom_update_byte only writes if the byte has changed, so this is
 * safe to run multiple times with no extra EEPROM wear.
 */

#include <avr/io.h>
#include <avr/eeprom.h>

/* ATtiny404 EEPROM is 128 bytes.  We only erase the 11 bytes used by the
 * firmware; the rest are left untouched. */
#define EEPROM_USED_BYTES  11

/* Display pin assignments (match number.c exactly). */
#define SDI_PIN  PIN1_bm   /* PA1 */
#define CLK_PIN  PIN2_bm   /* PA2 */
#define LD_PIN   PIN3_bm   /* PA3 */
#define DIG1_PIN PIN4_bm   /* PA4 — units    (PNP, LOW = on) */
#define DIG3_PIN PIN5_bm   /* PA5 — hundreds (PNP, LOW = on) */
#define DIG2_PIN PIN7_bm   /* PA7 — tens     (PNP, LOW = on) */

/* "---" segment pattern: middle bar only (G = bit 4). */
static const uint16_t SEG_DASH = 0b000010000;

static void seg_send(uint16_t w) {
    for (int8_t b = 15; b >= 0; b--) {
        if (w & ((uint16_t)1 << b)) PORTA.OUTSET = SDI_PIN;
        else                         PORTA.OUTCLR = SDI_PIN;
        PORTA.OUTSET = CLK_PIN;
        PORTA.OUTCLR = CLK_PIN;
    }
    PORTA.OUTSET = LD_PIN;
    PORTA.OUTCLR = LD_PIN;
}

static void show_dashes(void) {
    /* Drive all three digits with "---" permanently (no multiplexing needed). */
    PORTA.OUTCLR = DIG1_PIN | DIG2_PIN | DIG3_PIN; /* all three digits ON */
    seg_send(SEG_DASH);
}

void setup() {
    /* Display init. */
    PORTA.DIRSET = SDI_PIN | CLK_PIN | LD_PIN | DIG1_PIN | DIG2_PIN | DIG3_PIN;
    PORTA.OUTCLR = SDI_PIN | CLK_PIN | LD_PIN;
    PORTA.OUTSET = DIG1_PIN | DIG2_PIN | DIG3_PIN; /* all off initially */

    /* Optional serial confirm on PB2. */
    PORTB.DIRSET = PIN2_bm;
    USART0.BAUD  = (uint16_t)((16000000UL * 4UL) / 9600UL);
    USART0.CTRLC = USART_CHSIZE_8BIT_gc;
    USART0.CTRLB = USART_TXEN_bm;

    /* Erase only the bytes the firmware uses. */
    for (uint8_t i = 0; i < EEPROM_USED_BYTES; i++) {
        eeprom_update_byte((uint8_t *)(uint16_t)i, 0xFF);
    }

    /* Serial confirmation. */
    while (!(USART0.STATUS & USART_DREIF_bm));
    USART0.TXDATAL = 'O';
    while (!(USART0.STATUS & USART_DREIF_bm));
    USART0.TXDATAL = 'K';
    while (!(USART0.STATUS & USART_DREIF_bm));
    USART0.TXDATAL = '\n';

    /* Show "---" to indicate completion. */
    show_dashes();
}

void loop() {
    /* Nothing — display holds "---" until reflashed. */
}
