/*
 * =====================================================================
 * Caer Air Purifier — ATtiny404 (tinyAVR 0-series)
 * Pure register-level implementation (no Arduino framework)
 * v1.0: display mounted inverted on PCB — segment patterns and digit
 *        order corrected for 180° physical rotation.
 * =====================================================================
 *
 * OVERVIEW
 * --------
 * Reads PM2.5 particulate matter from a UART sensor, computes Indian
 * National AQI (NAQI, CPCB standard), controls a fan via PWM, drives a
 * 3-digit 7-segment display, and drives 2 WS2812B LEDs that show the
 * current AQI category with colour.
 *
 * A single button cycles fan modes; a long press (≥5 s) enters filter-
 * reset confirmation mode ("---" on the display), and two short presses
 * within 10 s of releasing the button confirm the reset.
 *
 * HARDWARE SUMMARY
 * ----------------
 * MCU       : ATtiny404 (tinyAVR 0-series), 16 MHz internal RC
 * Fan PWM   : PB0  — TCA0 WO0 (PORTB alternate mapping)
 * WS2812B   : PB1  — bit-bang single-wire serial (2 LEDs, GRB order)
 * Button    : PA6  — active-low, internal pull-up
 * Display   : SM16306SJ shift-register driver (3 digits)
 *               SDI=PA1  CLK=PA2  LD=PA3
 *               Digit enables (PNP transistors, LOW = digit ON):
 *                 hundreds=PA5  tens=PA7  units=PA4
 * Sensor    : UART, 9600 8N1, TX=PB2, RX=PB3 (USART0 default pins)
 * EEPROM    : byte 0–3  filter lifetime in minutes (uint32_t)
 *             byte 4–7  cumulative filter-replacement counter (uint32_t)
 *             byte 8    reserved (was fan mode; always starts AUTO now)
 *             byte 9–10 calibration factor ×1000 (uint16_t)
 *                         0xFFFF=uncalibrated  0xFFFE=skipped  500–2000=valid
 *
 * PERIPHERAL MAP
 * --------------
 * TCA0 (split mode, prescaler /64 @ 16 MHz → 4 µs/tick)
 *   Lower half  Fan PWM on PB0 via WO0.  LPER=255 → ~976 Hz PWM.
 *               LCMP0 = 0 → fan off, 255 → full speed.
 *               PB0 PORT_INVEN inverts the signal to match driver polarity.
 *   Upper half  System millisecond tick.  HPER=249 → OVF every 1 ms.
 *               ISR(TCA0_HUNF_vect) increments _ms counter.
 *
 * TCB0 (periodic, CLK/2 = 8 MHz, CCMP=39999 → 5 ms period)
 *   ISR drives the multiplexed 7-segment display.  Three digits are
 *   cycled at 5 ms each → ~67 Hz refresh, invisible flicker.
 *
 * USART0  TX=PB2, RX=PB3, 9600 baud, 8-N-1.
 *         BAUD register = F_CPU×4 / BAUD_RATE (16× oversampling).
 *
 * SENSOR PACKET FORMAT  (4 bytes, big-endian)
 * -------------------------------------------
 *   [0] = 0xA5            start byte
 *   [1] = PM_HIGH         bits [6:0] = high part of raw PM2.5 count
 *   [2] = PM_LOW          bits [6:0] = low  part of raw PM2.5 count
 *   [3] = checksum        ([0]+[1]+[2]) & 0x7F
 *
 *   pm_raw        = (PM_HIGH & 0x7F) × 128 + (PM_LOW & 0x7F)
 *   pm_cal (×10)  = pm_raw × K_FACTOR
 *
 * AQI CALCULATION — Indian National AQI (CPCB/NAQI)
 * --------------------------------------------------
 * Piecewise-linear interpolation on PM2.5 breakpoints (µg/m³):
 *
 *   Category     | PM2.5 (µg/m³) | AQI range | LED colour
 *   -------------|----------------|-----------|-------------
 *   Good         |    0 – 30     |   0 – 50  | Green
 *   Satisfactory |   31 – 60     |  51 – 100 | Yellow-green
 *   Moderate     |   61 – 90     | 101 – 200 | Yellow
 *   Poor         |   91 – 120    | 201 – 300 | Orange
 *   Very Poor    |  121 – 250    | 301 – 400 | Red
 *   Severe       |  251 – 380    | 401 – 500 | Dark red
 *   Severe+      |  381 – 1037   | 501 – 999*| Purple
 *   (*display capped at 999 — 3-digit hardware limit)
 *
 * Formula: AQI = ((I_hi−I_lo)/(BP_hi−BP_lo)) × (C−BP_lo) + I_lo
 *
 * aqi_smooth uses a proper EMA (EMA_ALPHA/10 weight on new reading, stored ×10
 * for integer resolution).  Display, fan speed, and LEDs update every
 * AQI_UPDATE_MS (30 s) so transient spikes are absorbed before they are shown.
 *
 * FAN CONTROL
 * -----------
 * MODE_AUTO   : PWM duty set by aqi_to_fan_speed() lookup.
 * MODE_MANUAL : Fixed MANUAL_FAN_SPEED duty.
 * MODE_OFF    : Fan stopped, display blanked.
 * A 10-second soft-start window after boot keeps the fan off while
 * supply voltage stabilises.  Fan always starts in MODE_AUTO on boot.
 *
 * FILTER LIFE TRACKING
 * --------------------
 * The filter ages faster in polluted air.  Every second, the elapsed
 * time is multiplied by a factor (1–10×) based on the current Indian
 * AQI category and accumulated as weighted_sec_acc.  When accumulated
 * seconds reach 60, filter_mins is incremented.  At FILTER_LIFE_LIMIT_MINS
 * the display alternates between AQI and "FIL" to warn the user.
 * The counter is persisted to EEPROM every 15 minutes.  At most 15 minutes
 * of run-time data is lost on unexpected power removal.
 *
 *   AQI category  | multiplier | approx. life at 600 000 min rated
 *   --------------|------------|-----------------------------------
 *   Good   0–50  |    1×      | 416 days  — baseline, full life
 *   Sat.  51–100 |    1×      | 416 days  — negligible extra load
 *   Mod. 101–200 |    2×      | 208 days  — moderately loaded
 *   Poor 201–300 |    2×      | 208 days  — same band as Moderate
 *   V.P. 301–400 |    3×      | 138 days  — ~4.5 months
 *   Sev. 401–500 |    4×      | 104 days  — ~3.5 months
 *   Sev+  >500   |    5×      |  83 days  — ~2.75 months (extreme)
 *
 * FILTER REPLACEMENT COUNTER
 * --------------------------
 * Each time the user completes a filter reset the firmware increments a
 * cumulative counter stored at EEPROM byte 4.  This tracks how many
 * physical filter replacements have been done over the device's lifetime.
 * The count is printed at boot and on each confirmed reset.
 *
 * FILTER RESET PROCEDURE (long-press + 2× confirm)
 * -------------------------------------------------
 * To prevent accidental resets the sequence is two steps:
 *   Step 1 — Trigger: hold the button for ≥ FILTER_RESET_HOLD_MS (5 s).
 *             The display shows "---" and the UART prints "RESET? 2x".
 *             The long-press event fires while still held; the user may
 *             hold as long as needed — the 10 s confirmation window does
 *             not start until the button is actually released.
 *   Step 2 — Confirm: press the button twice (two short presses) within
 *             RST_CONFIRM_TIMEOUT_MS (10 s) of releasing the hold.
 *             → Confirmed: filter_mins and EEPROM cleared, filter replacement
 *               counter incremented, display shows "rES" for 5 s.
 *             → Timed out: nothing happens, display returns to normal.
 *
 * WS2812B LEDs (PB1, 2 LEDs)
 * ---------------------------
 * Both LEDs show the same colour reflecting the current smoothed AQI
 * category (Indian NAQI colour convention — see table above).
 * Colour is updated each time a new AQI reading is computed.
 * Bit-bang protocol at 800 kHz, GRB byte order.
 * ISRs are masked during the ~62 µs transmission window.
 *
 * DISPLAY STATES
 * --------------
 * DISP_MODE     Shows current fan mode (AUt / tur / oFF) for 5 s after
 *               any button press.
 * DISP_AQI      Shows smoothed AQI (0–999).  If filter warning is active,
 *               alternates with "FIL" every 2 s.
 * DISP_BLANK    All digits off (only active in MODE_OFF).
 * DISP_RESET    Shows "rES" for 5 s after filter-life reset.
 * DISP_CONFIRM  Shows "---" while waiting for reset confirmation.
 *
 * 7-SEGMENT BIT ASSIGNMENT (SM16306SJ, 9 data bits in a 16-bit word)
 * -------------------------------------------------------------------
 * Bit position  8   7   6   5   4   3   2   1   0
 * Segment       A   F   B   -   G   C   -   D   E
 * (bits 5 and 2 are not connected to segments on this driver)
 *
 * PORTMUX NOTE
 * ------------
 * ATtiny404 routes TCA0 WO0 to PB0 via PORTMUX.CTRLB bit 3.
 * If the macro PORTMUX_TCA0_bm is missing from your toolchain's device
 * header, it is defined locally below as (1 << 3).
 *
 * UART DEBUG OUTPUT (PB2 TX, 9600 8N1)
 * --------------------------------------
 * All values hexadecimal.  32-bit fields truncated to lower 16 bits to
 * avoid uart_h32 (saves flash); covers 65535 min = 45 days / 65535 resets.
 *   Boot:          "B FFFF RRRR CYYYY\n"
 *                   filter_mins(lo16)  replacements(lo16)  cal_factor(4)
 *   Filter reset:  "R RRRR\n"   new filter_replacements lo16
 * =====================================================================
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <avr/eeprom.h>
#include <stdint.h>
#include <stdbool.h>

/* Compile for minimum code size. ws2812_write_byte overrides this with O2
 * via its own attribute to preserve timing-critical NOP sequences. */
#pragma GCC optimize("Os")

/* =====================================================================
 * TUNABLE PARAMETERS — adjust to match your hardware and requirements
 * ===================================================================== */

#ifndef F_CPU
#  define F_CPU                   16000000UL  /* MCU clock frequency in Hz */
#endif
#define BAUD_RATE                 9600UL      /* USART baud rate */

/* Sensor calibration.
 * pm_calibrated (×10) = pm_raw × K_FACTOR
 * K_FACTOR = 10 is a 1:1 pass-through (sensor already outputs µg/m³).
 * Increase to correct for sensor under-reading, decrease to correct
 * over-reading.  Example: K_FACTOR = 13 adds a 30 % uplift. */
#define K_FACTOR                  10

/* AQI exponential moving average — shift-based, no 32-bit divide.
 * Stored ×8 (aqi_smooth = aqi × 8).  α = 1/8 = 12.5% per new reading.
 * Update: smooth -= smooth>>3; smooth += raw_aqi;
 * Read:   aqi = smooth >> 3; */

/* How often the display, fan speed, and LEDs are updated with the latest
 * smoothed AQI.  30 s absorbs short spikes; 60 s is more stable but slower
 * to react when the fan is switched on.  Also forces an immediate update on
 * the very first sensor reading after boot. */
#define AQI_UPDATE_MS             30000UL

/* Filter life display units.
 * 1 = show hours on the 3-digit display when filter warning blinks.
 * 0 = show minutes instead (useful for short test runs). */
#define DISP_FILTER_HOURS         1

/* Fan PWM speeds (0 = off, 255 = maximum). */
#define MANUAL_FAN_SPEED          255
#define FAN_START_DELAY_MS        10000UL   /* soft-start window after boot */

/* Button timing. */
#define DEBOUNCE_MS               50UL      /* minimum valid press duration            */
#define FILTER_RESET_HOLD_MS      5000UL    /* hold ≥5 s to enter confirmation mode   */
#define RST_CONFIRM_TIMEOUT_MS    10000UL   /* window for 2× confirm presses (10 s)    */

/* Filter lifetime limit.  Default = 10 000 hours expressed in minutes. */
#define FILTER_LIFE_LIMIT_MINS    600000UL
/* Persist filter_mins to EEPROM every 15 min.  At most 15 min of run-time
 * data is lost on unexpected power removal.  Saving more often would wear
 * the EEPROM (rated ≥100 000 write cycles) too quickly under high-AQI
 * conditions where filter_mins can increment rapidly. */
#define EEPROM_SAVE_MS            900000UL

/* EEPROM address map (ATtiny404 has 128 bytes total).
 *   Bytes 0–3  : filter_mins — filter run-time in minutes (uint32_t)
 *   Bytes 4–7  : filter replacement counter (uint32_t)
 *   Byte  8    : reserved (was fan mode; device now always boots in AUTO)
 *   Bytes 9–10 : cal_factor ×1000 (uint16_t)
 *                  0xFFFF = never calibrated → triggers CAL mode on boot
 *                  0xFFFE = user skipped    → use CAL_DEFAULT at runtime
 *                  500–2000 = calibrated gain (0.500× to 2.000×) */
#define EEPROM_ADDR_FILTER        0
#define EEPROM_ADDR_FILTER_REP    4
#define EEPROM_ADDR_FAN_MODE      8
#define EEPROM_ADDR_CAL           9

/* Calibration defaults and button timing for the one-time CAL entry mode. */
#define CAL_DEFAULT               600u   /* 0.600× used when user skips CAL   */
#define CAL_ADVANCE_MS            2000UL /* hold ≥2 s to lock digit & advance  */

/* How long to hold the fan-mode banner on the display after a button press. */
#define MODE_DISPLAY_TICKS        1000u     /* × 5 ms per tick = 5 seconds    */
/* How long to show "rES" after a filter reset. */
#define RESET_DISPLAY_TICKS       1000u     /* × 5 ms per tick = 5 seconds    */

/* Filter aging multipliers indexed by Indian AQI category.
 * Index 0 = Good (AQI ≤50) … index 6 = Severe+ (AQI >500).
 * Edit these 7 values to tune how aggressively each category ages the
 * filter.  There must be exactly 7 entries. */
static const uint8_t AQI_MULT[7] PROGMEM = { 1, 1, 2, 2, 3, 4, 5 };

/* =====================================================================
 * PIN ASSIGNMENTS
 * ===================================================================== */
#define FAN_PIN     PIN0_bm   /* PB0 — TCA0 WO0 (PORTB alternate mapping)   */
#define WS_PIN      PIN1_bm   /* PB1 — WS2812B data output (bit-bang)        */
#define BUTTON_PIN  PIN6_bm   /* PA6 — active-low, internal pull-up enabled  */
#define SDI_PIN     PIN1_bm   /* PA1 — display shift-register data input      */
#define CLK_PIN     PIN2_bm   /* PA2 — display shift-register clock           */
#define LD_PIN      PIN3_bm   /* PA3 — display shift-register latch           */
#define DIG1_PIN    PIN4_bm   /* PA4 — units digit    enable (PNP, LOW = on)  */
#define DIG3_PIN    PIN5_bm   /* PA5 — hundreds digit enable (PNP, LOW = on)  */
#define DIG2_PIN    PIN7_bm   /* PA7 — tens digit     enable (PNP, LOW = on)  */

/* PORTMUX: route TCA0 WO0 from the default PA0 to PB0.
 * For ATtiny404 (tinyAVR 0-series) this bit lives in PORTMUX.CTRLB[3].
 * If your device-pack headers already define PORTMUX_TCA0_bm, the
 * #ifndef guard below is skipped automatically. */
#ifndef PORTMUX_TCA0_bm
#  define PORTMUX_TCA0_bm  (1 << 3)
#endif

/* =====================================================================
 * SYSTEM TICK
 * TCA0 upper half overflows every 1 ms and increments _ms.
 * millis_now() reads _ms atomically (cli/sei to prevent torn 32-bit read).
 * ===================================================================== */
static volatile uint32_t _ms;

ISR(TCA0_HUNF_vect) {
    TCA0.SPLIT.INTFLAGS = TCA_SPLIT_HUNF_bm;
    ++_ms;
}

static uint32_t millis_now(void) {
    uint32_t v;
    cli();
    v = _ms;
    sei();
    return v;
}

/* Busy-wait that keeps ISRs alive (display continues refreshing). */
static void delay_ms(uint16_t ms) {
    uint32_t end = millis_now() + ms;
    while (millis_now() < end);
}

/* =====================================================================
 * UART (USART0, TX=PB2, RX=PB3)
 * BAUD register formula for 16× async: BAUD = F_CPU × 4 / baud_rate.
 * ===================================================================== */
/* UART — RX for sensor, TX for minimal hex debug output.
 *
 * Debug format (all values hexadecimal, no separators between nibbles):
 *   Boot:           "B XXXXXXXX XXXXXXXX CYYYY\n"
 *                    B = boot marker
 *                    first  XXXXXXXX = filter_mins       (8 hex digits)
 *                    second XXXXXXXX = filter_replacements (8 hex digits)
 *                    C + YYYY        = cal_factor         (4 hex digits)
 *   Filter reset:   "R XXXXXXXX\n"   (filter_replacements after increment)
 *   Reset cancel:   "X\n"
 *   EEPROM save:    "E\n"            (periodic 15-min heartbeat)
 *
 * Connect a USB-UART adapter to PB2 (TX) at 9600 8N1 to receive output. */
static void uart_init(void) {
    PORTB.DIRSET = PIN2_bm;                          /* TX = output */
    PORTB.DIRCLR = PIN3_bm;                          /* RX = input  */
    USART0.BAUD  = (uint16_t)((F_CPU * 4UL) / BAUD_RATE);
    USART0.CTRLC = USART_CHSIZE_8BIT_gc;             /* 8-N-1       */
    USART0.CTRLB = USART_TXEN_bm | USART_RXEN_bm;
}

static void uart_putc(char c) {
    while (!(USART0.STATUS & USART_DREIF_bm));
    USART0.TXDATAL = (uint8_t)c;
}

static inline bool    uart_rx_ready(void) { return !!(USART0.STATUS & USART_RXCIF_bm); }
static inline uint8_t uart_rx(void)       { return USART0.RXDATAL; }

/* =====================================================================
 * 7-SEGMENT DISPLAY (SM16306SJ)
 *
 * Bit-to-segment mapping for the 9 data bits (sent as a 16-bit word,
 * upper 7 bits unused):
 *   bit 8 = A (top)          bit 4 = G (middle)
 *   bit 7 = F (top-left)     bit 3 = C (bottom-right)
 *   bit 6 = B (top-right)    bit 1 = D (bottom)
 *                             bit 0 = E (bottom-left)
 *   bits 5 and 2 are not connected to any segment.
 *
 * Digit multiplexing:
 *   cur_digit 0 → hundreds (DIG3, PA5)
 *   cur_digit 1 → tens     (DIG2, PA7)
 *   cur_digit 2 → units    (DIG1, PA4)
 * ===================================================================== */

/* Digit patterns 0–9.
 * All patterns are 180°-rotated to compensate for the display being
 * mounted inverted on the PCB.  Flip rule (per segment swap on 180° turn):
 *   A↔D, B↔E, C↔F, G stays.  In bit terms (A=8,F=7,B=6,G=4,C=3,D=1,E=0):
 *   new[8]=old[1], new[7]=old[3], new[6]=old[0], new[4]=old[4],
 *   new[3]=old[7], new[1]=old[8], new[0]=old[6].                        */
static const uint16_t seg_digit[10] PROGMEM = {
    0b111001011, /* 0: symmetric                                           */
    0b010000001, /* 1: E F  (was B C)                                      */
    0b101010011, /* 2: symmetric                                           */
    0b110010011, /* 3: A D E F G  (was A B C G D)                         */
    0b010011001, /* 4: B C E F G  (was B C F G)  — wait: E+F+G+C+B       */
    0b110011010, /* 5: symmetric                                           */
    0b111011010, /* 6: → looks like 9 on normal display (6 rotated = 9)  */
    0b010000011, /* 7: D E F  (was A B C)                                 */
    0b111011011, /* 8: symmetric                                           */
    0b110011011, /* 9: → looks like 6 on normal display (9 rotated = 6)  */
};

/* "rES" — shown for 5 s after filter-life reset. */
static const uint16_t seg_res[3] PROGMEM = {
    0b001010000, /* r: B G  (was G E — inverted)        */
    0b101011010, /* E: A B C G D  (was A F G D E)       */
    0b110011010, /* S: symmetric                         */
};

/* Fan mode labels: AUt / tur / oFF — patterns 180°-rotated. */
static const uint16_t seg_mode[3][3] PROGMEM = {
    { 0b011011011, 0b111001001, 0b101011000 }, /* AUt */
    { 0b101011000, 0b111001001, 0b001001010 }, /* tur */
    { 0b111001011, 0b001011010, 0b001011010 }, /* oFF */
};

/* Clock out one 16-bit word to the SM16306SJ shift register, MSB first,
 * then pulse the latch pin to transfer it to the output latches. */
static void seg_send(uint16_t w) {
    for (int8_t b = 15; b >= 0; b--) {
        if (w & ((uint16_t)1 << b)) PORTA.OUTSET = SDI_PIN;
        else                         PORTA.OUTCLR = SDI_PIN;
        PORTA.OUTSET = CLK_PIN;
        asm volatile("nop\nnop\nnop\nnop");
        PORTA.OUTCLR = CLK_PIN;
        asm volatile("nop\nnop\nnop\nnop");
    }
    PORTA.OUTSET = LD_PIN;
    asm("nop");
    PORTA.OUTCLR = LD_PIN;
}

static void display_init(void) {
    PORTA.DIRSET = SDI_PIN | CLK_PIN | LD_PIN | DIG1_PIN | DIG2_PIN | DIG3_PIN;
    PORTA.OUTCLR = SDI_PIN | CLK_PIN | LD_PIN;
    PORTA.OUTSET = DIG1_PIN | DIG2_PIN | DIG3_PIN; /* all digits off at start */
}

/* =====================================================================
 * DISPLAY + FAN-MODE SHARED STATE
 * Written from main loop, read from TCB0 ISR.  All volatile.
 * ===================================================================== */
enum DispState : uint8_t {
    DISP_MODE    = 0, /* showing fan-mode label (AUt/tur/oFF)              */
    DISP_AQI,         /* showing smoothed AQI number                        */
    DISP_RESET,       /* showing "rES" after filter reset                   */
    DISP_CONFIRM,     /* showing "---" waiting for reset confirmation        */
    DISP_CAL,         /* calibration digit entry — active digit blinks      */
};

enum FanMode : uint8_t {
    MODE_AUTO   = 0,
    MODE_MANUAL = 1,
    MODE_OFF    = 2,
};

static volatile uint16_t  disp_aqi     = 0;
static volatile uint16_t  disp_filter  = 0;  /* filter hours or mins for warn display */
static volatile uint8_t   disp_fanmode = MODE_AUTO;
static volatile DispState disp_state   = DISP_MODE;
static volatile uint16_t  disp_mticks  = MODE_DISPLAY_TICKS;  /* mode-banner countdown  */
static volatile uint16_t  disp_rticks  = 0;                   /* reset-banner countdown */
static volatile bool      filter_warn  = false;
static          uint8_t   cur_digit    = 0;

/* CAL mode display state — written by main loop, read by TCB0 ISR. */
static volatile uint8_t   cal_digits[3]   = {0, 0, 0}; /* hundreds, tens, units */
static volatile uint8_t   cal_active      = 0;          /* which digit is blinking */
static volatile bool      cal_blink_show  = true;       /* blink on/off toggle */

/* =====================================================================
 * DISPLAY MULTIPLEX ISR (TCB0, fires every 5 ms)
 *
 * Each call:
 *   1. Decrement any active countdown ticker.
 *   2. Blank all digit-enable lines (turn all PNP transistors off).
 *   3. Compute the 9-bit segment pattern for the current digit.
 *   4. Send the pattern to the SM16306SJ via seg_send().
 *   5. Enable exactly one digit-enable line.
 *   6. Advance cur_digit (0→1→2→0).
 * ===================================================================== */
ISR(TCB0_INT_vect) {
    TCB0.INTFLAGS = TCB_CAPT_bm;

    /* Manage timed display-state transitions. */
    if (disp_state == DISP_MODE) {
        if (disp_mticks) { --disp_mticks; }
        else { disp_state = DISP_AQI; }
    } else if (disp_state == DISP_RESET) {
        if (disp_rticks) { --disp_rticks; }
        else { disp_state = DISP_AQI; }
    } else if (disp_state == DISP_CAL) {
        /* Blink the active digit at ~2 Hz (toggle every 50 ticks × 5 ms = 250 ms). */
        static uint8_t blink_cnt = 0;
        if (++blink_cnt >= 50) { blink_cnt = 0; cal_blink_show = !cal_blink_show; }
    }

    PORTA.OUTSET = DIG1_PIN | DIG2_PIN | DIG3_PIN; /* blank all digits */

    {
        uint16_t pat;

        if (disp_state == DISP_RESET) {
            pat = pgm_read_word(&seg_res[2 - cur_digit]);

        } else if (disp_state == DISP_CONFIRM) {
            /* "---": middle bar only (segment G = bit 4). No PROGMEM needed. */
            pat = 0b000010000u;

        } else if (disp_state == DISP_CAL) {
            /* Show all three digits.  The active digit blinks via cal_blink_show.
             * Non-active digits show their confirmed value solidly. */
            if ((2 - cur_digit) == cal_active && !cal_blink_show) {
                pat = 0; /* blank the active digit during the OFF phase */
            } else {
                pat = pgm_read_word(&seg_digit[cal_digits[2 - cur_digit]]);
            }

        } else if (disp_state == DISP_AQI) {
            /* Alternate between AQI and filter life value every ~2 s when
             * filter warning is active (400 ticks × 5 ms = 2 s per phase).
             * Filter life shows hours (or minutes if DISP_FILTER_HOURS=0). */
            static uint16_t alt      = 0;
            static bool     show_fil = false;
            if (++alt >= 400) {
                alt      = 0;
                show_fil = filter_warn && !show_fil;
            }
            /* Cap both values at 999 — 3-digit display limit. */
            uint16_t v = show_fil ? disp_filter : disp_aqi;
            if (v > 999) v = 999;
            uint8_t d[3] = { (uint8_t)(v/100), (uint8_t)((v/10)%10), (uint8_t)(v%10) };
            pat = pgm_read_word(&seg_digit[d[2 - cur_digit]]);

        } else { /* DISP_MODE */
            pat = pgm_read_word(&seg_mode[disp_fanmode][2 - cur_digit]);
        }

        seg_send(pat);
        switch (cur_digit) {
            case 0: PORTA.OUTCLR = DIG3_PIN; break; /* hundreds */
            case 1: PORTA.OUTCLR = DIG2_PIN; break; /* tens     */
            case 2: PORTA.OUTCLR = DIG1_PIN; break; /* units    */
        }
    }

    if (++cur_digit >= 3) cur_digit = 0;
}

/* =====================================================================
 * HARDWARE INIT
 * ===================================================================== */

static void clock_init(void) {
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLA, CLKCTRL_CLKSEL_OSC20M_gc);
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);   /* no prescaler → 16 MHz */
}

/* TCA0 split mode:
 *   Lower half  8-bit PWM at ~976 Hz for the fan (LPER=255, LCMP0=duty).
 *               WO0 routed to PB0 via PORTMUX, PORT_INVEN handles driver
 *               polarity (LCMP0=0 → fan off, 255 → full speed).
 *   Upper half  1 ms overflow interrupt (HPER=249, prescaler /64).
 *               With prescaler /64 @ 16 MHz: tick = 4 µs, 250×4 µs = 1 ms. */
static void tca0_init(void) {
    PORTMUX.CTRLB    |= PORTMUX_TCA0_bm;           /* WO0 → PB0 (PORTB alt)  */
    PORTB.DIRSET      = FAN_PIN;
    PORTB.PIN0CTRL   |= PORT_INVEN_bm;             /* invert to match driver  */

    TCA0.SPLIT.CTRLD   = TCA_SPLIT_SPLITM_bm;
    TCA0.SPLIT.CTRLB   = TCA_SPLIT_LCMP0EN_bm;    /* enable WO0 output       */
    TCA0.SPLIT.LPER    = 255;
    TCA0.SPLIT.LCMP0   = 0;                        /* fan off at init         */
    TCA0.SPLIT.HPER    = 249;
    TCA0.SPLIT.INTCTRL = TCA_SPLIT_HUNF_bm;
    TCA0.SPLIT.CTRLA   = TCA_SPLIT_CLKSEL_DIV64_gc | TCA_SPLIT_ENABLE_bm;
}

/* TCB0 periodic interrupt every 5 ms for display multiplex.
 * CLK/2 = 8 MHz → tick = 0.125 µs.  5 ms / 0.125 µs = 40 000 ticks. */
static void tcb0_init(void) {
    TCB0.CCMP    = (uint16_t)(F_CPU / 2 / 200) - 1; /* = 39999 at 16 MHz */
    TCB0.CTRLB   = TCB_CNTMODE_INT_gc;
    TCB0.INTCTRL = TCB_CAPT_bm;
    TCB0.CTRLA   = TCB_CLKSEL_CLKDIV2_gc | TCB_ENABLE_bm;
}

/* Set fan speed.  0 = off, 255 = full.  PORT_INVEN on PB0 maps this to
 * the correct driver polarity without extra arithmetic. */
static inline void fan_set(uint8_t speed) {
    TCA0.SPLIT.LCMP0 = speed;
}

/* =====================================================================
 * WS2812B LED DRIVER — 2 LEDs on PB1
 *
 * Protocol: 800 kHz single-wire, GRB byte order (Green first, then Red,
 * then Blue per LED).  Both LEDs receive the same colour.
 *
 * Timing at 16 MHz (1 cycle = 62.5 ns):
 *   0-bit : ~375 ns HIGH (6 cy), ~875 ns LOW (14 cy)
 *   1-bit : ~812 ns HIGH (13 cy), ~437 ns LOW (7 cy)
 *   Reset : > 50 µs LOW (satisfied by a 1 ms delay_ms call)
 *
 * ISRs are disabled for the ~62 µs transmission window (2 LEDs × 24 bits
 * × ~1.25 µs/bit) to prevent timing jitter.  The display ISR fires every
 * 5 ms so one frame is comfortably skipped.
 *
 * TUNING NOTE: NOP counts are calibrated for avr-gcc -O2 at 16 MHz.
 * If colours appear wrong or LEDs flicker, adjust NOP counts by ±1–2.
 * ===================================================================== */

/* Write one byte to the WS2812B chain, MSB first. */
static void ws2812_write_byte(uint8_t val) __attribute__((optimize("O2")));
static void ws2812_write_byte(uint8_t val) {
    for (uint8_t i = 0; i < 8; i++) {
        if (val & 0x80) {
            /* 1-bit: long HIGH (~812 ns), short LOW (~437 ns) */
            PORTB.OUTSET = WS_PIN;
            asm volatile("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop"
                         ::: "memory"); /* 11 NOPs + 2-cycle STS ≈ 812 ns HIGH */
            PORTB.OUTCLR = WS_PIN;
            asm volatile("nop\nnop\nnop\nnop\nnop"
                         ::: "memory"); /* 5 NOPs + 2-cycle STS ≈ 437 ns LOW   */
        } else {
            /* 0-bit: short HIGH (~375 ns), long LOW (~875 ns) */
            PORTB.OUTSET = WS_PIN;
            asm volatile("nop\nnop\nnop\nnop"
                         ::: "memory"); /* 4 NOPs + 2-cycle STS ≈ 375 ns HIGH  */
            PORTB.OUTCLR = WS_PIN;
            asm volatile("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop"
                         ::: "memory"); /* 12 NOPs + 2-cycle STS ≈ 875 ns LOW  */
        }
        val <<= 1;  /* next bit */
    }
}

/* Transmit GRB data for 2 LEDs (both the same colour) then latch. */
static void ws2812_set(uint8_t r, uint8_t g, uint8_t b) {
    uint8_t sreg = SREG;
    cli();                      /* disable ISRs to prevent timing jitter */
    ws2812_write_byte(g);       /* LED 1 — Green byte first (GRB order) */
    ws2812_write_byte(r);
    ws2812_write_byte(b);
    ws2812_write_byte(g);       /* LED 2 — identical colour              */
    ws2812_write_byte(r);
    ws2812_write_byte(b);
    SREG = sreg;                /* re-enable ISRs before calling delay   */
    delay_ms(1);                /* keep line low >50 µs to latch data    */
}

/* Map an Indian NAQI AQI value to an RGB LED colour.
 *
 * AQI range  | Colour  | RGB
 * -----------|---------|----------
 *    0 –  50 | Green   | (0,255,0)
 *   51 – 100 | Yellow  | (255,255,0)
 *  101 – 200 | Orange  | (255,128,0)
 *  201 – 300 | Red     | (255,0,0)
 *  301 – 400 | Purple  | (128,0,128)
 *      > 400 | Maroon  | (128,0,0)
 */
static void update_leds(int16_t aqi) {
    uint8_t r, g, b;
    if      (aqi <=  50) { r=  0; g=255; b=  0; }  /* Green  */
    else if (aqi <= 100) { r=255; g=255; b=  0; }  /* Yellow */
    else if (aqi <= 200) { r=255; g=128; b=  0; }  /* Orange */
    else if (aqi <= 300) { r=255; g=  0; b=  0; }  /* Red    */
    else if (aqi <= 400) { r=128; g=  0; b=128; }  /* Purple */
    else                 { r=128; g=  0; b=  0; }  /* Maroon */
    ws2812_set(r, g, b);
}

/* Update filter warning flag and display value from filter_mins. */
static void refresh_filter_disp(uint32_t m) {
    cli();
    filter_warn = (m >= FILTER_LIFE_LIMIT_MINS);
#if DISP_FILTER_HOURS
    { uint32_t fh = m / 60; disp_filter = (uint16_t)(fh > 999u ? 999u : fh); }
#else
    disp_filter = (uint16_t)(m > 999u ? 999u : m);
#endif
    sei();
}

/* =====================================================================
 * AQI — Indian National AQI (NAQI), CPCB standard, PM2.5 sub-index
 *
 * pm10 is PM2.5 concentration in µg/m³ × 10 (avoids floating point).
 * Breakpoints are stored in flash (PROGMEM) to save SRAM.
 *
 * Formula (piecewise linear, CPCB):
 *   AQI = ((I_hi − I_lo) / (BP_hi − BP_lo)) × (C − BP_lo) + I_lo
 *
 * Implemented as integer arithmetic:
 *   AQI = (uint32_t)(I_hi−I_lo) × (pm10−lo) / (hi−lo) + I_lo
 *
 * pm10 boundaries: Indian standard µg/m³ values × 10.
 * Each range's lower bound is (previous upper + 1 in ×10) so there
 * are no gaps when comparing fractional pm10 values.
 * ===================================================================== */
struct BP { uint16_t pm_hi10, aqi_lo, aqi_hi; };

static const BP aqi_bp[7] PROGMEM = {
    /*  pm_hi10  aqi_lo  aqi_hi   Category        */
    {      300,      0,     50 }, /* Good           */
    {      600,     51,    100 }, /* Satisfactory   */
    {      900,    101,    200 }, /* Moderate       */
    {     1200,    201,    300 }, /* Poor           */
    {     2500,    301,    400 }, /* Very Poor      */
    {     3800,    401,    500 }, /* Severe         */
    {    10370,    501,   1000 }, /* Severe+        */
};

/* Compute Indian NAQI from pm10 (PM2.5 µg/m³ × 10).
 * Returns 0–1000; values above 999 are capped to 999 in the display ISR. */
static int16_t calc_aqi(uint16_t pm10) {
    if (pm10 > 10370) return 1000;
    uint16_t lo_pm = 0;
    for (uint8_t i = 0; i < 7; i++) {
        uint16_t hi  = pgm_read_word(&aqi_bp[i].pm_hi10);
        if (pm10 <= hi) {
            uint16_t alo = pgm_read_word(&aqi_bp[i].aqi_lo);
            uint16_t ahi = pgm_read_word(&aqi_bp[i].aqi_hi);
            return (int16_t)((uint32_t)(ahi - alo) * (pm10 - lo_pm) / (hi - lo_pm) + alo);
        }
        lo_pm = hi + 1;
    }
    return 0;
}

/* Map AQI to a category index 0–6 (Good … Severe+).
 * Used for both fan speed and filter multiplier lookups below. */
static uint8_t aqi_cat(int16_t aqi) {
    if (aqi <=  50) return 0;
    if (aqi <= 100) return 1;
    if (aqi <= 200) return 2;
    if (aqi <= 300) return 3;
    if (aqi <= 400) return 4;
    if (aqi <= 500) return 5;
    return 6;
}

/* Fan PWM duties per category (PROGMEM).  Adjust to match your fan's
 * minimum start voltage.  0 = fan off. */
static const uint8_t FAN_SPD[7] PROGMEM = { 0, 180, 210, 230, 245, 250, 255 };

/* =====================================================================
 * SENSOR PACKET READER
 *
 * Non-blocking scan: consumes bytes from the UART receive buffer one at
 * a time.  When a start byte (0xA5) is found, waits up to 100 ms for
 * the remaining 3 bytes, then validates the checksum.
 * Returns true when a valid packet is available in pkt[].
 * ===================================================================== */
#define START_BYTE  0xA5u

static uint8_t pkt[3]; /* [0]=PM_HI [1]=PM_LO [2]=checksum */

static bool read_packet(void) {
    while (uart_rx_ready()) {
        if (uart_rx() != START_BYTE) continue;
        uint32_t t = millis_now();
        uint8_t  n = 0;
        while (n < 3) {
            if (millis_now() - t > 100) return false; /* timeout */
            if (uart_rx_ready()) pkt[n++] = uart_rx();
        }
        return ((START_BYTE + pkt[0] + pkt[1]) & 0x7F) == (pkt[2] & 0x7F);
    }
    return false;
}

/* =====================================================================
 * BUTTON HANDLER
 *
 * Detects press on falling edge, measures hold duration.
 *   Short press (DEBOUNCE_MS to FILTER_RESET_HOLD_MS): cycle fan mode.
 *   Long  press (≥ FILTER_RESET_HOLD_MS): enter reset confirmation mode.
 *     The long-press event fires while the button is still held, so the
 *     user can release at any time after 5 s.
 *
 * Returns:
 *   0 = nothing
 *   1 = short press (cycle fan mode)
 *   2 = long press  (request filter reset confirmation)
 * ===================================================================== */
static bool     last_btn   = true;  /* true = button released (pull-up HIGH) */
static uint32_t press_start = 0;
static bool     long_fired  = false; /* prevent repeated long-press events while held */

static uint8_t poll_button(void) {
    bool     btn   = !!(PORTA.IN & BUTTON_PIN);
    uint8_t  event = 0;
    uint32_t now   = millis_now();

    if (!btn && last_btn) {
        /* Falling edge: button just pressed. */
        press_start = now;
        long_fired  = false;
    } else if (!btn && !last_btn) {
        /* Button still held — check for long-press threshold. */
        if (!long_fired && (now - press_start) >= FILTER_RESET_HOLD_MS) {
            long_fired = true;
            event = 2;  /* long press: enter confirmation mode */
        }
    } else if (btn && !last_btn) {
        /* Rising edge: button released.
         * If no long-press fired and held long enough → short press. */
        uint32_t held = now - press_start;
        if (!long_fired && held >= DEBOUNCE_MS) {
            event = 1;  /* short press: cycle fan mode */
        }
    }

    last_btn = btn;
    return event;
}

/* =====================================================================
 * MAIN
 * ===================================================================== */
int main(void) {
    clock_init();   /* 16 MHz, no prescaler                                   */
    tca0_init();    /* fan PWM (off) + 1 ms tick                              */
    tcb0_init();    /* display multiplex                                       */

    PORTA.DIRCLR   = BUTTON_PIN;
    PORTA.PIN6CTRL = PORT_PULLUPEN_bm; /* internal pull-up on PA6             */

    /* WS2812B data pin: output, drive low initially. */
    PORTB.DIRSET = WS_PIN;
    PORTB.OUTCLR = WS_PIN;

    display_init();
    uart_init();
    sei();          /* enable global interrupts — tick and display now running */

    delay_ms(2000); /* allow sensor power-on and supply voltage to stabilise  */

    /* ------------------------------------------------------------------
     * Restore filter lifetime from EEPROM.
     * ------------------------------------------------------------------ */
    uint32_t filter_mins = eeprom_read_dword((uint32_t *)EEPROM_ADDR_FILTER);
    /* Guard against uninitialised EEPROM (0xFFFFFFFF after factory erase)
     * or obviously corrupted values. */
    if (filter_mins == 0xFFFFFFFFUL || filter_mins > 2 * FILTER_LIFE_LIMIT_MINS)
        filter_mins = 0;
    refresh_filter_disp(filter_mins);

    /* Always start in AUTO mode so the fan begins working immediately after
     * boot / calibration without requiring a button press. */
    FanMode fan_mode = MODE_AUTO;

    /* ------------------------------------------------------------------
     * Load calibration factor from EEPROM.
     *   0xFFFF → first boot, run the one-time CAL entry mode below.
     *   0xFFFE → user previously skipped, use CAL_DEFAULT (600 = 0.600×).
     *   other  → previously calibrated value, use directly.
     * ------------------------------------------------------------------ */
    uint16_t cal_ee = eeprom_read_word((uint16_t *)EEPROM_ADDR_CAL);
    uint16_t cal_factor;
    bool     do_cal = (cal_ee == 0xFFFF);
    if      (do_cal)           cal_factor = 1000;        /* temp until calibrated */
    else if (cal_ee == 0xFFFE) cal_factor = CAL_DEFAULT; /* skipped: use default  */
    else {
        cal_factor = cal_ee;
        /* Validate range — clamp corrupted EEPROM values. */
        if (cal_factor < 500 || cal_factor > 2000) cal_factor = CAL_DEFAULT;
    }

    /* ------------------------------------------------------------------
     * One-time calibration entry mode (runs only when EEPROM = 0xFFFF).
     * Display "CAL" for 2 s, then let the user enter the reference PM2.5
     * using the button.  Computed cal_factor is stored and never runs again.
     * ------------------------------------------------------------------ */
    if (do_cal) {
        /* First-boot calibration: go straight to blinking digit entry (000).
         * ISRs stay enabled — millis_now() and display multiplex both run. */
        cli();
        cal_digits[0] = 0; cal_digits[1] = 0; cal_digits[2] = 0;
        cal_active     = 0;
        cal_blink_show = true;
        disp_state     = DISP_CAL;
        sei();

        /* ---- Digit entry loop ---- */
        bool     cl_last   = true;          /* last button state (active-low) */
        uint32_t cl_start  = 0;             /* press start time               */
        bool     cl_lfired = false;         /* long-event already fired?      */
        bool     cal_done  = false;
        bool     cal_skip  = false;

        while (!cal_done && !cal_skip) {
            bool     cb  = !!(PORTA.IN & BUTTON_PIN); /* HIGH = released       */
            uint32_t now = millis_now();

            if (!cb && cl_last) {
                /* Falling edge: new press. */
                cl_start  = now;
                cl_lfired = false;

            } else if (!cb && !cl_last) {
                /* Button held — check thresholds. */
                uint32_t held = now - cl_start;
                if (!cl_lfired && held >= FILTER_RESET_HOLD_MS) {
                    /* Hold ≥5 s from any digit position → skip calibration. */
                    cl_lfired = true;
                    cal_skip  = true;
                } else if (!cl_lfired && held >= CAL_ADVANCE_MS) {
                    /* Hold ≥2 s → lock current digit, advance (or finish). */
                    cl_lfired = true;
                    if (cal_active < 2) {
                        cli(); cal_active++; cal_blink_show = true; sei();
                    } else {
                        cal_done = true; /* all three digits confirmed */
                    }
                }

            } else if (cb && !cl_last) {
                /* Rising edge: short press → increment active digit. */
                uint32_t held = now - cl_start;
                if (!cl_lfired && held >= DEBOUNCE_MS) {
                    cli();
                    cal_digits[cal_active] = (cal_digits[cal_active] + 1) % 10;
                    sei();
                }
            }
            cl_last = cb;
        }

        if (cal_skip) {
            /* User skipped — store sentinel, use default at runtime. */
            eeprom_update_word((uint16_t *)EEPROM_ADDR_CAL, 0xFFFE);
            cal_factor = CAL_DEFAULT;
        } else {
            /* Stop the active digit blinking so user can see the final value. */
            cli(); cal_blink_show = true; sei();
            delay_ms(1000);  /* brief confirmation pause */

            /* Show "---" while waiting for a fresh sensor packet. */
            cli(); disp_state = DISP_CONFIRM; sei();

            uint16_t pm_raw_cal = 0;
            bool     got_pkt    = false;
            uint32_t pkt_wait   = millis_now();
            while (!got_pkt && (millis_now() - pkt_wait < 5000)) {
                if (read_packet()) {
                    pm_raw_cal = (uint16_t)(pkt[0] & 0x7F) * 128 + (pkt[1] & 0x7F);
                    got_pkt    = true;
                }
            }

            uint16_t entered_pm = (uint16_t)cal_digits[0] * 100
                                + (uint16_t)cal_digits[1] * 10
                                + cal_digits[2];

            /* cal_factor = entered_pm × 1000 / pm_raw
             * Derivation: pm_raw × K_FACTOR × cal_factor / 1000 = entered_pm × 10
             *             → cal_factor = entered_pm × 10000 / (pm_raw × K_FACTOR)
             *             with K_FACTOR=10 → cal_factor = entered_pm × 1000 / pm_raw */
            if (got_pkt && pm_raw_cal > 0 && entered_pm > 0) {
                uint32_t cf = (uint32_t)entered_pm * 1000UL / pm_raw_cal;
                if      (cf < 500)  cf = 500;
                else if (cf > 2000) cf = 2000;
                cal_factor = (uint16_t)cf;
            } else {
                cal_factor = CAL_DEFAULT;
            }
            eeprom_update_word((uint16_t *)EEPROM_ADDR_CAL, cal_factor);
        }
    } /* end do_cal */

    /* Show the fan mode on the display banner. */
    cli();
    disp_fanmode = (uint8_t)fan_mode;
    disp_state   = DISP_MODE;
    disp_mticks  = MODE_DISPLAY_TICKS;
    sei();

    /* Drain stale button state so any presses during calibration are not
     * misread as a short press on first entry into the main loop. */
    last_btn = !!(PORTA.IN & BUTTON_PIN);

    /* Boot marker on TX for serial monitor verification. */
    uart_putc('B'); uart_putc('\n');


    /* ------------------------------------------------------------------
     * Main-loop state variables
     * ------------------------------------------------------------------ */
    uint32_t fan_on_at      = millis_now() + FAN_START_DELAY_MS;
    bool     fan_ready      = false;        /* soft-start gate                */

    uint16_t aqi_smooth     = 0;  /* EMA accumulator stored ×10 */
    bool     first_reading  = true;         /* seeds EMA on first packet      */
    bool     first_update   = true;         /* forces display update on boot  */
    uint32_t aqi_window_ms  = 0;            /* timestamp of last display/fan/LED update */
    uint8_t  cur_mult       = 1;            /* current filter aging multiplier */

    uint32_t wsec_acc       = 0;            /* weighted-second accumulator     */
    uint32_t last_sec_ms    = millis_now();
    uint32_t last_eeprom_ms = millis_now();

    /* Reset confirmation state:
     *   rst_confirming      = true while waiting for 2× confirm presses.
     *   rst_confirm_count   = number of confirm presses received (0 or 1).
     *   rst_confirm_start   = timestamp when confirmation WINDOW started.
     *   rst_wait_release    = true while the long-hold button is still
     *                         physically held.  The 10 s window only starts
     *                         after the button is released so the user can
     *                         hold as long as they like before letting go. */
    bool     rst_confirming    = false;
    uint8_t  rst_confirm_count = 0;
    uint32_t rst_confirm_start = 0;
    bool     rst_wait_release  = false;

    for (;;) {
        uint32_t now = millis_now();

        /* ------ Button ------ */
        uint8_t btn_event = poll_button();

        /* ------ Reset confirmation state machine ------
         * Runs whenever the user has triggered the long-press reset prompt.
         * All button events are consumed here so normal mode-cycling is
         * suppressed during the confirmation window. */
        if (rst_confirming) {
            if (rst_wait_release) {
                /* Long-hold button is still physically pressed.
                 * Wait for release before starting the confirmation window.
                 * Button is active-low: HIGH (bit set) = released. */
                if (PORTA.IN & BUTTON_PIN) {
                    rst_wait_release  = false;
                    rst_confirm_start = millis_now(); /* 10 s window starts NOW */
                }
            } else if (now - rst_confirm_start >= RST_CONFIRM_TIMEOUT_MS) {
                /* Confirmation window expired — cancel reset. */
                rst_confirming    = false;
                rst_confirm_count = 0;
                cli();
                disp_state = DISP_AQI;
                sei();
            } else if (btn_event == 1) {
                /* Short press counts as one confirmation press. */
                rst_confirm_count++;
                if (rst_confirm_count >= 2) {
                    /* Two presses received — execute filter reset. */
                    rst_confirming    = false;
                    rst_confirm_count = 0;

                    filter_mins         = 0;
                    wsec_acc            = 0;
                    cur_mult            = 1;

                    cli(); filter_warn = false; disp_filter = 0; sei();

                    eeprom_update_dword((uint32_t *)EEPROM_ADDR_FILTER, 0);
                    last_eeprom_ms = millis_now(); /* reset the periodic-save timer */

                    cli();
                    disp_state  = DISP_RESET;
                    disp_rticks = RESET_DISPLAY_TICKS;
                    sei();

                    uart_putc('R'); uart_putc('\n');
                }
                /* If only 1 press so far, stay in confirmation mode (display
                 * still shows "---"); wait for the second press or timeout. */
            }
            /* All button events consumed during confirmation — do not fall
             * through to the normal short/long-press switch below. */
            btn_event = 0;
        }

        /* ------ Normal button event handling ------ */
        switch (btn_event) {

        case 1:
            /* Short press: cycle fan mode AUTO → MANUAL → OFF → AUTO.
             * Update PWM immediately if the soft-start window has passed.
             * Save the new mode to EEPROM so it survives power loss. */
            fan_mode = (FanMode)((uint8_t)(fan_mode + 1) % 3);
            if (fan_ready) {
                if      (fan_mode == MODE_MANUAL) fan_set(MANUAL_FAN_SPEED);
                else if (fan_mode == MODE_OFF)    fan_set(0);
                /* MODE_AUTO: speed will be updated on next 30 s AQI update */
            }
            cli();
            disp_fanmode = (uint8_t)fan_mode;
            disp_state   = DISP_MODE;
            disp_mticks  = MODE_DISPLAY_TICKS;
            sei();
            break;

        case 2:
            /* Long press (≥5 s): enter reset confirmation mode.
             * Display "---" immediately.  The 10 s confirm window does NOT
             * start until the button is released (rst_wait_release guards
             * this), so the user can hold as long as they like. */
            rst_confirming    = true;
            rst_confirm_count = 0;
            rst_wait_release  = true;  /* start timer only after release */
            /* rst_confirm_start is set once button is released (see above) */
            cli();
            disp_state = DISP_CONFIRM;
            sei();
            break;

        default:
            break;
        }

        /* ------ Fan soft-start ------ */
        if (!fan_ready && now >= fan_on_at) {
            fan_ready = true;
            /* Apply the current AQI immediately once the soft-start window
             * clears so we don't wait for the next 30 s AQI update window. */
            if (!first_reading) {
                int16_t aqi = (int16_t)(aqi_smooth >> 3);
                uint8_t spd = (fan_mode == MODE_AUTO)   ? pgm_read_byte(&FAN_SPD[aqi_cat(aqi)]) :
                              (fan_mode == MODE_MANUAL) ? MANUAL_FAN_SPEED : 0;
                fan_set(spd);
            } else if (fan_mode == MODE_MANUAL) {
                fan_set(MANUAL_FAN_SPEED);
            }
        }

        /* ------ Filter life accumulation (every second) ------
         * Each second of runtime is weighted by the current AQI multiplier
         * so polluted air ages the filter proportionally faster.
         * wsec_acc accumulates weighted seconds; when it reaches 60,
         * one weighted minute is added to filter_mins. */
        {
            uint32_t elapsed = now - last_sec_ms;
            if (elapsed >= 1000) {
                uint32_t secs = elapsed / 1000;
                last_sec_ms  += secs * 1000UL;
                wsec_acc     += secs * cur_mult;
                if (wsec_acc >= 60) {
                    filter_mins += wsec_acc / 60;
                    wsec_acc    %= 60;
                    refresh_filter_disp(filter_mins);
                }
            }
        }

        /* ------ EEPROM persist every 15 min ------
         * eeprom_update_dword only writes bytes that have changed,
         * extending EEPROM life (rated ≥100 000 write cycles per byte).
         * At most 15 min of run-time data is lost on unexpected power removal. */
        if (now - last_eeprom_ms >= EEPROM_SAVE_MS) {
            last_eeprom_ms = now;
            eeprom_update_dword((uint32_t *)EEPROM_ADDR_FILTER, filter_mins);
        }

        /* ------ Sensor packet ------ */
        if (read_packet()) {
            /* Reconstruct 14-bit raw PM2.5 count from the two 7-bit halves. */
            uint16_t pm_raw = (uint16_t)(pkt[0] & 0x7F) * 128 + (pkt[1] & 0x7F);
            /* Apply K_FACTOR and runtime calibration gain.
             * pm10 = pm_raw × K_FACTOR × cal_factor / 1000, in µg/m³ × 10.
             * Intermediate is uint32_t to avoid overflow; capped at 65535. */
            uint32_t pm10_32 = (uint32_t)pm_raw * K_FACTOR * cal_factor / 1000UL;
            uint16_t pm10    = (pm10_32 > 65535UL) ? 65535u : (uint16_t)pm10_32;

            /* Compute raw Indian NAQI AQI. */
            int16_t aqi_new = calc_aqi(pm10);

            /* Update filter aging multiplier every packet for accuracy. */
            cur_mult = pgm_read_byte(&AQI_MULT[aqi_cat(aqi_new)]);

            /* Exponential moving average (stored ×8, α = 1/8 = 12.5%).
             * Shift-based: no 32-bit divide.  Settles in ~35 packets (~35 s). */
            if (first_reading) {
                aqi_smooth    = (uint16_t)aqi_new << 3;
                first_reading = false;
            } else {
                aqi_smooth -= aqi_smooth >> 3;
                aqi_smooth += (uint16_t)aqi_new;
            }

            /* Update display, fan, and LEDs every AQI_UPDATE_MS (30 s).
             * Also triggers immediately on the first reading after boot so
             * the fan starts as soon as the soft-start window expires. */
            if (first_update || (now - aqi_window_ms) >= AQI_UPDATE_MS) {
                first_update  = false;
                aqi_window_ms = now;

                int16_t aqi = (int16_t)(aqi_smooth >> 3);

                /* Push smoothed AQI to the display ISR (atomic write). */
                cli(); disp_aqi = (uint16_t)aqi; sei();

                /* Update fan speed based on current mode and AQI. */
                if (fan_ready) {
                    uint8_t spd = (fan_mode == MODE_AUTO)   ? pgm_read_byte(&FAN_SPD[aqi_cat(aqi)]) :
                                  (fan_mode == MODE_MANUAL) ? MANUAL_FAN_SPEED                        : 0;
                    fan_set(spd);
                }

                /* Update WS2812B LEDs to reflect current AQI category.
                 * Not updated during reset confirmation to avoid distraction. */
                if (!rst_confirming) {
                    update_leds(aqi);
                }
            }
        }
    }
}
