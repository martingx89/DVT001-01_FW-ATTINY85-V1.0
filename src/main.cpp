#include <Arduino.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <avr/power.h>
#include <avr/interrupt.h>

#define VIB_PIN PB0
#define BUTTON_PIN PB2

// ---- globals -----------------------------------------------------------
volatile bool button_pressed = false;
volatile uint16_t wdt_counter = 0; // increments on each WDT interrupt

// tracked in units returned by wdtMillis()/millis
uint16_t last_activity = 0;
uint8_t vib_state = 0;
uint16_t vib_start = 0;

// constants
constexpr uint16_t WDT_MS_PER_TICK = 16;
constexpr uint16_t INACTIVITY_TIMEOUT_MS = 5000; // ~5 seconds

// vibration timing (milliseconds)
constexpr uint16_t MODE1_ON_MS = 500;
constexpr uint16_t MODE1_TOTAL_MS = 600;
constexpr uint16_t MODE2_TOGGLE_MS = 150;
constexpr uint16_t MODE2_TOTAL_MS = 750;
constexpr uint16_t MODE3_TOTAL_MS = 2000;

// vibration modes (1..3). 0 means idle.

ISR(PCINT0_vect)
{
  button_pressed = true;
  last_activity = wdt_counter;
}

ISR(WDT_vect)
{
  wdt_counter++;
}

// ----- timing helpers ----------------------------------------------------
// The built-in Arduino `millis()` implementation relies on Timer0 and 32-bit
// counters; our project disables most peripherals and uses the watchdog timer
// to conserve power.  Rather than fighting with the Arduino runtime we
// provide a small replacement that returns a 16‑bit millisecond value derived
// from the WDT interrupt count.
//
// We intentionally avoid a full 32‑bit API because the ATtiny85 has limited
// RAM and the code only ever needs relative delays of a few seconds.  If the
// ISR ever increments while `now` is being computed, the worst that can happen
// is a 16 ms error, which is acceptable for this application.

static inline uint16_t wdtMillis()
{
  // each watchdog tick is configured for ~16 ms (see setup())
  return wdt_counter * WDT_MS_PER_TICK;
}

void setup()
{
  DDRB |= (1 << VIB_PIN);
  DDRB &= ~(1 << BUTTON_PIN);
  PORTB |= (1 << BUTTON_PIN);

  // PWM Timer0
  TCCR0A = _BV(COM0A1) | _BV(WGM01) | _BV(WGM00);
  TCCR0B = _BV(CS01); // Prescaler 8

  // PCINT
  GIMSK |= _BV(PCIE);
  PCMSK |= _BV(PCINT2);

  // WDT 16ms
  wdt_disable();
  WDTCR |= _BV(WDCE) | _BV(WDE);
  WDTCR = _BV(WDIE) | _BV(WDP3);

  ADCSRA &= ~_BV(ADEN);
  power_adc_disable();

  sei();
}

void enterSleep()
{
  TCCR0B = 0; // Wyłącz PWM
  OCR0A = 0;

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();
  sleep_cpu();
  sleep_disable();
  TCCR0B = _BV(CS01); // Restore PWM
}

void loop()
{
  uint16_t now = wdtMillis();

  if (button_pressed)
  {
    button_pressed = false;
    // read two configuration bits at PB3/PB4 and map 0..3 → 1..4
    vib_state = (((PINB >> 3) & 0x03) + 1);
    vib_start = now;
    last_activity = now;
  }

  OCR0A = 0;
  switch (vib_state)
  {
  case 1:
    if (now - vib_start < MODE1_ON_MS)
      OCR0A = 128;
    else if (now - vib_start >= MODE1_TOTAL_MS)
      vib_state = 0;
    break;
  case 2:
    if (((now / MODE2_TOGGLE_MS) % 2) != 0)
      OCR0A = 255;
    if (now - vib_start > MODE2_TOTAL_MS)
      vib_state = 0;
    break;
  case 3:
    OCR0A = 64;
    if (now - vib_start > MODE3_TOTAL_MS)
      vib_state = 0;
    break;
  }

  // `now` and `last_activity` are already expressed in milliseconds (see
  // wdtMillis()).  Compare directly against the timeout constant rather than
  // converting back and forth.
  if ((now - last_activity) > INACTIVITY_TIMEOUT_MS)
  {
    enterSleep();
  }
}
