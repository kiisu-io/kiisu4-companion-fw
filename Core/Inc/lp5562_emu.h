#pragma once

#include <stdint.h>

// Full LP5562 RGB LED driver emulation for the Kiisu AUX MCU.
//
// The Flipper Zero main firmware drives its RGB status LED through an LP5562
// I2C LED driver (7-bit address 0x30):
//   * register 0x00/0x01  chip enable + engine exec/op modes
//   * registers 0x02..0x04 direct B/G/R PWM values, 0x05..0x07 currents
//   * register 0x08       configuration (clock/PWM frequency only)
//   * registers 0x09..0x0B engine program counters
//   * register 0x0C       interrupt status
//   * register 0x0D       reset
//   * register 0x0E/0x0F  white channel value/current (kept as backlight by
//                         the companion firmware, not driven on the RGB LED)
//   * registers 0x10..0x6F three 16-word program memories (engines 1..3)
//   * register 0x70       LED output source map (direct / engine 1..3)
//
// The AUX MCU already receives every write addressed to 0x30 (the firmware
// update protocol and the OLED backlight live on the same address).  This
// module turns those writes into real RGB LED output, including the program
// execution engines (Set PWM, Ramp/Wait, Go-to-Start, Branch/Loop, End,
// Trigger) so that the main firmware can drive the LED exactly like on a
// Flipper Zero: boot flash, charging red / charged green, notification blinks,
// apps controlling the LED, etc.
//
// Once the main firmware writes any LP5562 register (anything <= 0x70), the
// module takes ownership of the RGB LED and the AUX MCU's own LED effects are
// suppressed.  If no LP5562 traffic ever arrives, the original companion LED
// behaviour remains untouched.

void lp5562_emu_init(void);

// Called from rw_i2c_reg_written() (I2C ISR context) for address 0x30.
// Only stores register state/flags; program execution and output PWM are
// computed in lp5562_emu_tick().
void lp5562_emu_on_write(uint8_t reg, uint8_t value);

// Called when the host reads interrupt status (reg 0x0C): returns pending
// engine interrupt bits and clears them (read-to-clear on real hardware).
uint8_t lp5562_emu_read_status(void);

// Called regularly from the main loop (and inner blocking loops) with the
// current HAL tick in milliseconds.  Runs the engines and updates the RGB PWM
// duty values.
void lp5562_emu_tick(uint32_t now_ms);

// Non-zero when the main firmware owns the RGB LED via LP5562 traffic.
uint8_t lp5562_emu_owner_active(void);

// Called by the firmware-update success path to hand the LED back to the AUX
// MCU (green success blink) before the auxiliary MCU powers off.
void lp5562_emu_owner_release(void);

// High-frequency sigma-delta PWM for the RGB LED, called from the 10 kHz TIM6
// ISR.  Does nothing unless the LP5562 owns the LED.
void lp5562_rgb_isr_step(void);

#ifdef LP5562_EMU_HOST_TEST
uint8_t lp5562_emu_test_duty(uint8_t ch);
uint32_t lp5562_emu_test_last_bsrr(void);
uint8_t lp5562_emu_test_status(void);
#endif
