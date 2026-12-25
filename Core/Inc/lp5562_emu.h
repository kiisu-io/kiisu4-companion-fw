#pragma once

#include <stdint.h>

// LP5562 RGB LED driver emulation for the Kiisu AUX MCU.
//
// Emulates the RGB channels, output source map and program engines 1-3 of
// the LP5562 LED driver (I2C address 0x30) so the main firmware can control
// the RGB LED as on Flipper Zero.
//
// When the main firmware writes an LP5562 register (<= 0x70), the AUX MCU
// hands RGB LED control over to it. The white channel (register 0x0E) stays
// used as the OLED backlight brightness control.

void lp5562_emu_init(void);

// Called from the I2C handler for writes to address 0x30.
// Stores register state; engine and output updates run in lp5562_emu_tick().
void lp5562_emu_on_write(uint8_t reg, uint8_t value);

// Returns and clears pending engine interrupt bits (reg 0x0C).
uint8_t lp5562_emu_read_status(void);

// Runs the engines and updates RGB PWM duties.
// Call periodically from the main loop with the HAL tick in milliseconds.
void lp5562_emu_tick(uint32_t now_ms);

// Returns non-zero when the main firmware owns the RGB LED.
uint8_t lp5562_emu_owner_active(void);

// Releases RGB LED ownership for the AUX firmware-update success blink.
void lp5562_emu_owner_release(void);

// Sigma-delta RGB PWM step, called from the 10 kHz TIM6 ISR.
// Does nothing unless the main firmware owns the RGB LED.
void lp5562_rgb_isr_step(void);

#ifdef LP5562_EMU_HOST_TEST
uint8_t lp5562_emu_test_duty(uint8_t ch);
uint32_t lp5562_emu_test_last_bsrr(void);
uint8_t lp5562_emu_test_status(void);
#endif
