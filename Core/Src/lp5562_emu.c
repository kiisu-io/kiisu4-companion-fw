#include "lp5562_emu.h"
#include <string.h>

#ifdef LP5562_EMU_HOST_TEST
// Host test build: no STM32 headers / GPIO.
#define LED_R_Pin 0x0400u
#define LED_G_Pin 0x0800u
#define LED_B_Pin 0x2000u
static volatile struct { volatile uint32_t BSRR; } fake_gpioc;
#define GPIOC (&fake_gpioc)
static inline uint32_t emu_irq_lock(void) { return 0; }
static inline void emu_irq_unlock(uint32_t p) { (void)p; }
#else
#include "main.h"
static inline uint32_t emu_irq_lock(void) {
  uint32_t p = __get_PRIMASK();
  __disable_irq();
  return p;
}
static inline void emu_irq_unlock(uint32_t p) { __set_PRIMASK(p); }
#endif

// Mirror a register value back into rw_i2c_emu's register bank so that the
// main firmware reads back hardware-updated fields (e.g. engine EXEC bits
// cleared by an End command, PC registers, interrupt status).
void rw_i2c_update_reg_mirror(uint8_t address, uint8_t reg, uint8_t value);

#define LP5562_I2C_ADDRESS 0x30u

// LP5562 registers
#define REG_ENABLE        0x00u
#define REG_OPMODE        0x01u
#define REG_B_PWM         0x02u
#define REG_G_PWM         0x03u
#define REG_R_PWM         0x04u
#define REG_B_CURRENT     0x05u
#define REG_G_CURRENT     0x06u
#define REG_R_CURRENT     0x07u
#define REG_CONFIG        0x08u
#define REG_ENG1_PC       0x09u
#define REG_ENG2_PC       0x0Au
#define REG_ENG3_PC       0x0Bu
#define REG_STATUS        0x0Cu
#define REG_RESET         0x0Du
#define REG_W_PWM         0x0Eu
#define REG_W_CURRENT     0x0Fu
#define REG_LED_MAP       0x70u

#define REG_PROG_FIRST    0x10u
#define REG_PROG_LAST     0x6Fu

#define NUM_ENGINES       3u
#define PROG_BYTES        32u
#define PROG_WORDS        16u

// reg 0x00 bits
#define ENABLE_CHIP_EN    (1u << 6)

// Engine execution / op-mode values (2 bits per engine).
#define ENG_HOLD          0u
#define ENG_STEP          1u
#define ENG_RUN           2u
#define ENG_LOAD          1u

// Internal channel indices: 0=red, 1=green, 2=blue.
// reg 0x70 layout: blue [1:0], green [3:2], red [5:4], white [7:6].
static const uint8_t s_ch_shift[3] = {4u, 2u, 0u};

// Register state written from I2C ISR context
static volatile uint8_t s_owner;       // main firmware took the RGB LED
static volatile uint8_t s_reg00;       // enable / engine exec bits
static volatile uint8_t s_reg01;       // engine op modes
static volatile uint8_t s_reg08;       // config (stored only)
static volatile uint8_t s_reg70;       // channel source map
static volatile uint8_t s_status;      // engine interrupt status bits
static volatile uint8_t s_val[3];      // R,G,B direct PWM values (0..255)
static volatile uint8_t s_current[3];  // R,G,B current registers (stored)
static volatile uint8_t s_prog[NUM_ENGINES][PROG_BYTES]; // program memory
static volatile uint8_t s_reset_pending; // engine runtime must be cleared
static volatile uint8_t s_pc_write_pending; // bitmask of engines with a PC write
static volatile uint8_t s_pc_write_value[NUM_ENGINES];

// State computed in main-loop tick and read by TIM6 ISR
static volatile uint8_t s_out[3];      // effective R,G,B duty 0..255

// Program execution engine runtime (main loop only, except reset handled via
// s_reset_pending / PC writes via pending registers).
typedef struct {
  uint8_t running;
  uint8_t pc;
  uint8_t output;          // 8-bit PWM value produced by the engine
  uint8_t in_wait;
  uint8_t in_ramp;
  uint8_t ramp_steps_left;
  uint8_t ramp_decrease;
  uint32_t next_us;        // next wait/ramp event timestamp (us)
  uint32_t ramp_step_us;   // duration of one ramp step (us)
  uint8_t waiting_trigger_mask;
  uint8_t received_triggers;
  uint8_t loop_init[PROG_WORDS];
  uint8_t loop_rem[PROG_WORDS];
} lp_engine_t;

static lp_engine_t s_engines[NUM_ENGINES];
static uint8_t s_pc_mirror[NUM_ENGINES];

static void lp_mirror(uint8_t reg, uint8_t value) {
  rw_i2c_update_reg_mirror(LP5562_I2C_ADDRESS, reg, value);
}

// LP5562 register reset defaults (datasheet register table): PWM values 0,
// current registers 0xAF (17.5 mA), LED map 0x39 (engines 3/2/1 selected).
static void lp5562_apply_register_defaults(void) {
  s_reg00 = 0;
  s_reg01 = 0;
  s_reg08 = 0;
  s_reg70 = 0x39;
  s_status = 0;
  for(uint8_t ch = 0; ch < 3u; ch++) {
    s_val[ch] = 0;
    s_current[ch] = 0xAF;
    s_out[ch] = 0;
    s_pc_mirror[ch] = 0xFF;
  }
}

static uint8_t engine_shift(uint8_t idx) {
  // Engine 1 (idx 0) uses bits [5:4], engine 2 [3:2], engine 3 [1:0].
  return (uint8_t)((NUM_ENGINES - 1u - idx) * 2u);
}

static uint16_t engine_word(uint8_t idx, uint8_t pc) {
  const volatile uint8_t* p = s_prog[idx];
  uint8_t off = (uint8_t)((pc & 0x0Fu) * 2u);
  return (uint16_t)(((uint16_t)p[off] << 8) | (uint16_t)p[off + 1u]);
}

static uint8_t time_reached(uint32_t now_us, uint32_t deadline_us) {
  return ((int32_t)(now_us - deadline_us) >= 0) ? 1u : 0u;
}

void lp5562_emu_init(void) {
  uint32_t p = emu_irq_lock();
  s_owner = 0;
  lp5562_apply_register_defaults();
  memset((void*)s_prog, 0, sizeof(s_prog));
  memset(s_engines, 0, sizeof(s_engines));
  s_reset_pending = 0;
  s_pc_write_pending = 0;
  for(uint8_t i = 0; i < NUM_ENGINES; i++) s_pc_write_value[i] = 0;
  emu_irq_unlock(p);
}

void lp5562_emu_owner_release(void) {
  uint32_t p = emu_irq_lock();
  s_owner = 0;
  s_out[0] = s_out[1] = s_out[2] = 0;
  // Make sure a future re-activation starts from a clean engine state.
  s_reset_pending = 1;
#ifndef LP5562_EMU_HOST_TEST
  // Active-low LEDs: drive all RGB pins high (off) so the AUX success blink
  // can take over cleanly on the next main-loop pass.
  GPIOC->BSRR = (LED_R_Pin | LED_G_Pin | LED_B_Pin);
#else
  fake_gpioc.BSRR = (LED_R_Pin | LED_G_Pin | LED_B_Pin);
#endif
  emu_irq_unlock(p);
}

uint8_t lp5562_emu_owner_active(void) {
  return s_owner;
}

static void lp5562_reset_state(void) {
  // Called from I2C ISR context when reg 0x0D is written.
  lp5562_apply_register_defaults();
  memset((void*)s_prog, 0, sizeof(s_prog));
  s_pc_write_pending = 0;
  s_reset_pending = 1;
}

uint8_t lp5562_emu_read_status(void) {
  uint32_t lock = emu_irq_lock();
  uint8_t v = s_status;
  s_status = 0;
  lp_mirror(REG_STATUS, 0);
  emu_irq_unlock(lock);
  return v;
}

void lp5562_emu_on_write(uint8_t reg, uint8_t value) {
  // Any write to the LP5562 register space (0x00..0x70) means a Flipper
  // firmware is present and expects to own the RGB LED.  Firmware-update and
  // settings traffic on this I2C address uses only regs 0xC0..0xFF.
  if(reg <= REG_LED_MAP) {
    s_owner = 1;
  }

  if(reg <= 0x0Fu) {
    switch(reg) {
    case REG_ENABLE:
      s_reg00 = value;
      break;
    case REG_OPMODE:
      s_reg01 = value;
      break;
    case REG_B_PWM:
      s_val[2] = value;
      break;
    case REG_G_PWM:
      s_val[1] = value;
      break;
    case REG_R_PWM:
      s_val[0] = value;
      break;
    case REG_B_CURRENT:
      s_current[2] = value;
      break;
    case REG_G_CURRENT:
      s_current[1] = value;
      break;
    case REG_R_CURRENT:
      s_current[0] = value;
      break;
    case REG_CONFIG:
      s_reg08 = value;
      break;
    case REG_ENG1_PC:
    case REG_ENG2_PC:
    case REG_ENG3_PC: {
      uint8_t idx = (uint8_t)(reg - REG_ENG1_PC);
      s_pc_write_value[idx] = (uint8_t)(value & 0x0Fu);
      s_pc_write_pending |= (uint8_t)(1u << idx);
      break;
    }
    case REG_STATUS:
      // Interrupt status is cleared by reading; writes are ignored.
      break;
    case REG_RESET:
      lp5562_reset_state();
      break;
    case REG_W_PWM:
    case REG_W_CURRENT:
      // White channel is repurposed as the OLED backlight by the companion
      // firmware (rw_i2c_get_backlight reads reg 0x0E).  Not an RGB LED.
      break;
    default:
      break;
    }
  } else if(reg >= REG_PROG_FIRST && reg <= REG_PROG_LAST) {
    uint8_t off = (uint8_t)(reg - REG_PROG_FIRST);
    uint8_t idx = (uint8_t)(off / PROG_BYTES);
    s_prog[idx][off % PROG_BYTES] = value;
  } else if(reg == REG_LED_MAP) {
    s_reg70 = value;
  }
}

static void engine_stop_runtime(lp_engine_t* e, uint8_t zero_output) {
  e->running = 0;
  e->in_wait = 0;
  e->in_ramp = 0;
  e->ramp_steps_left = 0;
  e->waiting_trigger_mask = 0;
  if(zero_output) e->output = 0;
}

static void engine_clear_exec_bits(uint8_t idx) {
  uint32_t lock = emu_irq_lock();
  uint8_t shift = engine_shift(idx);
  uint8_t v = (uint8_t)(s_reg00 & ~(0x03u << shift));
  s_reg00 = v;
  lp_mirror(REG_ENABLE, v);
  emu_irq_unlock(lock);
}

static void engine_start(lp_engine_t* e, uint32_t now_us) {
  memset(e, 0, sizeof(*e));
  e->running = 1;
  e->pc = 0;
  e->output = 0;
  e->next_us = now_us;
}

static void engine_execute(uint8_t idx, lp_engine_t* e, uint32_t now_us) {
  // Wait-for-trigger stall handling.
  if(e->waiting_trigger_mask) {
    if((e->received_triggers & e->waiting_trigger_mask) == e->waiting_trigger_mask) {
      e->received_triggers &= (uint8_t)~e->waiting_trigger_mask;
      e->waiting_trigger_mask = 0;
      e->pc = (uint8_t)((e->pc + 1u) & 0x0Fu);
    } else {
      return;
    }
  }

  // Active ramp progression.
  if(e->in_ramp) {
    if(!time_reached(now_us, e->next_us)) return;
    while(e->in_ramp && time_reached(now_us, e->next_us)) {
      if(e->ramp_decrease) {
        if(e->output > 0) e->output--;
      } else {
        if(e->output < 255u) e->output++;
      }
      e->next_us += e->ramp_step_us;
      if(--e->ramp_steps_left == 0) {
        e->in_ramp = 0;
      }
    }
    if(e->in_ramp) return;
  }

  // Timed wait progression.
  if(e->in_wait) {
    if(!time_reached(now_us, e->next_us)) return;
    e->in_wait = 0;
  }

  // Execute up to 32 instructions per tick.  This bounds CPU use on tight
  // loops (Go-to-Start, infinite branches) while still executing all normal
  // programs immediately.
  for(uint8_t guard = 0; guard < 32u; guard++) {
    uint8_t pc = (uint8_t)(e->pc & 0x0Fu);
    uint16_t w = engine_word(idx, pc);

    if(w == 0x0000u) {
      // Go-to-Start: reset PC and continue from instruction 0 next tick.
      e->pc = 0;
      break;
    }

    if((w & 0xFF00u) == 0x4000u) {
      // Set PWM value (low 8 bits).
      e->output = (uint8_t)(w & 0xFFu);
      e->pc = (uint8_t)((pc + 1u) & 0x0Fu);
      continue;
    }

    // Ramp/Wait: bit15 = 0, bit14 = prescale, bits13:8 = step time,
    // bit7 = sign (1 = decrease), bits6:0 = increment (0 = wait).
    if((w & 0x8000u) == 0u) {
      uint8_t prescale = (uint8_t)((w >> 14) & 0x01u);
      uint8_t step_time = (uint8_t)((w >> 8) & 0x3Fu);
      uint8_t decrease = (uint8_t)((w >> 7) & 0x01u);
      uint8_t increment = (uint8_t)(w & 0x7Fu);
      if(step_time == 0u) {
        // Invalid/zero-time instruction: skip to avoid stalling the engine.
        e->pc = (uint8_t)((pc + 1u) & 0x0Fu);
        continue;
      }
      // 32.768 kHz / 16 = 2048 Hz -> 488 us per step; /512 = 64 Hz -> 15.625 ms.
      uint32_t step_us = (uint32_t)step_time * (prescale ? 15625u : 488u);
      if(increment == 0u) {
        // Wait instruction: pause for one step period.
        e->next_us = now_us + step_us;
        e->in_wait = 1;
        e->pc = (uint8_t)((pc + 1u) & 0x0Fu);
        return;
      }
      // Ramp instruction: increment is followed by increment+1 steps.
      e->ramp_steps_left = (uint8_t)(increment + 1u);
      e->ramp_step_us = step_us;
      e->ramp_decrease = decrease;
      e->in_ramp = 1;
      e->next_us = now_us + step_us;
      e->pc = (uint8_t)((pc + 1u) & 0x0Fu);
      return;
    }

    uint8_t op = (uint8_t)((w >> 13) & 0x07u);
    if(op == 0x05u) {
      // Branch: loop count bits12:7 (0 = infinite), step number bits3:0.
      uint8_t loop_count = (uint8_t)((w >> 7) & 0x3Fu);
      uint8_t step = (uint8_t)(w & 0x0Fu);
      if(loop_count == 0u) {
        e->pc = step;
        continue;
      }
      if(!e->loop_init[pc]) {
        e->loop_init[pc] = 1;
        e->loop_rem[pc] = loop_count;
      }
      if(e->loop_rem[pc] > 0u) {
        e->loop_rem[pc]--;
        e->pc = step;
      } else {
        e->loop_rem[pc] = loop_count;
        e->pc = (uint8_t)((pc + 1u) & 0x0Fu);
      }
      continue;
    }

    if(op == 0x06u) {
      // End: bit12 = interrupt, bit11 = reset PWM to 0.
      uint8_t intr = (uint8_t)((w >> 12) & 0x01u);
      uint8_t reset = (uint8_t)((w >> 11) & 0x01u);
      if(reset) e->output = 0;
      if(intr) {
        uint32_t lock = emu_irq_lock();
        s_status |= (uint8_t)(1u << idx);
        lp_mirror(REG_STATUS, s_status);
        emu_irq_unlock(lock);
      }
      engine_stop_runtime(e, 0);
      e->pc = 0;
      memset(e->loop_init, 0, sizeof(e->loop_init));
      memset(e->loop_rem, 0, sizeof(e->loop_rem));
      engine_clear_exec_bits(idx);
      return;
    }

    if(op == 0x07u) {
      // Trigger: send mask bits9:7, wait mask bits3:1 (1 bit per engine).
      uint8_t send = (uint8_t)((w >> 7) & 0x07u);
      uint8_t wait = (uint8_t)((w >> 1) & 0x07u);
      for(uint8_t t = 0; t < NUM_ENGINES; t++) {
        if(send & (1u << t)) {
          s_engines[t].received_triggers |= (uint8_t)(1u << idx);
        }
      }
      if(wait) {
        if((e->received_triggers & wait) == wait) {
          e->received_triggers &= (uint8_t)~wait;
          e->pc = (uint8_t)((pc + 1u) & 0x0Fu);
          continue;
        }
        e->waiting_trigger_mask = wait;
        return;
      }
      e->pc = (uint8_t)((pc + 1u) & 0x0Fu);
      continue;
    }

    // Unknown opcode: NOP.
    e->pc = (uint8_t)((pc + 1u) & 0x0Fu);
  }
}

void lp5562_emu_tick(uint32_t now_ms) {
  if(!s_owner) {
    s_out[0] = s_out[1] = s_out[2] = 0;
    return;
  }

  uint32_t now_us = now_ms * 1000u;

  if(s_reset_pending) {
    s_reset_pending = 0;
    memset(s_engines, 0, sizeof(s_engines));
    for(uint8_t i = 0; i < NUM_ENGINES; i++) s_pc_mirror[i] = 0xFF;
  }
  if(s_pc_write_pending) {
    uint32_t lock = emu_irq_lock();
    uint8_t pending = s_pc_write_pending;
    uint8_t vals[NUM_ENGINES];
    for(uint8_t i = 0; i < NUM_ENGINES; i++) vals[i] = s_pc_write_value[i];
    s_pc_write_pending = 0;
    emu_irq_unlock(lock);
    for(uint8_t i = 0; i < NUM_ENGINES; i++) {
      if(pending & (1u << i)) {
        if(!s_engines[i].running) {
          s_engines[i].pc = vals[i];
        }
      }
    }
  }

  // Run the three program execution engines.  First update run/start/stop
  // state for all engines so that simultaneously started engines can
  // exchange triggers during the execution pass.
  uint8_t should_run[NUM_ENGINES];
  for(uint8_t idx = 0; idx < NUM_ENGINES; idx++) {
    lp_engine_t* e = &s_engines[idx];
    uint8_t shift = engine_shift(idx);
    uint8_t reg00 = s_reg00;
    uint8_t reg01 = s_reg01;
    uint8_t chip_en = (reg00 & ENABLE_CHIP_EN) ? 1u : 0u;
    uint8_t exec = (uint8_t)((reg00 >> shift) & 0x03u);
    uint8_t mode = (uint8_t)((reg01 >> shift) & 0x03u);
    uint8_t want_run = (chip_en && exec == ENG_RUN && mode == ENG_RUN) ? 1u : 0u;
    should_run[idx] = want_run;

    if(!want_run) {
      if(e->running) {
        // Engine was stopped/disabled externally; drop its output.
        engine_stop_runtime(e, 1);
      }
      if(!chip_en || mode == 0u || mode == 1u) {
        // Disabled / Load modes keep the engine output at 0.
        e->output = 0;
        e->pc = 0;
      }
    } else if(!e->running) {
      engine_start(e, now_us);
    }
  }

  for(uint8_t idx = 0; idx < NUM_ENGINES; idx++) {
    if(!should_run[idx]) continue;
    lp_engine_t* e = &s_engines[idx];
    engine_execute(idx, e, now_us);
    if(s_pc_mirror[idx] != e->pc) {
      s_pc_mirror[idx] = e->pc;
      lp_mirror((uint8_t)(REG_ENG1_PC + idx), e->pc);
    }
  }

  // Compute effective channel duties.
  uint8_t reg00 = s_reg00;
  uint8_t reg70 = s_reg70;
  uint8_t chip_en = (reg00 & ENABLE_CHIP_EN) ? 1u : 0u;
  uint8_t reg01 = s_reg01;
  uint8_t out[3];
  for(uint8_t ch = 0; ch < 3u; ch++) {
    uint8_t src = (uint8_t)((reg70 >> s_ch_shift[ch]) & 0x03u);
    uint8_t v = 0;
    if(chip_en) {
      if(src == 0u) {
        // Direct PWM register.  A zero current register means no output.
        if(s_current[ch] != 0u) v = s_val[ch];
      } else {
        uint8_t idx = (uint8_t)(src - 1u);
        uint8_t mode = (uint8_t)((reg01 >> engine_shift(idx)) & 0x03u);
        if(mode == 3u) {
          // Operation mode "Direct control": engine 1 follows B PWM (0x02),
          // engine 2 follows G PWM (0x03), engine 3 follows R PWM (0x04).
          static const uint8_t direct_src[3] = {2u, 1u, 0u};
          v = s_val[direct_src[idx]];
        } else {
          // Program engine output (engine 1..3).  Current register gating is
          // applied per channel as well (Flipper sets them to 50 in init).
          v = s_engines[idx].output;
        }
        if(s_current[ch] == 0u) v = 0;
      }
    }
    out[ch] = v;
  }
  s_out[0] = out[0];
  s_out[1] = out[1];
  s_out[2] = out[2];
}

void lp5562_rgb_isr_step(void) {
  static uint16_t acc_r, acc_g, acc_b;
  static uint8_t was_owner;

  if(!s_owner) {
    was_owner = 0;
    return;
  }
  if(!was_owner) {
    was_owner = 1;
    acc_r = acc_g = acc_b = 0;
  }

  uint32_t on_mask = 0;
  uint32_t off_mask = 0;

  acc_r += s_out[0];
  if(acc_r >= 255u) {
    acc_r -= 255u;
    on_mask |= LED_R_Pin;
  } else {
    off_mask |= LED_R_Pin;
  }

  acc_g += s_out[1];
  if(acc_g >= 255u) {
    acc_g -= 255u;
    on_mask |= LED_G_Pin;
  } else {
    off_mask |= LED_G_Pin;
  }

  acc_b += s_out[2];
  if(acc_b >= 255u) {
    acc_b -= 255u;
    on_mask |= LED_B_Pin;
  } else {
    off_mask |= LED_B_Pin;
  }

  // Active-low LED pins: lower BSRR bits set (drive high = off), upper bits
  // reset (drive low = on).
  GPIOC->BSRR = off_mask | (on_mask << 16);
}

#ifdef LP5562_EMU_HOST_TEST
uint8_t lp5562_emu_test_duty(uint8_t ch) { return (ch < 3u) ? s_out[ch] : 0u; }
uint32_t lp5562_emu_test_last_bsrr(void) { return fake_gpioc.BSRR; }
uint8_t lp5562_emu_test_status(void) { return s_status; }
#endif
