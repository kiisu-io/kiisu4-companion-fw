#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include "lp5562_emu.h"

// ---------------------------------------------------------------------------
// Host test stubs / helpers
// ---------------------------------------------------------------------------
static uint8_t mirror_regs[256];
void rw_i2c_update_reg_mirror(uint8_t address, uint8_t reg, uint8_t value) {
  if(address == 0x30) mirror_regs[reg] = value;
}

static void wr(uint8_t reg, uint8_t val) { lp5562_emu_on_write(reg, val); }
static void tick(uint32_t ms) { lp5562_emu_tick(ms); }
static uint8_t duty(uint8_t ch) { return lp5562_emu_test_duty(ch); } // 0=R,1=G,2=B

static void write_program(uint8_t engine, const uint16_t* words, uint8_t nwords) {
  uint8_t base = (uint8_t)(0x10 + 0x20 * (engine - 1));
  for(uint8_t i = 0; i < nwords; i++) {
    wr((uint8_t)(base + i * 2), (uint8_t)(words[i] >> 8));
    wr((uint8_t)(base + i * 2 + 1), (uint8_t)(words[i] & 0xFF));
  }
}

static void flipper_init(void) {
  // Exact register sequence of furi_hal_light_init() from Flipper firmware
  wr(0x0D, 0xFF); // lp5562_reset
  wr(0x07, 50);   // R current
  wr(0x06, 50);   // G current
  wr(0x05, 50);   // B current
  wr(0x0F, 150);  // W current
  wr(0x04, 0x00);
  wr(0x03, 0x00);
  wr(0x02, 0x00);
  wr(0x0E, 0x00);
  wr(0x00, 0xC0); // lp5562_enable: CHIP_EN | LOG_EN
  wr(0x08, 0x61); // lp5562_configure: INT_CLK_EN | PS_EN | PWM_HF
  wr(0x70, 0x00); // lp5562_configure: LED map = direct I2C
}

#define EXPECT_EQ(a, b) do { \
  int _a = (int)(a), _b = (int)(b); \
  if(_a != _b) { \
    fprintf(stderr, "FAIL %s:%d: %s (%d) != %s (%d)\n", \
            __FILE__, __LINE__, #a, _a, #b, _b); \
    return 1; \
  } \
} while(0)

int main(void) {
  // --- 0. Firmware-update registers on 0x30 must not take ownership
  lp5562_emu_init();
  wr(0xF1, 0xA0);
  wr(0xC0, 0x12);
  wr(0xF4, 0x34);
  tick(0);
  EXPECT_EQ(lp5562_emu_owner_active(), 0);
  EXPECT_EQ(duty(0), 0);
  EXPECT_EQ(duty(1), 0);
  EXPECT_EQ(duty(2), 0);

  // --- 1. Flipper boot init + direct channels
  flipper_init();
  EXPECT_EQ(lp5562_emu_owner_active(), 1);
  tick(10);
  EXPECT_EQ(duty(0), 0);
  EXPECT_EQ(duty(1), 0);
  EXPECT_EQ(duty(2), 0);

  // "RGB" boot flash then "rgb G" normal boot
  wr(0x04, 255); wr(0x03, 255); wr(0x02, 255);
  tick(11);
  EXPECT_EQ(duty(0), 255);
  EXPECT_EQ(duty(1), 255);
  EXPECT_EQ(duty(2), 255);
  wr(0x04, 0); wr(0x03, 255); wr(0x02, 0);
  tick(12);
  EXPECT_EQ(duty(0), 0);
  EXPECT_EQ(duty(1), 255);
  EXPECT_EQ(duty(2), 0);

  // Direct PWM values + current gating
  wr(0x04, 100);
  tick(13);
  EXPECT_EQ(duty(0), 100);
  wr(0x03, 128);
  tick(14);
  EXPECT_EQ(duty(1), 128);
  wr(0x06, 0);
  tick(15);
  EXPECT_EQ(duty(1), 0);
  wr(0x06, 50);
  tick(16);
  EXPECT_EQ(duty(1), 128);

  // Charging red / charged green / not charging off (power service sequences)
  wr(0x04, 255); wr(0x03, 0); wr(0x02, 0);
  tick(17);
  EXPECT_EQ(duty(0), 255);
  EXPECT_EQ(duty(1), 0);
  wr(0x04, 0); wr(0x03, 255);
  tick(18);
  EXPECT_EQ(duty(0), 0);
  EXPECT_EQ(duty(1), 255);
  wr(0x03, 0);
  tick(19);
  EXPECT_EQ(duty(0), 0);
  EXPECT_EQ(duty(1), 0);
  EXPECT_EQ(duty(2), 0);

  // --- 2. Blink program on engine 2 (exact Flipper execute_blink program)
  {
    tick(1000);
    wr(0x04, 0); wr(0x03, 0); wr(0x02, 0);
    wr(0x70, 0x00);
    wr(0x01, 0x04); // engine2 LOAD
    uint16_t prog[16];
    memset(prog, 0, sizeof(prog));
    prog[0] = 0x4000 | 200;          // Set PWM brightness
    prog[1] = (1 << 14) | (6 << 8);  // wait 93.75 ms (on_time 100 ms)
    prog[2] = 0x4000;                // Set PWM 0
    prog[3] = (1 << 14) | (25 << 8); // wait 390.625 ms (off 400 ms)
    prog[4] = 0x0000;                // Go to start
    write_program(2, prog, 5);
    wr(0x01, 0x08); // engine2 RUN
    wr(0x70, 0x20); // red source = engine2
    wr(0x00, 0xC8); // CHIP_EN + engine2 exec RUN
    tick(1000);
    EXPECT_EQ(duty(0), 200);
    tick(1093);
    EXPECT_EQ(duty(0), 200);
    tick(1094);
    EXPECT_EQ(duty(0), 0);
    tick(1484);
    EXPECT_EQ(duty(0), 0);
    tick(1485);
    EXPECT_EQ(duty(0), 0);
    tick(1486);
    EXPECT_EQ(duty(0), 200);

    // blink_set_color: switch engine2 output to green
    wr(0x70, (2 << 2));
    tick(1487);
    EXPECT_EQ(duty(0), 0);
    EXPECT_EQ(duty(1), 200);
    EXPECT_EQ(duty(2), 0);

    // blink_stop: sources direct then engine2 stopped
    wr(0x70, 0x00);
    wr(0x01, 0x00);
    tick(1488);
    EXPECT_EQ(duty(0), 0);
    EXPECT_EQ(duty(1), 0);
    EXPECT_EQ(duty(2), 0);
  }

  // --- 3. Ramp program on engine 1 (Set PWM, Ramp/Wait, End)
  {
    wr(0x01, 0x00);
    uint16_t prog[16];
    memset(prog, 0, sizeof(prog));
    prog[0] = 0x4000 | 10; // Set PWM 10
    prog[1] = 0x0104;      // prescale 0, step 1 (488us), up, inc 4 -> 5 steps
    prog[2] = 0xC000;      // End (keep PWM)
    write_program(1, prog, 3);
    wr(0x70, 0x10); // red source = engine1
    wr(0x01, 0x10); // engine1 LOAD
    wr(0x01, 0x20); // engine1 RUN
    wr(0x00, 0xE0); // CHIP_EN + engine1 exec RUN
    tick(2000);
    EXPECT_EQ(duty(0), 10);
    tick(2001);
    EXPECT_EQ(duty(0), 12);
    tick(2002);
    EXPECT_EQ(duty(0), 14);
    tick(2003);
    EXPECT_EQ(duty(0), 15);
    EXPECT_EQ(mirror_regs[0x00], 0xC0); // End cleared engine1 exec bits (mirror)
    tick(2004);
    EXPECT_EQ(duty(0), 15); // End keeps PWM value
  }

  // --- 4. Branch/loop on engine 3 (loop_count=1 -> ramp body runs twice)
  {
    wr(0x70, 0x00); // direct, values 0
    wr(0x00, 0xC0);
    uint16_t prog[16];
    memset(prog, 0, sizeof(prog));
    prog[0] = 0x4000 | 5; // Set PWM 5
    prog[1] = 0x0101;     // ramp up step 1 (488us), inc 1 -> 2 steps
    prog[2] = 0xA081;     // Branch loop_count=1, step=1
    prog[3] = 0xC000;     // End
    write_program(3, prog, 4);
    wr(0x70, 0x30); // red source = engine3
    wr(0x01, 0x01); // engine3 LOAD
    wr(0x01, 0x02); // engine3 RUN
    wr(0x00, 0xC2); // CHIP_EN + engine3 exec RUN
    tick(3000);
    EXPECT_EQ(duty(0), 5);
    tick(3001);
    EXPECT_EQ(duty(0), 7);
    tick(3002);
    EXPECT_EQ(duty(0), 9);
    tick(3003);
    EXPECT_EQ(duty(0), 9);
    EXPECT_EQ(mirror_regs[0x00], 0xC0);
  }

  // --- 5. Trigger send/wait between engines
  {
    wr(0x70, 0x00);
    wr(0x00, 0xC0);
    wr(0x01, 0x00);
    uint16_t p1[16], p2[16];
    memset(p1, 0, sizeof(p1));
    memset(p2, 0, sizeof(p2));
    p1[0] = 0x4000 | 7; // Set PWM 7
    p1[1] = 0xE100;     // Trigger: send to engine2 (mask 0b010 << 7)
    p1[2] = 0xC000;     // End
    p2[0] = 0xE002;     // Trigger: wait for engine1 (mask 0b001 << 1)
    p2[1] = 0x4000 | 9; // Set PWM 9
    p2[2] = 0xC000;     // End
    write_program(1, p1, 3);
    write_program(2, p2, 3);
    wr(0x70, 0x18); // red = engine1, green = engine2
    wr(0x01, 0x14); // engine1 LOAD | engine2 LOAD
    wr(0x01, 0x28); // engine1 RUN | engine2 RUN
    wr(0x00, 0xE8); // CHIP_EN + engine1 RUN + engine2 RUN
    tick(4000);
    EXPECT_EQ(duty(0), 7);
    EXPECT_EQ(duty(1), 9);
    tick(4001);
    EXPECT_EQ(mirror_regs[0x00], 0xC0);
  }

  // --- 6. End with reset bit clears PWM; End with interrupt sets status
  {
    wr(0x70, 0x00);
    wr(0x00, 0xC0);
    wr(0x01, 0x00);
    uint16_t prog[16];
    memset(prog, 0, sizeof(prog));
    prog[0] = 0x4000 | 40; // Set PWM 40
    prog[1] = 0xD000;      // End + interrupt, keep PWM
    write_program(1, prog, 2);
    wr(0x70, 0x10); // red = engine1
    wr(0x01, 0x10);
    wr(0x01, 0x20);
    wr(0x00, 0xE0);
    tick(5000);
    EXPECT_EQ(duty(0), 40);
    EXPECT_EQ(lp5562_emu_test_status(), 0x01);
    EXPECT_EQ(mirror_regs[0x0C], 0x01);
    EXPECT_EQ(lp5562_emu_read_status(), 0x01); // read-to-clear
    EXPECT_EQ(lp5562_emu_read_status(), 0x00);

    memset(prog, 0, sizeof(prog));
    prog[0] = 0x4000 | 40;
    prog[1] = 0xC800; // End + reset PWM to 0
    write_program(1, prog, 2);
    wr(0x01, 0x10);
    wr(0x01, 0x20);
    wr(0x00, 0xE0);
    tick(5001);
    EXPECT_EQ(duty(0), 0);
  }

  // --- 7. Reset register + re-init works
  {
    wr(0x04, 100);
    wr(0x70, 0x00);
    wr(0x00, 0xC0);
    tick(6000);
    EXPECT_EQ(duty(0), 100);
    wr(0x0D, 0xFF);
    tick(6001);
    EXPECT_EQ(duty(0), 0);
    EXPECT_EQ(duty(1), 0);
    EXPECT_EQ(duty(2), 0);
    EXPECT_EQ(lp5562_emu_owner_active(), 1);
    flipper_init();
    wr(0x04, 77);
    tick(6002);
    EXPECT_EQ(duty(0), 77);
  }

  // --- 7b. Direct-control opmode mapping (engine1<-B, engine2<-G, engine3<-R)
  {
    flipper_init();
    wr(0x02, 90); // B PWM
    wr(0x03, 60); // G PWM
    wr(0x04, 30); // R PWM
    wr(0x70, 0x39); // B<-eng1, G<-eng2, R<-eng3 (LP5562 reset default map)
    wr(0x01, 0x3F); // all engines op mode = 3 (direct control)
    tick(6500);
    EXPECT_EQ(duty(0), 30);
    EXPECT_EQ(duty(1), 60);
    EXPECT_EQ(duty(2), 90);
    flipper_init();
  }

  // --- 8. ISR sigma-delta output and owner release
  {
    wr(0x04, 255); wr(0x03, 0); wr(0x02, 128);
    tick(7000);
    int on_r = 0, on_g = 0, on_b = 0;
    for(int i = 0; i < 255; i++) {
      lp5562_rgb_isr_step();
      uint32_t b = lp5562_emu_test_last_bsrr();
      if(b & (0x0400u << 16)) on_r++;
      if(b & (0x0800u << 16)) on_g++;
      if(b & (0x2000u << 16)) on_b++;
    }
    EXPECT_EQ(on_r, 255);
    EXPECT_EQ(on_g, 0);
    if(on_b < 125 || on_b > 131) {
      fprintf(stderr, "FAIL: blue ISR on count %d not near 128\n", on_b);
      return 1;
    }

    lp5562_emu_owner_release();
    EXPECT_EQ(lp5562_emu_owner_active(), 0);
    EXPECT_EQ(duty(0), 0);
    uint32_t before = lp5562_emu_test_last_bsrr();
    lp5562_rgb_isr_step();
    EXPECT_EQ(lp5562_emu_test_last_bsrr(), before);
    tick(7001);
    EXPECT_EQ(duty(0), 0);

    // Re-activation by LP5562 traffic still works afterwards
    flipper_init();
    wr(0x04, 50);
    tick(7002);
    EXPECT_EQ(lp5562_emu_owner_active(), 1);
    EXPECT_EQ(duty(0), 50);
  }

  printf("ALL LP5562 EMULATION TESTS PASSED\n");
  return 0;
}
