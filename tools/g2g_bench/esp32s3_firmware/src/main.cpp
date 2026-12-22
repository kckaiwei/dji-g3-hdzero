#include <Arduino.h>
#include "esp32-hal-rmt.h"
#include "esp_timer.h"

static constexpr int kLedPin = 14;
static constexpr size_t kTotalLeds = 64;
static constexpr size_t kActiveLeds = 56;
static constexpr size_t kFocusLedIdx = 27;
static constexpr int64_t kFastStepUs = 2000;
static constexpr int64_t kSlowStepUs = 100000;
static constexpr int64_t kRowScanStepUs = 8000;
static constexpr int64_t kBlock2x2StepUs = 4000;
static constexpr int64_t kFocusTimeoutUs = 15000000;
static constexpr int64_t kWalkTimeoutUs = 35000000;
static constexpr int64_t kSlowTimeoutUs = 35000000;
static constexpr int64_t kFlashTimeoutUs = 35000000;

static rmt_obj_t* g_rmt = nullptr;
static rmt_data_t g_rmt_buf[kTotalLeds * 24];
static uint32_t g_pixels[kTotalLeds];

static const uint32_t kRowColors[8] = {
    0xFF0000u,
    0x00FF00u,
    0x0000FFu,
    0xFFFF00u,
    0x00FFFFu,
    0xFF00FFu,
    0xFF6000u,
    0xFFFFFFu,
};

static const uint32_t kFlipColors[6] = {
    0xFF0000u,
    0x00FF00u,
    0x0000FFu,
    0xFFFF00u,
    0x00FFFFu,
    0xFF00FFu,
};

static const int64_t kFlipDurationsUs[6] = {
    60000,
    80000,
    60000,
    100000,
    60000,
    80000,
};

static const int64_t kFullFlashOnUs = 230000;
static const int64_t kFullFlashOffDurationsUs[8] = {
    263000,
    277000,
    293000,
    307000,
    269000,
    283000,
    311000,
    257000,
};

static const uint32_t kFlashCycleColors[4] = {
    0xFF0000u,
    0x00FF00u,
    0x0000FFu,
    0xFFFFFFu,
};

enum class BenchMode : uint8_t {
  kOff = 0,
  kFocus = 1,
  kWalk2ms = 2,
  kWalkSlow = 3,
  kFullFlash = 4,
  kWalk2msDim = 5,
  kRowScan8ms = 6,
  kBlock2x2 = 7,
  kChromaFlip = 8,
  kColorFlashDim = 9,
  kSplitTopBot = 10,
  kCheckerCal = 11,
};

static BenchMode g_mode = BenchMode::kOff;
static uint8_t g_cur_idx = 0;
static uint8_t g_flash_color_idx = 0;
static uint8_t g_dim_level = 38;
static uint32_t g_override_rgb = 0u;
static bool g_flash_on = false;
static int64_t g_next_tick_us = 0;
static int64_t g_auto_off_us = 0;

static uint32_t scale_rgb(uint32_t rgb, uint8_t level) {
  const uint32_t r = (((rgb >> 16) & 0xFFu) * level + 127u) / 255u;
  const uint32_t g = (((rgb >> 8) & 0xFFu) * level + 127u) / 255u;
  const uint32_t b = ((rgb & 0xFFu) * level + 127u) / 255u;
  return (r << 16) | (g << 8) | b;
}

static void encode_rgb(size_t led_idx, uint32_t rgb) {
  const uint8_t r = static_cast<uint8_t>((rgb >> 16) & 0xFFu);
  const uint8_t g = static_cast<uint8_t>((rgb >> 8) & 0xFFu);
  const uint8_t b = static_cast<uint8_t>(rgb & 0xFFu);
  const uint8_t bytes[3] = {r, g, b};
  rmt_data_t* dst = &g_rmt_buf[led_idx * 24];
  size_t bit_out = 0;
  for (size_t c = 0; c < 3; ++c) {
    const uint8_t v = bytes[c];
    for (int bpos = 7; bpos >= 0; --bpos) {
      if ((v & (1u << bpos)) != 0u) {
        dst[bit_out].level0 = 1;
        dst[bit_out].duration0 = 8;
        dst[bit_out].level1 = 0;
        dst[bit_out].duration1 = 4;
      } else {
        dst[bit_out].level0 = 1;
        dst[bit_out].duration0 = 4;
        dst[bit_out].level1 = 0;
        dst[bit_out].duration1 = 8;
      }
      ++bit_out;
    }
  }
}

static void show_count(size_t count) {
  if (g_rmt == nullptr || count == 0 || count > kTotalLeds) {
    return;
  }
  for (size_t i = 0; i < count; ++i) {
    encode_rgb(i, g_pixels[i]);
  }
  rmtWriteBlocking(g_rmt, g_rmt_buf, count * 24);
}

static void clear_buf() {
  for (size_t i = 0; i < kTotalLeds; ++i) {
    g_pixels[i] = 0u;
  }
}

static void all_off() {
  clear_buf();
  show_count(kTotalLeds);
  delayMicroseconds(350);
  g_mode = BenchMode::kOff;
  g_override_rgb = 0u;
  g_auto_off_us = 0;
}

static void enter_focus_led() {
  clear_buf();
  g_pixels[kFocusLedIdx] = 0xFFFFFFu;
  show_count(kTotalLeds);
  delayMicroseconds(350);
  g_mode = BenchMode::kFocus;
  g_auto_off_us = esp_timer_get_time() + kFocusTimeoutUs;
}

static void init_anchors(uint8_t level) {
  clear_buf();
  g_pixels[56] = scale_rgb(0x0000FFu, level);
  g_pixels[63] = scale_rgb(0xFF0000u, level);
  show_count(kTotalLeds);
  delayMicroseconds(350);
}

static const char* mode_name(BenchMode m) {
  switch (m) {
    case BenchMode::kOff:
      return "OFF";
    case BenchMode::kFocus:
      return "FOCUS_LED";
    case BenchMode::kWalk2ms:
      return "WALK_2MS";
    case BenchMode::kWalkSlow:
      return "WALK_SLOW";
    case BenchMode::kFullFlash:
      return "FULL_FLASH";
    case BenchMode::kWalk2msDim:
      return "WALK_2MS_DIM";
    case BenchMode::kRowScan8ms:
      return "ROW_SCAN_8MS";
    case BenchMode::kBlock2x2:
      return "BLOCK2X2_4MS";
    case BenchMode::kChromaFlip:
      return "CHROMA_FLIP_DIM";
    case BenchMode::kColorFlashDim:
      return "COLOR_FLASH_DIM";
    case BenchMode::kSplitTopBot:
      return "SPLIT_TB_FLIP";
    case BenchMode::kCheckerCal:
      return "CHECKER_CAL";
  }
  return "UNKNOWN";
}

void setup() {
  Serial.begin(115200);
  g_rmt = rmtInit(kLedPin, RMT_TX_MODE, RMT_MEM_64);
  if (g_rmt != nullptr) {
    rmtSetTick(g_rmt, 100);
  }
  all_off();
  g_cur_idx = 0;
  g_flash_color_idx = 0;
  g_next_tick_us = esp_timer_get_time();
  Serial.println("ESP32-S3 G2G MATRIX READY: mode=OFF (0=off c=focus 2=walk s=slow f=flash w=dim_walk a=row8ms b=blk2x2 d=chroma_flip e=color_flash l/m/h/u=10/15/20/100% ?=state)");
}

void loop() {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    const int64_t now_cmd = esp_timer_get_time();
    if (ch == '0' || ch == 'x' || ch == 'X' || ch == 'o' || ch == 'O') {
      all_off();
      Serial.println("MODE: OFF");
    } else if (ch == '3') {
      g_dim_level = 8;
      Serial.println("BRIGHTNESS: 3% (8/255)");
    } else if (ch == '5') {
      g_dim_level = 13;
      Serial.println("BRIGHTNESS: 5% (13/255)");
    } else if (ch == '7') {
      g_dim_level = 18;
      Serial.println("BRIGHTNESS: 7% (18/255)");
    } else if (ch == 'l' || ch == 'L') {
      g_dim_level = 26;
      Serial.println("BRIGHTNESS: 10% (26/255)");
    } else if (ch == 'm' || ch == 'M') {
      g_dim_level = 38;
      Serial.println("BRIGHTNESS: 15% (38/255)");
    } else if (ch == 'h' || ch == 'H') {
      g_dim_level = 51;
      Serial.println("BRIGHTNESS: 20% (51/255)");
    } else if (ch == 'u' || ch == 'U') {
      g_dim_level = 255;
      Serial.println("BRIGHTNESS: 100% (255/255)");
    } else if (ch == '!') {
      g_override_rgb = 0u;
      Serial.println("COLOR: MULTI");
    } else if (ch == 'r' || ch == 'R') {
      g_override_rgb = 0xFF0000u;
      Serial.println("COLOR: RED");
    } else if (ch == 'g' || ch == 'G') {
      g_override_rgb = 0x00FF00u;
      Serial.println("COLOR: GREEN");
    } else if (ch == 'n' || ch == 'N') {
      g_override_rgb = 0x0000FFu;
      Serial.println("COLOR: BLUE");
    } else if (ch == 'y' || ch == 'Y') {
      g_override_rgb = 0xFFFF00u;
      Serial.println("COLOR: YELLOW");
    } else if (ch == 'q' || ch == 'Q') {
      g_override_rgb = 0x00FFFFu;
      Serial.println("COLOR: CYAN");
    } else if (ch == 'p' || ch == 'P') {
      g_override_rgb = 0xFF00FFu;
      Serial.println("COLOR: MAGENTA");
    } else if (ch == 'i' || ch == 'I') {
      g_override_rgb = 0xFFFFFFu;
      Serial.println("COLOR: WHITE");
    } else if (ch == 'c' || ch == 'C' || ch == '1') {
      enter_focus_led();
      Serial.println("MODE: FOCUS_LED (idx=27 steady white, auto-off 15s)");
    } else if (ch == '2') {
      g_mode = BenchMode::kWalk2ms;
      init_anchors(255);
      g_cur_idx = 0;
      g_next_tick_us = now_cmd;
      g_auto_off_us = now_cmd + kWalkTimeoutUs;
      Serial.println("MODE: 2.000 ms/LED walk 100% (56 LEDs = 112 ms cycle, auto-off 20s)");
    } else if (ch == 'w' || ch == 'W') {
      g_mode = BenchMode::kWalk2msDim;
      init_anchors(g_dim_level);
      g_cur_idx = 0;
      g_next_tick_us = now_cmd;
      g_auto_off_us = now_cmd + kWalkTimeoutUs;
      Serial.print("MODE: 2.000 ms/LED walk dim level=");
      Serial.println(g_dim_level);
    } else if (ch == 'a' || ch == 'A') {
      g_mode = BenchMode::kRowScan8ms;
      clear_buf();
      show_count(kTotalLeds);
      g_cur_idx = 0;
      g_next_tick_us = now_cmd;
      g_auto_off_us = now_cmd + kWalkTimeoutUs;
      Serial.print("MODE: 8.000 ms/row 8-color scan dim level=");
      Serial.println(g_dim_level);
    } else if (ch == 'b' || ch == 'B') {
      g_mode = BenchMode::kBlock2x2;
      clear_buf();
      show_count(kTotalLeds);
      g_cur_idx = 0;
      g_next_tick_us = now_cmd;
      g_auto_off_us = now_cmd + kWalkTimeoutUs;
      Serial.print("MODE: 4.000 ms 2x2 color block scan dim level=");
      Serial.println(g_dim_level);
    } else if (ch == 'd' || ch == 'D') {
      g_mode = BenchMode::kChromaFlip;
      clear_buf();
      show_count(kTotalLeds);
      g_cur_idx = 0;
      g_next_tick_us = now_cmd;
      g_auto_off_us = now_cmd + kWalkTimeoutUs;
      Serial.print("MODE: 4x4 constant-luma aperiodic chroma flip dim level=");
      Serial.println(g_dim_level);
    } else if (ch == 'e' || ch == 'E') {
      g_mode = BenchMode::kColorFlashDim;
      clear_buf();
      show_count(kTotalLeds);
      g_flash_on = false;
      g_flash_color_idx = 0;
      g_next_tick_us = now_cmd;
      g_auto_off_us = now_cmd + kFlashTimeoutUs;
      Serial.print("MODE: Full-matrix 40ms/160ms RGBW flash dim level=");
      Serial.println(g_dim_level);
    } else if (ch == 't' || ch == 'T') {
      g_mode = BenchMode::kSplitTopBot;
      clear_buf();
      show_count(kTotalLeds);
      g_cur_idx = 0;
      g_next_tick_us = now_cmd;
      g_auto_off_us = now_cmd + kWalkTimeoutUs;
      Serial.print("MODE: Top/Bottom staggered 40ms/80ms chroma flip dim level=");
      Serial.println(g_dim_level);
    } else if (ch == 'k' || ch == 'K') {
      g_mode = BenchMode::kCheckerCal;
      clear_buf();
      const uint32_t pal[3] = {0xFF0000u, 0x00FF00u, 0x0000FFu};
      for (size_t r = 0; r < 8; ++r) {
        for (size_t col = 0; col < 8; ++col) {
          if (((r + col) & 1u) == 0u) {
            g_pixels[r * 8 + col] = scale_rgb(pal[(r + col / 2) % 3u], g_dim_level);
          }
        }
      }
      show_count(kTotalLeds);
      delayMicroseconds(350);
      g_auto_off_us = now_cmd + kSlowTimeoutUs;
      Serial.print("MODE: Static RGB focus checkerboard dim level=");
      Serial.println(g_dim_level);
    } else if (ch == 's' || ch == 'S') {
      g_mode = BenchMode::kWalkSlow;
      init_anchors(255);
      g_cur_idx = 0;
      g_next_tick_us = now_cmd;
      g_auto_off_us = now_cmd + kSlowTimeoutUs;
      Serial.println("MODE: 100 ms/LED slow alignment walk (auto-off 30s)");
    } else if (ch == 'f' || ch == 'F') {
      g_mode = BenchMode::kFullFlash;
      clear_buf();
      show_count(kTotalLeds);
      g_flash_on = false;
      g_cur_idx = 0;
      g_next_tick_us = now_cmd + 120000;
      g_auto_off_us = now_cmd + kFlashTimeoutUs;
      Serial.println("MODE: Full-matrix dark-to-white flash 100% (230 ms ON / 257-311 ms coprime OFF, auto-off 35s)");
    } else if (ch == '?') {
      Serial.print("STATE: ");
      Serial.print(mode_name(g_mode));
      Serial.print(" DIM_LEVEL=");
      Serial.println(g_dim_level);
    }
  }

  if (g_mode == BenchMode::kOff) {
    delay(2);
    return;
  }

  const int64_t now = esp_timer_get_time();
  if (g_auto_off_us > 0 && now >= g_auto_off_us) {
    all_off();
    Serial.println("MODE: OFF (auto-off timeout)");
    return;
  }

  if (g_mode == BenchMode::kFocus || g_mode == BenchMode::kCheckerCal) {
    delay(2);
    return;
  }

  if (now < g_next_tick_us) {
    return;
  }

  if (g_mode == BenchMode::kFullFlash) {
    g_flash_on = !g_flash_on;
    int64_t dur = kFullFlashOnUs;
    if (!g_flash_on) {
      dur = kFullFlashOffDurationsUs[g_cur_idx & 7u];
      g_cur_idx = static_cast<uint8_t>((g_cur_idx + 1u) & 7u);
    }
    g_next_tick_us += dur;
    if (now - g_next_tick_us > dur) {
      g_next_tick_us = now + dur;
    }
    const uint32_t c = g_flash_on ? 0xFFFFFFu : 0x000000u;
    for (size_t i = 0; i < kTotalLeds; ++i) {
      g_pixels[i] = c;
    }
    show_count(kTotalLeds);
    return;
  }

  if (g_mode == BenchMode::kColorFlashDim) {
    g_flash_on = !g_flash_on;
    g_next_tick_us += g_flash_on ? 40000 : 160000;
    if (now - g_next_tick_us > 40000) {
      g_next_tick_us = now + (g_flash_on ? 40000 : 160000);
    }
    uint32_t c = 0u;
    if (g_flash_on) {
      c = scale_rgb(kFlashCycleColors[g_flash_color_idx], g_dim_level);
      g_flash_color_idx = static_cast<uint8_t>((g_flash_color_idx + 1) % 4);
    }
    for (size_t i = 0; i < kTotalLeds; ++i) {
      g_pixels[i] = c;
    }
    show_count(kTotalLeds);
    return;
  }

  if (g_mode == BenchMode::kRowScan8ms) {
    g_next_tick_us += kRowScanStepUs;
    if (now - g_next_tick_us > kRowScanStepUs) {
      g_next_tick_us = now + kRowScanStepUs;
    }
    clear_buf();
    const uint8_t row = static_cast<uint8_t>(g_cur_idx & 7u);
    const uint32_t base_c = (g_override_rgb != 0u) ? g_override_rgb : kRowColors[row];
    const uint32_t c = scale_rgb(base_c, g_dim_level);
    for (size_t col = 0; col < 8; ++col) {
      g_pixels[row * 8 + col] = c;
    }
    show_count(kTotalLeds);
    g_cur_idx = static_cast<uint8_t>((row + 1) & 7u);
    return;
  }

  if (g_mode == BenchMode::kBlock2x2) {
    g_next_tick_us += kBlock2x2StepUs;
    if (now - g_next_tick_us > kBlock2x2StepUs) {
      g_next_tick_us = now + kBlock2x2StepUs;
    }
    clear_buf();
    const uint8_t blk = static_cast<uint8_t>(g_cur_idx & 15u);
    const size_t r0 = static_cast<size_t>((blk / 4) * 2);
    const size_t c0 = static_cast<size_t>((blk % 4) * 2);
    const uint32_t base_c = (g_override_rgb != 0u) ? g_override_rgb : kRowColors[blk & 7u];
    const uint32_t c = scale_rgb(base_c, g_dim_level);
    g_pixels[r0 * 8 + c0] = c;
    g_pixels[r0 * 8 + c0 + 1] = c;
    g_pixels[(r0 + 1) * 8 + c0] = c;
    g_pixels[(r0 + 1) * 8 + c0 + 1] = c;
    show_count(kTotalLeds);
    g_cur_idx = static_cast<uint8_t>((blk + 1) & 15u);
    return;
  }

  if (g_mode == BenchMode::kSplitTopBot) {
    g_next_tick_us += 40000;
    if (now - g_next_tick_us > 40000) {
      g_next_tick_us = now + 40000;
    }
    clear_buf();
    const uint8_t top_step = static_cast<uint8_t>((g_cur_idx / 2u) % 6u);
    const uint8_t bot_step = static_cast<uint8_t>((((g_cur_idx + 1u) / 2u) + 3u) % 6u);
    const uint32_t c_top = scale_rgb(kFlipColors[top_step], g_dim_level);
    const uint32_t c_bot = scale_rgb(kFlipColors[bot_step], g_dim_level);
    for (size_t r = 0; r < 2; ++r) {
      for (size_t col = 0; col < 8; ++col) {
        g_pixels[r * 8 + col] = c_top;
        g_pixels[(r + 6) * 8 + col] = c_bot;
      }
    }
    show_count(kTotalLeds);
    g_cur_idx = static_cast<uint8_t>((g_cur_idx + 1u) % 12u);
    return;
  }

  if (g_mode == BenchMode::kChromaFlip) {
    const uint8_t step = static_cast<uint8_t>(g_cur_idx % 6u);
    const int64_t dur = kFlipDurationsUs[step];
    g_next_tick_us += dur;
    if (now - g_next_tick_us > dur) {
      g_next_tick_us = now + dur;
    }
    clear_buf();
    const uint32_t c = scale_rgb(kFlipColors[step], g_dim_level);
    for (size_t r = 2; r < 6; ++r) {
      for (size_t col = 2; col < 6; ++col) {
        g_pixels[r * 8 + col] = c;
      }
    }
    show_count(kTotalLeds);
    g_cur_idx = static_cast<uint8_t>((step + 1) % 6u);
    return;
  }

  const int64_t step_us = (g_mode == BenchMode::kWalkSlow) ? kSlowStepUs : kFastStepUs;
  const uint8_t level = (g_mode == BenchMode::kWalk2msDim) ? g_dim_level : 255u;
  g_next_tick_us += step_us;
  if (now - g_next_tick_us > step_us) {
    g_next_tick_us = now + step_us;
  }

  const uint8_t prev = (g_cur_idx == 0) ? (kActiveLeds - 1) : (g_cur_idx - 1);
  g_pixels[prev] = 0u;
  const uint32_t walk_c = (g_override_rgb != 0u) ? g_override_rgb : kRowColors[g_cur_idx / 8];
  g_pixels[g_cur_idx] = scale_rgb(walk_c, level);
  show_count(kActiveLeds);
  g_cur_idx = static_cast<uint8_t>((g_cur_idx + 1) % kActiveLeds);
}
