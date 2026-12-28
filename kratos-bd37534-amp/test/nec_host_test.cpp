// =============================================================================
//  kratos_bd37534_amp - host unit test for the NEC decoder
// -----------------------------------------------------------------------------
//  The decoder of src/nec_decoder.cpp is pure logic (no Arduino headers), so
//  it can be verified on a PC without the amplifier:
//
//      g++ -std=c++11 -Wall -Wextra -Werror -I src
//          test/nec_host_test.cpp src/nec_decoder.cpp -o nec_test
//      ./nec_test
//
//  The waveforms below are the ones a TSOP1738 delivers for NEC frames,
//  expressed in microseconds; the decoder is fed with 50 us ticks, exactly
//  like ir_receiver.cpp does at run time.
// =============================================================================
#include <cstdio>
#include <cstdlib>

#include "nec_decoder.h"

namespace {

int failures = 0;

uint8_t ticks(long micros) {
  long t = (micros + 25) / 50;
  if (t < 0) t = 0;
  if (t > 255) t = 255;
  return (uint8_t)t;
}

// Adds +/- jitterPercent to a nominal pulse length, like a real receiver.
long jittered(long value, int jitterPercent) {
  if (jitterPercent == 0) return value;
  const long delta = (value * jitterPercent) / 100;
  return value + ((rand() % 2) ? delta : -delta);
}

// One complete NEC data frame, least significant bit first.
void feedFrame(NecDecoder &decoder, uint32_t code, int jitterPercent = 0) {
  decoder.onPulse(true, ticks(jittered(9000, jitterPercent)));   // leader mark
  decoder.onPulse(false, ticks(jittered(4500, jitterPercent)));  // leader space
  for (uint8_t bit = 0; bit < 32; ++bit) {
    decoder.onPulse(true, ticks(jittered(560, jitterPercent)));
    const long space = ((code >> bit) & 1u) ? 1690 : 560;
    decoder.onPulse(false, ticks(jittered(space, jitterPercent)));
  }
  decoder.onPulse(true, ticks(jittered(560, jitterPercent)));    // closing mark
}

// NEC repeat frame: 9 ms mark, 2.25 ms space, 560 us mark.
void feedRepeat(NecDecoder &decoder) {
  decoder.onPulse(true, ticks(9000));
  decoder.onPulse(false, ticks(2250));
  decoder.onPulse(true, ticks(560));
}

void expect(bool condition, const char *what) {
  if (!condition) {
    std::printf("  FAILED: %s\n", what);
    ++failures;
  }
}

void expectFrame(NecDecoder &decoder, uint32_t expected, const char *what) {
  uint32_t code = 0;
  if (!decoder.takeFrame(code)) {
    std::printf("  FAILED: %s (no frame)\n", what);
    ++failures;
    return;
  }
  if (code != expected) {
    std::printf("  FAILED: %s (got 0x%08lX, expected 0x%08lX)\n", what,
                (unsigned long)code, (unsigned long)expected);
    ++failures;
  } else {
    std::printf("  ok: %s -> 0x%08lX\n", what, (unsigned long)code);
  }
}

}  // namespace

int main() {
  // The eleven codes of the original remote control (config.h, IR_1..IR_11).
  const uint32_t remote[] = {0xFF02FD, 0xFFC23D, 0xFF906F, 0xFFA857, 0xFF22DD,
                             0xFFE01F, 0xFFA25D, 0xFFE21D, 0xFFB04F, 0xFFFFFFFF,
                             0xFF629D};

  std::printf("NEC decoder host test\n");

  NecDecoder decoder;
  for (uint8_t i = 0; i < 9; ++i) {
    decoder.reset();
    feedFrame(decoder, remote[i]);
    char label[32];
    std::snprintf(label, sizeof(label), "IR_%u", (unsigned)(i + 1));
    expectFrame(decoder, remote[i], label);
  }

  // IR_10 is the repeat frame, IR_11 another normal code.
  decoder.reset();
  feedRepeat(decoder);
  expectFrame(decoder, NecDecoder::REPEAT_CODE, "IR_10 repeat frame");
  decoder.reset();
  feedFrame(decoder, 0xFF629D);
  expectFrame(decoder, 0xFF629D, "IR_11");

  // Bit order: a value with a single high bit at both ends.
  decoder.reset();
  feedFrame(decoder, 0x80000001u);
  expectFrame(decoder, 0x80000001u, "LSB first, bit 31 high");

  // +/-15 % timing jitter, as the receiver and the ISR produce it.
  srand(12345);
  for (uint8_t i = 0; i < 200; ++i) {
    decoder.reset();
    feedFrame(decoder, 0xFF02FD, 15);
    uint32_t code = 0;
    if (!decoder.takeFrame(code) || code != 0xFF02FD) {
      expect(false, "jittered frame");
      break;
    }
  }
  std::printf("  ok: 200 frames with +/-15 %% jitter\n");

  // Noise must never produce a frame.
  decoder.reset();
  for (uint8_t i = 0; i < 64; ++i) {
    decoder.onPulse((i % 3) == 0, (uint8_t)(3 + (i % 9)));
  }
  uint32_t dummy = 0;
  expect(!decoder.takeFrame(dummy), "noise produces no frame");

  // A truncated frame must not block the next complete one.
  decoder.reset();
  decoder.onPulse(true, ticks(9000));
  decoder.onPulse(false, ticks(4500));
  decoder.onPulse(true, ticks(560));
  decoder.onPulse(false, ticks(560));
  feedFrame(decoder, 0xFF906F);
  expectFrame(decoder, 0xFF906F, "recovery after a truncated frame");

  // Two frames in a row: the second one is decoded as well.
  decoder.reset();
  feedFrame(decoder, 0xFF22DD);
  uint32_t first = 0;
  expect(decoder.takeFrame(first) && first == 0xFF22DD, "first of two frames");
  feedFrame(decoder, 0xFFE01F);
  expectFrame(decoder, 0xFFE01F, "second of two frames");

  if (failures == 0) {
    std::printf("ALL TESTS PASSED\n");
    return EXIT_SUCCESS;
  }
  std::printf("%d TEST(S) FAILED\n", failures);
  return EXIT_FAILURE;
}
