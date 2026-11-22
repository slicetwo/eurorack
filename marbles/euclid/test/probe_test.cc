// PC tests for stage 9a: the read-only flash sector probe.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

#include "marbles/euclid/flash_probe.h"

using namespace marbles::euclid;

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond, ...)                              \
  do {                                                \
    ++g_checks;                                       \
    if (!(cond)) {                                    \
      ++g_failures;                                   \
      if (g_failures <= 40) {                         \
        printf("FAIL %s:%d: ", __FILE__, __LINE__);   \
        printf(__VA_ARGS__);                          \
        printf("\n");                                 \
      }                                               \
    }                                                 \
  } while (0)

struct TRng {
  uint32_t s;
  explicit TRng(uint32_t seed) : s(seed ? seed : 1) {}
  uint32_t Next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
};

static void TestConstants() {
  // The sector is the last 128 KB of a 1 MB chip.
  CHECK(kStorageSectorStart + kStorageSectorBytes == 0x08100000u, "sector ends at the end of 1 MB flash");
  CHECK(kStorageSectorStart == 0x08000000u + 1024u * 1024u - 128u * 1024u, "sector start");
  CHECK(kStorageSectorWords * 4 == kStorageSectorBytes, "word count");
  CHECK(kStorageNeededFlashKb == 1024, "needs 1 MB");
  // The firmware's own linker script ends its flash region at 0x08100000, so
  // the sector sits inside it: the firmware must stay far below this address.
  CHECK(kStorageSectorStart > 0x08008000u + 512u * 1024u, "far above the firmware start");
}

static void TestEmpty() {
  std::vector<uint32_t> sector(kStorageSectorWords, kBlankWord);
  const ProbeResult r = ProbeSector(sector.data(), kStorageSectorWords, 1024, kStorageNeededFlashKb);
  CHECK(r.state == PROBE_EMPTY && r.non_blank_words == 0, "blank sector is empty");
  // Larger chips are fine too.
  const ProbeResult big = ProbeSector(sector.data(), kStorageSectorWords, 2048, kStorageNeededFlashKb);
  CHECK(big.state == PROBE_EMPTY, "2 MB chip is fine");
}

static void TestOneWordAnywhere() {
  const uint32_t positions[] = {0, 1, 2, 13, 14, 15, 16, 1000, 16383, 16384, 32766, 32767};
  const uint32_t values[] = {0, 1, 0x7FFFFFFF, 0xFFFFFFFE, 0xEFFFFFFF, 0xFFFFFFF7};
  for (size_t p = 0; p < sizeof(positions) / sizeof(positions[0]); ++p) {
    for (size_t v = 0; v < sizeof(values) / sizeof(values[0]); ++v) {
      std::vector<uint32_t> sector(kStorageSectorWords, kBlankWord);
      sector[positions[p]] = values[v];
      const ProbeResult r = ProbeSector(sector.data(), kStorageSectorWords, 1024, kStorageNeededFlashKb);
      CHECK(r.state == PROBE_NOT_EMPTY, "word %u = %08x must be seen", positions[p], values[v]);
      CHECK(r.non_blank_words == 1 && r.first_non_blank == positions[p], "count and position");
    }
  }
}

static void TestFuzz() {
  TRng rng(99);
  for (int n = 0; n < 2000; ++n) {
    std::vector<uint32_t> sector(kStorageSectorWords, kBlankWord);
    uint32_t expect = 0, first = 0;
    const int writes = rng.Next() % 6;
    for (int w = 0; w < writes; ++w) {
      const uint32_t i = rng.Next() % kStorageSectorWords;
      const uint32_t v = rng.Next();
      if (sector[i] == kBlankWord && v != kBlankWord) ++expect;
      if (sector[i] != kBlankWord && v == kBlankWord) --expect;
      sector[i] = v;
    }
    expect = 0;
    bool seen = false;
    for (uint32_t i = 0; i < kStorageSectorWords; ++i)
      if (sector[i] != kBlankWord) { if (!seen) { first = i; seen = true; } ++expect; }
    const ProbeResult r = ProbeSector(sector.data(), kStorageSectorWords, 1024, kStorageNeededFlashKb);
    CHECK((r.state == PROBE_NOT_EMPTY) == seen, "state matches contents");
    CHECK(r.non_blank_words == expect, "count %u wanted %u", r.non_blank_words, expect);
    if (seen) CHECK(r.first_non_blank == first, "first index");
  }
}

static void TestSmallChipNeverReads() {
  // With too little flash the sector must not be touched: a null pointer would
  // crash if it were.
  const ProbeResult r = ProbeSector(0, kStorageSectorWords, 512, kStorageNeededFlashKb);
  CHECK(r.state == PROBE_TOO_SMALL, "512 KB chip is too small");
  const ProbeResult r2 = ProbeSector(0, kStorageSectorWords, 1023, kStorageNeededFlashKb);
  CHECK(r2.state == PROBE_TOO_SMALL, "1023 KB is too small");
  const ProbeResult r3 = ProbeSector(0, kStorageSectorWords, 0, kStorageNeededFlashKb);
  CHECK(r3.state == PROBE_TOO_SMALL, "0 KB (bad read) is too small");
  std::vector<uint32_t> sector(kStorageSectorWords, kBlankWord);
  const ProbeResult exact = ProbeSector(sector.data(), kStorageSectorWords, 1024, kStorageNeededFlashKb);
  CHECK(exact.state == PROBE_EMPTY, "exactly 1024 KB is enough");
}

static void TestLed() {
  CHECK(ProbeShowing(0) && ProbeShowing(kProbeShowMs - 1), "shown at first");
  CHECK(!ProbeShowing(kProbeShowMs) && !ProbeShowing(kProbeShowMs + 5000), "then stops");
  for (uint32_t t = 0; t < kProbeShowMs; t += 7) {
    CHECK(ProbeLed(PROBE_EMPTY, t) == kLedGreen, "empty is steady green");
    CHECK(ProbeLed(PROBE_NOT_EMPTY, t) == 0xff0000, "not empty is steady red");
  }
  int on = 0, off = 0;
  for (uint32_t t = 0; t < 1000; ++t) {
    const uint32_t c = ProbeLed(PROBE_TOO_SMALL, t);
    CHECK(c == 0xff0000 || c == kLedOff, "blink uses red or off");
    if (c) ++on; else ++off;
  }
  CHECK(on == 500 && off == 500, "blink is half on, half off (%d, %d)", on, off);
  CHECK(ProbeLed(PROBE_TOO_SMALL, 0) == kLedOff && ProbeLed(PROBE_TOO_SMALL, kProbeBlinkHalfMs - 1) == kLedOff,
        "blink starts off");
  CHECK(ProbeLed(PROBE_TOO_SMALL, kProbeBlinkHalfMs) == 0xff0000, "then red");
  // The colours are all distinguishable from each other.
  CHECK(ProbeLed(PROBE_EMPTY, 0) != ProbeLed(PROBE_NOT_EMPTY, 0), "green vs red");
  // The elapsed time works with wrap-around subtraction.
  const uint32_t start = 0xFFFFFF00u;
  const uint32_t now = start + 300;  // wraps past zero
  CHECK(ProbeShowing(now - start), "elapsed time survives the counter wrapping");
}

int main() {
  TestConstants();
  TestEmpty();
  TestOneWordAnywhere();
  TestFuzz();
  TestSmallChipNeverReads();
  TestLed();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) printf("ALL PROBE TESTS PASSED\n");
  return g_failures == 0 ? 0 : 1;
}
