// Stage 9a: a read-only look at the flash sector set aside for saved settings.
//
// It only reads. It reports on the EXT LED for the first few seconds after
// power-up:
//   steady green   the chip has the flash we need and the sector is empty
//   steady red     the sector already contains something (nothing is written
//                  or erased; we need to find out what before using it)
//   fast red blink the chip reports less flash than expected, so the sector
//                  was not read at all
//
// The scan itself is pure logic over a block of words, so it is tested on a PC.

#ifndef MARBLES_EUCLID_FLASH_PROBE_H_
#define MARBLES_EUCLID_FLASH_PROBE_H_

#include <stdint.h>

#include "marbles/euclid/control_surface.h"

namespace marbles {
namespace euclid {

// Where the settings sector would be: the last 128 KB sector of a 1 MB chip.
static const uint32_t kStorageSectorStart = 0x080E0000;
static const uint32_t kStorageSectorBytes = 0x20000;
static const uint32_t kStorageSectorWords = kStorageSectorBytes / 4;
// Flash that must exist for that sector to exist (in KB).
static const uint32_t kStorageNeededFlashKb = 1024;
// The chip's own record of its flash size, in KB (16 bits at this address).
static const uint32_t kFlashSizeRegister = 0x1FFF7A22;

static const uint32_t kBlankWord = 0xFFFFFFFF;  // what erased flash reads as
static const uint32_t kProbeShowMs = 8000;
static const uint32_t kProbeBlinkHalfMs = 125;

enum ProbeState {
  PROBE_EMPTY,
  PROBE_NOT_EMPTY,
  PROBE_TOO_SMALL
};

struct ProbeResult {
  ProbeState state;
  uint32_t non_blank_words;  // how many words are not blank
  uint32_t first_non_blank;  // index of the first one (only if not empty)
};

// `words` is the sector, `count` its length in words. If the chip reports less
// flash than `needed_kb`, `words` is not touched at all.
inline ProbeResult ProbeSector(
    const volatile uint32_t* words, uint32_t count,
    uint32_t flash_kb, uint32_t needed_kb) {
  ProbeResult r;
  r.non_blank_words = 0;
  r.first_non_blank = 0;
  if (flash_kb < needed_kb) {
    r.state = PROBE_TOO_SMALL;
    return r;
  }
  for (uint32_t i = 0; i < count; ++i) {
    if (words[i] != kBlankWord) {
      if (r.non_blank_words == 0) r.first_non_blank = i;
      ++r.non_blank_words;
    }
  }
  r.state = r.non_blank_words == 0 ? PROBE_EMPTY : PROBE_NOT_EMPTY;
  return r;
}

// True while the probe result is on display.
inline bool ProbeShowing(uint32_t elapsed_ms) {
  return elapsed_ms < kProbeShowMs;
}

// The EXT LED colour for the result (only meaningful while ProbeShowing()).
inline uint32_t ProbeLed(ProbeState state, uint32_t elapsed_ms) {
  switch (state) {
    case PROBE_EMPTY: return kLedGreen;
    case PROBE_NOT_EMPTY: return 0xff0000;
    default: return ((elapsed_ms / kProbeBlinkHalfMs) & 1) ? 0xff0000 : kLedOff;
  }
}

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_FLASH_PROBE_H_
