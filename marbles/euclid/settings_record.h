// Saved settings and their record format in flash. Pure logic, no hardware.
//
// What is saved (44 bytes): for each of the six channels, the stored value of
// every page (hits, steps, rotation, gate length, random length, probability,
// fill CV depth), then the X clock mode and the X clock ratio. Nothing live is
// saved: tempo, the T ratio and the shuffle follow their knobs, and the fill CV
// itself is a live signal.
//
// A record is 14 words (56 bytes):
//   word 0       magic
//   word 1       version << 16 | payload bytes
//   word 2       CRC-32 of word 1 and the payload
//   words 3..13  the payload (44 bytes)
// The words are programmed in the order 0, 1, 3 to 13, and word 2 (the
// checksum) LAST, so a record cut short by a power failure never looks valid.

#ifndef MARBLES_EUCLID_SETTINGS_RECORD_H_
#define MARBLES_EUCLID_SETTINGS_RECORD_H_

#include <stdint.h>

#include "marbles/euclid/euclid_pattern.h"
#include "marbles/euclid/gate_engine.h"
#include "marbles/euclid/ratio_clock.h"

namespace marbles {
namespace euclid {

// Same order as the control surface's pages.
const int kSavedPages = 7;

struct SavedSettings {
  uint8_t value[kNumChannels][kSavedPages];
  uint8_t x_mode;
  uint8_t x_ratio;
};

const uint32_t kRecordMagic = 0x31435545;  // "EUC1"
const uint32_t kRecordVersion = 1;
const uint32_t kRecordWords = 14;
const uint32_t kPayloadBytes = sizeof(SavedSettings);
const uint32_t kPayloadWords = 11;
static_assert(sizeof(SavedSettings) == 44, "the record layout assumes 44 bytes");
static_assert(sizeof(SavedSettings) == kPayloadWords * 4, "payload words");
static_assert(kPayloadWords + 3 == kRecordWords, "record words");
static_assert(kSavedPages == 7, "pages saved");

// The order the words of a record are programmed in (the checksum, word 2, last).
const uint32_t kRecordProgramOrder[kRecordWords] = {0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 2};

// Page indices (the same numbers as ControlSurface's Page enum).
enum SavedPage {
  SAVED_HITS = 0,
  SAVED_STEPS,
  SAVED_ROTATION,
  SAVED_GATE,
  SAVED_RANDOM,
  SAVED_PROBABILITY,
  SAVED_FILL
};

// The stock values every channel starts with and returns to on a reset.
const int kStockSteps = 16;
const int kStockGate = 1;  // percent: the shortest gate, so a trigger

inline SavedSettings DefaultSettings() {
  SavedSettings s;
  for (int c = 0; c < kNumChannels; ++c) {
    s.value[c][SAVED_HITS] = 0;
    s.value[c][SAVED_STEPS] = kStockSteps;
    s.value[c][SAVED_ROTATION] = 0;
    s.value[c][SAVED_GATE] = kStockGate;
    s.value[c][SAVED_RANDOM] = 0;
    s.value[c][SAVED_PROBABILITY] = 100;
    s.value[c][SAVED_FILL] = 100;
  }
  s.x_mode = 0;
  s.x_ratio = static_cast<uint8_t>(kUnityRatio);
  return s;
}

inline bool SettingsEqual(const SavedSettings& a, const SavedSettings& b) {
  const uint8_t* x = reinterpret_cast<const uint8_t*>(&a);
  const uint8_t* y = reinterpret_cast<const uint8_t*>(&b);
  for (uint32_t i = 0; i < sizeof(SavedSettings); ++i) {
    if (x[i] != y[i]) return false;
  }
  return true;
}

// Every value must be one the firmware can really hold. A record with anything
// else is rejected whole.
inline bool SettingsValid(const SavedSettings& s) {
  for (int c = 0; c < kNumChannels; ++c) {
    const uint8_t* v = s.value[c];
    if (v[SAVED_HITS] > kBuilderMaxSteps) return false;
    if (v[SAVED_STEPS] < kMinSteps || v[SAVED_STEPS] > kBuilderMaxSteps) return false;
    if (v[SAVED_ROTATION] > kBuilderMaxSteps - 1) return false;
    if (v[SAVED_GATE] < 1 || v[SAVED_GATE] > 99) return false;
    if (v[SAVED_RANDOM] > 100) return false;
    if (v[SAVED_PROBABILITY] > 100) return false;
    if (v[SAVED_FILL] > 100) return false;
  }
  if (s.x_mode > 2) return false;
  if (s.x_ratio >= kNumRatios) return false;
  return true;
}

// CRC-32 (the common one), over `count` 32-bit words, least significant byte
// first.
inline uint32_t RecordCrc(const uint32_t* words, uint32_t count) {
  uint32_t crc = 0xFFFFFFFF;
  for (uint32_t i = 0; i < count; ++i) {
    for (int b = 0; b < 4; ++b) {
      crc ^= (words[i] >> (8 * b)) & 0xff;
      for (int k = 0; k < 8; ++k) {
        crc = (crc >> 1) ^ (0xEDB88320 & (0 - (crc & 1)));
      }
    }
  }
  return ~crc;
}

// The checksum of a record's 14 words: word 1 and the payload (words 3 to 13),
// not the marker and not the checksum word itself.
inline uint32_t RecordChecksum(const uint32_t* words) {
  uint32_t covered[1 + kPayloadWords];
  covered[0] = words[1];
  for (uint32_t i = 0; i < kPayloadWords; ++i) covered[1 + i] = words[3 + i];
  return RecordCrc(covered, 1 + kPayloadWords);
}

inline void BuildRecord(const SavedSettings& s, uint32_t* words) {
  for (uint32_t i = 0; i < kRecordWords; ++i) words[i] = 0;
  const uint8_t* src = reinterpret_cast<const uint8_t*>(&s);
  for (uint32_t i = 0; i < kPayloadBytes; ++i) {
    words[3 + i / 4] |= static_cast<uint32_t>(src[i]) << (8 * (i % 4));
  }
  words[0] = kRecordMagic;
  words[1] = (kRecordVersion << 16) | kPayloadBytes;
  words[2] = RecordChecksum(words);
}

// True (and `out` filled) only for a complete, intact record of this version.
inline bool ParseRecord(const uint32_t* words, SavedSettings* out) {
  if (words[0] != kRecordMagic) return false;
  if (words[1] != ((kRecordVersion << 16) | kPayloadBytes)) return false;
  if (words[2] != RecordChecksum(words)) return false;
  SavedSettings s;
  uint8_t* dst = reinterpret_cast<uint8_t*>(&s);
  for (uint32_t i = 0; i < kPayloadBytes; ++i) {
    dst[i] = static_cast<uint8_t>(words[3 + i / 4] >> (8 * (i % 4)));
  }
  if (!SettingsValid(s)) return false;
  *out = s;
  return true;
}

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_SETTINGS_RECORD_H_
