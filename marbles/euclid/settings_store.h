// The settings store: records in one 128 KB flash sector, newest valid record
// wins. Pure logic over a small flash interface, so it is tested on a PC with a
// simulated flash that follows the real rules (a word can only be programmed
// once between erases) and can lose power at any point.
//
// The flash interface (`Flash`) needs:
//   uint32_t Read(uint32_t word) const;           word index within the sector
//   bool Program(uint32_t word, uint32_t value);  false if the chip reports an error
//   bool EraseAll();                              false if the chip reports an error
//
// Rules this class keeps:
//   * It erases only inside Init(), which runs once at power-up before the audio
//     starts. Never while playing.
//   * It programs one word per Step() call, so a save is spread over many audio
//     blocks and each stall is as short as one word.
//   * It only programs words that read as blank (a slot that is not blank
//     switches storage off), and every record is read back after it is written.
//   * It never erases a sector that does not look like its own: if any used slot
//     does not start with the record marker (or the start of one), storage is
//     switched off and nothing is written or erased.
//   * Any failure switches storage off for the rest of the session. The module
//     keeps working, it just stops saving.

#ifndef MARBLES_EUCLID_SETTINGS_STORE_H_
#define MARBLES_EUCLID_SETTINGS_STORE_H_

#include <stdint.h>

#include "marbles/euclid/settings_record.h"
#include "marbles/euclid/stage_config.h"  // the clean-up test switch lives there

namespace marbles {
namespace euclid {

const uint32_t kStoreWords = 32768;                    // a 128 KB sector
// EUCLID_STORE_TEST_SLOTS (stage_config.h) is only for the sector clean-up test
// build: it makes the sector count as full after that many records, so the
// erase can be watched on the module. Normally it is not defined.
#ifdef EUCLID_STORE_TEST_SLOTS
const uint32_t kStoreSlots = EUCLID_STORE_TEST_SLOTS;
static_assert(EUCLID_STORE_TEST_SLOTS >= 2 &&
              EUCLID_STORE_TEST_SLOTS <= kStoreWords / kRecordWords,
              "test slot count out of range");
#else
const uint32_t kStoreSlots = kStoreWords / kRecordWords;  // 2340 records
#endif

enum StoreStatus {
  STORE_BLANK,      // nothing saved yet; defaults in use
  STORE_LOADED,     // saved settings loaded
  STORE_RECOVERED,  // the sector was full and was erased; saved settings kept
  STORE_DISABLED    // not usable: nothing will be saved
};

template <typename Flash>
class SettingsStore {
 public:
  SettingsStore() { Reset(); }

  // Storage is not available at all (wrong chip, code too large, ...). Touches
  // no flash.
  void InitDisabled() {
    Reset();
    status_ = STORE_DISABLED;
  }

  // Scan the sector, load the newest valid record. If the sector is full and is
  // ours, erase it and keep the newest record (slow: a second or two).
  void Init(Flash* flash) {
    Reset();
    flash_ = flash;

    int32_t last_used = -1;
    for (uint32_t slot = 0; slot < kStoreSlots; ++slot) {
      uint32_t words[kRecordWords];
      ReadSlot(slot, words);
      if (IsBlank(words)) continue;
      last_used = static_cast<int32_t>(slot);
      // A used slot must start with our marker, or with part of it (a power
      // failure while the marker itself was being programmed). Anything else
      // is not ours: leave the whole sector alone.
      // (Our writes program the marker first, so a used slot never has a blank
      // marker word.)
      if (words[0] == 0xFFFFFFFF || (words[0] & kRecordMagic) != kRecordMagic) {
        settings_ = DefaultSettings();  // do not use anything from this sector
        have_saved_ = false;
        status_ = STORE_DISABLED;
        return;
      }
      SavedSettings s;
      if (ParseRecord(words, &s)) {
        settings_ = s;
        have_saved_ = true;
      }
    }
    next_slot_ = static_cast<uint32_t>(last_used + 1);
    status_ = have_saved_ ? STORE_LOADED : STORE_BLANK;

    if (next_slot_ >= kStoreSlots) Recover();
  }

  StoreStatus status() const { return status_; }
  // True while records can still be written.
  bool usable() const { return status_ != STORE_DISABLED && !failed_; }
  bool failed() const { return failed_; }
  bool busy() const { return busy_; }
  bool full() const { return next_slot_ >= kStoreSlots; }
  bool have_saved() const { return have_saved_; }
  const SavedSettings& settings() const { return settings_; }
  uint32_t next_slot() const { return next_slot_; }

  // Start writing a record. False if storage is off, a write is already under
  // way, or the sector is full (saving then waits for the next power-up).
  bool Begin(const SavedSettings& s) {
    if (!usable() || busy_ || !SettingsValid(s)) return false;
    if (next_slot_ >= kStoreSlots) return false;
    // The slot must be blank. If it is not, the sector is not behaving as it
    // should: stop writing for this session.
    uint32_t existing[kRecordWords];
    ReadSlot(next_slot_, existing);
    if (!IsBlank(existing)) {
      failed_ = true;
      return false;
    }
    writing_ = s;
    BuildRecord(s, record_);
    step_ = 0;
    busy_ = true;
    return true;
  }

  // Program the next word of the record under way. Returns true when the record
  // is finished (check failed() to see whether it worked), false while words
  // remain.
  bool Step() {
    if (!busy_) return true;
    const uint32_t index = kRecordProgramOrder[step_];
    if (!flash_->Program(next_slot_ * kRecordWords + index, record_[index])) {
      Finish(false);
      return true;
    }
    ++step_;
    if (step_ < kRecordWords) return false;
    // Read it back.
    uint32_t words[kRecordWords];
    ReadSlot(next_slot_, words);
    bool same = true;
    for (uint32_t i = 0; i < kRecordWords; ++i) {
      if (words[i] != record_[i]) same = false;
    }
    Finish(same);
    return true;
  }

 private:
  void Reset() {
    flash_ = 0;
    settings_ = DefaultSettings();
    writing_ = DefaultSettings();
    have_saved_ = false;
    failed_ = false;
    busy_ = false;
    status_ = STORE_BLANK;
    next_slot_ = 0;
    step_ = 0;
    for (uint32_t i = 0; i < kRecordWords; ++i) record_[i] = 0;
  }

  void ReadSlot(uint32_t slot, uint32_t* words) const {
    for (uint32_t i = 0; i < kRecordWords; ++i) {
      words[i] = flash_->Read(slot * kRecordWords + i);
    }
  }

  static bool IsBlank(const uint32_t* words) {
    for (uint32_t i = 0; i < kRecordWords; ++i) {
      if (words[i] != 0xFFFFFFFF) return false;
    }
    return true;
  }

  void Finish(bool ok) {
    // The slot is used up either way.
    ++next_slot_;
    busy_ = false;
    if (ok) {
      settings_ = writing_;
      have_saved_ = true;
    } else {
      failed_ = true;
    }
  }

  // The sector is full: erase it and put the newest record back at the start.
  void Recover() {
    const SavedSettings keep = settings_;
    const bool had_saved = have_saved_;
    if (!flash_->EraseAll()) {
      status_ = STORE_DISABLED;
      return;
    }
    for (uint32_t i = 0; i < kStoreWords; ++i) {
      if (flash_->Read(i) != 0xFFFFFFFF) {
        status_ = STORE_DISABLED;  // the erase did not work
        return;
      }
    }
    next_slot_ = 0;
    status_ = STORE_RECOVERED;
    settings_ = DefaultSettings();
    have_saved_ = false;
    if (had_saved) {
      if (Begin(keep)) {
        while (!Step()) {
        }
      }
      if (failed_) status_ = STORE_DISABLED;
    }
  }

  Flash* flash_;
  SavedSettings settings_;   // newest saved (or the defaults)
  SavedSettings writing_;    // the record being written
  bool have_saved_;
  bool failed_;
  bool busy_;
  StoreStatus status_;
  uint32_t next_slot_;
  uint32_t step_;
  uint32_t record_[kRecordWords];
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_SETTINGS_STORE_H_
