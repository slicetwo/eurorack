// When to save. Watches the current settings; once they have been quiet for
// kSaveDelayMs and differ from what is saved, it writes one record, one flash
// word per Update() call. Pure logic, tested on a PC.

#ifndef MARBLES_EUCLID_SETTINGS_SAVER_H_
#define MARBLES_EUCLID_SETTINGS_SAVER_H_

#include <stdint.h>

#include "marbles/euclid/settings_record.h"
#include "marbles/euclid/settings_store.h"

namespace marbles {
namespace euclid {

static const uint32_t kSaveDelayMs = 3000;

template <typename Store>
class SettingsSaver {
 public:
  SettingsSaver() : store_(0), writing_(false), gave_up_(false),
                    changed_ms_(0) {
    last_saved_ = DefaultSettings();
    pending_ = last_saved_;
    in_flight_ = last_saved_;
  }

  // `saved` is what the module starts with (what was loaded, or the defaults).
  void Init(Store* store, const SavedSettings& saved) {
    store_ = store;
    last_saved_ = saved;
    pending_ = saved;
    writing_ = false;
    gave_up_ = false;
    changed_ms_ = 0;
  }

  // Call regularly (once per audio block is fine). Returns true on the one call
  // in which a save has just completed successfully.
  bool Update(uint32_t now_ms, const SavedSettings& current) {
    if (store_ == 0 || !store_->usable()) {
      writing_ = false;
      return false;
    }
    if (writing_) {
      if (!store_->Step()) return false;       // more words to go
      writing_ = false;
      if (store_->failed()) return false;      // storage is now off
      last_saved_ = in_flight_;
      // Remember any change made while the write was under way.
      if (!SettingsEqual(current, pending_)) {
        pending_ = current;
        changed_ms_ = now_ms;
      }
      return true;
    }
    if (!SettingsEqual(current, pending_)) {
      pending_ = current;
      changed_ms_ = now_ms;
    }
    if (gave_up_) return false;  // the sector is full; wait for a power-up
    if (SettingsEqual(pending_, last_saved_)) return false;
    if (now_ms - changed_ms_ < kSaveDelayMs) return false;
    if (!store_->Begin(pending_)) {
      if (store_->full()) gave_up_ = true;
      return false;
    }
    in_flight_ = pending_;
    writing_ = true;
    return false;
  }

  bool writing() const { return writing_; }
  bool gave_up() const { return gave_up_; }

 private:
  Store* store_;
  SavedSettings last_saved_;
  SavedSettings pending_;
  SavedSettings in_flight_;
  bool writing_;
  bool gave_up_;
  uint32_t changed_ms_;
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_SETTINGS_SAVER_H_
