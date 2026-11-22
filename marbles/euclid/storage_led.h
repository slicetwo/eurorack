// What the LEDs say about settings storage. Pure logic, tested on a PC.
//
// For the first seconds after power-up the I button LED (which has red and
// green) shows how storage came up:
//   steady green    nothing saved yet, storage ready
//   steady yellow   saved settings loaded
//   slow yellow     the sector was full: it was cleaned and the settings kept
//   steady red      storage is off (the sector holds something that is not ours,
//                   or a flash error): the module runs, but saves nothing
//   fast red blink  this chip or build has no room for storage: saves nothing
// After that, each completed save flashes the EXT LED (green only) once.

#ifndef MARBLES_EUCLID_STORAGE_LED_H_
#define MARBLES_EUCLID_STORAGE_LED_H_

#include <stdint.h>

#include "marbles/euclid/control_surface.h"
#include "marbles/euclid/settings_store.h"

namespace marbles {
namespace euclid {

static const uint32_t kBootShowMs = 6000;
static const uint32_t kBootSlowBlinkHalfMs = 500;
static const uint32_t kBootFastBlinkHalfMs = 125;
static const uint32_t kSaveBlipMs = 400;
static const uint32_t kLedYellow = 0xffff00;
static const uint32_t kLedRed = 0xff0000;

enum BootStorage {
  BOOT_BLANK,
  BOOT_LOADED,
  BOOT_RECOVERED,
  BOOT_OFF,
  BOOT_NO_ROOM
};

inline BootStorage BootStorageOf(StoreStatus status, bool has_room) {
  if (!has_room) return BOOT_NO_ROOM;
  switch (status) {
    case STORE_BLANK: return BOOT_BLANK;
    case STORE_LOADED: return BOOT_LOADED;
    case STORE_RECOVERED: return BOOT_RECOVERED;
    default: return BOOT_OFF;
  }
}

inline bool BootShowing(uint32_t elapsed_ms) { return elapsed_ms < kBootShowMs; }

inline uint32_t BootLed(BootStorage s, uint32_t elapsed_ms) {
  switch (s) {
    case BOOT_BLANK: return kLedGreen;
    case BOOT_LOADED: return kLedYellow;
    case BOOT_RECOVERED:
      return ((elapsed_ms / kBootSlowBlinkHalfMs) & 1) ? kLedOff : kLedYellow;
    case BOOT_OFF: return kLedRed;
    default:
      return ((elapsed_ms / kBootFastBlinkHalfMs) & 1) ? kLedOff : kLedRed;
  }
}

// `since_ms`: time since the last completed save.
inline bool SaveBlipShowing(uint32_t since_ms) { return since_ms < kSaveBlipMs; }

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_STORAGE_LED_H_
