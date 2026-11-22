// Which test build the firmware is compiled as. Change this one file to pick
// a stage. With none of these defined, the module runs the original Marbles
// firmware (and the original code is still all there).
//
//   EUCLID_STAGE5: knobs, hold-and-turn pages, pickup and LED feedback on top
//                  of the stage 4 clock system. Fixed shuffle, no storage yet.

#ifndef MARBLES_EUCLID_STAGE_CONFIG_H_
#define MARBLES_EUCLID_STAGE_CONFIG_H_

#define EUCLID_STAGE5 1

// Sector clean-up test build only: make the settings sector count as full after
// this many saves, so the erase can be watched. Leave this line commented out
// for normal use.
// #define EUCLID_STORE_TEST_SLOTS 8

#endif  // MARBLES_EUCLID_STAGE_CONFIG_H_
