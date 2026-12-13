// PC tests for stage 9b: saved settings (record format, flash store, saver),
// against a simulated flash that follows the real rules and can lose power at
// any point.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

#include "marbles/euclid/control_surface.h"
#include "marbles/euclid/length_control.h"
#include "marbles/euclid/settings_record.h"
#include "marbles/euclid/settings_saver.h"
#include "marbles/euclid/mode_button.h"
#include "marbles/euclid/storage_led.h"
#include "marbles/euclid/settings_store.h"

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
  int Range(int lo, int hi) { return lo + static_cast<int>(Next() % (hi - lo + 1)); }
};

// ---- A flash that follows the real rules -----------------------------------

struct SimFlash {
  std::vector<uint32_t> w;
  long programs, erases;
  long violations;          // programs of a word that was not blank
  long budget;              // programs left before power is lost (-1: no limit)
  bool garbage_on_loss;     // the word being programmed when power is lost is half done
  bool dead;                // power was lost
  bool fail_erase;          // the erase reports an error
  long erase_words;         // how many words an erase really clears (-1: all)
  bool lie_erase;           // a partial erase still reports success
  bool drop_bit;            // programs report success but one bit stays set
  long fail_program_at;     // the n-th program reports an error (-1: never)
  TRng rng;
  std::vector<uint32_t> log;  // word indices programmed, in order

  SimFlash() : w(kStoreWords, 0xFFFFFFFF), programs(0), erases(0), violations(0),
               budget(-1), garbage_on_loss(false), dead(false), fail_erase(false),
               erase_words(-1), lie_erase(false), drop_bit(false), fail_program_at(-1), rng(5) {}

  uint32_t Read(uint32_t i) const { return w[i]; }

  bool Program(uint32_t i, uint32_t v) {
    if (dead) return false;
    if (budget == 0) {
      dead = true;
      if (garbage_on_loss) w[i] &= (v | rng.Next());  // some bits cleared, some not
      return false;
    }
    if (budget > 0) --budget;
    ++programs;
    if (fail_program_at >= 0 && programs == fail_program_at) return false;
    if (w[i] != 0xFFFFFFFF) ++violations;
    log.push_back(i);
    uint32_t value = v;
    if (drop_bit) value |= 0x00000100;  // a bit that did not take
    w[i] &= value;
    return true;
  }

  bool EraseAll() {
    ++erases;
    if (fail_erase) return false;
    const uint32_t n = erase_words < 0 ? kStoreWords : static_cast<uint32_t>(erase_words);
    for (uint32_t i = 0; i < n; ++i) w[i] = 0xFFFFFFFF;
    return erase_words < 0 || lie_erase;
  }

  // A fresh power-up: power is back, counters kept.
  void PowerUp() { dead = false; budget = -1; }
};

typedef SettingsStore<SimFlash> Store;
typedef SettingsSaver<Store> Saver;

static SavedSettings RandomSettings(TRng* rng) {
  SavedSettings s;
  for (int c = 0; c < kNumChannels; ++c) {
    s.value[c][SAVED_HITS] = rng->Range(0, kMaxSteps);
    s.value[c][SAVED_STEPS] = rng->Range(kMinSteps, kMaxSteps);
    s.value[c][SAVED_ROTATION] = rng->Range(0, kMaxSteps - 1);
    s.value[c][SAVED_GATE] = rng->Range(1, 99);
    s.value[c][SAVED_RANDOM] = rng->Range(0, 100);
    s.value[c][SAVED_PROBABILITY] = rng->Range(0, 100);
    s.value[c][SAVED_FILL] = rng->Range(0, 100);
  }
  s.x_mode = rng->Range(0, 2);
  s.x_ratio = rng->Range(0, kNumRatios - 1);
  return s;
}

// Write one record completely.
static bool SaveNow(Store* store, const SavedSettings& s) {
  if (!store->Begin(s)) return false;
  int steps = 0;
  while (!store->Step()) {
    ++steps;
    if (steps > 100) return false;
  }
  return !store->failed();
}

// ---- Record format ----------------------------------------------------------

static void TestRecord() {
  CHECK(sizeof(SavedSettings) == 44 && kRecordWords == 14, "sizes");
  // The program order: every word once, marker first, checksum last.
  bool seen[kRecordWords] = {false};
  for (uint32_t i = 0; i < kRecordWords; ++i) {
    CHECK(kRecordProgramOrder[i] < kRecordWords && !seen[kRecordProgramOrder[i]], "order is a permutation");
    seen[kRecordProgramOrder[i]] = true;
  }
  CHECK(kRecordProgramOrder[0] == 0 && kRecordProgramOrder[kRecordWords - 1] == 2, "marker first, checksum last");

  // CRC-32 of "123456789" is 0xCBF43926 (the standard check value).
  const uint32_t check[3] = {0x34333231, 0x38373635, 0x00000039};
  // Words are consumed 4 bytes each, so use the 8 bytes then verify the 9th via
  // a second routine: compare the two-word prefix with the known CRC of
  // "12345678" (0x9AE0DAAF).
  CHECK(RecordCrc(check, 2) == 0x9AE0DAAF, "CRC-32 matches the standard (got %08x)", RecordCrc(check, 2));

  TRng rng(1);
  for (int n = 0; n < 500; ++n) {
    const SavedSettings s = (n == 0) ? DefaultSettings() : RandomSettings(&rng);
    uint32_t words[kRecordWords];
    BuildRecord(s, words);
    SavedSettings back;
    CHECK(ParseRecord(words, &back), "a good record parses");
    CHECK(SettingsEqual(s, back), "and comes back unchanged");
    // Every single-bit flip is caught.
    for (uint32_t i = 0; i < kRecordWords; ++i) {
      for (int b = 0; b < 32; ++b) {
        uint32_t bad[kRecordWords];
        memcpy(bad, words, sizeof(bad));
        bad[i] ^= (1u << b);
        SavedSettings tmp;
        CHECK(!ParseRecord(bad, &tmp), "bit flip word %u bit %d not caught", i, b);
      }
    }
    // A record that is only partly programmed never parses.
    for (uint32_t i = 0; i <= kRecordWords; ++i) {
      uint32_t part[kRecordWords];
      for (uint32_t j = 0; j < kRecordWords; ++j) part[j] = 0xFFFFFFFF;
      for (uint32_t k = 0; k < i; ++k) {
        const uint32_t idx = kRecordProgramOrder[k];
        part[idx] = words[idx];
      }
      SavedSettings tmp;
      const bool parsed = ParseRecord(part, &tmp);
      CHECK(parsed == (i == kRecordWords), "record with %u of 14 words programmed: parsed %d", i, parsed);
    }
  }
  // Range limits: a record with a good checksum but an impossible value is
  // rejected, and the limits themselves are accepted.
  struct Limit { int page; int lo; int hi; };
  const Limit limits[] = {
    {SAVED_HITS, 0, 32}, {SAVED_STEPS, 1, 32}, {SAVED_ROTATION, 0, 31},
    {SAVED_GATE, 1, 99}, {SAVED_RANDOM, 0, 100}, {SAVED_PROBABILITY, 0, 100},
    {SAVED_FILL, 0, 100}};
  for (size_t l = 0; l < sizeof(limits) / sizeof(limits[0]); ++l) {
    for (int c = 0; c < kNumChannels; ++c) {
      const int values[] = {limits[l].lo - 1, limits[l].lo, limits[l].lo + 1,
                            limits[l].hi - 1, limits[l].hi, limits[l].hi + 1};
      for (size_t vi = 0; vi < sizeof(values) / sizeof(values[0]); ++vi) {
        const int v = values[vi];
        if (v < 0 || v > 255) continue;
        SavedSettings s = DefaultSettings();
        s.value[c][limits[l].page] = static_cast<uint8_t>(v);
        uint32_t words[kRecordWords];
        BuildRecord(s, words);  // the checksum is right for these values
        SavedSettings back;
        const bool ok = ParseRecord(words, &back);
        const bool inside = v >= limits[l].lo && v <= limits[l].hi;
        CHECK(ok == inside, "page %d value %d: parsed %d, wanted %d", limits[l].page, v, ok, inside);
      }
    }
  }
  SavedSettings m = DefaultSettings();
  uint32_t words[kRecordWords];
  SavedSettings back;
  m.x_mode = 3; BuildRecord(m, words); CHECK(!ParseRecord(words, &back), "x_mode 3 rejected");
  m.x_mode = 2; BuildRecord(m, words); CHECK(ParseRecord(words, &back), "x_mode 2 accepted");
  m.x_ratio = kNumRatios; BuildRecord(m, words); CHECK(!ParseRecord(words, &back), "ratio 11 rejected");
  m.x_ratio = kNumRatios - 1; BuildRecord(m, words); CHECK(ParseRecord(words, &back), "ratio 10 accepted");
  // Version and length fields.
  BuildRecord(DefaultSettings(), words);
  words[1] = ((kRecordVersion + 1) << 16) | kPayloadBytes;
  CHECK(!ParseRecord(words, &back), "another version is not read");
  words[2] = RecordChecksum(words);
  CHECK(!ParseRecord(words, &back), "another version with a valid checksum is not read");
  BuildRecord(DefaultSettings(), words);
  words[1] = (kRecordVersion << 16) | (kPayloadBytes + 4);
  words[2] = RecordChecksum(words);
  CHECK(!ParseRecord(words, &back), "another length with a valid checksum is not read");
  {
    const SavedSettings d = DefaultSettings();
    for (int c = 0; c < kNumChannels; ++c) {
      CHECK(d.value[c][SAVED_HITS] == 0 && d.value[c][SAVED_STEPS] == 16 &&
            d.value[c][SAVED_ROTATION] == 0 && d.value[c][SAVED_GATE] == 1 &&
            d.value[c][SAVED_RANDOM] == 0 && d.value[c][SAVED_PROBABILITY] == 100 &&
            d.value[c][SAVED_FILL] == 100, "default values per channel");
    }
    CHECK(d.x_mode == 0 && d.x_ratio == kUnityRatio, "default X mode and ratio");
  }
  CHECK(!ParseRecord(std::vector<uint32_t>(kRecordWords, 0xFFFFFFFF).data(), &back), "blank is not a record");
  CHECK(!ParseRecord(std::vector<uint32_t>(kRecordWords, 0).data(), &back), "zeros are not a record");
}

// ---- Store ------------------------------------------------------------------

static void TestStoreBasics() {
  SimFlash f;
  Store s;
  s.Init(&f);
  CHECK(s.status() == STORE_BLANK && !s.have_saved() && s.usable(), "blank sector");
  CHECK(SettingsEqual(s.settings(), DefaultSettings()), "defaults when blank");
  CHECK(f.programs == 0 && f.erases == 0, "starting up writes nothing");

  TRng rng(3);
  SavedSettings last = DefaultSettings();
  for (int n = 0; n < 50; ++n) {
    last = RandomSettings(&rng);
    f.log.clear();
    CHECK(s.Begin(last), "can begin");
    CHECK(s.busy(), "busy");
    int steps = 1;
    while (!s.Step()) ++steps;
    CHECK(steps == 14, "a record takes 14 programs, took %d", steps);
    CHECK(f.log.size() == 14, "14 words programmed");
    const uint32_t base = static_cast<uint32_t>(n) * kRecordWords;
    for (size_t i = 0; i < f.log.size(); ++i)
      CHECK(f.log[i] == base + kRecordProgramOrder[i], "program order at %zu", i);
    CHECK(!s.busy() && !s.failed(), "done");
    // Power-cycle.
    Store again;
    again.Init(&f);
    CHECK(again.status() == STORE_LOADED && again.have_saved(), "loaded");
    CHECK(SettingsEqual(again.settings(), last), "newest record wins (n=%d)", n);
    CHECK(again.next_slot() == static_cast<uint32_t>(n) + 1, "next slot");
  }
  CHECK(f.violations == 0, "never programmed a word that was not blank");
  CHECK(f.erases == 0, "no erase");
  // Invalid settings are refused.
  SavedSettings bad = DefaultSettings();
  bad.value[0][SAVED_GATE] = 0;
  CHECK(!s.Begin(bad), "invalid settings refused");
  // A second Begin while one is under way is refused.
  CHECK(s.Begin(last), "begin");
  CHECK(!s.Begin(last), "no second begin while busy");
  while (!s.Step()) {}
}

static void TestTornWrites() {
  for (int mode = 0; mode < 2; ++mode) {
    for (int existing = 0; existing <= 5; existing += (existing < 2 ? 1 : 3)) {
      for (long cut = 0; cut <= 14; ++cut) {
        SimFlash f;
        f.garbage_on_loss = (mode == 1);
        TRng rng(100 + cut + existing);
        Store s;
        s.Init(&f);
        SavedSettings before = DefaultSettings();
        for (int e = 0; e < existing; ++e) {
          before = RandomSettings(&rng);
          CHECK(SaveNow(&s, before), "setup save");
        }
        const SavedSettings next = RandomSettings(&rng);
        f.budget = cut;  // power is lost after `cut` more programs
        CHECK(s.Begin(next), "begin");
        int guard = 0;
        while (!s.Step() && guard++ < 30) {}
        f.PowerUp();
        Store back;
        back.Init(&f);
        CHECK(back.status() != STORE_DISABLED, "a torn write never switches storage off (cut %ld mode %d)", cut, mode);
        if (cut >= 14) {
          // Every word including the checksum made it: the record is complete.
          CHECK(SettingsEqual(back.settings(), next), "complete record is used (cut %ld)", cut);
        } else {
          CHECK(SettingsEqual(back.settings(), before),
                "torn write ignored, previous settings kept (cut %ld mode %d existing %d)", cut, mode, existing);
        }
        // Saving carries on afterwards, and survives another power-up.
        const SavedSettings after = RandomSettings(&rng);
        CHECK(SaveNow(&back, after), "can save after a torn write (cut %ld)", cut);
        Store third;
        third.Init(&f);
        CHECK(SettingsEqual(third.settings(), after), "and it is what loads next (cut %ld)", cut);
        CHECK(f.violations == 0, "no program of a used word (cut %ld mode %d)", cut, mode);
        CHECK(f.erases == 0, "no erase");
      }
    }
  }
}

static void FillSector(Store* s, TRng* rng, uint32_t records, SavedSettings* last) {
  for (uint32_t i = 0; i < records; ++i) {
    *last = RandomSettings(rng);
    CHECK(SaveNow(s, *last), "fill save %u", i);
  }
}

static void TestFullSector() {
  SimFlash f;
  Store s;
  s.Init(&f);
  TRng rng(9);
  SavedSettings last = DefaultSettings();
  FillSector(&s, &rng, kStoreSlots, &last);
  CHECK(s.full(), "sector is full after %u records", kStoreSlots);
  CHECK(!s.Begin(RandomSettings(&rng)), "no room: Begin refuses, and does not erase");
  CHECK(f.erases == 0, "no erase while running");
  CHECK(s.usable(), "still usable");

  // The next power-up recovers: one erase, the newest record kept.
  Store again;
  again.Init(&f);
  CHECK(f.erases == 1, "one erase at power-up");
  CHECK(again.status() == STORE_RECOVERED, "recovered");
  CHECK(SettingsEqual(again.settings(), last), "the newest settings survive the erase");
  CHECK(again.next_slot() == 1, "continues after the kept record");
  CHECK(f.violations == 0, "no violations");
  SavedSettings after = RandomSettings(&rng);
  CHECK(SaveNow(&again, after), "can save again");
  Store third;
  third.Init(&f);
  CHECK(third.status() == STORE_LOADED && SettingsEqual(third.settings(), after), "and it loads");
  CHECK(f.erases == 1, "no second erase");

  // A full sector with a torn record among them still recovers.
  SimFlash g;
  Store gs;
  gs.Init(&g);
  SavedSettings glast;
  FillSector(&gs, &rng, 100, &glast);
  g.budget = 6;
  gs.Begin(RandomSettings(&rng));
  while (!gs.Step() && !g.dead) {}
  g.PowerUp();
  Store g2;
  g2.Init(&g);
  FillSector(&g2, &rng, kStoreSlots - 101, &glast);
  CHECK(g2.full(), "full with a torn slot in it");
  Store g3;
  g3.Init(&g);
  CHECK(g3.status() == STORE_RECOVERED && SettingsEqual(g3.settings(), glast), "recovers with a torn slot");
}

static void TestRecoveryFailures() {
  TRng rng(21);
  {  // erase reports an error
    SimFlash f;
    Store s; s.Init(&f);
    SavedSettings last; FillSector(&s, &rng, kStoreSlots, &last);
    f.fail_erase = true;
    const long programs = f.programs;
    Store again; again.Init(&f);
    CHECK(again.status() == STORE_DISABLED && !again.usable(), "erase error: storage off");
    CHECK(f.programs == programs, "nothing programmed after a failed erase");
    CHECK(!again.Begin(DefaultSettings()), "no saving");
  }
  {  // erase only partly clears the sector
    SimFlash f;
    Store s; s.Init(&f);
    SavedSettings last; FillSector(&s, &rng, kStoreSlots, &last);
    f.erase_words = 1000;
    Store again; again.Init(&f);
    CHECK(again.status() == STORE_DISABLED, "partly erased sector: storage off");
  }
  {  // erase reports success but only partly clears the sector
    SimFlash f;
    Store s; s.Init(&f);
    SavedSettings last; FillSector(&s, &rng, kStoreSlots, &last);
    f.erase_words = 1000; f.lie_erase = true;
    const long programs = f.programs;
    Store again; again.Init(&f);
    CHECK(again.status() == STORE_DISABLED && !again.usable(), "lying erase: storage off");
    CHECK(f.programs == programs, "nothing programmed after a lying erase");
  }
  {  // power lost while rewriting the kept record after the erase
    SimFlash f;
    Store s; s.Init(&f);
    SavedSettings last; FillSector(&s, &rng, kStoreSlots, &last);
    f.budget = 5;
    Store again; again.Init(&f);
    CHECK(again.status() == STORE_DISABLED, "power loss during the rewrite switches storage off this session");
    f.PowerUp();
    Store third; third.Init(&f);
    CHECK(third.status() != STORE_DISABLED, "and the next power-up copes");
    // Either the newest settings were lost with the erase (defaults), never garbage.
    CHECK(SettingsEqual(third.settings(), DefaultSettings()) || SettingsEqual(third.settings(), last), "defaults or the saved settings");
    CHECK(SaveNow(&third, last), "saving works again");
  }
}

static void TestForeignData() {
  TRng rng(77);
  for (int variant = 0; variant < 6; ++variant) {
    SimFlash f;
    switch (variant) {
      case 0:  // random junk everywhere
        for (uint32_t i = 0; i < kStoreWords; ++i) {
          uint32_t v = rng.Next();
          if (i % kRecordWords == 0) v &= ~kRecordMagic | 0x1;  // never looks like our marker
          f.w[i] = v;
        }
        break;
      case 1:  // a single non-blank word at the start
        f.w[0] = 0x12345678;
        break;
      case 2: {  // good records, then junk in a later slot
        Store s; s.Init(&f);
        for (int i = 0; i < 4; ++i) SaveNow(&s, RandomSettings(&rng));
        f.w[10 * kRecordWords] = 0xDEADBEEF;
        f.programs = 0;
        break;
      }
      case 3:  // a blank marker word but data after it
        f.w[3] = 0x0;
        break;
      case 4:  // zeros
        for (uint32_t i = 0; i < kStoreWords; ++i) f.w[i] = 0;
        break;
      default:  // full of 0x31435545 words but not records (marker everywhere is "ours-looking")
        for (uint32_t i = 0; i < kStoreWords; ++i) f.w[i] = 0xFFFFFFFF;
        f.w[kRecordWords * 5] = 0x00000001;
        break;
    }
    const long programs = f.programs;
    Store s;
    s.Init(&f);
    CHECK(s.status() == STORE_DISABLED, "foreign data (variant %d): storage off", variant);
    CHECK(f.erases == 0, "foreign data (variant %d) is never erased", variant);
    CHECK(f.programs == programs, "foreign data (variant %d) is never written to", variant);
    CHECK(!s.Begin(DefaultSettings()), "no saving into foreign data");
    CHECK(SettingsEqual(s.settings(), DefaultSettings()), "defaults in use");
  }
  // Words past the last slot are never looked at.
  SimFlash f;
  f.w[kStoreSlots * kRecordWords + 2] = 0x1234;
  Store s; s.Init(&f);
  CHECK(s.status() == STORE_BLANK && s.usable(), "tail words are ignored");
  // InitDisabled touches nothing.
  Store d;
  d.InitDisabled();
  CHECK(d.status() == STORE_DISABLED && !d.usable() && !d.Begin(DefaultSettings()), "disabled store");
}

static void TestWriteFailures() {
  TRng rng(55);
  {  // the chip reports an error part way
    SimFlash f;
    Store s; s.Init(&f);
    const SavedSettings first = RandomSettings(&rng);
    CHECK(SaveNow(&s, first), "first save");
    f.fail_program_at = f.programs + 6;
    CHECK(!SaveNow(&s, RandomSettings(&rng)), "a failing save reports failure");
    CHECK(s.failed() && !s.usable(), "storage off after an error");
    CHECK(!s.Begin(DefaultSettings()), "no more writes this session");
    f.fail_program_at = -1;
    Store again; again.Init(&f);
    CHECK(again.status() == STORE_LOADED && SettingsEqual(again.settings(), first), "previous settings still load");
  }
  {  // programs claim success but a bit did not take: caught by the read-back
    SimFlash f;
    Store s; s.Init(&f);
    f.drop_bit = true;
    CHECK(!SaveNow(&s, RandomSettings(&rng)), "read-back catches a bad write");
    CHECK(!s.usable(), "storage off");
    CHECK(!s.have_saved(), "settings not claimed as saved");
  }
  {  // the slot to write has gone dirty: storage switches off, nothing is programmed
    SimFlash f;
    Store s; s.Init(&f);
    SaveNow(&s, RandomSettings(&rng));
    f.w[1 * kRecordWords + 4] = 0x0F0F0F0F;
    const long programs = f.programs;
    CHECK(!s.Begin(RandomSettings(&rng)), "no write into a dirty slot");
    CHECK(s.failed() && !s.usable(), "storage off");
    CHECK(f.programs == programs && f.violations == 0, "nothing programmed");
  }
}

// ---- Saver ------------------------------------------------------------------

struct SaverRig {
  SimFlash f;
  Store store;
  Saver saver;
  uint32_t now;
  SavedSettings current;
  long saved_events;
  long max_programs_per_update;
  SaverRig() : now(100000), saved_events(0), max_programs_per_update(0) {
    store.Init(&f);
    current = store.settings();
    saver.Init(&store, current);
  }
  void Tick(uint32_t ms = 1) {
    for (uint32_t i = 0; i < ms; ++i) {
      ++now;
      const long before = f.programs;
      if (saver.Update(now, current)) ++saved_events;
      if (f.programs - before > max_programs_per_update) max_programs_per_update = f.programs - before;
    }
  }
};

static void TestSaverTiming() {
  SaverRig r;
  r.Tick(10000);
  CHECK(r.f.programs == 0, "nothing changed, nothing written");
  r.current.value[0][SAVED_HITS] = 5;
  r.Tick(3000);
  CHECK(r.f.programs == 0 && !r.saver.writing(), "not before the quiet time is over");
  r.Tick(1);
  CHECK(r.saver.writing() && r.f.programs == 0, "begins once 3 seconds have passed");
  r.Tick(1);
  CHECK(r.f.programs == 1, "then one word per call");
  r.Tick(100);
  CHECK(r.saved_events == 1 && r.f.programs == 14, "one record of 14 words (got %ld programs)", r.f.programs);
  CHECK(r.max_programs_per_update == 1, "at most one word per call (%ld)", r.max_programs_per_update);
  r.Tick(20000);
  CHECK(r.saved_events == 1 && r.f.programs == 14, "no further writes");
  // Changes restart the timer.
  r.current.value[1][SAVED_GATE] = 20;
  r.Tick(2500);
  r.current.value[1][SAVED_GATE] = 21;
  r.Tick(2500);
  r.current.value[1][SAVED_GATE] = 22;
  r.Tick(2500);
  CHECK(r.f.programs == 14, "kept changing: nothing written yet");
  r.Tick(1000);
  r.Tick(100);
  CHECK(r.saved_events == 2 && r.f.programs == 28, "written once things go quiet");
  Store check; check.Init(&r.f);
  CHECK(SettingsEqual(check.settings(), r.current), "what is saved is the latest");
  // A change that is put back saves nothing.
  const SavedSettings keep = r.current;
  r.current.x_mode = 2;
  r.Tick(1000);
  r.current = keep;
  r.Tick(10000);
  CHECK(r.saved_events == 2 && r.f.programs == 28, "change undone before the timer ran out: nothing written");
  // A change during a write is picked up afterwards.
  r.current.value[2][SAVED_STEPS] = 7;
  r.Tick(3000);
  r.Tick(3);                       // a write is under way
  CHECK(r.saver.writing(), "writing");
  r.current.value[3][SAVED_ROTATION] = 3;
  r.Tick(8000);
  CHECK(r.saved_events == 4, "the change made during the write is saved too (events %ld)", r.saved_events);
  Store check2; check2.Init(&r.f);
  CHECK(SettingsEqual(check2.settings(), r.current), "latest saved");
  CHECK(r.f.erases == 0 && r.f.violations == 0, "no erase, no violations");
}

static void TestSaverNeverErases() {
  SaverRig r;
  TRng rng(4);
  // Many saves until the sector is full: saving then stops quietly.
  long guard = 0;
  while (!r.store.full() && guard < 100000000L) {
    r.current = RandomSettings(&rng);
    r.Tick(kSaveDelayMs + 20);
    ++guard;
  }
  CHECK(r.store.full(), "sector filled by saves");
  CHECK(r.f.erases == 0, "no erase while running");
  const long programs = r.f.programs;
  r.current = RandomSettings(&rng);
  r.Tick(20000);
  CHECK(r.f.programs == programs && r.f.erases == 0, "full: saving stops, no erase, no writes");
  CHECK(r.saver.gave_up(), "gave up");
  // Next power-up recovers with the newest saved settings.
  Store again; again.Init(&r.f);
  CHECK(again.status() == STORE_RECOVERED, "recovered at power-up");
  CHECK(r.f.erases == 1, "exactly one erase, at power-up");
}

static void TestSaverWithBrokenStore() {
  SimFlash f;
  Store s;
  s.InitDisabled();
  Saver saver;
  saver.Init(&s, DefaultSettings());
  SavedSettings cur = DefaultSettings();
  cur.x_mode = 1;
  for (uint32_t t = 0; t < 20000; ++t) CHECK(!saver.Update(t, cur), "disabled storage never saves");
  CHECK(f.programs == 0, "and writes nothing");
  // A store that fails during a save stops the saver too.
  SaverRig r;
  r.f.fail_program_at = 5;
  r.current.x_mode = 2;
  r.Tick(5000);
  CHECK(!r.store.usable(), "store failed");
  const long programs = r.f.programs;
  r.current.x_mode = 1;
  r.Tick(20000);
  CHECK(r.f.programs == programs && r.saved_events == 0, "no saves after a failure");
}

// Random use: changes, time passing, power-ups, power loss mid-save. After every
// power-up the settings come back as the last completed save.
static void TestFuzz() {
  for (int seed = 1; seed <= 40; ++seed) {
    TRng rng(seed * 7919);
    SimFlash f;
    f.garbage_on_loss = (seed & 1) != 0;
    Store store;
    store.Init(&f);
    Saver saver;
    SavedSettings current = store.settings();
    SavedSettings expected = current;       // what a power-up must give
    saver.Init(&store, current);
    uint32_t now = 1000;
    long erases_at_start = 0;
    for (int step = 0; step < 6000; ++step) {
      switch (rng.Next() % 12) {
        case 0: case 1: current = RandomSettings(&rng); break;
        case 2: current.value[rng.Next() % kNumChannels][rng.Next() % kSavedPages] =
                    static_cast<uint8_t>(rng.Range(1, 30)); break;
        default: break;
      }
      now += rng.Range(1, 900);
      const long programs_before = f.programs;
      const bool done = saver.Update(now, current);
      CHECK(f.programs - programs_before <= 1, "at most one program per update");
      if (done) expected = store.settings();
      if (rng.Next() % 40 == 0) {
        // Power loss at a random moment, maybe mid-record, then power-up.
        if (rng.Next() % 2) f.budget = rng.Range(0, 14);
        for (int i = 0; i < 20; ++i) {
          if (saver.Update(now + i, current)) expected = store.settings();
        }
        f.PowerUp();
        store.Init(&f);
        CHECK(store.status() != STORE_DISABLED, "never disabled by power loss (seed %d)", seed);
        // What loads is exactly the last save that completed.
        CHECK(SettingsEqual(store.settings(), expected),
              "after a power-up the last completed save comes back (seed %d step %d)", seed, step);
        current = expected;
        saver.Init(&store, current);
      }
    }
    CHECK(f.violations == 0, "never programmed a used word (seed %d)", seed);
    CHECK(f.erases == erases_at_start, "never erased while running (seed %d)", seed);
  }
}

// ---- Surface and length control --------------------------------------------

static void TestSurfaceExportImport() {
  {  // A fresh surface (and fresh mode / ratio) is exactly the defaults, so
     // nothing is saved at power-up when nothing was changed.
    EuclidChannel ch[kNumChannels];
    ControlSurface cs;
    cs.Init(ch);
    SavedSettings out = DefaultSettings();
    for (int c = 0; c < kNumChannels; ++c)
      for (int p = 0; p < kSavedPages; ++p) out.value[c][p] = 77;
    cs.Export(&out);
    out.x_mode = static_cast<uint8_t>(X_MODE_INDEPENDENT);
    out.x_ratio = static_cast<uint8_t>(kUnityRatio);
    CHECK(SettingsEqual(out, DefaultSettings()), "fresh surface exports the defaults");
    CHECK(SettingsValid(out), "and they are valid");
  }
  TRng rng(8);
  for (int n = 0; n < 200; ++n) {
    EuclidChannel ch[kNumChannels];
    ControlSurface cs;
    cs.Init(ch);
    SavedSettings in = RandomSettings(&rng);
    cs.Import(in);
    SavedSettings out = DefaultSettings();
    cs.Export(&out);
    for (int c = 0; c < kNumChannels; ++c)
      for (int p = 0; p < kSavedPages; ++p)
        CHECK(out.value[c][p] == in.value[c][p], "export returns what was imported (c%d p%d)", c, p);
    // The channels use the imported values.
    for (int c = 0; c < kNumChannels; ++c) {
      ch[c].Refresh();
      CHECK(ch[c].steps() == in.value[c][SAVED_STEPS], "steps applied");
      const int hits = in.value[c][SAVED_HITS] > in.value[c][SAVED_STEPS] ? in.value[c][SAVED_STEPS] : in.value[c][SAVED_HITS];
      CHECK(ch[c].hits() == hits, "hits applied (limited by steps)");
      CHECK(ch[c].gate_pct() == in.value[c][SAVED_GATE], "gate applied");
      CHECK(ch[c].random_pct() == in.value[c][SAVED_RANDOM], "random applied");
      CHECK(ch[c].probability_pct() == in.value[c][SAVED_PROBABILITY], "probability applied");
      CHECK(cs.fill_depth(c) == in.value[c][SAVED_FILL], "depth applied");
    }
    // The fill CV offset is a live signal and is not part of what is exported.
    cs.SetFillOffset(0, 3);
    SavedSettings out2 = DefaultSettings();
    cs.Export(&out2);
    for (int p = 0; p < kSavedPages; ++p) CHECK(out2.value[0][p] == in.value[0][p], "fill offset not exported");
  }
  // The raw hit count is kept even if steps are fewer (it comes back if steps grow).
  EuclidChannel ch[kNumChannels];
  ControlSurface cs;
  cs.Init(ch);
  SavedSettings s = DefaultSettings();
  s.value[0][SAVED_HITS] = 20;
  s.value[0][SAVED_STEPS] = 5;
  cs.Import(s);
  SavedSettings out = DefaultSettings();
  cs.Export(&out);
  CHECK(out.value[0][SAVED_HITS] == 20, "raw hits kept");
  // At power-up the hits follow the knobs (a knob at 0 means no hits); every
  // other saved value comes back unchanged.
  float knobs[kNumChannels] = {0, 0, 0, 0, 0, 0};
  bool buttons[kNumButtons] = {false};
  cs.Update(knobs, buttons, 1000);
  SavedSettings after = DefaultSettings();
  cs.Export(&after);
  CHECK(after.value[0][SAVED_HITS] == 0, "hits follow the knob at power-up, got %d", after.value[0][SAVED_HITS]);
  for (int p = 0; p < kSavedPages; ++p) {
    if (p == SAVED_HITS) continue;
    CHECK(after.value[0][p] == out.value[0][p], "page %d comes back from flash", p);
  }
}

static void TestLengthSetRatio() {
  LengthControl lc;
  lc.SetXRatio(3);
  CHECK(lc.x_ratio() == 3, "ratio set");
  lc.SetXRatio(-1);
  CHECK(lc.x_ratio() == kUnityRatio, "bad ratio falls back to x1");
  lc.SetXRatio(kNumRatios);
  CHECK(lc.x_ratio() == kUnityRatio, "bad ratio falls back to x1 (high)");
  lc.SetXRatio(kNumRatios - 1);
  CHECK(lc.x_ratio() == kNumRatios - 1, "top ratio");
}

static void TestStorageLed() {
  CHECK(BootStorageOf(STORE_BLANK, true) == BOOT_BLANK, "blank");
  CHECK(BootStorageOf(STORE_LOADED, true) == BOOT_LOADED, "loaded");
  CHECK(BootStorageOf(STORE_RECOVERED, true) == BOOT_RECOVERED, "recovered");
  CHECK(BootStorageOf(STORE_DISABLED, true) == BOOT_OFF, "off");
  CHECK(BootStorageOf(STORE_BLANK, false) == BOOT_NO_ROOM, "no room beats status");
  CHECK(BootLed(BOOT_BLANK, 1000) == kLedGreen, "blank is green");
  CHECK(BootLed(BOOT_LOADED, 5999) == kLedYellow, "loaded is yellow");
  CHECK(BootLed(BOOT_OFF, 10) == kLedRed, "off is red");
  CHECK(BootLed(BOOT_RECOVERED, 0) == kLedYellow && BootLed(BOOT_RECOVERED, 500) == kLedOff &&
        BootLed(BOOT_RECOVERED, 1000) == kLedYellow, "recovered blinks slowly");
  CHECK(BootLed(BOOT_NO_ROOM, 0) == kLedRed && BootLed(BOOT_NO_ROOM, 125) == kLedOff &&
        BootLed(BOOT_NO_ROOM, 250) == kLedRed, "no room blinks fast");
  CHECK(BootShowing(5999) && !BootShowing(6000), "boot display lasts 6 s");
  CHECK(SaveBlipShowing(0) && SaveBlipShowing(399) && !SaveBlipShowing(400), "blip lasts 0.4 s");
}

int main() {
  TestStorageLed();
  TestRecord();
  TestStoreBasics();
  TestTornWrites();
  TestFullSector();
  TestRecoveryFailures();
  TestForeignData();
  TestWriteFailures();
  TestSaverTiming();
  TestSaverNeverErases();
  TestSaverWithBrokenStore();
  TestFuzz();
  TestSurfaceExportImport();
  TestLengthSetRatio();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) printf("ALL SETTINGS TESTS PASSED\n");
  return g_failures == 0 ? 0 : 1;
}
