// What the mind recorded, for the tests: the typed records (protocol/wire.toml "The typed records") as values.
// The Mind's come out of its flight recorder (mind_rig.h MindRig::recs()); a part tested without a Mind hands
// its events straight to an EventTap (record/events.h).
#ifndef KILO_HOST_TESTS_RECORDS_H
#define KILO_HOST_TESTS_RECORDS_H
#include <cstring>
#include <string>
#include <vector>
#include "record/events.h"
#include "tests/blocks.h"

namespace kilo {

// A typed record's struct, and its texts (each ended by a 0, the last by the record's end).
template <class T>
T fields(const Rec& r) {
  T t = {};
  std::memcpy(&t, r.payload.data(), r.payload.size() < sizeof t ? r.payload.size() : sizeof t);
  return t;
}
inline std::vector<std::string> texts(const Rec& r, size_t n) {
  std::vector<std::string> out;
  if (r.payload.size() < n) return out;
  std::string rest = r.payload.substr(n);
  size_t a = 0;
  for (;;) {
    size_t z = rest.find('\0', a);
    out.push_back(rest.substr(a, z == std::string::npos ? std::string::npos : z - a));
    if (z == std::string::npos) break;
    a = z + 1;
  }
  return out;
}
// The first record of kind from `from` on.
inline const Rec* typed(const std::vector<Rec>& rs, uint8_t kind, size_t from = 0) {
  for (size_t i = from; i < rs.size(); i++)
    if (rs[i].kind == kind) return &rs[i];
  return nullptr;
}

// Every record of a kind, its struct and its texts.
template <class T>
struct Found {
  uint64_t t_us;
  T v;
  std::vector<std::string> text;
};
template <class T>
std::vector<Found<T>> all(const std::vector<Rec>& rs, uint8_t kind) {
  std::vector<Found<T>> out;
  for (const Rec& r : rs)
    if (r.kind == kind) out.push_back({r.t_us, fields<T>(r), texts(r, sizeof(T))});
  return out;
}

// Records of kind; type: of frames, this message.
inline size_t count_kind(const std::vector<Rec>& rs, uint8_t kind, int type = -1) {
  size_t n = 0;
  for (const Rec& r : rs) n += r.kind == kind && (type < 0 || (!r.payload.empty() && (uint8_t)r.payload[0] == type));
  return n;
}

struct Records {
  struct Key {
    std::string grid;
    uint8_t outcome, reason;
  };
  struct Ask {
    kilo_rec_request_t r;
    std::string name;
  };
  struct Wish {
    kilo_now_want_t w;
    std::string grid, name;
  };
  struct Has {
    kilo_now_activity_t a;
    std::string name;
  };
  struct Play {
    std::string name;
    uint32_t run;
    int end;  // enum play_end; -1: not ended
  };
  std::vector<Key> keys;  // the outcomes (ACCEPTED, a key's arrival, left out)
  std::vector<Ask> asks;
  std::vector<Wish> wishes;
  std::vector<Has> had;  // who had the body, as it changed
  std::vector<std::string> choices;
  std::vector<Play> plays;
  std::vector<kilo_now_posture_t> postures;
  std::vector<kilo_rec_pack_state_t> batteries;
  std::vector<kilo_rec_pi_power_t> supply;

  Records() = default;
  explicit Records(const std::vector<Rec>& rs) {
    for (const Rec& r : rs) {
      auto text = [&](size_t n, size_t i) {
        std::vector<std::string> t = texts(r, n);
        return i < t.size() ? t[i] : std::string();
      };
      switch (r.kind) {
        case KILO_WALK_RECORD_KEY: {
          kilo_rec_key_t k = fields<kilo_rec_key_t>(r);
          if (k.outcome != KILO_KEY_OUTCOME_ACCEPTED) keys.push_back({text(sizeof k, 0), k.outcome, k.reason});
          break;
        }
        case KILO_WALK_RECORD_REQUEST:
          asks.push_back({fields<kilo_rec_request_t>(r), text(sizeof(kilo_rec_request_t), 0)});
          break;
        case KILO_WALK_RECORD_WANT:
          wishes.push_back({fields<kilo_now_want_t>(r), text(sizeof(kilo_now_want_t), 0), text(sizeof(kilo_now_want_t), 1)});
          break;
        case KILO_WALK_RECORD_ACTIVITY:
          had.push_back({fields<kilo_now_activity_t>(r), text(sizeof(kilo_now_activity_t), 0)});
          break;
        case KILO_WALK_RECORD_CHOICE: choices.push_back(text(sizeof(kilo_rec_choice_t), 0)); break;
        case KILO_WALK_RECORD_PLAY_BEGIN:
          plays.push_back({text(sizeof(kilo_rec_play_begin_t), 0), fields<kilo_rec_play_begin_t>(r).run, -1});
          break;
        case KILO_WALK_RECORD_PLAY_END:
          for (Play& p : plays)
            if (p.run == fields<kilo_rec_play_end_t>(r).run) p.end = fields<kilo_rec_play_end_t>(r).reason;
          break;
        case KILO_WALK_RECORD_POSTURE: postures.push_back(fields<kilo_now_posture_t>(r)); break;
        case KILO_WALK_RECORD_PACK_STATE: batteries.push_back(fields<kilo_rec_pack_state_t>(r)); break;
        case KILO_WALK_RECORD_PI_POWER: supply.push_back(fields<kilo_rec_pi_power_t>(r)); break;
        default: break;
      }
    }
  }

  // How often the key (null: any) came out so (reason -1: for any).
  size_t key(const char* grid, int outcome, int reason = -1) const {
    size_t n = 0;
    for (const Key& k : keys)
      n += (grid == nullptr || k.grid == grid) && k.outcome == outcome && (reason < 0 || k.reason == reason);
    return n;
  }
  // The request path said this of what (enum request_what), accepted or not; reason -1: any.
  size_t asked(int what, bool accepted, int reason = -1, size_t from = 0) const {
    size_t n = 0;
    for (size_t i = from; i < asks.size(); i++)
      n += asks[i].r.what == what && (asks[i].r.accepted != 0) == accepted && (reason < 0 || asks[i].r.reason == reason);
    return n;
  }
  bool done(const char* grid) const { return key(grid, KILO_KEY_OUTCOME_DONE) != 0; }
  // Its last press came out so.
  bool last(const char* grid, int outcome, int reason = -1) const {
    for (size_t i = keys.size(); i-- > 0;)
      if (keys[i].grid == grid) return keys[i].outcome == outcome && (reason < 0 || keys[i].reason == reason);
    return false;
  }
  // The key's wish went through this step (enum want_step).
  bool wished(const char* grid, int step) const {
    for (const Wish& w : wishes)
      if (w.grid == grid && w.w.step == step) return true;
    return false;
  }
  // Requests refused (enum request_asker, enum key_reason; -1: any).
  size_t refused(int asker, int reason = -1, const char* name = nullptr) const {
    size_t n = 0;
    for (const Ask& a : asks)
      n += !a.r.accepted && (asker < 0 || a.r.asker == asker) && (reason < 0 || a.r.reason == reason) &&
           (name == nullptr || a.name == name);
    return n;
  }
  // Requests accepted of a kind (enum request_what).
  size_t accepted(int asker, int what, const char* name = nullptr) const {
    size_t n = 0;
    for (const Ask& a : asks)
      n += a.r.accepted && a.r.asker == asker && a.r.what == what && (name == nullptr || a.name == name);
    return n;
  }
  bool chose(const char* activity) const {
    for (const std::string& c : choices)
      if (c == activity) return true;
    return false;
  }
  // Plays of the trick that began (null: of any).
  size_t played(const char* name) const {
    size_t n = 0;
    for (const Play& p : plays) n += p.end != KILO_PLAY_END_REFUSED && (name == nullptr || p.name == name);
    return n;
  }
  size_t ended(const char* name, int end) const {
    size_t n = 0;
    for (const Play& p : plays) n += p.end == end && (name == nullptr || p.name == name);
    return n;
  }
};

struct EventTap final : record::EventLog {
  Records recs;
  void key_outcome(uint16_t, const char* grid, const char*, uint8_t outcome, uint8_t reason, const char*) override {
    if (outcome != KILO_KEY_OUTCOME_ACCEPTED) recs.keys.push_back({grid, outcome, reason});
  }
  void request(uint8_t asker, uint8_t what, bool accepted, uint8_t reason, uint8_t check, uint8_t posture, uint32_t id,
               const char* name, const char*) override {
    recs.asks.push_back({{asker, what, (uint8_t)accepted, reason, check, posture, id}, name != nullptr ? name : ""});
  }
  void want(const kilo_now_want_t& w, const char* grid, const char* name, const char*) override {
    recs.wishes.push_back({w, grid != nullptr ? grid : "", name != nullptr ? name : ""});
  }
  void turn(const kilo_rec_turn_t&, const char*) override {}
  void activity(const kilo_now_activity_t& a, const char* name) override {
    recs.had.push_back({a, name != nullptr ? name : ""});
  }
  void move_refused(const char*, const char*) override {}
  void trick_choice(uint8_t, bool, const char*, const char*) override {}
  void choice(const char* chosen, const char*, uint8_t, uint8_t, uint8_t, uint8_t) override {
    recs.choices.push_back(chosen);
  }
};

}  // namespace kilo

#endif
