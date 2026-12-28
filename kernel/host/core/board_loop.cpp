#include "board_loop.h"
#include "learn/numbers.h"
#include <dlfcn.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "proto/kilo_frame.h"
#include "proto/kilo_model.h"
#include "proto/kilo_protocol.h"

namespace kilo {
namespace sim {

using planner::real;

namespace {
constexpr int kHeartbeatTicks = 5;
constexpr uint8_t kHind = KILO_SUPPORT_FLAGS_RB | KILO_SUPPORT_FLAGS_LB, kFront = KILO_SUPPORT_FLAGS_LF | KILO_SUPPORT_FLAGS_RF;

template <class F>
void find(void* library, const char* name, F* to) {
  *to = reinterpret_cast<F>(dlsym(library, name));
  if (*to != nullptr) return;
  fprintf(stderr, "the board's library has no %s\n", name);
  abort();
}
}  // namespace

BoardLoop::BoardLoop(void* library, uint8_t posture, int kp_q8) {
  decltype(&vb_cold) cold;
  find(library, "vb_cold", &cold);
  find(library, "vb_attitude", &attitude_);
  find(library, "vb_correct", &correct_);
  find(library, "vb_receive", &receive_);
  find(library, "vb_main", &tick_);
  find(library, "vb_take", &take_);
  find(library, "vb_says", &says_);
  cold(1, KILO_RESET_CAUSE_COLD, 0);
  says_(&now_);
  if (kp_q8 >= 0) {
    kilo_set_balance_t b = planner::BodyModel().balance.goal(true);
    b.kp_q8 = (uint8_t)kp_q8;
    send(KILO_MSG_SET_BALANCE, &b, sizeof b);
  }
  const kilo_set_posture_t p = {(uint8_t)now_.epoch, posture, 1, 0};
  send(KILO_MSG_SET_POSTURE, &p, sizeof p);
  for (int i = 0; i < kilo::learn::numbers().loops.fit.stand_ticks; i++) {
    if (i % kHeartbeatTicks == 0) send(KILO_MSG_HEARTBEAT, nullptr, 0);
    step();
  }
  first_ = now_.tick + 1;
}

void BoardLoop::send(uint8_t type, const void* payload, uint8_t n) {
  uint8_t wire[KILO_MAX_WIRE];
  receive_(wire, kilo_frame_encode(type, seq_++, static_cast<const uint8_t*>(payload), n, wire));
}

void BoardLoop::step() {
  uint8_t wire[4096];  // (what it says goes nowhere)
  int at;
  tick_();
  while (take_(wire, sizeof wire, &at) == (int)sizeof wire) {}
  says_(&now_);
}

const kcd_board_says& BoardLoop::tick(int k, const real* reads) {
  int waiting = 0;  // the keys the board still has ahead of it
  for (size_t i = sent_; i-- > 0 && keys_[i].tick > k;) waiting++;
  for (; sent_ < keys_.size(); sent_++, waiting++) {
    const kcd_key& key = keys_[sent_];
    if (isnan(key.at_s) ? key.tick - k >= KILO_POSE_MAX_AHEAD_TICKS || waiting >= kilo::learn::numbers().loops.fit.board_keys
                        : key.at_s >= (k + 1) * KILO_TICK_MS / 1000.0)
      break;
    kilo_pose_t p = {};
    p.epoch = (uint8_t)now_.epoch;
    p.tick = (uint16_t)(first_ + key.tick);
    p.flags = (uint8_t)(key.flags & ~KILO_POSE_OLD_FLAGS);  // (as today's board takes them)
    p.support = key.support;
    memcpy(p.leg, key.leg, sizeof p.leg);
    memcpy(p.head, key.head, sizeof p.head);
    p.pitch = key.pitch, p.roll = key.roll;
    send(KILO_MSG_POSE, &p, sizeof p);
  }
  if (k % kHeartbeatTicks == 0) send(KILO_MSG_HEARTBEAT, nullptr, 0);
  if (reads != nullptr) {
    int a16[4];
    for (int i = 0; i < 4; i++) a16[i] = (int)lrint((double)reads[i] * 16);
    attitude_(a16[0], a16[1], a16[2], a16[3], 0);
  }
  step();
  kcd_board_says s = {};
  memcpy(s.out, now_.out, sizeof s.out);
  memcpy(s.corr, now_.balance_corr, sizeof s.corr);
  s.active = now_.balance_active, s.support = now_.stream_support, s.limited = now_.limited, s.fall = now_.fall_state;
  s.on_tripod = now_.stream_state != 0 && !(now_.stream_support & kFront) && (now_.stream_support & kHind);
  log_.push_back(s);
  return log_.back();
}

void BoardLoop::in_play(void* ctx, int k, const real imu[4], real joints[], int* on_tripod) {
  const kcd_board_says& s = static_cast<BoardLoop*>(ctx)->tick(k, imu);
  for (int j = 0; j < (int)KILO_JOINT_COUNT; j++) joints[j] = (real)s.out[j] / 16;
  *on_tripod = s.on_tripod;
}

}  // namespace sim
}  // namespace kilo

using kilo::sim::BoardLoop;

extern "C" {
void* kcd_board(void* library, int posture, int kp_q8) { return new BoardLoop(library, (uint8_t)posture, kp_q8); }
void kcd_board_free(void* board) { delete static_cast<BoardLoop*>(board); }
void kcd_board_keys(void* board, const kcd_key* keys, int n) { static_cast<BoardLoop*>(board)->keys(keys, n); }
int kcd_board_log(const void* board, kcd_board_says* out, int cap) {
  const auto& log = static_cast<const BoardLoop*>(board)->log();
  for (int i = 0; i < cap && i < (int)log.size(); i++) out[i] = log[(size_t)i];
  return (int)log.size();
}
void kcd_board_joints(void* board, const int32_t* corr, int n, double* start, double* joints) {
  BoardLoop& b = *static_cast<BoardLoop*>(board);
  const auto put = [](const int32_t* out, double* to) {
    for (int j = 0; j < (int)KILO_JOINT_COUNT; j++) to[j] = out[j] / 16.0;
  };
  put(b.now().out, start);
  for (int k = 0; k < n; k++) {
    b.correct(corr[2 * k], corr[2 * k + 1]);
    put(b.tick(k, nullptr).out, joints + (size_t)k * KILO_JOINT_COUNT);
  }
}
}
