// The board's core and the mind's copy of it (state/board_head.cpp) over a recording's inputs, a tick at a time, as a
// program that needs no library: so that it can be built with the whole numbers of the Pi (a 32-bit long, enums as short as
// they fit) as with this machine's. tests/board_arith.py gives both the same inputs and compares what
// they put out, to the bit. What this machine's build does against the board's own chip: kilo.logs.board.
//
//   in    an op a time: how many bytes follow, which op, and them
//   out   an Out a TICK
#include <stddef.h>
#include "state/board_head.cpp"

inline void* operator new(size_t, void* at) noexcept { return at; }

namespace {

enum Op : uint8_t { START, EPOCH, FRAME, TICK };
struct Tick {
  int16_t pitch, roll, rate_pitch, rate_roll, rate_yaw, gz;
  uint16_t batt_counts, bg_counts;
  uint8_t imu, agrees, batt_valid, bg_valid;
};
struct Out {
  int16_t joint[DRIVEN_COUNT], corr[2], ref[2], head[3];
  uint16_t counts[JOINT_COUNT], batt_mv;
  uint8_t mode, limited, support, given;
};

long sys(long n, long a, const void* b, unsigned long c) {
  long r;
#ifdef __i386__
  __asm__ volatile("int $0x80" : "=a"(r) : "a"(n == 0 ? 3 : n == 1 ? 4 : 1), "b"(a), "c"(b), "d"(c) : "memory");
#else
  __asm__ volatile("syscall" : "=a"(r) : "a"(n == 2 ? 60 : n), "D"(a), "S"(b), "d"(c) : "rcx", "r11", "memory");
#endif
  return r;
}
[[noreturn]] void leave(int code) {
  for (;;) sys(2, code, nullptr, 0);
}

template <long kFile, unsigned long kSize>
struct Pipe {
  uint8_t b[kSize];
  unsigned long at = 0, n = 0;
  bool take(void* to, unsigned long want) {
    uint8_t* o = (uint8_t*)to;
    for (; want > 0; want--) {
      if (at == n) {
        const long got = sys(0, kFile, b, kSize);
        if (got <= 0) return false;
        at = 0, n = (unsigned long)got;
      }
      *o++ = b[at++];
    }
    return true;
  }
  void flush() {
    for (unsigned long k = 0; k < n;) {
      const long put = sys(1, kFile, b + k, n - k);
      if (put <= 0) leave(3);
      k += (unsigned long)put;
    }
    n = 0;
  }
  void give(const void* from, unsigned long len) {
    if (n + len > kSize) flush();
    memcpy(b + n, from, len);
    n += len;
  }
};
Pipe<0, 65536> in;
Pipe<1, 65536> out;
board::Body body;
alignas(8) uint8_t head_at[sizeof(kilo::state::BoardHead)];

void run() {
  auto& head = *new (head_at) kilo::state::BoardHead();
  board::body_init(body, nullptr, true, 0);
  for (uint8_t len, op, p[255]; in.take(&len, 1);) {
    if (!in.take(&op, 1) || !in.take(p, len)) leave(4);
    if (op == START) {  // (tick, epoch)
      uint16_t tick;
      memcpy(&tick, p, 2);
      board::body_init(body, nullptr, true, p[2]);
      body.tick = tick;
      head = kilo::state::BoardHead();
      head.at_tick(tick);
      head.epoch(p[2]);
    } else if (op == EPOCH) {
      if (p[0] != body.epoch) board::body_epoch_bump(body), body.epoch = p[0];
      head.epoch(p[0]);
    } else if (op == FRAME) {
      const uint8_t* m = p + 1;
      board::body_link_frame(body);
      if (p[0] == KILO_MSG_POSE) {
        kilo_pose_t k;
        memcpy(&k, m, sizeof k);
        head.pose(k);
        k.flags &= (uint8_t)~KILO_POSE_OLD_FLAGS;
        board::body_pose(body, (const uint8_t*)&k);
      } else if (p[0] == KILO_MSG_SET_POSTURE) {
        kilo_set_posture_t k;
        memcpy(&k, m, sizeof k);
        head.posture(k);
        board::body_goal_posture(body, k.epoch, k.posture, k.transition_ticks, k.flags);
      } else if (p[0] == KILO_MSG_SET_HEAD) {
        kilo_set_head_t k;
        memcpy(&k, m, sizeof k);
        head.head(k);
        board::body_goal_head(body, m);
      } else if (p[0] == KILO_MSG_SET_BALANCE) {
        board::body_goal_balance(body, m);
      }
    } else {
      Tick t;
      memcpy(&t, p, sizeof t);
      board::TickIn i = {};
      i.imu = t.imu;
      i.att.pitch = t.pitch, i.att.roll = t.roll, i.att.gz = t.gz, i.att.agrees = t.agrees;
      i.att.rate_pitch = t.rate_pitch, i.att.rate_roll = t.rate_roll, i.att.rate_yaw = t.rate_yaw;
      i.batt_valid = t.batt_valid, i.batt_counts = t.batt_counts, i.bg_valid = t.bg_valid, i.bg_counts = t.bg_counts;
      Out o;
      memset(&o, 0, sizeof o);
      board::body_tick(body, i, o.counts);
      head.corrects(body.bal.ax[board::BAL_ROLL].corr, body.bal.ax[board::BAL_PITCH].corr);
      head.step();
      for (int k = 0; k < (int)DRIVEN_COUNT; k++) o.joint[k] = body.arb.out[k];
      for (int a = 0; a < 2; a++) o.corr[a] = body.bal.ax[a].corr;
      for (int a = 0; a < 2; a++) o.ref[a] = body.bal.ref[a];
      for (int k = 0; k < 3; k++) o.head[k] = head.a16(k), o.given = (uint8_t)(o.given | (head.given(k) ? 1 << k : 0));
      o.batt_mv = board::battery_mv(body.batt);
      o.mode = board::body_mode(body), o.limited = body.arb.limited, o.support = board::body_support(body);
      out.give(&o, sizeof o);
    }
  }
  out.flush();
}

}  // namespace

extern "C" {
void* memcpy(void* to, const void* from, size_t n) {
  for (size_t k = 0; k < n; k++) ((uint8_t*)to)[k] = ((const uint8_t*)from)[k];
  return to;
}
void* memmove(void* to, const void* from, size_t n) {
  if (to <= from) return memcpy(to, from, n);
  while (n-- > 0) ((uint8_t*)to)[n] = ((const uint8_t*)from)[n];
  return to;
}
void* memset(void* to, int v, size_t n) {
  for (size_t k = 0; k < n; k++) ((uint8_t*)to)[k] = (uint8_t)v;
  return to;
}
int memcmp(const void* a, const void* b, size_t n) {
  for (size_t k = 0; k < n; k++)
    if (((const uint8_t*)a)[k] != ((const uint8_t*)b)[k]) return ((const uint8_t*)a)[k] - ((const uint8_t*)b)[k];
  return 0;
}
void board_arith_entry() {
  run();
  leave(0);
}
}
#ifdef __i386__
__asm__(".globl _start\n_start:\n  and $-16, %esp\n  call board_arith_entry\n");
#else
__asm__(".globl _start\n_start:\n  and $-16, %rsp\n  call board_arith_entry\n");
#endif
