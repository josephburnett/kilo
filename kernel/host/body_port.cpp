#include "body_port.h"
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

namespace kilo {

namespace {

constexpr uint32_t kMaxFds = 16;
constexpr uint32_t kFlagWall = 1;

uint64_t machine_us() {
  MonotonicClock c;
  return c.now_us();
}

// The program is little-endian on every host it builds for (x86, ARM), as the protocol's structs assume.
struct __attribute__((packed)) Ask {
  uint64_t now_us, want_us;
  uint32_t n;
};
struct __attribute__((packed)) Answer {
  uint64_t now_us, next_us;
  uint32_t flags, n;
};

}  // namespace

void RealPort::wait(const struct pollfd* sockets, uint32_t n) {
  struct pollfd p[kMaxFds];
  uint32_t np = 0;
  p[np++] = {serial_.fd(), POLLIN, 0};
  for (uint32_t i = 0; i < n && np < kMaxFds; i++) p[np++] = sockets[i];
  poll(p, np, (int)(kPassUs / 1000u));
}

bool LockstepPort::open(const char* path) {
  struct sockaddr_un a;
  memset(&a, 0, sizeof a);
  a.sun_family = AF_UNIX;
  if (strlen(path) >= sizeof a.sun_path) {
    snprintf(error_, sizeof error_, "%s: too long for a Unix socket's name", path);
    return false;
  }
  strcpy(a.sun_path, path);
  fd_ = socket(AF_UNIX, SOCK_STREAM, 0);
  if (fd_ < 0 || connect(fd_, (struct sockaddr*)&a, sizeof a) != 0) {
    snprintf(error_, sizeof error_, "connect %s: %s", path, strerror(errno));
    close();
    return false;
  }
  if (!take(&now_, sizeof now_)) {
    snprintf(error_, sizeof error_, "%s: the body gave no time", path);
    return false;
  }
  next_ = now_;
  wall_last_ = machine_us();
  return true;
}

void LockstepPort::close() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
}

// n bytes from the body, however long it computes; false when it is gone.
bool LockstepPort::take(void* out, size_t n) {
  uint8_t* p = (uint8_t*)out;
  while (fd_ >= 0 && n > 0) {
    ssize_t r = ::recv(fd_, p, n, 0);
    if (r < 0 && errno == EINTR) continue;
    if (r <= 0) close();
    else {
      p += r;
      n -= (size_t)r;
    }
  }
  return fd_ >= 0;
}

int32_t LockstepPort::read(uint8_t* buf, uint32_t n) {
  if (rx_.empty()) return fd_ >= 0 ? 0 : -1;
  if (n > rx_.size()) n = (uint32_t)rx_.size();
  memcpy(buf, rx_.data(), n);
  rx_.erase(rx_.begin(), rx_.begin() + n);
  return (int32_t)n;
}

int32_t LockstepPort::write(const uint8_t* buf, uint32_t n) {
  if (fd_ < 0) return -1;
  if (n > tx_free()) n = tx_free();
  tx_.insert(tx_.end(), buf, buf + n);
  return (int32_t)n;
}

// Wait on the laptop's sockets for as long as the pass may take, and let no more time pass than did: a pass
// that computed for longer than that makes the run slower, never makes up for it.
void LockstepPort::keep_to_the_wall(const struct pollfd* sockets, uint32_t n, uint64_t* want) {
  const uint64_t until = wall_last_ + (*want - now_);
  uint64_t at = machine_us();
  if (at < until) {
    struct pollfd p[kMaxFds];
    uint32_t np = 0;
    for (; np < n && np < kMaxFds; np++) p[np] = sockets[np];
    struct timespec left = {0, (long)((until - at) * 1000u)};
    ppoll(p, np, &left, nullptr);
    at = machine_us();
    if (at < until) *want = now_ + (at > wall_last_ ? at - wall_last_ : 1u);
  }
  wall_last_ = at;
}

void LockstepPort::wait(const struct pollfd* sockets, uint32_t n) {
  if (fd_ < 0) return;
  uint64_t want = now_ + kPassUs;
  if (wall_) keep_to_the_wall(sockets, n, &want);
  if (tx_.empty() && want < next_) {
    now_ = want;
    return;
  }
  Ask ask = {now_, want, (uint32_t)tx_.size()};
  std::vector<uint8_t> out((const uint8_t*)&ask, (const uint8_t*)&ask + sizeof ask);
  out.insert(out.end(), tx_.begin(), tx_.end());
  tx_.clear();
  for (size_t sent = 0; sent < out.size();) {
    ssize_t w = ::send(fd_, out.data() + sent, out.size() - sent, MSG_NOSIGNAL);
    if (w < 0 && errno == EINTR) continue;
    if (w <= 0) return close();
    sent += (size_t)w;
  }
  Answer ans;
  if (!take(&ans, sizeof ans)) return;
  size_t had = rx_.size();
  rx_.resize(had + ans.n);
  if (ans.n > 0 && !take(rx_.data() + had, ans.n)) return;
  now_ = ans.now_us;
  next_ = ans.next_us;
  bool wall = (ans.flags & kFlagWall) != 0;
  if (wall && !wall_) wall_last_ = machine_us();
  wall_ = wall;
}

}  // namespace kilo
