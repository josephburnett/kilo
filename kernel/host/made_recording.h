// A recording made of a named run (made_scene.h named()): the body link's frames of the run and its pictures through the real
// workers of sight and the recorder, as blocks the tools read like any other (kilo.logs). A MARK says which run it is, so
// that whoever reads it can ask the scene for the truth: `made scene=walk seed=3 seen=his`.
//
//   build/made-recording NAME SEED exact|his FILE     exact: a perfect camera; his: blurred, noisy and a row at a time (Seeing::his())
//
// Its clock stands still while a stage runs: the times in its TIMING records are 0.
#ifndef KILO_HOST_MADE_RECORDING_H
#define KILO_HOST_MADE_RECORDING_H
#include <stdint.h>
#include <string>
#include <vector>
#include "made_scene.h"

namespace made {

struct Which {
  std::string scene;
  uint32_t seed = 1;
  bool his = false;
  std::string mark() const;
  // Of a MARK's text; false: not a made recording's.
  static bool of(const std::string& mark, Which* out);
  bool make(const kilo::state::Body& body, Made* out) const;
};
// session: with a sight session on from its first picture, so that every working picture is in it. Empty: no such name.
std::vector<uint8_t> recording_of(const Which& which, const kilo::state::Body& body, bool session = false);

}  // namespace made

#endif
