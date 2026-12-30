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
// How a run is recorded.
struct How {
  bool session = false;                 // a sight session is on from its first picture: every working picture is in it
  uint32_t dark_from = 0, dark_to = 0;  // the frames from the one to the other show nothing: a hand over the lens
  // The camera's sensor takes the mind's settings, and the scene is lit by them (made_scene.h shot_by): the loop of
  // [loops.light] is in the run. false: its registers are read only, and every frame is exposed as the scene's Seeing says.
  bool sets = false;
  double own_gain = 1;                  // the gain its own automatics have it at (and Seeing's exposure), until the mind sets it
  const std::vector<uint8_t>* map = nullptr;  // the map he begins with, as the card's file has it (map/store.h); null: none
  std::vector<uint8_t>* map_after = nullptr;  // takes the map as he would save it at the end
  bool blind = false;                   // no camera: only what the link carried is recorded (for whoever reads the board's streams alone)
};
// A run through the workers of sight and the recorder: its blocks, back to back. mark: the MARK it begins with.
std::vector<uint8_t> recording_of(Made& m, const std::string& mark, const kilo::state::Body& body, const How& how = How());
// ... of a named one. Empty: no such name.
std::vector<uint8_t> recording_of(const Which& which, const kilo::state::Body& body, bool session = false);

}  // namespace made

#endif
