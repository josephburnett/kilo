// A made recording into a file (made_recording.h).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "made_recording.h"
#include "power/battery.h"

int main(int argc, char** argv) {
  // (... [session] [map FILE]: the map as he would save it at the end, into FILE)
  const bool session = argc >= 6 && strcmp(argv[5], "session") == 0;
  const char* map_to = argc == (session ? 8 : 7) && strcmp(argv[argc - 2], "map") == 0 ? argv[argc - 1] : nullptr;
  if ((argc != 5 && !session && map_to == nullptr) || (argc > (session ? 6 : 5) && map_to == nullptr) || (strcmp(argv[3], "exact") != 0 && strcmp(argv[3], "his") != 0)) {
    fprintf(stderr, "made-recording NAME SEED exact|his FILE [session] [map FILE]; the names:");
    for (const char* n : made::kNames) fprintf(stderr, " %s", n);
    fprintf(stderr, "\n");
    return 2;
  }
  static const kilo::state::Body body(kilo::power::spec_moves());
  const made::Which which{argv[1], (uint32_t)atoi(argv[2]), strcmp(argv[3], "his") == 0};
  made::Made m;
  std::vector<uint8_t> b, map;
  if (which.make(body, &m)) {
    made::How how;
    how.session = session, how.map_after = map_to != nullptr ? &map : nullptr;
    b = made::recording_of(m, which.mark(), body, how);
  }
  if (FILE* to = !b.empty() && map_to != nullptr ? fopen(map_to, "wb") : nullptr) {
    fwrite(map.data(), 1, map.size(), to);
    fclose(to);
  }
  FILE* f = b.empty() ? nullptr : fopen(argv[4], "wb");
  if (f == nullptr) {
    fprintf(stderr, b.empty() ? "no such run\n" : "the file cannot be written\n");
    return 1;
  }
  const bool ok = fwrite(b.data(), 1, b.size(), f) == b.size();
  return fclose(f) == 0 && ok ? 0 : 1;
}
