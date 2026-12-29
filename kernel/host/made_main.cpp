// A made recording into a file (made_recording.h).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "made_recording.h"
#include "power/battery.h"

int main(int argc, char** argv) {
  const bool session = argc == 6 && strcmp(argv[5], "session") == 0;
  if ((argc != 5 && !session) || (strcmp(argv[3], "exact") != 0 && strcmp(argv[3], "his") != 0)) {
    fprintf(stderr, "made-recording NAME SEED exact|his FILE [session]; the names:");
    for (const char* n : made::kNames) fprintf(stderr, " %s", n);
    fprintf(stderr, "\n");
    return 2;
  }
  static const kilo::state::Body body(kilo::power::spec_moves());
  const std::vector<uint8_t> b = made::recording_of({argv[1], (uint32_t)atoi(argv[2]), strcmp(argv[3], "his") == 0}, body, session);
  FILE* f = b.empty() ? nullptr : fopen(argv[4], "wb");
  if (f == nullptr) {
    fprintf(stderr, b.empty() ? "no such run\n" : "the file cannot be written\n");
    return 1;
  }
  const bool ok = fwrite(b.data(), 1, b.size(), f) == b.size();
  return fclose(f) == 0 && ok ? 0 : 1;
}
