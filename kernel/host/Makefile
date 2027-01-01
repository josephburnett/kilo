# The mind core on the Linux host: the kilo-mind-host program, the unit
# tests, and a freestanding build that proves the core needs nothing from
# libc or libstdc++ beyond memcpy/memset/memcmp and from libm beyond the
# engine's float functions (what Circle gives).
#
#   make              build/kilo-mind-host, build/walk-demo
#   make core         the mind's code as a library for the laptop: build/libkilocore.so, -frozen.so; the board's: libkiloboard.so, -frozen.so
#   make check        unit tests (sanitizers; the frozen model, but test_requirements the live one, and the made rooms on both)
#   make bench        the engine's cost per tick, the Noise handshake's (no sanitizers)
#   make freestanding the core built and linked with -ffreestanding -nostdlib
#
# kernel/host/test.sh runs all three and the program against its virtual bodies. It builds with `make all core
# tests benches freestanding`, which makes only what changed, and runs the tests itself, many at once.

KERNEL := ..
REPO := ../..
include $(KERNEL)/mind/sources.mk

CXX ?= g++
CC ?= gcc
PYTHON ?= python3
B := build
# The protocol's headers, Python and vectors, from the spec.
PROTOCOL := $(REPO)/protocol
include $(PROTOCOL)/gen.mk

WARN := -Wall -Wextra -Werror
# -ffp-contract=off: no fused multiply-add, so the solver's look-ahead
# matches what next() then computes (as on the Cortex-A7, which has FMA). -fno-math-errno: sqrtf is an instruction, not a libm call.
FPFLAGS := -ffp-contract=off -fno-math-errno
CXXFLAGS := -std=c++17 $(WARN) -O2 -fno-exceptions -fno-rtti $(FPFLAGS) -I$(KERNEL)/mind -I.
CFLAGS := -std=c99 $(WARN) -O2
SAN := -fsanitize=address,undefined -fno-sanitize-recover=all -g

CORE_CXX := $(filter %.cpp,$(MIND_SRCS))
CORE_C := $(filter %.c,$(MIND_SRCS))
HOST_SRCS := main.cpp body_port.cpp posix.cpp baud.cpp
TESTS := test_fmt test_frames test_link test_names test_engine test_walker
# What Kilo needs of the live model (the others are built on the frozen one: below).
TESTS += test_requirements
# What he may be asked by what he has been shown to do (limits/).
TESTS += test_limits
# The Noise layer's known answers (tests/gen_noise_vectors.py; test.sh checks they are current).
NOISE_VECTORS := tests/noise_vectors.txt

# The laptop interface: POSIX sockets for --listen, its
# unit tests, and the build id STATUS reports (kernel/build-id.mk, as
# kernel/Makefile's KILO_BUILD).
HOST_SRCS += net_posix.cpp
TESTS += test_host
BUILD_ID_FILE := $(B)/mind-build-id
include $(KERNEL)/build-id.mk
MIND_BUILD := $(BUILD_ID)
$(B)/obj/host/main.o: CXXFLAGS += -DKILO_MIND_BUILD=0x$(MIND_BUILD)
# --authorized-keys' default: this checkout's key list, the one the Circle kernel builds in.
$(B)/obj/host/main.o: CXXFLAGS += -DKILO_AUTHORIZED_KEYS='"$(abspath $(KERNEL)/keys/authorized_keys)"'
$(B)/obj/host/main.o: $(B)/mind-build-id

# Body flashing: the image, CRC-32, manifest and the
# STK500 flasher against a scripted optiboot, and the host channel's flash
# messages (the core sources are in mind/sources.mk).
TESTS += test_flash
# The mind's kernel onto its SD card (UPDATE_*): the updater against an in-memory card.
TESTS += test_update
# Tricks, perception, behaviour, remote and the Mind (their block is at the end;
# TESTS must be complete here, before `check:` reads it for its prerequisites).
TESTS += test_tricks test_perception test_behaviour test_remote test_mind
# The flight recorder (record/): its blocks, the recorder in the Mind, what the RAM log keeps, the card saver.
TESTS += test_record
# The recording read back (record/reader.h): what the recorder wrote, old versions, damage, the picture filter.
TESTS += test_reader
# The card saver's hand-over between two real threads (the Pi's two cores), under ThreadSanitizer (its rule below;
# run with address randomisation off: ThreadSanitizer cannot map its shadow beside a randomised layout here).
TESTS += test_card_hand
# The mDNS responder (net/mdns.h): what it answers, to whom, its probes and announcements.
TESTS += test_mdns
# Light sleep (power/): A7 then 30 s of nothing, waking, the network policy, the battery trend.
TESTS += test_power
# The distance guard and the alive layer (guard/, behaviour/alive): a walk at a wall in the Mind.
TESTS += test_guard
# Kilo's sounds (sound/): the renderer, the player, the events' hooks in the Mind, SOUND over the host channel.
TESTS += test_sound
# The eye signals (signal/): the eye language, its priorities over the guard, SET_EYES, the Mind's call sites.
TESTS += test_signal
# The camera (camera/): which buffer does what, the packing, its state, and a frame over the host channel.
TESTS += test_camera
# The stages and the worker that runs them (stream/, vision/stages.h, vision/worker.h), their records and what
# is dropped when there is no room.
TESTS += test_vision
# What he senses and makes of it, whole in the recording: how still, how far off (tests/check_senses.py: with the board).
TESTS += test_senses
# His sources against each other (cross/, learn/lag.h): made motions with known errors, and a recording of one.
TESTS += test_cross
# The sensor's registers through the worker, in the recording; the loop that sets them, against a made room and sensor.
TESTS += test_exposure test_light
# The picture's own motion (vision/self_motion): made pictures moved by known amounts, at both sizes.
TESTS += test_self_motion
# Where the camera is and what it sees (state/view.h), and the made runs and rooms the tests of sight stand on. MADE_TESTS: the
# tests that use those (made_run.h, made_scene.h).
MADE_TESTS := test_made test_map
TESTS += test_made
# The front half of sight (vision/points.h, follow.h) on made runs, each track held to the truth.
MADE_TESTS += test_points test_follow
TESTS += test_points test_follow
# Where he is and the map (map/): made rooms and paths with exact truth, and what he says of them held against it.
TESTS += test_map
# The whole of sight: made pictures through both workers into a recording, held against the run's truth; the estimator
# over that recording again; the map across a restart.
MADE_TESTS += test_sight
TESTS += test_sight
# The whole of sight in a dim made room, the sensor left as it stood and set by the mind ([loops.light]).
MADE_TESTS += test_dim
TESTS += test_dim
# The exploring mode: the whole mind in made rooms he moves through by himself (tests/explore_rig.h), the grid and the choices
# against truth.
MADE_TESTS += test_explore
TESTS += test_explore
# The neck learned from his pictures (learn/neck.h): the head's slow sweep in a made room, drawn with another neck than the model's.
MADE_TESTS += test_neck
TESTS += test_neck
# The floor's echo learned from his readings (learn/floor.h): the slow nod on a made floor, heard by a sensor with another rule than the model's.
MADE_TESTS += test_floor
TESTS += test_floor
# Kilo measures himself (measure/): the script, its poses' safety, its sweeps on the model, C5 twice in the Mind.
TESTS += test_measure
# The state estimate and the intents (intent/): the estimate and the steps on their own, B6 and A7 in the Mind.
TESTS += test_intent
# The original firmware's skills as engine moves (engine/skill.h): the conversion, the prediction, the keys, a play each.
TESTS += test_skills
# What the recordings teach (learn/): made walks and runs with known numbers in them.
TESTS += test_learn
# ... and the fit of the model by the dynamics (learn/fit.h), on the library's double-precision objects.
TESTS += test_fit

.PHONY: all check bench freestanding clean tests benches list-tests
all: $(B)/kilo-mind-host $(B)/walk-demo

# ---- the frozen model (protocol/frozen_model.toml) --------------------------------------
# The unit tests and the libraries' -frozen.so are built on the frozen model: the protocol header generated
# from the spec with the frozen [model] (protocol/gen.py --frozen; the same guard as the live header, so
# included first it is the only one). They test the code's properties on a body that does not change as
# Kilo learns his own; tests/test_requirements.cpp tests what Kilo needs of the live model.
FROZEN_H := $(B)/frozen/kilo_protocol.h
FROZEN := -include $(FROZEN_H) -DKILO_MODEL_FROZEN
FROZEN_CXX := $(FROZEN) -include $(B)/frozen/kilo_model.h
# (gen.py leaves an unchanged header alone, so what includes it is rebuilt only when it changed.)
$(FROZEN_H): $(B)/frozen/made
	@:
$(B)/frozen/made: $(wildcard $(PROTOCOL)/*.toml) $(PROTOCOL)/gen.py $(PROTOCOL)/py/kilo_spec.py
	@mkdir -p $(dir $@)
	$(PYTHON) $(PROTOCOL)/gen.py --frozen $(dir $@)
	@touch $@

# ---- the program ----------------------------------------------------------
CORE_OBJS := $(CORE_CXX:%.cpp=$(B)/obj/%.o) $(CORE_C:%.c=$(B)/obj/%.o)
HOST_OBJS := $(HOST_SRCS:%.cpp=$(B)/obj/host/%.o)

# As kernel/Makefile builds it (the results are the same at any level: whole numbers).
$(B)/obj/mind/vision/%.o: CXXFLAGS += -O3
$(B)/frz/mind/vision/%.o: CXXFLAGS += -O3
$(B)/obj/%.o: $(KERNEL)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -MMD -MP -c $< -o $@
$(B)/obj/%.o: $(KERNEL)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@
$(B)/obj/host/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -MMD -MP -c $< -o $@

$(B)/kilo-mind-host: $(CORE_OBJS) $(HOST_OBJS) $(B)/obj/gen/sounds.gen.o
	$(CXX) $^ -o $@

# Kilo's sounds: kernel/sounds/*.wav packed as kernel/Makefile packs them, for
# kilo-mind-host's sound list (the tool runs every build and rewrites the table only when it changed).
# KILO_SOUNDS_DIR (as kernel/Makefile's, but absolute or relative to kernel/host): another directory of .wav files.
KILO_SOUNDS_DIR ?= $(KERNEL)/sounds
SOUNDS_GEN := $(B)/gen/sounds.gen.cpp
.PHONY: kilo-sounds
kilo-sounds:
	@:
$(SOUNDS_GEN): kilo-sounds
	@mkdir -p $(dir $@)
	@$(PYTHON) $(KERNEL)/tools/pack_sounds.py "$(KILO_SOUNDS_DIR)" $@ --shown-as "$(if $(filter $(KERNEL)/sounds,$(KILO_SOUNDS_DIR)),kernel/sounds,$(KILO_SOUNDS_DIR))"
$(B)/obj/gen/sounds.gen.o: $(SOUNDS_GEN)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

# The walk against the virtual body (kernel/host/test.sh).
$(B)/walk-demo: $(CORE_OBJS) $(B)/obj/host/walk_demo.o $(B)/obj/host/body_port.o $(B)/obj/host/posix.o $(B)/obj/host/baud.o
	$(CXX) $^ -o $@

# ---- the core as a library the laptop loads (core/core.h; tools/kilo/core) ------------------------
# `make core` builds both: on the live model, and on the frozen one for the Python tests. Position-
# independent objects of their own; nothing of it is in the Pi's image.
# The model again in double precision, for the laptop's fits (core/exact.cpp) and the trick dynamics
# (mind/sim, core/play.cpp): the same sources, compiled into a namespace of their own.
EXACT_SRCS := mind/planner/model.cpp mind/engine/rest.cpp mind/tricks/model.cpp mind/tricks/gate.cpp mind/perception/stillness.cpp \
              mind/util/fmt.cpp mind/sim/dynamics.cpp mind/sim/rigid.cpp mind/measure/script.cpp mind/learn/fit.cpp mind/learn/numbers.cpp mind/learn/stats.cpp
# The reader of recordings, beside their writer: only the laptop reads them.
READER_SRCS := mind/record/reader.cpp mind/record/plays.cpp mind/record/old_text.cpp mind/record/private.cpp
# What his recordings teach the model (mind/learn): on the laptop, over a recording.
LEARN_SRCS := $(filter-out mind/learn/fit.cpp,$(patsubst $(KERNEL)/%,%,$(wildcard $(KERNEL)/mind/learn/*.cpp)))
DBL := -DKILO_PLANNER_DOUBLE -Dkilo=kilo_exact
LIB_OBJS := $(CORE_CXX:%.cpp=$(B)/pic/%.o) $(CORE_C:%.c=$(B)/pic/%.o) $(B)/pic/host/core/core.o $(B)/pic/host/core/sense.o $(B)/pic/host/core/replay.o $(B)/pic/host/core/asked.o $(B)/pic/host/core/moves.o \
            $(B)/pic/dbl/host/core/exact.o $(B)/pic/dbl/host/core/play.o $(B)/pic/dbl/host/core/board_loop.o $(B)/pic/dbl/host/core/fit.o $(EXACT_SRCS:%.cpp=$(B)/pic/dbl/%.o) \
            $(READER_SRCS:%.cpp=$(B)/pic/%.o) $(B)/pic/host/core/recording.o $(B)/pic/host/core/falls.o $(B)/pic/host/core/run_card.o \
            $(LEARN_SRCS:%.cpp=$(B)/pic/%.o) $(B)/pic/host/core/learn.o $(B)/pic/host/core/learn_pack.o $(B)/pic/host/core/learn_play.o $(B)/pic/host/core/learn_loops.o $(B)/pic/host/core/learn_score.o $(B)/pic/host/core/learn_waits.o $(B)/pic/host/core/cross.o $(B)/pic/host/core/tracks.o $(B)/pic/host/core/atlas.o \
            $(B)/pic/host/made_run.o $(B)/pic/host/made_scene.o $(B)/pic/host/made_recording.o
FRZ_OBJS := $(LIB_OBJS:$(B)/pic/%=$(B)/frz/%)
PIC := -fPIC -fno-semantic-interposition
# What the laptop read of the headers' structs (tools/kilo/core/header.py), checked by the compiler in both
# precisions: a struct laid out otherwise there does not build.
HEADER_PY := $(REPO)/tools/kilo/core/header.py
LAYOUT := $(B)/gen/layout.cpp
LAYOUT_OBJS := $(B)/pic/gen/layout.o $(B)/pic/dbl/gen/layout.o
$(LAYOUT): $(HEADER_PY) core/core.h core/recording.h core/learn.h core/cross.h core/tracks.h core/atlas.h $(PROTOCOL)/c/kilo_model.h $(addprefix $(KERNEL)/mind/,record/reader.h record/old_text.h planner/model.h)
	$(PYTHON) $(HEADER_PY) core $@
	@touch $@
$(LAYOUT_OBJS): $(LAYOUT)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@
$(B)/pic/dbl/% $(B)/frz/dbl/%: CXXFLAGS += $(DBL)
$(B)/pic/dbl/host/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(PIC) -MMD -MP -c $< -o $@
$(B)/pic/dbl/%.o: $(KERNEL)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(PIC) -MMD -MP -c $< -o $@
$(B)/frz/dbl/host/%.o: %.cpp $(FROZEN_H)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(FROZEN_CXX) $(PIC) -MMD -MP -c $< -o $@
$(B)/frz/dbl/%.o: $(KERNEL)/%.cpp $(FROZEN_H)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(FROZEN_CXX) $(PIC) -MMD -MP -c $< -o $@
$(B)/pic/host/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(PIC) -MMD -MP -c $< -o $@
$(B)/pic/%.o: $(KERNEL)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(PIC) -MMD -MP -c $< -o $@
$(B)/pic/%.o: $(KERNEL)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(PIC) -MMD -MP -c $< -o $@
$(B)/frz/host/%.o: %.cpp $(FROZEN_H)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(FROZEN_CXX) $(PIC) -MMD -MP -c $< -o $@
$(B)/frz/%.o: $(KERNEL)/%.cpp $(FROZEN_H)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(FROZEN_CXX) $(PIC) -MMD -MP -c $< -o $@
$(B)/frz/%.o: $(KERNEL)/%.c $(FROZEN_H)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(FROZEN) $(PIC) -MMD -MP -c $< -o $@
$(B)/libkilocore.so: $(LIB_OBJS) $(LAYOUT_OBJS)
	$(CXX) -shared -Wl,--no-undefined $^ -o $@
$(B)/libkilocore-frozen.so: $(FRZ_OBJS)
	$(CXX) -shared -Wl,--no-undefined $^ -o $@
# The board's own core on the laptop, a library as well (body/test/virtual_board.h), on either model: his servos'
# zeros are compiled in, so a board on the frozen body is a build of its own.
BODY_DIR := $(REPO)/body
BOARD_OBJS := $(patsubst $(BODY_DIR)/%.cpp,$(B)/board/%.o,$(wildcard $(BODY_DIR)/src/core/*.cpp) \
                $(addprefix $(BODY_DIR)/test/,virtual_board.cpp board_replay.cpp fake_link_hal.cpp)) \
              $(patsubst $(BODY_DIR)/%.c,$(B)/board/%.o,$(wildcard $(BODY_DIR)/src/proto/*.c)) $(B)/board/layout.o $(B)/board/board_main.o
FRZ_BOARD_OBJS := $(BOARD_OBJS:$(B)/board/%=$(B)/frz-board/%)
$(B)/board/%.o: $(BODY_DIR)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) -std=c++17 $(WARN) -O2 -fPIC -MMD -MP -c $< -o $@
$(B)/board/%.o: $(BODY_DIR)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -fPIC -MMD -MP -c $< -o $@
$(B)/frz-board/%.o: $(BODY_DIR)/%.cpp $(FROZEN_H)
	@mkdir -p $(dir $@)
	$(CXX) -std=c++17 $(WARN) $(FROZEN) -O2 -fPIC -MMD -MP -c $< -o $@
$(B)/frz-board/%.o: $(BODY_DIR)/%.c $(FROZEN_H)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(FROZEN) -fPIC -MMD -MP -c $< -o $@
$(B)/board/layout.cpp: $(HEADER_PY) $(BODY_DIR)/test/virtual_board.h
	$(PYTHON) $(HEADER_PY) board $@
	@touch $@
$(B)/board/layout.o $(B)/frz-board/layout.o: $(B)/board/layout.cpp
	@mkdir -p $(dir $@)
	$(CXX) -std=c++17 $(WARN) -fPIC -I$(BODY_DIR)/test -c $< -o $@
$(B)/board/board_main.o: core/board_main.cpp
	@mkdir -p $(dir $@)
	$(CXX) -std=c++17 $(WARN) -O2 -fPIC -MMD -MP -c $< -o $@
$(B)/frz-board/board_main.o: core/board_main.cpp $(FROZEN_H)
	@mkdir -p $(dir $@)
	$(CXX) -std=c++17 $(WARN) $(FROZEN) -O2 -fPIC -MMD -MP -c $< -o $@
$(B)/libkiloboard.so: $(BOARD_OBJS)
$(B)/libkiloboard-frozen.so: $(FRZ_BOARD_OBJS)
$(B)/libkiloboard.so $(B)/libkiloboard-frozen.so:
	$(CXX) -shared -Wl,--no-undefined -Wl,-Bsymbolic $^ -o $@
.PHONY: core
core: $(B)/made-recording $(B)/libkilocore.so $(B)/libkilocore-frozen.so $(B)/libkiloboard.so $(B)/libkiloboard-frozen.so

# ---- unit tests (sanitizers, own objects, the frozen model) ----------------------------------
# (The recorder's tests read what it wrote with the reader, record/reader.h.)
SAN_OBJS := $(CORE_CXX:%.cpp=$(B)/san/%.o) $(CORE_C:%.c=$(B)/san/%.o) $(READER_SRCS:%.cpp=$(B)/san/%.o) $(LEARN_SRCS:%.cpp=$(B)/san/%.o)

$(B)/san/%.o: $(KERNEL)/%.cpp $(FROZEN_H)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(FROZEN_CXX) $(SAN) -O1 -MMD -MP -c $< -o $@
$(B)/san/%.o: $(KERNEL)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(SAN) -O1 -MMD -MP -c $< -o $@
$(B)/test_card_hand: tests/test_card_hand.cpp $(KERNEL)/mind/record/card_hand.cpp
	$(CXX) $(CXXFLAGS) -fsanitize=thread -g -O1 -MMD -MP $^ -o $@ -pthread
# The made runs and rooms (made_run.h, made_scene.h) and recordings of them (made_recording.h): a ray a pixel, so as fast as the
# compiler has it, no sanitizers.
MADE_SRCS := made_run.cpp made_scene.cpp made_recording.cpp
MADE_OBJS := $(MADE_SRCS:%.cpp=$(B)/made/%.o)
$(B)/made/%.o: %.cpp $(FROZEN_H)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(FROZEN_CXX) -O3 -fno-trapping-math -MMD -MP -c $< -o $@
# (The tests on them go through whole runs of pictures: on the library's optimised objects, not the sanitized ones.)
FAST_OBJS := $(CORE_CXX:%.cpp=$(B)/frz/%.o) $(CORE_C:%.c=$(B)/frz/%.o) $(READER_SRCS:%.cpp=$(B)/frz/%.o) $(LEARN_SRCS:%.cpp=$(B)/frz/%.o)
# The same on the live model, for the laptop: in the library, and as a program that writes a recording.
$(B)/pic/host/made%.o: CXXFLAGS += -O3 -fno-trapping-math
$(B)/made-recording: $(B)/pic/host/made_main.o $(LIB_OBJS)
	$(CXX) $^ -o $@
$(MADE_TESTS:%=$(B)/%): $(B)/%: tests/%.cpp $(MADE_OBJS) $(FAST_OBJS) $(FROZEN_H)
	$(CXX) $(CXXFLAGS) $(FROZEN_CXX) -MMD -MP $< $(MADE_OBJS) $(FAST_OBJS) -o $@
$(B)/%: tests/%.cpp $(SAN_OBJS) $(FROZEN_H)
	$(CXX) $(CXXFLAGS) $(FROZEN_CXX) $(SAN) -O1 -MMD -MP $< $(SAN_OBJS) -o $@
# The made rooms and tables on the live model too (the neck, the lens and the delays as his recordings have them): what
# moves him by sight is held to the body he has. A suite of its own, live_test_explore (LIVE_TESTS), on the library's own
# objects: the mind, the made runs and rooms.
$(B)/live/%: tests/%.cpp $(LIB_OBJS)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -MMD -MP $< $(LIB_OBJS) -o $@
EXACT_TEST_OBJS := $(EXACT_SRCS:%.cpp=$(B)/frz/dbl/%.o) $(B)/frz/mind/proto/crc16.o
$(B)/test_fit: tests/test_fit.cpp $(EXACT_TEST_OBJS) $(FROZEN_H)
	$(CXX) $(CXXFLAGS) $(FROZEN_CXX) $(DBL) -MMD -MP $< $(EXACT_TEST_OBJS) -o $@
# What Kilo needs of the live model: the one unit test on it (the program's objects).
$(B)/test_requirements: tests/test_requirements.cpp $(CORE_OBJS)
	$(CXX) $(CXXFLAGS) -MMD -MP $< $(CORE_OBJS) -o $@

# The JSON vectors flattened to lines a C++ test reads without a JSON parser.
$(B)/vectors.txt: tests/flatten_vectors.py $(wildcard $(PROTOCOL)/vectors/*.json) $(PROTOCOL)/py/kilo_protocol.py
	@mkdir -p $(B)
	$(PYTHON) tests/flatten_vectors.py $(REPO) > $@

LIVE_TESTS := test_explore
tests: $(TESTS:%=$(B)/%) $(LIVE_TESTS:%=$(B)/live/%) $(B)/vectors.txt $(B)/test_noise
list-tests:
	@echo $(TESTS) test_noise $(LIVE_TESTS:%=live_%)
check: tests
	@fail=0; for t in $(TESTS); do \
		run=; [ $$t = test_card_hand ] && run="setarch $$(uname -m) -R"; \
		$$run $(B)/$$t $(B)/vectors.txt || fail=1; done; \
	for t in $(LIVE_TESTS); do $(B)/live/$$t || fail=1; done; \
	$(B)/test_noise $(NOISE_VECTORS) || fail=1; exit $$fail

# ---- the engine's cost per tick (optimised as the kernel is, no sanitizers) --------
$(B)/bench_engine: tests/bench_engine.cpp $(CORE_OBJS)
	$(CXX) $(CXXFLAGS) $< $(CORE_OBJS) -o $@
# The host channel's Noise handshake and records (as the kernel's boot bench).
$(B)/bench_noise: tests/bench_noise.cpp $(CORE_OBJS)
	$(CXX) $(CXXFLAGS) $< $(CORE_OBJS) -o $@
# The flight recorder's per-tick cost and a host pass during a download.
$(B)/bench_walks: tests/bench_walks.cpp $(CORE_OBJS)
	$(CXX) $(CXXFLAGS) $< $(CORE_OBJS) -o $@
# The picture's own motion, a pair of pictures.
$(B)/bench_self_motion: tests/bench_self_motion.cpp $(CORE_OBJS)
	$(CXX) $(CXXFLAGS) $< $(CORE_OBJS) -o $@
# Points and follow, over a made walk (made_scene.h: on the frozen model's objects, as the tests of sight).
$(B)/bench_points: tests/bench_points.cpp $(MADE_OBJS) $(FAST_OBJS) $(FROZEN_H)
	$(CXX) $(CXXFLAGS) $(FROZEN_CXX) -MMD -MP $< $(MADE_OBJS) $(FAST_OBJS) -o $@
# The checks of his sources against each other.
$(B)/bench_cross: tests/bench_cross.cpp $(CORE_OBJS)
	$(CXX) $(CXXFLAGS) $< $(CORE_OBJS) -o $@
benches: $(B)/bench_cross $(B)/bench_engine $(B)/bench_noise $(B)/bench_walks $(B)/bench_self_motion $(B)/bench_points
bench: benches
	$(B)/bench_engine
	$(B)/bench_noise
	$(B)/bench_walks
	$(B)/bench_self_motion
	$(B)/bench_points
	$(B)/bench_cross

# ---- freestanding check -----------------------------------------------------
# Only the compiler's own headers (stdint.h, stddef.h, stdarg.h), no libc's;
# then a static link with -nostdlib against stubs of the allowed functions:
# any other undefined symbol (printf, sqrt, operator new, __cxa_*) fails it.
FREE := -ffreestanding -nostdinc -isystem $(shell $(CXX) -print-file-name=include) -isystem tests/freestanding \
        -fno-stack-protector -fno-pie -fno-asynchronous-unwind-tables -O2 $(WARN) $(FPFLAGS)
FREE_OBJS := $(CORE_CXX:%.cpp=$(B)/free/%.o) $(CORE_C:%.c=$(B)/free/%.o)
# memcpy memmove memset memcmp: circle/util.h. The rest: the toolchain's libm, which
# Circle links (STDLIB_SUPPORT 1), the planner's float functions (planner/fmath.h;
# GCC turns a sinf and a cosf of the same angle into sincosf).
ALLOWED := memcpy memmove memset memcmp sinf cosf sincosf tanf atanf atan2f

# The board's core, as the mind has it, with this machine's whole numbers and with the Pi's (state/board_head.cpp asserts them in
# both builds): a 32-bit long, short enums, Circle's char with a sign. The same program run over the recordings by tests/board_arith.py.
ARITH := -std=c++17 $(FREE) -fno-tree-loop-distribute-patterns -fno-exceptions -fno-rtti -fno-threadsafe-statics \
         -I$(KERNEL)/mind -nostdlib -static -no-pie -MMD -MP
$(B)/board-arith-pi: ARITH += -m32 -fsigned-char -fshort-enums -DKILO_AS_THE_PI
$(B)/board-arith $(B)/board-arith-pi: tests/board_arith.cpp
	@mkdir -p $(B)
	$(CXX) $(ARITH) $< -o $@
.PHONY: arith
arith: $(B)/board-arith $(B)/board-arith-pi

$(B)/free/%.o: $(KERNEL)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) -std=c++17 $(FREE) -fno-exceptions -fno-rtti -fno-threadsafe-statics -I$(KERNEL)/mind -MMD -MP -c $< -o $@
$(B)/free/%.o: $(KERNEL)/%.c
	@mkdir -p $(dir $@)
	$(CC) -std=c99 $(FREE) -MMD -MP -c $< -o $@
$(B)/free/stubs.o: tests/freestanding_stubs.c
	@mkdir -p $(dir $@)
	$(CC) -std=c99 $(FREE) -MMD -MP -c $< -o $@

freestanding: $(FREE_OBJS) $(B)/free/stubs.o
	ld -r -o $(B)/free/core.o $(FREE_OBJS)
	@undef=$$(nm -u $(B)/free/core.o | awk '{print $$2}' | sort -u | tr '\n' ' '); \
	echo "core's undefined symbols: $${undef:-none}"; \
	for s in $$undef; do case " $(ALLOWED) " in *" $$s "*) ;; *) echo "not allowed: $$s"; exit 1;; esac; done
	$(CC) -nostdlib -static -no-pie -Wl,-e,kilo_freestanding_entry $(B)/free/core.o $(B)/free/stubs.o \
	    -o $(B)/free/core.elf
	@echo "freestanding link ok: $(B)/free/core.elf"

clean:
	rm -rf $(B)

-include $(shell find $(B) -name '*.d' 2>/dev/null)

# ---- tricks, perception, behaviour, remote and the Mind ------------
# Perception and behaviour compute in double (util/dmath.h): the drives' arousal decay needs exp, the eyes'
# breathing sin. Circle links libm, which has them.
ALLOWED += exp sin

# ---- finding Kilo by name (net/mdns.h) ----------------------------------------------------
# The responder on a loopback UDP port, for test.sh's `kilo find --ask`.
all: $(B)/mdns-host
$(B)/mdns-host: $(B)/obj/mind/net/mdns.o $(B)/obj/mind/util/fmt.o $(B)/obj/host/mdns_host.o
	$(CXX) $^ -o $@
