# Kilo mind kernel: a Circle bare-metal image for the Raspberry Pi 2 B.
#
#   make -C kernel               Circle libraries, build/kernel7.img
#   make -C kernel boot          download the Raspberry Pi firmware into circle/boot (network)
#   make -C kernel clean         remove build/
#   make -C kernel circle-clean  remove the objects built inside the submodules (Circle, the camera's driver)

TOOLCHAIN ?= $(HOME)/opt/arm-gnu-toolchain-15.2.rel1-x86_64-arm-none-eabi

CIRCLEHOME := circle
CAMERAHOME := libcamera
# "override" so a stale circle/Config.mk cannot win over these.
override PREFIX := $(TOOLCHAIN)/bin/arm-none-eabi-
override RASPPI := 2
override AARCH  := 32
# Circle's default: link libgcc and the toolchain's libm, nothing else.
# No libc, no libstdc++, no exceptions or RTTI.
override STDLIB_SUPPORT := 1

BUILD  := build
TARGET := $(BUILD)/kernel7
# Rules.mk's "clean" runs "rm -f *.o ... $(EXTRACLEAN)" in this directory.
EXTRACLEAN := -r $(BUILD)

# The SD card (body.bin, body.json): Circle's FatFs addon (long names, read
# and write) over its SD driver addon. lib/fs/fat, Circle's own FAT driver,
# reads 8.3 names only; lib/fs has the partition manager the SD driver uses.
CIRCLE_LIBS := \
	$(CIRCLEHOME)/addon/fatfs/libfatfs.a \
	$(CIRCLEHOME)/addon/SDCard/libsdcard.a \
	$(CIRCLEHOME)/lib/usb/libusb.a \
	$(CIRCLEHOME)/lib/input/libinput.a \
	$(CIRCLEHOME)/lib/fs/libfs.a \
	$(CIRCLEHOME)/lib/net/libnet.a \
	$(CIRCLEHOME)/lib/sched/libsched.a \
	$(CIRCLEHOME)/lib/libcircle.a
# The ribbon camera's driver (libcamera, by Circle's author; src/camera.h), built against this Circle: the
# circle folder inside it is its own submodule and stays empty. It depends on Circle's objects not at all, on
# its headers and options as they do: circle-config cleans it with them.
CAMERA_LIB := $(CAMERAHOME)/lib/libcamera.a
CIRCLE_LIBDIRS := lib lib/usb lib/input lib/fs lib/sched lib/net addon/fatfs addon/SDCard

# The protocol's headers, from the spec (mind/proto is a link to ../protocol/c).
PROTOCOL := ../protocol
include $(PROTOCOL)/gen.mk

# The portable mind core lists its sources in mind/sources.mk as MIND_SRCS,
# paths relative to this directory (.cpp or .c).
-include mind/sources.mk
MIND_OBJS := $(patsubst %.c,$(BUILD)/%.o,$(patsubst %.cpp,$(BUILD)/%.o,$(MIND_SRCS)))

OBJS := $(BUILD)/src/main.o $(BUILD)/src/kernel.o $(BUILD)/src/seams.o $(BUILD)/src/bootprobe.o \
	$(BUILD)/src/net.o $(BUILD)/src/camera.o $(BUILD)/src/plannerbench.o $(BUILD)/src/bootcard.o $(BUILD)/src/cores.o $(BUILD)/src/power.o \
	$(MIND_OBJS)

# Build options:
#   KILO_BOOT_PROBE=1|0     GPIO21 (header pin 40) marks the boot for a scope (default 1)
#   KILO_PLANNER_BENCH=0|1  time the walking planner and the Noise handshake once at boot, no body involved
#                           (default 0; the figures are log lines for a person to read)
#   KILO_MDNS=1|0           answer mDNS queries for kilo.local and the _kilo._tcp service (default 1)
#   KILO_LIGHT_SLEEP=1|0    light sleep: the servos off 3 s after the remote's A7 (or 2 min lying idle in REST),
#                           the Pi's idle loop after 30 s more of nothing (default 1; 0: A7 is plain rest)
#   KILO_SOUND=1|0          Kilo's sounds on the 3.5 mm jack: kernel/sounds/*.wav packed into the
#                           image, Circle's PWM sound device (default 1; 0: no sound code, no sounds, no libsound)
KILO_BOOT_PROBE ?= 1
KILO_PLANNER_BENCH ?= 0
KILO_MDNS ?= 1
KILO_LIGHT_SLEEP ?= 1
KILO_SOUND ?= 1
ifeq ($(filter 0 1,$(KILO_SOUND)),)
$(error KILO_SOUND must be 0 or 1)
endif
KILO_DEFS := -DKILO_BOOT_PROBE=$(KILO_BOOT_PROBE) -DKILO_PLANNER_BENCH=$(KILO_PLANNER_BENCH) -DKILO_MDNS=$(KILO_MDNS) \
	-DKILO_LIGHT_SLEEP=$(KILO_LIGHT_SLEEP) -DKILO_SOUND=$(KILO_SOUND)

# Kilo's sounds: the PWM sound device (src/sound.cpp, Circle's lib/sound) and the
# table tools/pack_sounds.py packs from sounds/*.wav into build/gen/sounds.gen.cpp, every build (it
# rewrites the table only when it changed, prints the size report, and stops the build when a file
# cannot be used or the sounds are over the budget). KILO_SOUND=0: none of it.
ifeq ($(KILO_SOUND),1)
CIRCLE_LIBS := $(CIRCLEHOME)/lib/sound/libsound.a $(CIRCLE_LIBS)
CIRCLE_LIBDIRS += lib/sound
OBJS += $(BUILD)/src/sound.o $(BUILD)/gen/sounds.gen.o
endif
LIBS := $(CAMERA_LIB) $(CIRCLE_LIBS)

.DEFAULT_GOAL := all
.PHONY: all toolchain circle-config circle circle-clean camera-source boot

all: $(TARGET).img

# Dependencies come from -MMD below, not from Rules.mk's .d rules.
CHECK_DEPS := 0
# Circle's compile options beyond its defaults (see circle-config below).
CIRCLE_DEFINES := -DARM_ALLOW_MULTI_CORE -DNO_SDHOST
include $(CIRCLEHOME)/Rules.mk

INCLUDE += -I mind
$(BUILD)/src/camera.o: INCLUDE += -I $(CAMERAHOME)/include -I $(CAMERAHOME)/lib
# Circle's options (CONFIG_MK below) for our objects too, also in the run that
# rewrites Config.mk (Rules.mk read the old one before it changed).
CPPFLAGS += $(CIRCLE_DEFINES)

# The whole mind core as on the host (kernel/host/Makefile FPFLAGS), so the
# maths the host tests check is the maths that runs here: no fused
# multiply-add (the planner's slot-end prediction must equal what it then
# computes), sqrt as an instruction.
FPFLAGS := -ffp-contract=off -fno-math-errno
$(BUILD)/mind/%.o: CPPFLAGS += $(FPFLAGS)
# As the host's: a warning stops the build. (Here an int32_t is a long, so a %d for one is found here alone.)
$(BUILD)/mind/%.o: CPPFLAGS += -Werror
# The picture's arithmetic is long loops over whole numbers: at -O3 the compiler does several pixels at once.
$(BUILD)/mind/vision/%.o: CPPFLAGS += -O3
# No function of ours, C++ or C, may take more of a stack than a quarter of a core's in one frame: the build stops at
# one that does. Each core's stack is kCoreStackBytes (mind/platform.h, read from there: the one place that has it),
# they lie back to back with nothing between, and a frame larger than what is left of one is written into the next
# core's. (How deep the calls go is measured on the host: host/tests/stack_rig.h.)
CORE_STACK := $(shell sed -n 's/^constexpr uint32_t kCoreStackBytes = \(0x[0-9A-Fa-f]*\|[0-9]*\);.*/\1/p' mind/platform.h)
ifeq ($(CORE_STACK),)
$(error mind/platform.h no longer says kCoreStackBytes as this Makefile reads it)
endif
FRAME_MOST := $(shell echo $$(( $(CORE_STACK) / 4 )))
FRAME_FLAGS := -Wframe-larger-than=$(FRAME_MOST) -Werror=frame-larger-than=$(FRAME_MOST)
$(BUILD)/mind/%.o $(BUILD)/src/%.o: CPPFLAGS += $(FRAME_FLAGS)
$(BUILD)/mind/%.o $(BUILD)/src/%.o: CFLAGS += $(FRAME_FLAGS)

# Build id (build-id.mk): the kernel logs it and serves it as
# STATUS.mind_build (kernel/host's KILO_MIND_BUILD, same hash).
BUILD_ID_FILE := $(BUILD)/build-id
include build-id.mk
KILO_BUILD := $(BUILD_ID)
$(BUILD)/src/kernel.o: CPPFLAGS += -DKILO_BUILD=0x$(KILO_BUILD)
$(BUILD)/src/kernel.o: $(BUILD)/build-id

# Who may talk to Kilo: the laptops'
# public keys, compiled into kernel.o from KILO_AUTHORIZED_KEYS (default
# keys/authorized_keys, committed; a path relative to kernel/, or absolute:
# a test build uses a throwaway list). keys/gen_keys.py runs every build,
# rewrites the header only when the list changed, and stops the build, saying
# what to do, while the list has no key.
KILO_AUTHORIZED_KEYS ?= keys/authorized_keys
KEYS_SHOWN := $(if $(filter keys/authorized_keys,$(KILO_AUTHORIZED_KEYS)),kernel/keys/authorized_keys,$(KILO_AUTHORIZED_KEYS))
KEYS_H := $(BUILD)/gen/authorized_keys.h
.PHONY: kilo-keys
kilo-keys:
	@:
$(KEYS_H): kilo-keys
	@python3 keys/gen_keys.py "$(KILO_AUTHORIZED_KEYS)" $@ --shown-as "$(KEYS_SHOWN)"
$(BUILD)/src/kernel.o: $(KEYS_H)
$(BUILD)/src/kernel.o: CPPFLAGS += -I $(BUILD)/gen

# KILO_SOUNDS_DIR: where the .wav files are (default sounds/, i.e. kernel/sounds; a path relative to
# kernel/, or absolute: a test build with other sounds).
KILO_SOUNDS_DIR ?= sounds
SOUNDS_SHOWN := $(if $(filter sounds,$(KILO_SOUNDS_DIR)),kernel/sounds,$(KILO_SOUNDS_DIR))
SOUNDS_GEN := $(BUILD)/gen/sounds.gen.cpp
.PHONY: kilo-sounds
kilo-sounds:
	@:
$(SOUNDS_GEN): kilo-sounds
	@mkdir -p $(@D)
	@python3 tools/pack_sounds.py "$(KILO_SOUNDS_DIR)" $@ --shown-as "$(SOUNDS_SHOWN)"
$(BUILD)/gen/sounds.gen.o: $(SOUNDS_GEN) mind/sound/sound.h
	@echo "  CPP   $@"
	@$(CPP) $(CPPFLAGS) -c -o $@ $<

# The options reach src/ only; build/options changes when they do, so
# switching them rebuilds what reads them.
$(shell mkdir -p $(BUILD) && (echo $(KILO_DEFS) | cmp -s - $(BUILD)/options || echo $(KILO_DEFS) > $(BUILD)/options))
$(BUILD)/src/%.o: CPPFLAGS += $(KILO_DEFS)
$(filter $(BUILD)/src/%,$(OBJS)): $(BUILD)/options

# Relink when the object list changes (a mind source added or removed).
$(shell mkdir -p $(BUILD) && (echo $(OBJS) | cmp -s - $(BUILD)/objs || echo $(OBJS) > $(BUILD)/objs))
$(TARGET).img: $(BUILD)/objs

toolchain:
	@test -x $(PREFIX)gcc || { echo "no toolchain at $(TOOLCHAIN)"; exit 1; }

# Circle's Config.mk is git-ignored inside the submodule. Generated here,
# rewritten only when its content changes; then every Circle library is
# built again (Circle's own makefiles do not depend on Config.mk, and a
# library built with other options would not match the kernel's headers).
# The options (src/cores.h says why):
#   ARM_ALLOW_MULTI_CORE  core 1 runs the card saver's SD card calls
#   NO_SDHOST             the SD card through the EMMC controller, whose driver
#                         polls from the calling core: with SDHOST the data
#                         moves in an interrupt handler, and every interrupt
#                         runs on core 0, the main loop's
define CONFIG_MK
RASPPI = $(RASPPI)
AARCH = $(AARCH)
PREFIX = $(PREFIX)
STDLIB_SUPPORT = $(STDLIB_SUPPORT)
DEFINE += $(CIRCLE_DEFINES)
endef
export CONFIG_MK
circle-config: toolchain
	@if ! printf '%s\n' "$$CONFIG_MK" | cmp -s - $(CIRCLEHOME)/Config.mk; then \
		if [ -f $(CIRCLEHOME)/Config.mk ]; then \
			echo "  Circle's options changed: its libraries are built again"; \
			$(MAKE) --no-print-directory circle-clean; \
		fi; \
		printf '%s\n' "$$CONFIG_MK" > $(CIRCLEHOME)/Config.mk; \
	fi

# The libraries the kernel links. Each directory has its own
# up-to-date check, so this is cheap when nothing changed.
circle: circle-config
	@$(MAKE) --no-print-directory -s -C $(CIRCLEHOME)/tools
	@for d in $(CIRCLE_LIBDIRS); do $(MAKE) --no-print-directory -s -C $(CIRCLEHOME)/$$d || exit 1; done

$(CIRCLE_LIBS): circle
	@:

camera-source:
	@test -f $(CAMERAHOME)/lib/Makefile || { \
		echo "no camera driver in kernel/$(CAMERAHOME): git submodule update --init kernel/$(CAMERAHOME)"; exit 1; }
$(BUILD)/src/camera.o: | camera-source

$(CAMERA_LIB): circle | camera-source
	@$(MAKE) --no-print-directory -s -C $(CAMERAHOME)/lib CIRCLEHOME=$(abspath $(CIRCLEHOME)) libcamera.a

circle-clean:
	@cd $(CIRCLEHOME) && ./makeall --nosample clean >/dev/null
	@rm -f $(CAMERAHOME)/lib/*.o $(CAMERAHOME)/lib/*.d $(CAMERA_LIB)
	@for d in addon/fatfs addon/SDCard; do $(MAKE) --no-print-directory -s -C $(CIRCLEHOME)/$$d clean >/dev/null; done

boot: circle-config
	$(MAKE) -C $(CIRCLEHOME)/boot

$(OBJS): | circle-config

$(BUILD)/%.o: %.cpp
	@mkdir -p $(@D)
	@echo "  CPP   $@"
	@$(CPP) $(CPPFLAGS) -MMD -MP -c -o $@ $<

$(BUILD)/%.o: %.c
	@mkdir -p $(@D)
	@echo "  CC    $@"
	@$(CC) $(CFLAGS) $(C_STANDARD) -MMD -MP -c -o $@ $<

# (not the sounds table's: its .d would be remade, and make restarted, every build: its one header is above)
-include $(filter-out $(BUILD)/gen/sounds.gen.d,$(OBJS:.o=.d))
