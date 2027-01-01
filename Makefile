# The commands a person types. `make` alone prints them and does nothing.
# Each is one line here: the work is in tools/, kernel/ and the kilo command.
#   HOST=   where Kilo is on the network (default: found by his name)
#   BOOT=   which start of his: 58 for data/rec-card-b58.krec
SHELL  := /bin/bash
HOST   ?= kilo.local
MAIN   := $(shell cd "$$(git rev-parse --git-common-dir)/.." && pwd)
PYTHON ?= $(MAIN)/.venv/bin/python
export PATH := $(dir $(PYTHON)):$(HOME)/.local/bin:$(PATH)
export PYTHONPATH := $(CURDIR)/tools
KILO   := $(PYTHON) -c 'import sys; from kilo.cli import main; sys.exit(main(sys.argv[1:]))'

.DEFAULT_GOAL := help
MAKEFLAGS += --no-print-directory
.NOTPARALLEL:
.PHONY: help write-build move-recordings show-card find-kilo show-kilo update-kilo copy-recordings maintenance-on maintenance-off \
        measure-head measure-floor build test test-protocol test-board test-mind test-tools learn report \
        export-run play-run runs-wanted check-model steady clean setup

help:  ## this list; nothing is changed
	@awk -F ':.*## ' '/^##@/ { printf "\n%s\n", substr($$0, 5) } /^[a-z-]+:.*## / { printf "  make %-18s %s\n", $$1, $$2 }' $(firstword $(MAKEFILE_LIST))
	@echo

##@ Kilo's card, in this computer's reader
write-build:  ## put this checkout's build on the card; his recordings stay on it
	@tools/card.sh write-build
move-recordings:  ## copy his recordings into data/, then DELETE them from the card (the server)
	@tools/card.sh move-recordings
show-card:  ## what the card holds; nothing is changed
	@tools/card.sh show

##@ Kilo over the network, switched on (HOST=address when he is not found by name)
find-kilo:  ## is he there, and at what address
	@$(KILO) find --timeout 5
show-kilo:  ## how he is: builds, battery, what he is doing
	@$(KILO) status --host $(HOST)
update-kilo:  ## put this checkout's build on him and restart him; he must lie limp
	@$(KILO) update --host $(HOST)
copy-recordings:  ## copy his recordings into data/; they stay on his card (small ones: big ones by the card)
	@$(KILO) fetch --host $(HOST)
maintenance-on:  ## he lies limp and nothing may move him, until maintenance-off or a restart
	@$(KILO) maintenance on --host $(HOST)
maintenance-off:  ## he may move again when asked
	@$(KILO) maintenance off --host $(HOST)
measure-head:  ## he turns his head slowly for a minute, standing in the open: how his neck and eye sit
	@$(KILO) measure head --host $(HOST)
measure-floor:  ## he nods slowly over a clear floor: where it answers his distance sensor
	@$(KILO) measure nod --host $(HOST)

##@ The code
build:  ## build both programs, and check that the board's fits
	$(MAKE) -C kernel
	body/tools/size_check.sh
test:  ## every test, before a build goes on him (half an hour)
	tools/check-all.sh
test-protocol:  ## only the messages and records
	bash protocol/test.sh
test-board:  ## only the board's program: its tests, its size
	bash body/tools/host_tests.sh && bash body/tools/size_check.sh
test-mind:  ## only the mind's program, simulated rooms and tables included (make test-mind ONLY="test_guard sight")
	bash kernel/host/test.sh $(ONLY)
test-tools:  ## only this computer's tools (after test-mind: they use what it built)
	tools/check-all.sh python
clean:  ## throw away what was built; the next build starts from nothing
	rm -rf kernel/build kernel/host/build build

##@ His recordings (BOOT=58: the start it is about)
learn:  ## work out what new recordings teach (ten minutes and more), after they are in data/
	$(PYTHON) -m kilo.logs refresh
report:  ## what happened in it: make report BOOT=58
	@test -n "$(BOOT)" || { echo "which start? make report BOOT=58"; exit 2; }
	@$(PYTHON) -m kilo.logs card data/rec-card-b$(BOOT).krec
	@$(PYTHON) -m kilo.logs sight data/rec-card-b$(BOOT).krec
export-run:  ## write a run out for COLMAP, 3D viewers and ROS, into ~/kilo-logs/export
	@test -n "$(BOOT)" || { echo "which start? make export-run BOOT=58"; exit 2; }
	$(PYTHON) -m kilo.logs export data/rec-card-b$(BOOT).krec --out $(HOME)/kilo-logs/export/b$(BOOT)
play-run:  ## play a run back in the browser, on this computer only (needs: pip install rerun-sdk)
	@test -n "$(BOOT)" || { echo "which start? make play-run BOOT=58"; exit 2; }
	$(PYTHON) -m kilo.logs rerun data/rec-card-b$(BOOT).krec --serve
runs-wanted:  ## which runs with Kilo would teach the most that is not known yet
	@$(PYTHON) -m kilo.logs plan
steady:  ## how well his walking is foreseen and kept: the scores of plans/steady-kilo.md
	@$(KILO) model steady

check-model:  ## does the model still predict every recorded move as well as it did
	@$(KILO) model score --check

##@ A new computer
setup:  ## Python for a fresh clone (the compilers: docs/setup.md)
	python3 -m venv --system-site-packages $(MAIN)/.venv
	$(MAIN)/.venv/bin/pip install -e $(CURDIR)/tools pytest
