# The generated protocol files (protocol/gen.py), brought up to date as a Makefile is read: before any rule
# looks at a header's time, so a change to the spec rebuilds what includes it. gen.py touches only what changed.
# Include with PROTOCOL set to this directory.
PYTHON ?= python3
$(shell $(PYTHON) $(PROTOCOL)/gen.py)
ifneq ($(.SHELLSTATUS),0)
$(error the protocol files were not generated: $(PROTOCOL)/gen.py says why)
endif
