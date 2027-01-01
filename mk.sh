#!/bin/bash
# mk.sh NAME: the trial program on the tree as it stands -> scratch/NAME
W=/home/joe/kilo/.claude/worktrees/agent-aef89ae99ecec88a2; cd $W/kernel/host
export PYTHON=/home/joe/kilo/.venv/bin/python PYTHONPATH=$W/tools
cat > $W/scratch/t.mk <<'M'
include Makefile
trial-objs: $(LIB_OBJS)
	@echo $(LIB_OBJS) > ../../scratch/objs.txt
M
make -j4 -f $W/scratch/t.mk trial-objs 2>&1 | grep -E " error |error:|Error " 
g++ -std=c++17 -O2 -fno-exceptions -fno-rtti -ffp-contract=off -fno-math-errno -I../mind -I. -I$W/scratch $XF $W/scratch/trial.cpp $(cat $W/scratch/objs.txt) -o $W/scratch/$1 2>&1 | grep -E "error|Error" ; ls -la $W/scratch/$1
