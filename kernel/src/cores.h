//
// cores.h: the work that is not the control loop's, each on a core of its
// own, so that the loop on core 0 never waits for it while Kilo moves:
//   core 1   the save's SD card calls the loop hands it (mind/record/card_hand.h)
//   core 2   the stages of sight on each of the camera's frames (mind/vision/worker.h)
//   core 3   where he is, from what sight's core found (mind/map/worker.h)
// Cores 2 and 3 run one thing, a worker of sight (mind/stream/worker.h).
//
// What makes this safe on Circle (built with ARM_ALLOW_MULTI_CORE and
// NO_SDHOST, kernel/Makefile):
// - Every peripheral interrupt stays on core 0 (doc/multicore.txt). The SD
//   card goes through the EMMC controller (NO_SDHOST), whose driver polls the
//   controller from the calling core and connects no interrupt, so the whole
//   of a card call, its data and the card's busy time, runs on core 1. (The
//   SDHOST driver Circle uses otherwise moves the data in its interrupt
//   handler: that would land on core 0, the time grows with the bytes as the
//   card bench showed: 1 ms for 512 B, 8 ms for 4 KB, 33 ms for 16 KB.)
// - FatFs is built reentrant (addon/fatfs/ffconf.h FF_FS_REENTRANT, a spin
//   lock per volume): a card call on core 0 (the kernel updater, the boot
//   flash check, the kept body images, the saver's own scan, read-backs,
//   deletes, the bench) waits for a call core 1 has under way, and the other
//   way round. The heap and CLogger lock across cores.
// - Core 1 touches the card and the hand-over only: no log of the Mind's,
//   no other device. CRecordCard never logs; the card was mounted on core 0
//   before the saver hands over its first call.
// - Core 2 touches the camera's frames (camera.h's lock, held for a few
//   instructions) and its own side of the channels to the loop
//   (mind/stream/channel.h). No log, no device. Core 3 touches its channels
//   alone: those to the loop, and the one core 2 fills.
// - Idle, all wait in wfe; a post (Wake), the end of a frame (the
//   camera's interrupt) or what is handed to core 3 wakes them with sev, which every
//   core sees: one woken for nothing looks and waits again.
// - A fault on core 2 or 3 is that core's own (CCoreFaults): its worker is
//   told what it was (Worker::fault) and the core sleeps for the rest of the
//   boot, its interrupts off. Nothing else stops: core 0 waits for neither
//   core. The hand-overs have no lock; the one there is, the camera's, is
//   held for a few instructions of which none can fail. Circle would halt all
//   the cores. That is still so for core 0 and core 1.
// - Before a restart both hand-overs are closed and the loop waits for what
//   is under way to end (Quiesce), so no restart cuts a card call short.
//
#ifndef KILO_SRC_CORES_H
#define KILO_SRC_CORES_H

#include "bootcard.h"
#include "seams.h"
#include "stream/worker.h"
#include "record/card_hand.h"
#include <circle/exceptionhandler.h>
#include <circle/memory.h>
#include <circle/multicore.h>
#include <circle/types.h>

class CKiloCores : public CMultiCoreSupport
{
public:
	CKiloCores (CMemorySystem *pMemorySystem, kilo::record::CardHand *pHand, CRecordCard *pCard,
		    kilo::stream::Worker *pVision, kilo::stream::Worker *pMap);

	// Starts cores 1 to 3 (CMultiCoreSupport::Initialize): last in
	// CKernel::Initialize. Then which of them run.
	void Start (void);
	boolean CardRuns (void) const	{ return m_bCardRuns; }

	// No more card calls, frames and tracks; wait up to nTimeoutUs for what
	// is under way to end. TRUE if nothing is left.
	boolean Quiesce (unsigned nTimeoutUs);

	void Run (unsigned nCore) override;

	// Something on this core failed. A core of sight's: its worker is
	// told, and this never returns. Any other: it does nothing.
	static void Failed (u8 uchKind, u32 nPC = 0, u32 nAddress = 0, u32 nLR = 0);

	// The hand-over's wake (CardHand::set_wake): sev.
	static void Wake (void *pParam);

private:
	void RunCard (void);
	void RunWorker (unsigned nWorker);

	static CKiloCores *s_pThis;

	kilo::record::CardHand *m_pHand;
	CRecordCard *m_pCard;
	CircleClock m_Clock;		// stateless: the physical counter, as on core 0
	static const unsigned Workers = 2;
	kilo::stream::Worker *m_pWorker[Workers];	// core 2's, core 3's
	volatile boolean m_bCardRuns;	// core 1 is in its loop
	volatile boolean m_bRuns[Workers];	// cores 2 and 3 are
};

// Circle's exceptions, but for a core of sight's: CKiloCores::Failed. What
// Circle finds wrong by itself (an assertion) comes by its logger's panic
// handler, called on the core that found it before all are halted.
class CCoreFaults : public CExceptionHandler
{
public:
	void Throw (unsigned nException) override;
	void Throw (unsigned nException, TAbortFrame *pFrame) override;

	static void Panic (void);
};

#endif
