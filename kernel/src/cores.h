//
// cores.h: the work that is not the control loop's, each on a core of its
// own, so that the loop on core 0 never waits for it while Kilo moves:
//   core 1   the save's SD card calls the loop hands it (mind/record/card_hand.h)
//   core 2   the stages of sight on each of the camera's frames (mind/camera/vision.h)
//   core 3   not used: it halts at once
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
//   (mind/stream/channel.h). No log, no device.
// - Idle, both wait in wfe; a post (Wake) or the end of a frame (the
//   camera's interrupt) wakes them with sev, which every core sees: one
//   woken for nothing looks and waits again.
// - Before a restart both hand-overs are closed and the loop waits for what
//   is under way to end (Quiesce), so no restart cuts a card call short.
//
#ifndef KILO_SRC_CORES_H
#define KILO_SRC_CORES_H

#include "bootcard.h"
#include "seams.h"
#include "camera/vision.h"
#include "record/card_hand.h"
#include <circle/memory.h>
#include <circle/multicore.h>
#include <circle/types.h>

class CKiloCores : public CMultiCoreSupport
{
public:
	CKiloCores (CMemorySystem *pMemorySystem, kilo::record::CardHand *pHand, CRecordCard *pCard,
		    kilo::camera::Vision *pVision);

	// Starts cores 1 to 3 (CMultiCoreSupport::Initialize): last in
	// CKernel::Initialize. Then which of them run.
	void Start (void);
	boolean CardRuns (void) const	{ return m_bCardRuns; }
	boolean VisionRuns (void) const	{ return m_bVisionRuns; }

	// No more card calls and no more frames; wait up to nTimeoutUs for what
	// is under way to end. TRUE if nothing is left.
	boolean Quiesce (unsigned nTimeoutUs);

	void Run (unsigned nCore) override;

	// The hand-over's wake (CardHand::set_wake): sev.
	static void Wake (void *pParam);

private:
	void RunCard (void);
	void RunVision (void);

	kilo::record::CardHand *m_pHand;
	CRecordCard *m_pCard;
	CircleClock m_Clock;		// stateless: the physical counter, as on core 0
	kilo::camera::Vision *m_pVision;
	volatile boolean m_bCardRuns;	// core 1 is in its loop
	volatile boolean m_bVisionRuns;	// core 2 is
};

#endif
