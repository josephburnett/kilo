//
// cardcore.h: the card saver's own core. Core 1 runs the save's SD card
// calls the main loop hands it (mind/record/card_hand.h), so the loop on
// core 0 never waits for the card while Kilo moves. Cores 2 and 3 are not
// used: they halt at once.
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
// - Idle, core 1 waits in wfe; core 0 wakes it with sev after a post.
// - Before a restart the hand-over is closed and the loop waits for a call
//   under way to end (Quiesce), so no restart cuts a card call short.
//
#ifndef KILO_SRC_CARDCORE_H
#define KILO_SRC_CARDCORE_H

#include "bootcard.h"
#include "seams.h"
#include "record/card_hand.h"
#include <circle/memory.h>
#include <circle/multicore.h>
#include <circle/types.h>

class CCardCore : public CMultiCoreSupport
{
public:
	CCardCore (CMemorySystem *pMemorySystem, kilo::record::CardHand *pHand, CRecordCard *pCard);

	// Starts cores 1 to 3 (CMultiCoreSupport::Initialize): last in
	// CKernel::Initialize. FALSE if core 1 did not start.
	boolean Start (void);

	// No more calls; wait up to nTimeoutUs for one under way to end. TRUE
	// if none is left.
	boolean Quiesce (unsigned nTimeoutUs);

	void Run (unsigned nCore) override;

	// The hand-over's wake (CardHand::set_wake): sev.
	static void Wake (void *pParam);

	unsigned Served (void) const	{ return m_nServed; }

private:
	kilo::record::CardHand *m_pHand;
	CRecordCard *m_pCard;
	CircleClock m_Clock;		// stateless: the physical counter, as on core 0
	volatile unsigned m_nServed;
	volatile boolean m_bRunning;	// core 1 is in its loop
};

#endif
