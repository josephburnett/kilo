//
// cores.cpp: the card's core and the camera's (see cores.h).
//
#include "cores.h"
#include <circle/synchronize.h>
#include <circle/timer.h>

CKiloCores::CKiloCores (CMemorySystem *pMemorySystem, kilo::record::CardHand *pHand, CRecordCard *pCard,
			kilo::camera::Vision *pVision)
:	CMultiCoreSupport (pMemorySystem),
	m_pHand (pHand),
	m_pCard (pCard),
	m_pVision (pVision),
	m_bCardRuns (FALSE),
	m_bVisionRuns (FALSE)
{
	m_pHand->set_wake (Wake, this);
}

void CKiloCores::Start (void)
{
	if (!Initialize ())
	{
		return;
	}

	// Initialize() returns once each core has taken its start address;
	// they are in Run() a moment later.
	unsigned nStart = CTimer::GetClockTicks ();
	while (   (!m_bCardRuns || !m_bVisionRuns)
	       && CTimer::GetClockTicks () - nStart < 100000)
	{
		DataMemBarrier ();
	}
}

void CKiloCores::Run (unsigned nCore)
{
	switch (nCore)
	{
	case 1:		RunCard ();	break;
	case 2:		RunVision ();	break;
	default:	break;		// halt
	}
}

// Nothing to do: sleep until an event. A sev between the look and the wfe
// leaves the event register set, so the wfe returns at once and the loop
// looks again.
void CKiloCores::RunCard (void)
{
	m_bCardRuns = TRUE;
	DataSyncBarrier ();
	for (;;)
	{
		if (!m_pHand->serve (*m_pCard, m_Clock))
		{
			asm volatile ("wfe");
		}
	}
}

void CKiloCores::RunVision (void)
{
	m_bVisionRuns = TRUE;
	DataSyncBarrier ();
	for (;;)
	{
		if (!m_pVision->step ())
		{
			asm volatile ("wfe");
		}
	}
}

void CKiloCores::Wake (void *pParam)
{
	(void) pParam;
	DataSyncBarrier ();
	asm volatile ("sev");
}

boolean CKiloCores::Quiesce (unsigned nTimeoutUs)
{
	m_pHand->close ();
	m_pVision->close ();
	unsigned nStart = CTimer::GetClockTicks ();
	while (!m_pHand->idle () || !m_pVision->idle ())
	{
		if (CTimer::GetClockTicks () - nStart > nTimeoutUs)
		{
			return FALSE;
		}
	}

	return TRUE;
}
