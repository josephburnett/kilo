//
// cardcore.cpp: the card saver's own core (see cardcore.h).
//
#include "cardcore.h"
#include <circle/synchronize.h>
#include <circle/timer.h>

CCardCore::CCardCore (CMemorySystem *pMemorySystem, kilo::record::CardHand *pHand, CRecordCard *pCard)
:	CMultiCoreSupport (pMemorySystem),
	m_pHand (pHand),
	m_pCard (pCard),
	m_nServed (0),
	m_bRunning (FALSE)
{
	m_pHand->set_wake (Wake, this);
}

boolean CCardCore::Start (void)
{
	if (!Initialize ())
	{
		return FALSE;
	}

	// Initialize() returns once each core has taken its start address;
	// core 1 is in Run() a moment later.
	unsigned nStart = CTimer::GetClockTicks ();
	while (!m_bRunning)
	{
		DataMemBarrier ();
		if (CTimer::GetClockTicks () - nStart > 100000)
		{
			return FALSE;
		}
	}

	return TRUE;
}

void CCardCore::Run (unsigned nCore)
{
	if (nCore != 1)
	{
		return;		// cores 2 and 3: halt
	}

	m_bRunning = TRUE;
	DataSyncBarrier ();
	for (;;)
	{
		if (m_pHand->serve (*m_pCard, m_Clock))
		{
			m_nServed = m_nServed + 1;
			continue;
		}

		// Nothing posted: sleep until an event. A post's sev between the
		// check above and this wfe leaves the event register set, so the
		// wfe returns at once and the loop looks again.
		asm volatile ("wfe");
	}
}

void CCardCore::Wake (void *pParam)
{
	(void) pParam;
	DataSyncBarrier ();
	asm volatile ("sev");
}

boolean CCardCore::Quiesce (unsigned nTimeoutUs)
{
	m_pHand->close ();
	unsigned nStart = CTimer::GetClockTicks ();
	while (!m_pHand->idle ())
	{
		if (CTimer::GetClockTicks () - nStart > nTimeoutUs)
		{
			return FALSE;
		}
	}

	return TRUE;
}
