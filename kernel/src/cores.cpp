//
// cores.cpp: the card's core and the two of sight (see cores.h).
//
#include "cores.h"
#include <circle/synchronize.h>
#include <circle/timer.h>

CKiloCores::CKiloCores (CMemorySystem *pMemorySystem, kilo::record::CardHand *pHand, CRecordCard *pCard,
			kilo::stream::Worker *pVision, kilo::stream::Worker *pMap)
:	CMultiCoreSupport (pMemorySystem),
	m_pHand (pHand),
	m_pCard (pCard),
	m_pWorker {pVision, pMap},
	m_bCardRuns (FALSE),
	m_bRuns {FALSE, FALSE}
{
	m_pHand->set_wake (Wake, this);
	pMap->set_wake (Wake, this);	// (core 2 has the camera's interrupt)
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
	while (   (!m_bCardRuns || !m_bRuns[0] || !m_bRuns[1])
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
	case 2:
	case 3:		RunWorker (nCore - 2);	break;
	default:	break;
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

void CKiloCores::RunWorker (unsigned nWorker)
{
	m_bRuns[nWorker] = TRUE;
	DataSyncBarrier ();
	for (;;)
	{
		if (!m_pWorker[nWorker]->step ())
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
	m_pWorker[0]->close ();
	m_pWorker[1]->close ();
	unsigned nStart = CTimer::GetClockTicks ();
	while (!m_pHand->idle () || !m_pWorker[0]->idle () || !m_pWorker[1]->idle ())
	{
		if (CTimer::GetClockTicks () - nStart > nTimeoutUs)
		{
			return FALSE;
		}
	}

	return TRUE;
}
