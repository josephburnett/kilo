//
// cores.cpp: the card's core and the two of sight (see cores.h).
//
#include "cores.h"
#include <circle/exception.h>
#include <circle/synchronize.h>
#include <circle/timer.h>

CKiloCores *CKiloCores::s_pThis = 0;

static_assert (KERNEL_STACK_SIZE == kilo::kCoreStackBytes, "mind/platform.h kCoreStackBytes is each core's stack");

CKiloCores::CKiloCores (CMemorySystem *pMemorySystem, kilo::record::CardHand *pHand, CRecordCard *pCard,
			kilo::stream::Worker *pVision, kilo::stream::Worker *pMap)
:	CMultiCoreSupport (pMemorySystem),
	m_pHand (pHand),
	m_pCard (pCard),
	m_pWorker {pVision, pMap},
	m_bCardRuns (FALSE),
	m_bRuns {FALSE, FALSE}
{
	s_pThis = this;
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
	for (unsigned i = 0; i < Workers; i++)
	{
		if (!m_bRuns[i])
		{
			m_pWorker[i]->fault (KILO_CORE_FAULT_KIND_NOT_STARTED);
		}
	}
}

void CKiloCores::Failed (u8 uchKind, u32 nPC, u32 nAddress, u32 nLR)
{
	unsigned nCore = ThisCore ();
	if (s_pThis == 0 || nCore < 2)
	{
		return;
	}
	s_pThis->m_pWorker[nCore - 2]->fault (uchKind, nPC, nAddress, nLR);
	DataSyncBarrier ();
	DisableIRQs ();
	DisableFIQs ();
	for (;;)
	{
		asm volatile ("wfi");
	}
}

void CCoreFaults::Throw (unsigned nException)
{
	CKiloCores::Failed (KILO_CORE_FAULT_KIND_GAVE_UP);
	CExceptionHandler::Throw (nException);
}

void CCoreFaults::Throw (unsigned nException, TAbortFrame *pFrame)
{
	u32 nAddress = 0;
	u8 uchKind = KILO_CORE_FAULT_KIND_UNDEFINED;
	if (nException == EXCEPTION_PREFETCH_ABORT)
	{
		uchKind = KILO_CORE_FAULT_KIND_PREFETCH;
		asm volatile ("mrc p15, 0, %0, c6, c0, 2" : "=r" (nAddress));	// IFAR
	}
	else if (nException == EXCEPTION_DATA_ABORT)
	{
		uchKind = KILO_CORE_FAULT_KIND_DATA;
		asm volatile ("mrc p15, 0, %0, c6, c0, 0" : "=r" (nAddress));	// DFAR
	}
	CKiloCores::Failed (uchKind, pFrame->pc, nAddress, pFrame->lr);
	CExceptionHandler::Throw (nException, pFrame);
}

void CCoreFaults::Panic (void)
{
	CKiloCores::Failed (KILO_CORE_FAULT_KIND_GAVE_UP);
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
