//
// kernel.h: the Kilo mind kernel: the whole mind core (kilo::Mind: the body
// link, the walker, tricks, perception, the IR remote, the behaviour runner
// and the laptop interface) on Circle, flashing the body, and updating
// this kernel on the SD card from the laptop (`kilo update --host`).
//
#ifndef KILO_KERNEL_H
#define KILO_KERNEL_H

#include "options.h"
#include "seams.h"
#include "bootcard.h"
#include "camera.h"
#include "cores.h"
#include "net.h"
#include "plannerbench.h"
#include "power.h"
#if KILO_SOUND
#include "sound.h"
#endif
#include "flash/cardflash.h"
#include "flash/flasher.h"
#include "flash/image.h"
#include "update/updater.h"
#include "mind.h"
#include <circle/actled.h>
#include <circle/bcmrandom.h>
#include <circle/devicenameservice.h>
#include <circle/exceptionhandler.h>
#include <circle/interrupt.h>
#include <circle/koptions.h>
#include <circle/logger.h>
#include <circle/net/netsubsystem.h>
#include <circle/nulldevice.h>
#include <circle/screen.h>
#include <circle/sched/scheduler.h>
#include <circle/timer.h>
#include <circle/types.h>
#include <circle/usb/usbhcidevice.h>

enum TShutdownMode
{
	ShutdownNone,
	ShutdownHalt,
	ShutdownReboot
};

// What the main loop learns from the link between two stats lines: the
// Mind's tap (Mind::set_tap); the Mind keeps the link's own listener.
struct CLinkWatch : kilo::LinkListener
{
	void on_hello (const kilo_hello_t &rHello, bool bSolicited) override;
	void on_telemetry (const kilo_telemetry_t &rTelemetry) override;

	CircleClock *m_pClock = 0;
	kilo::Log *m_pLog = 0;
	uint64_t m_nBootUs = 0;			// clock at the top of the kernel
	bool m_bFirstHello = false;		// logged once, and the boot probe's mark
	unsigned m_nTelemetry = 0;		// in the current second
	unsigned m_nOverruns = 0;		// TELEMETRY with the OVERRUN flag, current second
};

// The boot-time flash from the SD card hears through this: its signals (the
// Mind's eyes and sounds) and a walk to stop first.
struct CCardFlashHost : kilo::CardFlashHost
{
	void card_signal (kilo::signals::Signal Signal, const char *pWhy) override;
	void card_before_flash (void) override;
	void card_flash_over (const kilo_rec_flash_t &rFlash, const char *pWhy) override;
	void card_result_lost (void) override	{ m_pMind->recorder ().result_lost (); }

	kilo::Mind *m_pMind = 0;
};

// Durations within one stats second, in microseconds.
struct CTiming
{
	unsigned m_nCount = 0;
	unsigned m_nMax = 0;
	u64 m_nSum = 0;

	void Add (unsigned nUs)
	{
		m_nCount++;
		m_nSum += nUs;
		if (nUs > m_nMax)
		{
			m_nMax = nUs;
		}
	}
	unsigned Mean (void) const	{ return m_nCount != 0 ? (unsigned) (m_nSum / m_nCount) : 0; }
	void Reset (void)		{ m_nCount = 0; m_nMax = 0; m_nSum = 0; }
};

class CKernel
{
public:
	CKernel (void);

	boolean Initialize (void);
	TShutdownMode Run (void);

private:
	kilo::Serial *OpenSerial (void);
	void BootFlash (void);
	void WatchFlash (void);
	void DrainCircleLog (void);
	void LogStats (void);
	void UpdateLED (uint64_t nNowUs);
	void GateScreen (uint64_t nNowUs);
	void LightSleep (unsigned nUs);

private:
	// Construction order matters (Circle's samples use the same order).
	// No CSerialDevice member: the PL011 on GPIO14/15 is built in
	// OpenSerial, after the Mind (so its lines are in the ring).
	CActLED			m_ActLED;
	CKernelOptions		m_Options;
	CDeviceNameService	m_DeviceNameService;
	CScreenDevice		m_Screen;
	CNullDevice		m_Null;
	CScreenHold		m_ScreenHold;	// CLogger's target: the screen (or m_Null), shut while the link is up
	CExceptionHandler	m_ExceptionHandler;
	CInterruptSystem	m_Interrupt;
	CTimer			m_Timer;
	CLogger			m_Logger;
	CScheduler		m_Scheduler;
	CUSBHCIDevice		m_USBHCI;
	CNetSubSystem		m_Net;		// DHCP as "kilo"; the net task starts it
	CBcmRandomNumberGenerator m_Random;
	CircleRandom		m_KeyRandom;	// the host channel's ephemeral keys: m_Random, hashed

	CircleClock		m_Clock;
	CircleLog		m_CircleLog;	// into CLogger: the screen, or nowhere
	KernelLog		m_KernelLog;	// the Mind's platform Log: on to CircleLog
	CircleResetGpio		m_ResetGpio;	// GPIO4 released at once; the flasher pulses it
	SerialSlot		m_Serial;	// the Mind's Serial: m_pPl011 once open
	Pl011Serial		*m_pPl011;
	const char		*m_pSerialName;

	// The whole mind core (mind/mind.h): about 60 KB, on the heap (this
	// object lives on main()'s stack), built first in Initialize so that
	// every line, the USB scan's included, is in its ring. m_pLog is that
	// ring (mind.log(): `kilo log --host`), which passes each line on to
	// m_KernelLog; every part of the kernel logs through it.
	kilo::Mind		*m_pMind;
	kilo::Log		*m_pLog;
	CLinkWatch		m_Watch;

	CircleListener		*m_pListener;	// the network seams (40 KB of rings: five slots), served by the net task
	CKiloNet		*m_pNetTask;
	CPlannerBench		*m_pBench;	// 0 once done, or built without it
	CKiloPower		*m_pPower;	// light sleep's hardware (mind/power/sleep.h)
	CKiloCamera		*m_pCamera;	// the ribbon camera (camera.h), there or not
	kilo::vision::Worker	*m_pVision;	// what looks at its frames, on core 2 (mind/vision/worker.h)
	kilo::map::Worker	*m_pMap;	// what works out where he is, on core 3 (mind/map/worker.h)
#if KILO_SOUND
	CKiloSound		*m_pSound;	// Kilo's sounds on the 3.5 mm jack (sound.h)
#endif

	// Flashing the body: the laptop's FLASH_* through the Mind's host
	// server, and the image on the SD card at boot (mind/flash/cardflash.h).
	kilo::Flasher		*m_pFlasher;	// polled by the host server
	CBootCard		*m_pBootCard;	// the FAT partition: body.bin, body.json, body-result.txt, kernel7.*
	kilo::FlashImage	*m_pHostImage;	// 32 KB: FLASH_BEGIN..COMMIT fills it
	kilo::FlashImage	*m_pCardImage;	// 32 KB: the SD card's, at boot
	kilo::CardFlash		*m_pCardFlash;	// the boot-time check and flash (body-result.txt)
	kilo::BodyKeeper	*m_pKeeper;	// --persist: body.bin, body.json
	CCardFlashHost		m_CardFlashHost;

	// Updating this kernel on the SD card (`kilo update --host`): the Mind's
	// host server fills it from UPDATE_* and polls it; m_pBootCard is its
	// KernelStore.
	kilo::KernelUpdater	*m_pUpdater;	// its 4 MB image buffer on the heap

	// The other cores (cores.h): core 2 looks at the camera's frames; core 1 runs the save's SD card
	// calls handed over through m_pCardHand, so the loop never waits for them.
	kilo::record::CardHand	*m_pCardHand;
	CKiloCores		*m_pCores;
	boolean			m_bGoAhead;	// the boot flash check is over: the net task may scan USB
	boolean			m_bWasFlashing;
	boolean			m_bPoweroffLogged;

	CTiming			m_Period;	// pass to pass: the 1 ms sleep and the other tasks
	CTiming			m_Work;		// one pass's own work
	CTiming			m_MindPoll;	// Mind::poll()
	unsigned		m_nWakeups;	// light sleep: wfi returns this second
	boolean			m_bSlept;	// light sleep: a pass of it this second
};

#endif
