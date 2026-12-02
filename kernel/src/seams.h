//
// seams.h: the mind core's seams (mind/platform.h) on Circle.
//
// The body link's Serial (see kernel/README.md, "Body link"):
//   Pl011Serial  the SoC UART on GPIO14/15 (ttyS1), interrupt driven
//
// The screen behind CLogger: CScreenHold, which holds every line back while
// the body link is up (util/line_hold.h).
//
#ifndef KILO_SRC_SEAMS_H
#define KILO_SRC_SEAMS_H

#include "platform.h"		// the core's seams (mind/platform.h, -I mind)
#include "link/uart_errors.h"
#include "util/line_hold.h"
#include <circle/device.h>
#include <circle/spinlock.h>
#include <circle/gpiopin.h>
#include <circle/interrupt.h>
#include <circle/logger.h>
#include <circle/serial.h>
#include <circle/types.h>
#include <circle/bcmrandom.h>

// The PL011. Circle's CSerialDevice, with the free space of its TX ring made
// visible (AvailableForWrite() is protected).
class Pl011Serial final : public kilo::Serial
{
public:
	// Constructing it muxes GPIO14/15 to the UART (CKernel::OpenSerial news
	// it).
	Pl011Serial (CInterruptSystem *pInterrupt);

	// 8N1 at nBaud, interrupt driven, no NL -> CR NL translation.
	boolean Initialize (unsigned nBaud);

	int32_t read (uint8_t *pBuffer, uint32_t nCount) override;
	int32_t write (const uint8_t *pBuffer, uint32_t nCount) override;
	uint32_t tx_free (void) override;
	// A new line rate (the flasher's 115200 and back to 250000): waits up to
	// DrainUs for the TX ring and the shift register to empty, then
	// reprograms the divisor in place (seams.cpp). The interrupt, the GPIO
	// pins and both rings stay as they are.
	bool set_baud (uint32_t nBaud) override;

	// The longest set_baud() waits for queued bytes to go out: 2 KB at
	// 250000 baud is 82 ms.
	static const unsigned DrainUs = 100000;

	// The RX ring's size (Circle's SERIAL_BUF_SIZE; it holds one byte less).
	static const unsigned RxRingBytes = SERIAL_BUF_SIZE;

	// Receive errors reported by the driver, by kind, the overruns split
	// into the FIFO's (the interrupt too late) and the RX ring's (the loop
	// too late), and how full the ring was at the reads.
	kilo::UartErrors m_Errors;
	// set_baud() went ahead after DrainUs with bytes still queued.
	unsigned m_nDrainTimeouts;

private:
	class CPL011 : public CSerialDevice
	{
	public:
		CPL011 (CInterruptSystem *pInterrupt) : CSerialDevice (pInterrupt) {}
		unsigned TxFree (void) { return AvailableForWrite (); }
		unsigned RxFill (void) { return AvailableForRead (); }
	};


	CPL011 m_Device;
	unsigned m_nBaud;
};

// Random bytes for the host channel's ephemeral keys (mind/platform.h):
// the SoC's hardware RNG (CBcmRandomNumberGenerator, the one the link's
// seed and the behaviour seed come from), twice as many bits as asked for,
// hashed with BLAKE2b, so a weak bias in the generator does not reach the
// key. Fails (fail closed) if the generator repeats one word throughout:
// stuck.
class CircleRandom final : public kilo::Random
{
public:
	CircleRandom (CBcmRandomNumberGenerator *pRandom) : m_pRandom (pRandom), m_nCalls (0) {}
	bool fill (uint8_t *pBuffer, uint32_t nLength) override;

private:
	CBcmRandomNumberGenerator *m_pRandom;
	uint32_t m_nCalls;
};

// The system timer: 1 MHz, 64 bits (CTimer::GetClockTicks64), so no wrap.
class CircleClock final : public kilo::Clock
{
public:
	uint64_t now_us (void) override;
};

// The core's log lines into CLogger (the screen if there is one, else a null
// device), at or above a minimum level.
class CircleLog final : public kilo::Log
{
public:
	CircleLog (CLogger *pLogger, kilo::LogLevel Min) : m_pLogger (pLogger), m_Min (Min) {}
	void write (kilo::LogLevel Level, const char *pLine) override;
	void set_min (kilo::LogLevel Min) { m_Min = Min; }

private:
	CLogger *m_pLogger;
	kilo::LogLevel m_Min;
};

// The screen as CLogger's target, with a gate in front: every line Circle's
// logger prints (ours, through CircleLog, and Circle's own: USB, the
// network, a panic) comes here. While the gate is shut (CKernel::Run: the
// body link is up, or the flasher or the bridge has the UART) the text is
// held (util/line_hold.h, 16 KB; what does not fit is dropped and counted)
// and nothing touches the screen; while it is open, held lines go out one a
// pass (Release) and new ones straight through once none is held. A panic
// (Circle marks it "\x1b[1m") goes out at once with all that is held: the
// kernel stops after it.
//
// Why: a line on the screen scrolls the frame buffer (a copy of the whole
// screen), and on boot 20 each one written while the body was talking cost
// a PL011 overrun, 2-5 lost TELEMETRY frames (docs/movement-engine-results.md,
// "Boot 20"). Circle's screen path keeps interrupts on (its terminal lock is
// task level; CLogger's interrupt-level lock covers only the copy into its
// text buffer), so why exactly the interrupt came late is not known: the
// screen is simply not written while the link is up.
class CScreenHold final : public CDevice, private kilo::LineOut, private kilo::LineGate
{
public:
	static const unsigned HoldBytes = 16384;

	// pScreen: the screen, or a null device (SetScreen: once it is known).
	CScreenHold (CDevice *pScreen);
	void SetScreen (CDevice *pScreen)	{ m_pScreen = pScreen; }

	int Write (const void *pBuffer, size_t nCount) override;

	// The gate: open (the screen may be written) or shut. Main loop only.
	void SetOpen (boolean bOpen)	{ set_open (bOpen); }
	boolean IsOpen (void) const	{ return is_open (); }
	// While open: one held line onto the screen (after a note of what was
	// dropped, if anything was). Main loop only.
	void Release (void)		{ release (); }

	unsigned Held (void) const	{ return held (); }	// texts held since the start
	unsigned Dropped (void) const	{ return dropped (); }	// ... never shown: no room

private:
	void out (const char *pText, uint32_t nLength) override;
	void lock (void) override	{ m_Lock.Acquire (); }
	void unlock (void) override	{ m_Lock.Release (); }

	CDevice *m_pScreen;
	CSpinLock m_Lock;		// interrupt level: Circle's drivers may log from an interrupt
};

// The kernel's platform Log, behind the Mind's RAM ring (mind.log(): the
// ring takes every core line first, for `kilo log --host`, then hands it
// here). It passes lines on to CircleLog, except while muted:
// CKernel::DrainCircleLog mutes it to copy Circle's own log events into the
// ring alone, since CLogger already printed them.
class KernelLog final : public kilo::Log
{
public:
	KernelLog (kilo::Log *pNext) : m_pNext (pNext), m_bMuted (FALSE) {}
	void write (kilo::LogLevel Level, const char *pLine) override
	{
		if (!m_bMuted)
		{
			m_pNext->write (Level, pLine);
		}
	}
	void Mute (boolean bMuted)	{ m_bMuted = bMuted; }

private:
	kilo::Log *m_pNext;
	boolean m_bMuted;
};

// The body link's Serial for the Mind, which is built before the device is
// chosen (so the lines of the USB scan and the choice are in its ring):
// every call goes to the device set with Set(). Nothing calls it before
// then (the link opens in Mind::start()); if something did, it would read
// nothing and fail its writes.
class SerialSlot final : public kilo::Serial
{
public:
	SerialSlot (void) : m_pSerial (0) {}
	void Set (kilo::Serial *pSerial)	{ m_pSerial = pSerial; }

	int32_t read (uint8_t *pBuffer, uint32_t nCount) override
	{
		return m_pSerial != 0 ? m_pSerial->read (pBuffer, nCount) : 0;
	}
	int32_t write (const uint8_t *pBuffer, uint32_t nCount) override
	{
		return m_pSerial != 0 ? m_pSerial->write (pBuffer, nCount) : -1;
	}
	uint32_t tx_free (void) override
	{
		return m_pSerial != 0 ? m_pSerial->tx_free () : 0;
	}
	bool set_baud (uint32_t nBaud) override
	{
		return m_pSerial != 0 && m_pSerial->set_baud (nBaud);
	}

private:
	kilo::Serial *m_pSerial;
};

// GPIO4, the body's RESET, as an emulated open drain:
// released = input with no pull (the NyBoard's pull-up holds RESET high),
// asserted = output low. Never driven high.
class CircleResetGpio final : public kilo::Gpio
{
public:
	CircleResetGpio (void);			// released
	void reset_assert (void) override;
	void reset_release (void) override;

private:
	CGPIOPin m_Pin;
};

#endif
