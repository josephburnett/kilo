//
// camera.cpp: see camera.h.
//
#include "camera.h"
#include "camera/sensor.h"
#include "proto/kilo_model.h"
#include "util/log.h"
#include <camera/cameramodule1.h>
#include <circle/bcm2835.h>
#include <circle/bcm2835int.h>
#include <circle/bcmpropertytags.h>
#include <circle/gpiopin.h>
#include <circle/i2cmaster.h>
#include <circle/memio.h>
#include <circle/synchronize.h>
#include <circle/timer.h>
#include <vc4-regs-unicam.h>

using namespace kilo;
using camera::FrameKeeper;

static const unsigned PinSDA = 28;
static const unsigned PinSCL = 29;
static const unsigned PinPower = 41;
static const unsigned I2CDevice = 0;	// BSC0 ...
static const unsigned I2CConfig = 1;	// ... on GPIO28/29

// The sensor's registers: camera/sensor.h, the one place that knows them.
static const u8 SensorAddress = kilo::camera::sensor::kAddress;
static const u16 RegChipId = kilo::camera::sensor::kChipId;
static const u16 OV5647Id = kilo::camera::sensor::kOv5647;
static const unsigned WakeMs = 20;	// from its power-down line to its first answer
static const unsigned Tries = 3;	// ... tried this often, WakeMs apart

// The frame's own length in lines, most of them blank, and a line's time: the model's ([model.camera] frame_lines,
// line_us, which his recordings measured: the driver's own clocking would have a line 8 % longer). Together: how
// often a picture comes.
static const unsigned FrameLines = (unsigned) kilo::Numbers<float> ().model.camera.frame_lines;
static const unsigned LineNs = (unsigned) (kilo::Numbers<float> ().model.camera.line_us * 1000 + 0.5f);

// A 10-bit pixel is at most 0x3FF.
static const u16 MarkValue = 0xFFFF;
static const unsigned CacheLine = 64;
// How long the interrupt waits for a frame's last bytes to reach memory
// after the receiver said it has ended.
static const unsigned SettleUs = 20;

static const u32 ReceiverErrors = UNICAM_SBE | UNICAM_PBE | UNICAM_HOE | UNICAM_PLE | UNICAM_SSC
				| UNICAM_CRCE | UNICAM_IFO | UNICAM_OFO | UNICAM_BFO | UNICAM_DL;

// The I2C controller of I2CDevice, for ReadRegister().
static const uintptr I2CBase = ARM_BSC0_BASE;
static const u32 I2COn = 1 << 15, I2CStart = 1 << 7, I2CClear = 1 << 5, I2CRead = 1 << 0;	// its control
static const u32 I2CStretched = 1 << 9, I2CNoAnswer = 1 << 8, I2CHasByte = 1 << 5, I2CDone = 1 << 1;	// its status

static inline u32 ReadReg (u32 nOffset)			{ return read32 (ARM_CSI1_BASE + nOffset); }
static inline void WriteReg (u32 nOffset, u32 nValue)	{ write32 (ARM_CSI1_BASE + nOffset, nValue); }

CKiloCamera::CKiloCamera (CInterruptSystem *pInterrupt, kilo::Clock *pClock, kilo::Log *pLog)
:	m_pInterrupt (pInterrupt),
	m_pClock (pClock),
	m_pLog (pLog),
	m_pModule (0),
	m_Found (),
	m_pMemory (0),
	m_pNowhere (0),
	m_bOn (false)
{
}

void CKiloCamera::Start (void)
{
	if (!Find () || !Setup ())
	{
		CGPIOPin Power (PinPower, GPIOModeOutput);	// low: the sensor off
	}
}

void CKiloCamera::Fail (uint8_t uchState, uint8_t uchError)
{
	m_Found.state = uchState;
	m_Found.error = uchError;
}

// Is a sensor there, and which? With our own I2C transfers before the
// library's, which stop at the first failure without saying which it was.
bool CKiloCamera::Find (void)
{
	CGPIOPin Power (PinPower, GPIOModeOutput);
	Power.Write (HIGH);
	CTimer::Get ()->MsDelay (WakeMs);

	{	// Circle's I2C has no timeout: on a line held low it would wait for ever, so nothing is sent then
		CGPIOPin SDA (PinSDA, GPIOModeInputPullUp);
		CGPIOPin SCL (PinSCL, GPIOModeInputPullUp);
		CTimer::Get ()->usDelay (100);
		unsigned nSDA = SDA.Read (), nSCL = SCL.Read ();
		if (nSDA != HIGH || nSCL != HIGH)
		{
			logf (*m_pLog, LogLevel::Warn, "camera: its I2C lines do not idle high (SDA %u, SCL %u): not "
			      "tried; the ribbon?", nSDA, nSCL);
			Fail (KILO_CAMERA_STATE_ABSENT, KILO_CAMERA_ERROR_BUS_STUCK);

			return false;
		}
	}

	CI2CMaster I2C (I2CDevice, FALSE, I2CConfig);	// 100 kHz
	I2C.Initialize ();
	int nResult = 0;
	for (unsigned i = 0; i < Tries; i++)
	{
		if (i != 0)
		{
			CTimer::Get ()->MsDelay (WakeMs);
		}
		u8 Id[2] = {0, 0};
		for (unsigned k = 0; k < 2; k++)
		{
			u8 Reg[2] = {(u8) ((RegChipId + k) >> 8), (u8) (RegChipId + k)};
			nResult = I2C.Write (SensorAddress, Reg, sizeof Reg);
			if (nResult == sizeof Reg)
			{
				nResult = I2C.Read (SensorAddress, &Id[k], 1);
			}
			if (nResult < 0)
			{
				break;
			}
		}
		if (nResult < 0)
		{
			continue;
		}

		m_Found.sensor = (u16) (Id[0] << 8 | Id[1]);
		if (m_Found.sensor != OV5647Id)
		{
			logf (*m_pLog, LogLevel::Warn, "camera: a chip answers at I2C address 0x%x with id 0x%x, not an "
			      "OV5647 (0x%x): not started", (unsigned) SensorAddress, (unsigned) m_Found.sensor,
			      (unsigned) OV5647Id);
			Fail (KILO_CAMERA_STATE_ABSENT, KILO_CAMERA_ERROR_WRONG_SENSOR);

			return false;
		}
		logf (*m_pLog, LogLevel::Info, "camera: the sensor answers at I2C address 0x%x, chip id 0x%x (OV5647), "
		      "try %u", (unsigned) SensorAddress, (unsigned) m_Found.sensor, i + 1);

		return true;
	}

	logf (*m_pLog, LogLevel::Warn, "camera: none: nothing answers at I2C address 0x%x (%s, %u tries)",
	      (unsigned) SensorAddress, nResult == -I2C_MASTER_ERROR_CLKT ? "clock stretched too long" : "no acknowledge",
	      Tries);
	Fail (KILO_CAMERA_STATE_ABSENT, KILO_CAMERA_ERROR_NO_ANSWER);

	return false;
}

bool CKiloCamera::Setup (void)
{
	// The library asks the firmware for the receiver's power itself but does not say what came back.
	CBcmPropertyTags Tags;
	TPropertyTagDomainState Domain;
	Domain.nDomainId = DOMAIN_ID_UNICAM1;
	Domain.nOn = DOMAIN_STATE_ON;
	bool bPower = Tags.GetTag (PROPTAG_SET_DOMAIN_STATE, &Domain, sizeof Domain, 8);
	logf (*m_pLog, bPower ? LogLevel::Info : LogLevel::Warn, "camera: the receiver's power: the firmware %s (state %u)",
	      bPower ? "answered" : "refused", bPower ? (unsigned) Domain.nOn : 0);
	if (!bPower)
	{
		Fail (KILO_CAMERA_STATE_FAILED, KILO_CAMERA_ERROR_POWER);

		return false;
	}

	// Its destructor is never run: it would be the library's interrupt it disconnects.
	m_pModule = new CCameraModule1 (m_pInterrupt);
	if (!m_pModule->Initialize ())
	{
		logf (*m_pLog, LogLevel::Warn, "camera: the driver did not start the sensor (its own line says why)");
		Fail (KILO_CAMERA_STATE_FAILED, KILO_CAMERA_ERROR_START);

		return false;
	}
	bool bFormat = m_pModule->SetFormat (Width, Height, 10);
	CCameraDevice::TFormatInfo Info = {};
	if (bFormat)
	{
		Info = m_pModule->GetFormatInfo ();
	}
	if (   Info.Width != Width || Info.Height != Height || Info.BytesPerLine != BytesPerLine
	    || Info.ImageSize != FrameBytes || Info.Code != CCameraDevice::FormatSGBRG10)
	{
		logf (*m_pLog, LogLevel::Warn, "camera: format: asked for %ux%u 10-bit GBRG, the driver took %ux%u, %u B a "
		      "line, code 0x%x", Width, Height, Info.Width, Info.Height, Info.BytesPerLine, (unsigned) Info.Code);
		Fail (KILO_CAMERA_STATE_FAILED, KILO_CAMERA_ERROR_FORMAT);

		return false;
	}
	bool bControls =    m_pModule->SetControlValue (CCameraDevice::ControlVBlank, FrameLines - Height)
			 && m_pModule->SetControlValue (CCameraDevice::ControlAutoExposure, 1)
			 && m_pModule->SetControlValue (CCameraDevice::ControlAutoGain, 1)
			 && m_pModule->SetControlValue (CCameraDevice::ControlAutoWhiteBalance, 1);
	logf (*m_pLog, bControls ? LogLevel::Info : LogLevel::Warn,
	      "camera: format %ux%u, 10-bit Bayer GBRG, a frame of %u lines (%u us); exposure and gain the sensor's own until the "
	      "mind sets them, white balance %s", Width, Height, FrameLines, FrameLines * LineNs / 1000,
	      bControls ? "the sensor's own" : "NOT set");

	// The buffers: written by the receiver behind the cache's back. No line of
	// theirs may be dirty (it would be written over a frame later), so they
	// are cleaned out once here; after that the processor writes only the
	// mark, and cleans that.
	u8 *pMemory = new u8[FrameKeeper::kBuffers * FrameBytes + CacheLine];
	m_pMemory = (u8 *) (((uintptr) pMemory + CacheLine - 1) & ~(uintptr) (CacheLine - 1));
	pMemory = new u8[2 * CacheLine];
	m_pNowhere = (u8 *) (((uintptr) pMemory + CacheLine - 1) & ~(uintptr) (CacheLine - 1));
	unsigned nStart = CTimer::GetClockTicks ();
	CleanAndInvalidateDataCacheRange ((u32) (uintptr) m_pMemory, FrameKeeper::kBuffers * FrameBytes);
	unsigned nCacheUs = CTimer::GetClockTicks () - nStart;

	m_pInterrupt->DisconnectIRQ (ARM_IRQ_CAM1);	// the library's
	m_pInterrupt->ConnectIRQ (ARM_IRQ_CAM1, InterruptStub, this);

	m_Found.state = KILO_CAMERA_STATE_STARTING;
	m_Found.format = KILO_CAMERA_FORMAT_GBRG10P;
	m_Found.fps = (u8) ((1000000000u + FrameLines * LineNs / 2) / (FrameLines * LineNs));
	m_Found.width = Width;
	m_Found.height = Height;

	m_bOn = true;
	if (!m_pModule->Start (false))
	{
		m_bOn = false;
		m_pInterrupt->DisconnectIRQ (ARM_IRQ_CAM1);
		logf (*m_pLog, LogLevel::Warn, "camera: the driver did not start the frames (its own line says why)");
		Fail (KILO_CAMERA_STATE_FAILED, KILO_CAMERA_ERROR_START);

		return false;
	}
	m_Count.started_us = m_pClock->now_us ();
	logf (*m_pLog, LogLevel::Info, "camera: started, waiting for frames; %u buffers, %u KB of memory (their cache "
	      "cleaned in %u us)", FrameKeeper::kBuffers, FrameKeeper::kBuffers * FrameBytes / 1024, nCacheUs);

	return true;
}

void CKiloCamera::Stop (void)
{
	if (m_bOn)
	{
		m_pModule->Stop ();
		m_bOn = false;
	}
}

void CKiloCamera::counters (camera::Counters *pOut)
{
	m_Lock.Acquire ();
	*pOut = m_Count;
	pOut->first_us = m_Frames.first_us ();
	pOut->t_us = m_Frames.latest_us ();
	pOut->seq = m_Frames.latest_seq ();
	pOut->frames = m_Frames.frames ();
	pOut->dropped = m_Frames.dropped ();
	pOut->short_frames = m_Frames.broken ();
	m_Lock.Release ();
}

bool CKiloCamera::hold (uint32_t nAfter, camera::Frame *pOut)
{
	m_Lock.Acquire ();
	int nBuffer = m_Frames.hold (nAfter);
	m_Lock.Release ();
	if (nBuffer == FrameKeeper::kNone)
	{
		return false;
	}

	// The receiver wrote it behind the cache: what the cache still has of
	// this memory is an older frame's. With the interrupts on: nothing
	// writes a held buffer.
	unsigned nStart = CTimer::GetClockTicks ();
	CleanAndInvalidateDataCacheRange ((u32) (uintptr) Pixels (nBuffer), FrameBytes);
	unsigned nUs = CTimer::GetClockTicks () - nStart;
	m_Lock.Acquire ();
	if (nUs > m_Count.hold_max_us)
	{
		m_Count.hold_max_us = nUs;
	}
	m_Lock.Release ();

	pOut->pixels = Pixels (nBuffer);
	pOut->stride = Width;
	pOut->width = Width;
	pOut->height = Height;
	pOut->seq = m_Frames.seq (nBuffer);
	pOut->t_us = m_Frames.t_us (nBuffer);
	pOut->buffer = nBuffer;

	return true;
}

void CKiloCamera::release (const camera::Frame &rFrame)
{
	m_Lock.Acquire ();
	m_Frames.release (rFrame.buffer);
	m_Lock.Release ();
}

// One of the sensor's registers read (pRead) or written, at the clock the driver left the bus at (400 kHz). With a
// limit, which Circle's I2C does not have: a line held low must not hold core 2 for ever. False: no answer by then.
bool CKiloCamera::Transfer (u16 usRegister, u8 *pRead, u8 uchWrite, unsigned nLimitUs)
{
	unsigned nStart = CTimer::GetClockTicks ();
	PeripheralEntry ();
	bool bOK = true;
	for (unsigned nPart = 0; bOK && nPart < (pRead != 0 ? 2u : 1u); nPart++)	// which register (and its new value); then its byte
	{
		write32 (I2CBase + ARM_BSC_A__OFFSET, SensorAddress);
		write32 (I2CBase + ARM_BSC_C__OFFSET, I2CClear);
		write32 (I2CBase + ARM_BSC_S__OFFSET, I2CStretched | I2CNoAnswer | I2CDone);
		write32 (I2CBase + ARM_BSC_DLEN__OFFSET, nPart == 1 ? 1 : pRead != 0 ? 2 : 3);
		if (nPart == 0)
		{
			write32 (I2CBase + ARM_BSC_FIFO__OFFSET, usRegister >> 8);
			write32 (I2CBase + ARM_BSC_FIFO__OFFSET, usRegister & 0xFF);
			if (pRead == 0)
			{
				write32 (I2CBase + ARM_BSC_FIFO__OFFSET, uchWrite);
			}
		}
		write32 (I2CBase + ARM_BSC_C__OFFSET, I2COn | I2CStart | (nPart == 0 ? 0 : I2CRead));

		u32 nStatus;
		do
		{
			nStatus = read32 (I2CBase + ARM_BSC_S__OFFSET);
			bOK = CTimer::GetClockTicks () - nStart < nLimitUs;
		}
		while (bOK && !(nStatus & I2CDone));
		bOK = (nStatus & I2CDone) && !(nStatus & (I2CNoAnswer | I2CStretched));
		if (bOK && nPart == 1)
		{
			bOK = nStatus & I2CHasByte;
			*pRead = (u8) read32 (I2CBase + ARM_BSC_FIFO__OFFSET);
		}
	}
	if (!bOK)
	{
		write32 (I2CBase + ARM_BSC_C__OFFSET, I2CClear);	// the controller off: what it was sending ends here
	}
	write32 (I2CBase + ARM_BSC_S__OFFSET, I2CStretched | I2CNoAnswer | I2CDone);
	PeripheralExit ();

	return bOK;
}

// (what the transfer took comes off the time there is: at least 1 us, so that a sensor that never answers ends it)
bool CKiloCamera::Register (u16 usRegister, u8 *pRead, u8 uchWrite, uint32_t *pLeftUs)
{
	if (!m_bOn || *pLeftUs == 0)
	{
		return false;
	}
	unsigned nStart = CTimer::GetClockTicks ();
	bool bOK = Transfer (usRegister, pRead, uchWrite, *pLeftUs);
	unsigned nTook = CTimer::GetClockTicks () - nStart;
	*pLeftUs = nTook + 1 < *pLeftUs ? *pLeftUs - nTook - 1 : 0;

	return bOK;
}

bool CKiloCamera::reg_read (uint16_t usRegister, uint8_t *pValue, uint32_t *pLeftUs)
{
	return Register (usRegister, pValue, 0, pLeftUs);
}

bool CKiloCamera::reg_write (uint16_t usRegister, uint8_t uchValue, uint32_t *pLeftUs)
{
	return Register (usRegister, 0, uchValue, pLeftUs);
}

void CKiloCamera::Mark (int nBuffer)
{
	volatile u16 *pLast = Pixels (nBuffer) + Width * Height - 1;
	*pLast = MarkValue;
	CleanAndInvalidateDataCacheRange ((u32) (uintptr) pLast, sizeof *pLast);
}

bool CKiloCamera::Whole (int nBuffer)
{
	volatile u16 *pLast = Pixels (nBuffer) + Width * Height - 1;
	unsigned nStart = CTimer::GetClockTicks ();
	do
	{
		CleanAndInvalidateDataCacheRange ((u32) (uintptr) pLast, sizeof *pLast);
		if (*pLast != MarkValue)
		{
			return true;
		}
	}
	while (CTimer::GetClockTicks () - nStart < SettleUs);

	return false;
}

void CKiloCamera::Promise (int nBuffer)
{
	u8 *pTo = nBuffer != FrameKeeper::kNone ? (u8 *) Pixels (nBuffer) : m_pNowhere;
	u32 nAddress = BUS_ADDRESS ((uintptr) pTo);
	WriteReg (UNICAM_IBSA0, nAddress);
	WriteReg (UNICAM_IBEA0, nAddress + (nBuffer != FrameKeeper::kNone ? FrameBytes : 0));
}

// The receiver takes the next frame's address when that frame starts, so an
// address written during a frame is the following one's. It is written at
// the frame's start or on a line within it, never at its end: the next may
// have started by then, and whether it took the address could not be known.
// (The order Linux's driver for this receiver, bcm2835-unicam, keeps.)
// Until a buffer is promised the receiver is sent nowhere, so a frame whose
// start and lines were all missed here cannot be written over the last one.
void CKiloCamera::InterruptHandler (void)
{
	unsigned nStart = CTimer::GetClockTicks ();
	PeripheralEntry ();

	u32 nStatus = ReadReg (UNICAM_STA);
	WriteReg (UNICAM_STA, nStatus);		// writing them back clears them
	u32 nImage = ReadReg (UNICAM_ISTA);
	WriteReg (UNICAM_ISTA, nImage);

	m_Count.interrupts++;
	m_Count.rx_status |= nStatus;
	if (nStatus & ReceiverErrors)
	{
		m_Count.rx_errors++;
	}

	if (m_bOn && (nStatus & (UNICAM_IS | UNICAM_PI0)))
	{
		bool bEnd = (nImage & UNICAM_FEI) || (nStatus & UNICAM_PI0);
		if (bEnd)
		{
			int nCurrent = m_Frames.current ();
			bool bWhole = nCurrent != FrameKeeper::kNone && Whole (nCurrent);
			if (nCurrent != FrameKeeper::kNone && !bWhole)
			{
				m_Count.short_at = ReadReg (UNICAM_IBWP) - BUS_ADDRESS ((uintptr) Pixels (nCurrent));
			}
			bool bPromised = m_Frames.promised () != FrameKeeper::kNone;
			m_Lock.Acquire ();
			m_Frames.frame_end (bWhole, m_pClock->now_us ());
			m_Lock.Release ();
			DataSyncBarrier ();
			asm volatile ("sev");	// core 2 waits for it (cores.h)
			if (!bPromised)
			{
				Promise (FrameKeeper::kNone);
			}
		}
		if ((nImage & UNICAM_FSI) && m_Frames.promised () == FrameKeeper::kNone)
		{
			Promise (FrameKeeper::kNone);	// this frame has the address it needs; the next has none yet
		}
		if ((nImage & (UNICAM_FSI | UNICAM_LCI)) && !bEnd && m_Frames.promised () == FrameKeeper::kNone)
		{
			m_Lock.Acquire ();
			int nNext = m_Frames.frame_start ();
			m_Lock.Release ();
			if (nNext != FrameKeeper::kNone)
			{
				Mark (nNext);
				Promise (nNext);
			}
		}
	}

	PeripheralExit ();
	unsigned nUs = CTimer::GetClockTicks () - nStart;
	if (nUs > m_Count.isr_max_us)
	{
		m_Count.isr_max_us = nUs;
	}
}

void CKiloCamera::InterruptStub (void *pParam)
{
	static_cast<CKiloCamera *> (pParam)->InterruptHandler ();
}
