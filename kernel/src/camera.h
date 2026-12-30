//
// camera.h: the ribbon camera (OV5647, the Camera Module 1 and its copies)
// on the Pi 2 B's CSI connector, into memory, for the mind (mind/camera/).
//
// Circle's author's libcamera (kernel/libcamera) switches the sensor on, sets it up over I2C and sets
// up the SoC's camera receiver (Unicam). The receiver's interrupt is
// ours, not the library's, for two reasons:
// - the library's cleans the cache over a whole frame (600 KB) inside the
//   interrupt, long enough for the body link's 16-byte FIFO (640 us at
//   250000 baud) to overrun; ours touches one cache line;
// - the library's hands its buffers out in a fixed ring, so a frame that is
//   read slowly stops the capture; ours goes on around it (camera/frames.h).
//
// What it takes from the SoC, none of it used by anything else here:
//   GPIO28, 29   SDA, SCL to the sensor (BSC0, ALT0), on the CSI connector
//   GPIO41       the sensor's power-down line, on the CSI connector (high: on)
//   BSC0         the I2C controller (the header's GPIO2/3 are BSC1): the start's, then core 2's, which sets the
//                sensor's exposure, gain and frame length and reads them back (mind/vision/worker.h, mind/camera/sensor.h)
//   GPIO32       the camera's light: never switched on
//   CAM1 clock   its own clock generator, 100 MHz (the sound's PWM clock is another)
//   Unicam 1     with its own DMA: no channel of the DMA controller is used
//   IRQ CAM1     on core 0 like every other: about 5 a frame
//
// The format: 640x480, the smallest the driver has (the whole field of
// view, binned), 10-bit Bayer, one every [model.camera] frame_lines of
// line_us (61.7 ms). A frame is 614400 B in memory (a word a pixel). Each
// is read out in 14 ms; the sensor then waits, so it may gather light
// for nearly the whole frame. The start leaves the sensor's own automatic
// exposure and gain on; the mind takes them over once its first setting
// has been read back (mind/vision/light.h), and makes the frame longer
// for more light while he is still.
//
#ifndef KILO_SRC_CAMERA_H
#define KILO_SRC_CAMERA_H

#include "camera/camera.h"
#include "camera/frames.h"
#include "platform.h"
#include <circle/interrupt.h>
#include <circle/spinlock.h>
#include <circle/types.h>

class CCameraModule1;

class CKiloCamera final : public kilo::camera::Camera
{
public:
	static const unsigned Width = kilo::camera::kWidth;
	static const unsigned Height = kilo::camera::kHeight;
	static const unsigned BytesPerLine = Width * 2;
	static const unsigned FrameBytes = BytesPerLine * Height;

	CKiloCamera (CInterruptSystem *pInterrupt, kilo::Clock *pClock, kilo::Log *pLog);

	// Find the camera and start it: about 100 ms with one, about 70 ms
	// with none (it waits for the sensor to wake). Every step is a log line; with no camera there is one
	// warning. Whatever happens it returns, and found() says what it was.
	void Start (void);
	// The sensor and the receiver off (before a restart).
	void Stop (void);

	// kilo::camera::Camera
	const kilo_now_camera_t &found (void) const override	{ return m_Found; }
	void counters (kilo::camera::Counters *pOut) override;
	bool hold (uint32_t nAfter, kilo::camera::Frame *pOut) override;
	void release (const kilo::camera::Frame &rFrame) override;
	bool reg_read (uint16_t usRegister, uint8_t *pValue, uint32_t *pLeftUs) override;
	bool reg_write (uint16_t usRegister, uint8_t uchValue, uint32_t *pLeftUs) override;

private:
	bool Find (void);		// the sensor answers with its chip id
	bool Setup (void);		// the format, the buffers, the interrupt, frames on
	void Fail (uint8_t uchState, uint8_t uchError);
	bool Transfer (u16 usRegister, u8 *pRead, u8 uchWrite, unsigned nLimitUs);	// pRead 0: a write
	bool Register (u16 usRegister, u8 *pRead, u8 uchWrite, uint32_t *pLeftUs);

	void InterruptHandler (void);
	static void InterruptStub (void *pParam);
	bool Whole (int nBuffer);	// the frame's last pixel has arrived
	void Promise (int nBuffer);	// the receiver's next frame goes here (kNone: nowhere)
	void Mark (int nBuffer);	// ... with a mark in its last pixel no sensor can send

	uint16_t *Pixels (int nBuffer) const	{ return (uint16_t *) (m_pMemory + nBuffer * FrameBytes); }

private:
	CInterruptSystem *m_pInterrupt;
	kilo::Clock *m_pClock;
	kilo::Log *m_pLog;
	CCameraModule1 *m_pModule;	// 0: no camera
	kilo_now_camera_t m_Found;
	u8 *m_pMemory;			// the frame buffers, one after the other
	u8 *m_pNowhere;			// where a frame with no buffer is sent: 0 bytes are written there
	volatile bool m_bOn;		// the interrupt acts

	// The interrupt's; the readers, on core 0 (the laptop's fetch) and core 2
	// (mind/vision/worker.h), read and change them under the lock, each for
	// a few instructions: the interrupt waits no longer than that.
	CSpinLock m_Lock;
	kilo::camera::FrameKeeper m_Frames;
	kilo::camera::Counters m_Count;
};

#endif
