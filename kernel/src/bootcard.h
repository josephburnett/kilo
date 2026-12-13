//
// bootcard.h: the SD card's FAT partition. The core's KernelStore
// (mind/platform.h) for users that never overlap: the kernel updater
// (mind/update/updater.h, `kilo update --host`: kernel7.new, kernel7.img,
// kernel7.old), the boot-time flash check (mind/flash/cardflash.h, the
// card route: body.json, body.bin, body-result.txt) and the body images kept
// after a flash (mind/flash/keeper.h: body-good.img, body-prev.img, and
// --persist's body.bin and body.json).
//
// Circle's FatFs addon (addon/fatfs, ChaN's FatFs: long names, read and
// write) over its SD driver (addon/SDCard; the EMMC controller, polled from
// the calling core with no interrupt: kernel/Makefile builds Circle with
// NO_SDHOST). Circle's own lib/fs/fat reads 8.3 names only, and "body.json"
// is not one.
//
// Every call spins: the SD driver busy-waits (Circle's NO_BUSY_WAIT is off),
// so the core that makes it stops for the duration: the main loop for these
// users, who log their own steps. Not for interrupt context. FatFs is built
// reentrant (a lock per volume), so a call here waits for one the card
// saver's core (cardcore.h) has under way.
//
#ifndef KILO_SRC_BOOTCARD_H
#define KILO_SRC_BOOTCARD_H

#include "util/log.h"
#include "platform.h"
#include <SDCard/emmc.h>
#include <fatfs/ff.h>
#include <circle/interrupt.h>
#include <circle/timer.h>
#include <circle/types.h>

class CBootCard : public kilo::KernelStore
{
public:
	CBootCard (CInterruptSystem *pInterrupt, CTimer *pTimer, kilo::Log *pLog);

	// The SD card and its FAT partition, once: later calls return the first
	// one's result without touching the card again.
	boolean Mount (void);

	// kilo::KernelStore, for the kernel updater, the boot flash check and
	// the keeper: one file open at a time. The first call mounts the card.
	// Failures are logged with FatFs's error and the file's name.
	Result create (const char *pName) override;
	Result open (const char *pName) override;
	Result write (const uint8_t *pData, uint32_t nLen) override;
	int32_t read (uint8_t *pBuffer, uint32_t nLen) override;
	Result close (void) override;
	Result remove (const char *pName) override;
	Result rename (const char *pFrom, const char *pTo) override;
	Result sync (void) override;

private:
	// "SD:/name"
	void Path (char *pOut, unsigned nSize, const char *pName) const;

private:
	CInterruptSystem *m_pInterrupt;
	CTimer *m_pTimer;
	kilo::Log *m_pLog;
	CEMMCDevice *m_pEMMC;		// built at the first Mount()
	boolean m_bTried;
	boolean m_bMounted;
	FATFS m_FileSystem;
	FIL m_KernelFile;		// the KernelStore's open file
	boolean m_bKernelOpen;
	boolean m_bKernelWriting;
	char m_OpenName[32];		// the KernelStore's open file, for the log

	friend class CRecordCard;
};

// The flight recorder's saver (mind/record/saver.h) on the same FAT
// partition: kilo::RecordCard with a file and a directory object of its
// own, so the KernelStore's users never disturb it. The
// first ready() mounts the card (CBootCard::Mount: once, at the boot flash
// check normally). Every call spins as the SD driver does. A save's calls
// run on core 1 (cardcore.h), the saver's others (the scan, read-backs,
// deletes, the bench) on the main loop in quiet passes, never two at once.
// None of them logs: core 1 must not touch the Mind's log.
class CRecordCard : public kilo::RecordCard
{
public:
	CRecordCard (CBootCard *pCard);

	bool ready (void) override;
	Result make_dir (const char *pPath) override;
	Result create (const char *pPath) override;
	Result append (const char *pPath) override;
	Result open (const char *pPath) override;
	Result seek (uint32_t nOffset) override;
	Result write (const uint8_t *pData, uint32_t nLen) override;
	int32_t read (uint8_t *pBuffer, uint32_t nLen) override;
	Result sync (void) override;
	Result close (void) override;
	Result remove (const char *pPath) override;
	Result rename (const char *pFrom, const char *pTo) override;
	Result list_begin (const char *pDir) override;
	Result list_next (char *pName, uint32_t nSize, uint32_t *pSize) override;

private:
	Result Open (const char *pPath, BYTE uchMode);

	CBootCard *m_pCard;
	FIL m_File;
	boolean m_bOpen;
	DIR m_Dir;
	boolean m_bListing;
};

#endif
