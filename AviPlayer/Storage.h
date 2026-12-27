#pragma once
#include <Arduino.h>

// SD at /sd and a USB flash drive at /usb, both mounted at the same time.
// Nothing here ever formats a drive; callers must open files read-only.
enum Drive { DRIVE_SD = 0, DRIVE_USB = 1 };

void storageBegin(uint32_t usbWaitMs);
bool storagePoll();              // USB hot-plug; call only with no file open.
                                 // Returns true if a mount state changed.
bool storageRetrySD();           // try again if the card did not mount
bool storageMounted(Drive d);
bool storageUsbRemoved();        // unplugged and not yet cleaned up by storagePoll()
