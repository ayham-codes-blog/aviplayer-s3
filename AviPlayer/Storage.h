#pragma once
#include <Arduino.h>

// Mounts SD at /sd, or (if no card) a USB flash drive at /usb.
// Returns the mount point, or nullptr if neither is available yet.
const char *storageMount(uint32_t usbWaitMs);
bool storageUsbRemoved();
