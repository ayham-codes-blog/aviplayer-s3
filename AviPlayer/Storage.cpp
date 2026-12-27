#include "Storage.h"
#include <SPI.h>
#include <SD.h>
#include <string.h>
#include "usb/usb_host.h"
// Top-level header of the CI-built library: this is what lets arduino-cli
// find it. It pulls in usb/msc_host.h and usb/msc_host_vfs.h.
#include <usb_host_msc.h>
// Only the SD pin numbers are needed here; keep them in one place.
#include "PinsStorage.h"

static SPIClass sdSPI(HSPI);
static bool sdMounted = false;
static bool usbStarted = false;
static bool usbTried = false;      // one mount attempt per plug-in
static volatile int usbAddr = -1;
static volatile bool usbGone = false;
static msc_host_device_handle_t mscDev = nullptr;
static msc_host_vfs_handle_t mscVfs = nullptr;

static bool mountSD() {
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  const uint32_t speeds[] = {SD_SPI_HZ, 10000000};
  for (uint32_t hz : speeds) {
    if (SD.begin(SD_CS, sdSPI, hz, "/sd", 5, false /* never format */)) return true;
    SD.end();
  }
  sdSPI.end();
  return false;
}

static void usbLibTask(void *) {
  for (;;) {
    uint32_t flags = 0;
    usb_host_lib_handle_events(portMAX_DELAY, &flags);
  }
}

static void mscEvent(const msc_host_event_t *event, void *) {
  // The enum is declared inside the struct, so C++ needs the struct scope.
  if (event->event == msc_host_event_t::MSC_DEVICE_CONNECTED)
    usbAddr = event->device.address;
  else if (event->event == msc_host_event_t::MSC_DEVICE_DISCONNECTED) {
    usbAddr = -1;
    usbGone = true;
  }
}

static bool startUsb() {
  usb_host_config_t host = {};
  host.intr_flags = ESP_INTR_FLAG_LEVEL1;
  if (usb_host_install(&host) != ESP_OK) return false;
  xTaskCreatePinnedToCore(usbLibTask, "usblib", 4096, nullptr, 6, nullptr, 0);

  msc_host_driver_config_t drv = {};
  drv.create_backround_task = true;   // (sic) spelled this way in the API
  drv.task_priority = 5;
  drv.stack_size = 4096;
  drv.core_id = 0;
  drv.callback = mscEvent;
  return msc_host_install(&drv) == ESP_OK;
}

static void unmountUsb() {
  if (mscVfs) { msc_host_vfs_unregister(mscVfs); mscVfs = nullptr; }
  if (mscDev) { msc_host_uninstall_device(mscDev); mscDev = nullptr; }
}

static bool mountUsb(uint8_t addr) {
  if (msc_host_install_device(addr, &mscDev) != ESP_OK) {
    mscDev = nullptr;
    return false;
  }
  esp_vfs_fat_mount_config_t cfg = {};
  cfg.format_if_mount_failed = false;   // never format the user's drive
  cfg.max_files = 4;
  cfg.allocation_unit_size = 16384;
  if (msc_host_vfs_register(mscDev, "/usb", &cfg, &mscVfs) != ESP_OK) {
    mscVfs = nullptr;
    unmountUsb();
    return false;
  }
  return true;
}

// A pulled card stays "mounted" until something reads it, so probe sector 0.
static bool sdVanished() {
  static uint32_t last = 0;
  static uint8_t fails = 0;
  static uint8_t sector[512];
  if (!sdMounted || millis() - last < 2000) return false;
  last = millis();
  if (SD.readRAW(sector, 0)) { fails = 0; return false; }
  if (++fails < 2) return false;
  fails = 0;
  SD.end();
  sdSPI.end();
  sdMounted = false;
  return true;
}

bool storagePoll() {
  bool changed = sdVanished();
  if (usbGone) {
    usbGone = false;
    changed = mscVfs != nullptr;
    unmountUsb();
    usbTried = false;
  }
  int addr = usbAddr;
  if (addr >= 0 && !usbTried) {
    usbTried = true;
    if (mountUsb((uint8_t)addr)) changed = true;
  }
  return changed;
}

bool storageRetrySD() {
  if (!sdMounted) sdMounted = mountSD();
  return sdMounted;
}

void storageBegin(uint32_t usbWaitMs) {
  sdMounted = mountSD();
  // Always bring up USB as well, whether or not the card mounted.
  usbStarted = startUsb();
  if (!usbStarted) return;
  uint32_t t0 = millis();
  while (usbAddr < 0 && millis() - t0 < usbWaitMs) delay(50);
  storagePoll();
}

bool storageMounted(Drive d) { return d == DRIVE_SD ? sdMounted : mscVfs != nullptr; }

bool storageUsbRemoved() { return usbGone; }
