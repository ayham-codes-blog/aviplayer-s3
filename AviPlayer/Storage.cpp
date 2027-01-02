#include "Storage.h"
#include <SPI.h>
#include <SD.h>
#include <string.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <utime.h>
#include <sys/stat.h>
#include <vector>
#include "esp_vfs_fat.h"
#include "esp_rom_crc.h"
#include "diskio_impl.h"
#include "ff.h"
#include "sd_diskio.h"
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
static uint32_t generation[2] = {0, 0};
static BYTE usbDrive = 0xFF;       // FatFs drive number of /usb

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
  if (ff_diskio_get_drive(&usbDrive) != ESP_OK) usbDrive = 0xFF;   // the one register takes
  if (msc_host_vfs_register(mscDev, "/usb", &cfg, &mscVfs) != ESP_OK) {
    mscVfs = nullptr;
    unmountUsb();
    return false;
  }
  generation[DRIVE_USB]++;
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
    changed |= mscVfs != nullptr;    // keep an SD change seen above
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
  if (!sdMounted && (sdMounted = mountSD())) generation[DRIVE_SD]++;
  return sdMounted;
}

void storageBegin(uint32_t usbWaitMs) {
  if ((sdMounted = mountSD())) generation[DRIVE_SD]++;
  // Always bring up USB as well, whether or not the card mounted.
  usbStarted = startUsb();
  if (!usbStarted) return;
  uint32_t t0 = millis();
  while (usbAddr < 0 && millis() - t0 < usbWaitMs) delay(50);
  storagePoll();
}

bool storageMounted(Drive d) { return d == DRIVE_SD ? sdMounted : mscVfs != nullptr; }

bool storageUsbRemoved() { return usbGone; }

uint32_t storageGeneration(Drive d) { return generation[d]; }

bool storageAlive(Drive d) {
  if (d == DRIVE_USB) return mscVfs && !usbGone;
  static uint8_t sector[512];
  return sdMounted && SD.readRAW(sector, 0);
}

bool storageSpace(Drive d, uint64_t &total, uint64_t &freeBytes) {
  total = freeBytes = 0;
  if (!storageMounted(d)) return false;
  if (d == DRIVE_USB) return esp_vfs_fat_info("/usb", &total, &freeBytes) == ESP_OK;
  total = SD.totalBytes();
  const uint64_t used = SD.usedBytes();
  freeBytes = total > used ? total - used : 0;
  return total != 0;
}

// ------------------------------------------------------------ file actions
// The only writes to a drive. A new file is built under a temporary name,
// synced and size-checked before it takes its real name, and a move deletes
// the original only after that.
#define FS_DEPTH     16
#define FS_PATH_LEN  500
#define FS_NAME_LEN  255
#define FS_CLUSTER   32768ULL        // generous size for the free-space check

struct DirItem { std::string name; bool dir; };

static Drive driveOf(const std::string &p) {
  return p.compare(0, 4, "/usb") == 0 ? DRIVE_USB : DRIVE_SD;
}

// path is root itself or lies inside it (FAT ignores case)
static bool isUnder(const std::string &path, const std::string &root) {
  return path.size() >= root.size() &&
         !strncasecmp(path.c_str(), root.c_str(), root.size()) &&
         (path.size() == root.size() || path[root.size()] == '/');
}

// Why did the last call on this path fail?
static FsResult failure(const std::string &path) {
  const int e = errno;
  if (!storageAlive(driveOf(path))) return FS_GONE;
  if (e == ENOSPC) return FS_NO_SPACE;
  if (e == EROFS || e == EACCES || e == EPERM) return FS_PROTECTED;
  return FS_IO;
}

// Everything in a folder, hidden files included. The folder is closed again
// before the caller changes anything in it.
static FsResult listDir(const std::string &path, std::vector<DirItem> &out) {
  DIR *d = opendir(path.c_str());
  if (!d) return failure(path);
  errno = 0;
  while (dirent *e = readdir(d)) {
    if (strcmp(e->d_name, ".") && strcmp(e->d_name, ".."))
      out.push_back({e->d_name, e->d_type == DT_DIR});
    errno = 0;
  }
  const int err = errno;
  closedir(d);
  errno = err;
  return err ? failure(path) : FS_OK;
}

static FsResult measure(const std::string &path, FsStats &s, bool (*keepGoing)(), int depth) {
  struct stat st;
  if (path.size() > FS_PATH_LEN || depth > FS_DEPTH) return FS_LIMIT;
  if (keepGoing && !keepGoing()) return FS_CANCELLED;
  if (stat(path.c_str(), &st)) return failure(path);
  if (!S_ISDIR(st.st_mode)) {
    const uint32_t size = (uint32_t)st.st_size;      // off_t is signed 32-bit
    s.files++;
    s.bytes += size;
    s.needed += (size + FS_CLUSTER - 1) / FS_CLUSTER * FS_CLUSTER;
    return FS_OK;
  }
  s.dirs++;
  s.needed += FS_CLUSTER;
  std::vector<DirItem> items;
  FsResult r = listDir(path, items);
  for (size_t i = 0; i < items.size() && r == FS_OK; i++)
    r = measure(path + "/" + items[i].name, s, keepGoing, depth + 1);
  return r;
}

FsResult fsMeasure(const std::string &path, FsStats &s, bool (*keepGoing)()) {
  return measure(path, s, keepGoing, 0);
}

// An unused "dir/~tagNNN.tmp", or "" if there are none left.
static std::string spareName(const std::string &dir, const char *tag) {
  char leaf[20];
  struct stat st;
  for (unsigned i = 0; i < 1000; i++) {
    snprintf(leaf, sizeof(leaf), "/~%s%03u.tmp", tag, i);
    if (stat((dir + leaf).c_str(), &st)) return dir + leaf;
  }
  return "";
}

// "name (2).ext", "name (3).ext", ... "" if none is free.
static std::string freeName(const std::string &dir, const std::string &name, bool isDir) {
  const size_t dot = isDir ? std::string::npos : name.rfind('.');
  std::string stem = dot == std::string::npos || !dot ? name : name.substr(0, dot);
  const std::string ext = name.substr(stem.size());
  struct stat st;
  for (unsigned i = 2; i < 100; i++) {
    char n[8];
    snprintf(n, sizeof(n), " (%u)", i);
    while (!stem.empty() && stem.size() + strlen(n) + ext.size() > FS_NAME_LEN) {
      do stem.pop_back();            // never split a UTF-8 character
      while (!stem.empty() && ((uint8_t)stem.back() & 0xC0) == 0x80);
    }
    const std::string p = dir + "/" + stem + n + ext;
    if (stat(p.c_str(), &st)) return p;
  }
  return "";
}

// Gives the finished file `from` the name `to`. An existing `to` is set aside
// first and removed only once the new file is in place.
static FsResult takeName(const std::string &from, const std::string &to,
                         const std::string &dir, FsJob &job) {
  struct stat st;
  std::string old;
  uint32_t oldSize = 0;
  if (!stat(to.c_str(), &st)) {
    oldSize = (uint32_t)st.st_size;
    old = spareName(dir, "old");
    if (old.empty()) return FS_LIMIT;
    if (rename(to.c_str(), old.c_str())) return failure(to);
  }
  if (rename(from.c_str(), to.c_str())) {
    const FsResult r = failure(to);
    if (!old.empty()) rename(old.c_str(), to.c_str());
    return r;
  }
  if (!old.empty()) {
    unlink(old.c_str());
    if (job.changed) job.changed(to.c_str(), nullptr, oldSize);
  }
  return FS_OK;
}

// Reads the finished copy back from the drive and compares CRC-32.
static FsResult checkCopy(const std::string &path, uint32_t size, uint32_t want, FsJob &job) {
  const int in = ::open(path.c_str(), O_RDONLY);
  if (in < 0) return failure(path);
  FsResult r = FS_OK;
  uint32_t crc = 0, seen = 0;
  while (seen < size && r == FS_OK) {
    const size_t n = size - seen < job.bufLen ? size - seen : job.bufLen;
    errno = 0;
    const ssize_t got = ::read(in, job.buf, n);
    if (got <= 0) { r = failure(path); break; }
    crc = esp_rom_crc32_le(crc, job.buf, got);
    seen += got;
    if (job.tick && !job.tick(job)) r = FS_CANCELLED;
  }
  ::close(in);
  return r == FS_OK && crc != want ? FS_VERIFY : r;
}

static FsResult copyFile(const std::string &src, const std::string &dst,
                         const std::string &dir, const struct stat &st, FsJob &job) {
  const uint32_t size = (uint32_t)st.st_size;
  const int in = ::open(src.c_str(), O_RDONLY);
  if (in < 0) return failure(src);
  const std::string tmp = spareName(dir, "copy");
  const int out = tmp.empty() ? -1 : ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0666);
  if (out < 0) {
    const FsResult r = tmp.empty() ? FS_LIMIT : failure(tmp);
    ::close(in);
    return r;
  }
  FsResult r = FS_OK;
  uint32_t copied = 0, crc = 0;
  while (copied < size && r == FS_OK) {
    errno = 0;
    const size_t want = size - copied < job.bufLen ? size - copied : job.bufLen;
    const ssize_t got = ::read(in, job.buf, want);
    if (got <= 0) { r = failure(src); break; }
    crc = esp_rom_crc32_le(crc, job.buf, got);
    for (ssize_t at = 0; at < got;) {
      errno = 0;
      const ssize_t put = ::write(out, job.buf + at, got - at);
      if (put <= 0) {
        if (!errno) errno = ENOSPC;  // FatFs: a short write means "full"
        r = failure(tmp);
        break;
      }
      at += put;
    }
    if (r != FS_OK) break;
    copied += got;
    job.done += got;
    if (job.tick && !job.tick(job)) r = FS_CANCELLED;
  }
  if (r == FS_OK && fsync(out)) r = failure(tmp);
  if (::close(out) && r == FS_OK) r = failure(tmp);
  ::close(in);
  struct stat made;
  if (r == FS_OK && (stat(tmp.c_str(), &made) || (uint32_t)made.st_size != size)) r = FS_VERIFY;
  if (r == FS_OK) r = checkCopy(tmp, size, crc, job);
  if (r == FS_OK) {
    struct utimbuf times = {st.st_mtime, st.st_mtime};
    utime(tmp.c_str(), &times);      // best effort: keeps "sort by date" useful
    r = takeName(tmp, dst, dir, job);
  }
  if (r != FS_OK) unlink(tmp.c_str());     // only ever the incomplete copy
  return r;
}

FsResult fsWriteText(const std::string &path, const std::string &data) {
  return fsWriteData(path, data.data(), data.size());
}

FsResult fsWriteData(const std::string &path, const void *data, size_t size) {
  if (path.size() > FS_PATH_LEN) return FS_LIMIT;
  const std::string dir = path.substr(0, path.rfind('/'));
  const std::string tmp = spareName(dir, "copy");
  if (tmp.empty()) return FS_LIMIT;
  const int out = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0666);
  if (out < 0) return failure(tmp);
  FsResult r = FS_OK;
  for (size_t at = 0; at < size && r == FS_OK;) {
    errno = 0;
    const size_t n = size - at < 4096 ? size - at : 4096;
    const ssize_t put = ::write(out, (const char *)data + at, n);
    if (put > 0) { at += put; continue; }
    if (!errno) errno = ENOSPC;
    r = failure(tmp);
  }
  if (r == FS_OK && fsync(out)) r = failure(tmp);
  if (::close(out) && r == FS_OK) r = failure(tmp);
  FsJob job = {};
  if (r == FS_OK) r = takeName(tmp, path, dir, job);
  if (r != FS_OK) unlink(tmp.c_str());
  return r;
}

// A folder was renamed in one step: report every file now inside it.
static void reportMoved(const std::string &from, const std::string &to, FsJob &job, int depth) {
  struct stat st;
  if (depth > FS_DEPTH || stat(to.c_str(), &st)) return;
  if (!S_ISDIR(st.st_mode)) {
    job.done += (uint32_t)st.st_size;
    if (job.changed) job.changed(from.c_str(), to.c_str(), (uint32_t)st.st_size);
    return;
  }
  std::vector<DirItem> items;
  listDir(to, items);
  for (const DirItem &i : items)
    reportMoved(from + "/" + i.name, to + "/" + i.name, job, depth + 1);
}

static FsResult paste(const std::string &src, const std::string &dstDir, bool move,
                      FsClash clash, FsJob &job, int depth) {
  struct stat st, there;
  if (depth > FS_DEPTH || src.size() > FS_PATH_LEN) return FS_LIMIT;
  if (stat(src.c_str(), &st)) return failure(src);
  const bool isDir = S_ISDIR(st.st_mode);
  if (isDir && isUnder(dstDir, src)) return FS_INTO_SELF;
  const std::string name = src.substr(src.rfind('/') + 1);
  std::string dst = dstDir + "/" + name;
  if (isUnder(dst, src) && dst.size() == src.size()) return FS_SAME;
  bool exists = !stat(dst.c_str(), &there);
  if (exists) {
    if (clash == CLASH_ASK) return FS_EXISTS;
    if (clash == CLASH_SKIP) {
      FsStats s = {};
      measure(src, s, nullptr, depth);
      job.done += s.bytes;
      job.skipped++;
      return FS_OK;
    }
    if (clash == CLASH_RENAME) {
      dst = freeName(dstDir, name, isDir);
      if (dst.empty()) return FS_LIMIT;
      exists = false;
    } else if (isDir != (bool)S_ISDIR(there.st_mode)) {
      return FS_TYPE;                // never swap a folder for a file
    } else if (isUnder(src, dst)) {
      return FS_INTO_SELF;           // merging a folder into its own parent
    }
  }
  if (dst.size() > FS_PATH_LEN) return FS_LIMIT;
  job.name = name;
  if (job.tick && !job.tick(job)) return FS_CANCELLED;
  const bool sameDrive = driveOf(src) == driveOf(dst);

  if (move && sameDrive && !exists) {
    if (rename(src.c_str(), dst.c_str())) return failure(src);
    reportMoved(src, dst, job, depth);
    return FS_OK;
  }
  if (!isDir) {
    FsResult r;
    if (move && sameDrive) {
      r = takeName(src, dst, dstDir, job);
      if (r == FS_OK) job.done += (uint32_t)st.st_size;
    } else {
      r = copyFile(src, dst, dstDir, st, job);
      if (r == FS_OK && move && unlink(src.c_str())) return FS_KEPT;
    }
    if (r == FS_OK && move && job.changed)
      job.changed(src.c_str(), dst.c_str(), (uint32_t)st.st_size);
    return r;
  }
  if (!exists && mkdir(dst.c_str(), 0777)) return failure(dst);
  std::vector<DirItem> items;
  FsResult r = listDir(src, items);
  for (size_t i = 0; i < items.size() && r == FS_OK; i++)
    r = paste(src + "/" + items[i].name, dst, move,
              exists ? CLASH_OVERWRITE : CLASH_ASK, job, depth + 1);
  if (r == FS_OK && move && rmdir(src.c_str())) r = FS_KEPT;
  return r;
}

FsResult fsPaste(const std::string &src, const std::string &dstDir, bool move,
                 FsClash clash, FsJob &job) {
  return paste(src, dstDir, move, clash, job, 0);
}

static FsResult removeTree(const std::string &path, FsJob &job, int depth) {
  struct stat st;
  if (depth > FS_DEPTH || path.size() > FS_PATH_LEN) return FS_LIMIT;
  if (stat(path.c_str(), &st)) return failure(path);
  job.name = path.substr(path.rfind('/') + 1);
  if (job.tick && !job.tick(job)) return FS_CANCELLED;
  if (S_ISDIR(st.st_mode)) {
    std::vector<DirItem> items;
    FsResult r = listDir(path, items);
    for (size_t i = 0; i < items.size() && r == FS_OK; i++)
      r = removeTree(path + "/" + items[i].name, job, depth + 1);
    if (r != FS_OK) return r;
    if (rmdir(path.c_str())) return failure(path);
  } else {
    if (unlink(path.c_str())) return failure(path);
    if (job.changed) job.changed(path.c_str(), nullptr, (uint32_t)st.st_size);
  }
  job.done++;
  return FS_OK;
}

FsResult fsDelete(const std::string &path, FsJob &job) { return removeTree(path, job, 0); }

std::string fsNextFolderName(const std::string &dir) {
  struct stat st;
  for (unsigned i = 1; i < 1000; i++) {
    char leaf[16];
    snprintf(leaf, sizeof(leaf), "Folder_%02u", i);
    if (stat((dir + "/" + leaf).c_str(), &st)) return leaf;
  }
  return "";
}

FsResult fsNewFolder(const std::string &dir, const std::string &name) {
  struct stat st;
  const std::string p = dir + "/" + name;
  if (p.size() > FS_PATH_LEN) return FS_LIMIT;
  if (!stat(p.c_str(), &st)) return FS_EXISTS;
  if (mkdir(p.c_str(), 0777)) return failure(p);
  return FS_OK;
}

FsResult fsRename(const std::string &path, const std::string &name, FsJob &job) {
  const size_t slash = path.rfind('/');
  const std::string dir = path.substr(0, slash), to = dir + "/" + name;
  if (to == path) return FS_OK;
  if (to.size() > FS_PATH_LEN) return FS_LIMIT;
  struct stat st;
  // FAT sees "clip" and "Clip" as one name, so that goes through a temporary one
  if (!strcasecmp(path.c_str() + slash + 1, name.c_str())) {
    const std::string tmp = spareName(dir, "ren");
    if (tmp.empty()) return FS_LIMIT;
    if (rename(path.c_str(), tmp.c_str())) return failure(path);
    if (rename(tmp.c_str(), to.c_str())) {
      const FsResult r = failure(to);
      rename(tmp.c_str(), path.c_str());
      return r;
    }
  } else {
    if (!stat(to.c_str(), &st)) return FS_EXISTS;
    if (rename(path.c_str(), to.c_str())) return failure(path);
  }
  reportMoved(path, to, job, 0);     // saved positions follow every file
  return FS_OK;
}

// ------------------------------------------------------------------- format
// FAT32 with a partition table, on the SD card or the USB drive only; internal
// flash is not reachable from here. No file may be open on the drive.
static FsResult mkfs(uint8_t pdrv) {
  const size_t len = 16384;
  void *work = heap_caps_malloc(len, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!work) return FS_LIMIT;
  const char drive[3] = {(char)('0' + pdrv), ':', 0};
  const MKFS_PARM opt = {FM_FAT32, 0, 0, 0, 0};
  const FRESULT r = f_mkfs(drive, &opt, work, len);
  heap_caps_free(work);
  return r == FR_OK ? FS_OK : r == FR_WRITE_PROTECTED ? FS_PROTECTED
         : r == FR_MKFS_ABORTED ? FS_LIMIT : FS_IO;
}

FsResult fsFormat(Drive d) {
  if (d == DRIVE_SD) {
    if (sdMounted) SD.end();
    sdMounted = false;
    sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
    const uint8_t pdrv = sdcard_init(SD_CS, &sdSPI, SD_SPI_HZ);
    FsResult r = FS_GONE;
    if (pdrv != 0xFF) {
      r = mkfs(pdrv);
      sdcard_uninit(pdrv);
    }
    sdSPI.end();
    if ((sdMounted = mountSD())) generation[DRIVE_SD]++;
    return r == FS_OK && !sdMounted ? FS_IO : r;
  }
  if (d != DRIVE_USB) return FS_PROTECTED;
  if (!mscVfs || usbGone || usbDrive == 0xFF) return FS_GONE;
  const FsResult r = mkfs(usbDrive);
  unmountUsb();
  usbTried = false;                  // remount on the spot
  storagePoll();
  return r == FS_OK && !mscVfs ? FS_IO : r;
}
