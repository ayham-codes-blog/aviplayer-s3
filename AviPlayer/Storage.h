#pragma once
#include <Arduino.h>
#include <string>

// SD at /sd and a USB flash drive at /usb, both mounted at the same time.
// Only fsFormat() formats a drive, never on its own. Players and readers open
// files read-only; the only code that writes is the fs*() file actions at the
// bottom, which run when the user picks them from a menu.
enum Drive { DRIVE_SD = 0, DRIVE_USB = 1 };

void storageBegin(uint32_t usbWaitMs);
bool storagePoll();              // USB hot-plug; call only with no file open.
                                 // Returns true if a mount state changed.
bool storageRetrySD();           // try again if the card did not mount
bool storageMounted(Drive d);
bool storageUsbRemoved();        // unplugged and not yet cleaned up by storagePoll()
uint32_t storageGeneration(Drive d);  // changes on every new mount
bool storageAlive(Drive d);          // still physically there
bool storageSpace(Drive d, uint64_t &total, uint64_t &freeBytes);

// ------------------------------------------------------------ file actions
enum FsResult {
  FS_OK, FS_CANCELLED, FS_EXISTS, FS_SAME, FS_INTO_SELF, FS_TYPE, FS_LIMIT,
  FS_NO_SPACE, FS_PROTECTED, FS_GONE, FS_IO, FS_VERIFY, FS_KEPT
};
// What to do when the target name is taken. CLASH_ASK returns FS_EXISTS.
enum FsClash { CLASH_ASK, CLASH_OVERWRITE, CLASH_RENAME, CLASH_SKIP };
struct FsStats {
  uint64_t bytes;                    // file contents
  uint64_t needed;                   // space a copy would take, rounded up
  uint32_t files, dirs;
};
struct FsJob {
  uint8_t *buf;                      // DMA-capable transfer buffer
  size_t bufLen;
  uint64_t done, total;              // paste: bytes. delete: items
  uint32_t skipped;
  std::string name;                  // file being worked on
  bool (*tick)(FsJob &job);          // false = cancel
  // a file left `from`: now at `to`, or gone for good when `to` is null
  void (*changed)(const char *from, const char *to, uint32_t size);
};
FsResult fsMeasure(const std::string &path, FsStats &s, bool (*keepGoing)());
FsResult fsPaste(const std::string &src, const std::string &dstDir, bool move,
                 FsClash clash, FsJob &job);
FsResult fsDelete(const std::string &path, FsJob &job);
// renames in place; also handles a change of letter case only
FsResult fsRename(const std::string &path, const std::string &name, FsJob &job);
// creates a text file through a temporary one, fsync and ~old, like a copy
FsResult fsWriteText(const std::string &path, const std::string &data);
FsResult fsWriteData(const std::string &path, const void *data, size_t size);
// FAT32. Erases everything on the drive: confirm with the user first.
FsResult fsFormat(Drive d);
std::string fsNextFolderName(const std::string &dir);   // "Folder_NN" not in use
FsResult fsNewFolder(const std::string &dir, const std::string &name);
