// ESFloppy's current firmware version and a struct representing a header for ESFloppy firmware update files
// LisaNet fork: 1.0 + floppy remote 0.5. A new string per build, so the SD-card update runs without LEFT+RIGHT (the
// LisaFPGA keeps that chord for its menu). Keep the define on one line: package_fw.py takes its last word.
#define FIRMWARE_VERSION "1.0L5b"

// Firmware Changelog:
// 1.0 - Initial release
// 1.0L5 - LisaNet fork: floppy remote 0.5 (disk-image uploads while ESFloppy is the drive)
// 1.0L5a - remote DRIVE_INSERT takes only plain paths (one spelling per file), so an upload cannot replace a mounted image
// 1.0L5b - the SD server's HELLO reports this version (it said 1.0), for the WiFi board's Drive firmware card

struct FirmwareUpdateHeader {
    char magicString[8]; // A magic string "ESFloppy" that identifies this as an ESFloppy firmware update file
    char versionString[8]; // The firmware version string for this update file
    uint32_t firmwareSize; // The size of the firmware binary in bytes
    uint32_t firmwareCRC; // A 32-bit CRC of the firmware binary
};