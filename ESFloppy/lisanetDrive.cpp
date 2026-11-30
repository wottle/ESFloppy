// LisaNet floppy remote control -- NOT part of upstream ESFloppy; written with an AI assistant. See lisanet.h.
//
// In NORMAL mode the LisaFPGA board connects ESFloppy's link lines (FPGA_4 in, FPGA_5 out) to the WiFi board on J21, so
// while ESFloppy is the Lisa's floppy drive the WiFi board's web page can see what is inserted, insert an image and eject.
// Same frames as the SD server (A5 5A, CRC-32; docs/lisanet_link_protocol.md in the LisaFPGA repo), but only these
// commands, which the SD server does not have -- so the WiFi board can tell a drive from a server. Only the uploads
// (0x55-0x57) write to the card, and only under /LISASTORE/ and their staging file:
//   0x50 DRIVE_STATUS  -> u8 version, u8 emulMode, u8 flags (bit0 Twiggy, bit1 ESFloppy's own menu is open),
//                         then for drive 0 and drive 1: u8 flags (bit0 exists in this mode, bit1 inserted,
//                         bit2 eject pending), u8 name_len, name; then the firmware string
//   0x51 DRIVE_LIST    u16 start, path -> u16 next (0xFFFF = end), entries: u8 flags (bit0 directory), u64 size,
//                         u8 name_len, name. Only folders and images this drive mode accepts, as the OLED picker shows.
//   0x52 DRIVE_INSERT  u8 drive, path -> status
//   0x53 DRIVE_EJECT   u8 drive, u8 force -> status. Sony drives have no eject button, so they always force-eject
//                         (as a long SEL press does); a Twiggy can be asked to eject normally.
//   0x54 WIFI_NOTICE   u8 state, four u8-length strings -> status. WiFi setup help for the OLED (lisanetWifi.cpp).
//   0x55 DRIVE_UPLOAD_OPEN   u64 size, path -> status. (floppy remote 0.5) Starts writing a downloaded disk image onto the
//                         card while ESFloppy is the drive, for the WiFi board's FujiNet M: device (Lisa Store's Mount).
//                         Only "/LISASTORE/<name>.dc42" (UPLOAD_DIR; a plain name, no hidden or nested names), at most
//                         UPLOAD_MAX bytes. Written to UPLOAD_TEMP, reserved contiguously first (NO_CONTIGUOUS if the
//                         card cannot), as ESFloppy only mounts images in one unbroken run of sectors. IN_USE if that
//                         image is in a drive. A new OPEN discards an unfinished upload.
//   0x56 DRIVE_UPLOAD_WRITE  u64 offset, data (<= UPLOAD_CHUNK bytes) -> status, u16 written. In order: offset must be
//                         where the last write ended (BAD_REQUEST otherwise). NO_HANDLE without an OPEN.
//   0x57 DRIVE_UPLOAD_CLOSE  u8 abandon -> status. 0: synced, checked to be exactly the size given, and moved onto its
//                         name (replacing an older copy that is not in a drive). 1: discarded. An upload that sees no
//                         request for UPLOAD_IDLE_MS is discarded too (the WiFi board restarted), and so is a staged file
//                         left from before a restart. Nothing else on the card is ever written by the drive firmware.
// Everything runs in the SD task's idle loop, between the floppy core's track requests, exactly where the OLED UI and
// its file picker run -- so an insert here is the same operation as one picked on the OLED. An upload write is one
// card write of at most UPLOAD_CHUNK bytes, so a track request waits at most that long.
#include <Arduino.h>
#include <SdFat.h>
#include "types.h"
#include "diskLib.h"
#include "uiState.h"
#include "fwVersion.h"
#include "lisanet.h"

extern SdFat32 SDCard;
extern File32 disk[2];
extern DiskImageMetadata* diskMetadataPointers[2];
extern char driveFilenames[2][1024];
extern ConfigSettings configSettings;
extern TrackParams* sonyUiTrackParams;
extern TrackParams* twiggyUiTrackParams[2];
extern Screen* currentScreen;
extern Screen statusScreen;

enum : uint8_t { ST_OK = 0, ST_NOT_FOUND = 1, ST_EXISTS = 2, ST_IO = 3, ST_BAD_REQUEST = 4, ST_NO_HANDLE = 5,
                 ST_UNKNOWN_CMD = 6, ST_NO_CONTIGUOUS = 8, ST_UI_BUSY = 9, ST_BAD_IMAGE = 10, ST_IN_USE = 11 };
enum : uint8_t { CMD_DRIVE_STATUS = 0x50, CMD_DRIVE_LIST = 0x51, CMD_DRIVE_INSERT = 0x52, CMD_DRIVE_EJECT = 0x53,
                 CMD_WIFI_NOTICE = 0x54, CMD_UPLOAD_OPEN = 0x55, CMD_UPLOAD_WRITE = 0x56, CMD_UPLOAD_CLOSE = 0x57 };

#define UPLOAD_DIR      "/LISASTORE"
#define UPLOAD_TEMP     "/.LISANET/DLOAD.PRT"   // not the SD server's UPLOAD.PRT
#define UPLOAD_MAX      (1024UL * 1024UL)       // the M: device's limit: any 400K or 800K Disk Copy image fits
#define UPLOAD_CHUNK    2048
#define UPLOAD_IDLE_MS  30000

#define DRV_MAX_REQ  (9 + UPLOAD_CHUNK + 16)   // the largest request: an upload write
#define DRV_MAX_RESP 2400
#define DRV_RX_BUF   4096                      // > one whole request, so a frame that arrives during a track request
                                               // waits in the UART buffer (the WiFi board sends one at a time)

static HardwareSerial Link(1);
static bool linkUp = false;
static uint32_t rxHighSince = 0;

static uint32_t crcTable[256];
static void crcInit() {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        crcTable[i] = c;
    }
}
static uint32_t crcUpdate(uint32_t c, const uint8_t* p, size_t n) {
    while (n--) c = crcTable[(c ^ *p++) & 0xFF] ^ (c >> 8);
    return c;
}
static uint16_t rd16(const uint8_t* p) { return p[0] | (uint16_t)p[1] << 8; }

static uint8_t resp[DRV_MAX_RESP];
static size_t respLen;
static void begin(uint8_t st) { resp[0] = st; respLen = 1; }
static void put8(uint8_t v) { if (respLen < DRV_MAX_RESP) resp[respLen++] = v; }
static void put16(uint16_t v) { put8(v); put8(v >> 8); }
static void put64(uint64_t v) { for (int i = 0; i < 8; i++) { put8(v); v >>= 8; } }
static void putStr(const char* s, size_t max) {
    size_t n = strnlen(s, max);
    put8(n);
    for (size_t i = 0; i < n; i++) put8(s[i]);
}

static bool twiggyMode() { return configSettings.emulMode == ModeTwiggy; }
static bool driveExists(uint8_t d) { return d == 1 || (d == 0 && twiggyMode()); }
static TrackParams* trackParams(uint8_t d) { return twiggyMode() ? twiggyUiTrackParams[d] : sonyUiTrackParams; }

// ---- Uploads (0x55-0x57) ---------------------------------------------------------------------------------------------
static File32 upFile;
static bool uploading = false;
static uint64_t upSize = 0, upNext = 0;   // the size given, and the next offset expected (writes come in order)
static char upTarget[256];
static uint32_t upLastMs = 0;

static void uploadAbandon() {
    if (uploading) { upFile.close(); uploading = false; }
    SDCard.remove(UPLOAD_TEMP);
}

// "/LISASTORE/<name>": one plain name ending in .dc42, made of letters, digits, '.', '_' and '-', not hidden
static bool uploadPathOk(const char* path) {
    size_t dl = strlen(UPLOAD_DIR);
    if (strncmp(path, UPLOAD_DIR "/", dl + 1) != 0) return false;
    const char* name = path + dl + 1;
    size_t n = strlen(name);
    if (n < 6 || n > 64 || name[0] == '.' || strcasecmp(name + n - 5, ".dc42") != 0) return false;
    for (size_t i = 0; i < n; i++)
        if (!isalnum((unsigned char)name[i]) && name[i] != '.' && name[i] != '_' && name[i] != '-') return false;
    return true;
}

static bool inADrive(const char* path) {
    for (uint8_t d = 0; d < 2; d++)
        if (driveExists(d) && diskMetadataPointers[d]->diskInserted && strcasecmp(driveFilenames[d], path) == 0) return true;
    return false;
}

static uint64_t rd64(const uint8_t* p) { uint64_t v = 0; for (int i = 7; i >= 0; i--) v = (v << 8) | p[i]; return v; }

static uint8_t uploadOpen(const uint8_t* p, size_t n) {
    if (n < 9 + 1 || n - 8 >= sizeof upTarget) return ST_BAD_REQUEST;
    uint64_t size = rd64(p);
    char path[256];
    memcpy(path, p + 8, n - 8);
    path[n - 8] = 0;
    if (!uploadPathOk(path) || size < 84 || size > UPLOAD_MAX) return ST_BAD_REQUEST;
    if (inADrive(path)) return ST_IN_USE;
    uploadAbandon();
    SDCard.mkdir(UPLOAD_DIR, true);
    SDCard.mkdir("/.LISANET", true);
    if (!upFile.open(UPLOAD_TEMP, O_RDWR | O_CREAT | O_TRUNC)) return ST_IO;
    if (!upFile.preAllocate(size)) { upFile.close(); SDCard.remove(UPLOAD_TEMP); return ST_NO_CONTIGUOUS; }
    uploading = true;
    upSize = size;
    upNext = 0;
    strcpy(upTarget, path);
    upLastMs = millis();
    Serial.printf("[lisanet] remote: receiving %s (%llu bytes)\r\n", path, (unsigned long long)size);
    return ST_OK;
}

static uint8_t uploadClose(bool abandon) {
    if (!uploading) return abandon ? ST_OK : ST_NO_HANDLE;
    if (abandon) { uploadAbandon(); Serial.println("[lisanet] remote: upload abandoned"); return ST_OK; }
    bool ok = upNext == upSize && upFile.sync();   // every byte written, in order
    upFile.close();
    uploading = false;
    if (!ok) { SDCard.remove(UPLOAD_TEMP); return ST_IO; }
    if (inADrive(upTarget)) { SDCard.remove(UPLOAD_TEMP); return ST_IN_USE; }   // inserted from the OLED meanwhile
    if (SDCard.exists(upTarget) && !SDCard.remove(upTarget)) { SDCard.remove(UPLOAD_TEMP); return ST_IO; }
    if (!SDCard.rename(UPLOAD_TEMP, upTarget)) { SDCard.remove(UPLOAD_TEMP); return ST_IO; }
    Serial.printf("[lisanet] remote: received %s\r\n", upTarget);
    return ST_OK;
}

// One spelling per file: a leading '/', no "//", no "." or ".." parts, no trailing '/'. driveFilenames only ever holds
// such a path, so the in-use checks (which compare names, ignoring case as FAT does) cannot be fooled by "//X" or
// "/./X" naming the same file.
static bool plainPath(const char* p) {
    if (p[0] != '/' || !p[1]) return false;
    for (const char* seg = p + 1; *seg;) {
        const char* end = strchr(seg, '/');
        size_t n = end ? (size_t)(end - seg) : strlen(seg);
        if (n == 0) return false;                                   // "//" or a trailing '/'
        if ((n == 1 && seg[0] == '.') || (n == 2 && seg[0] == '.' && seg[1] == '.')) return false;
        if (!end) break;
        seg = end + 1;
        if (!*seg) return false;                                    // trailing '/'
    }
    return true;
}

static bool getPath(const uint8_t* p, size_t n, char* out, size_t cap) {
    if (n >= cap) return false;
    memcpy(out, p, n);
    out[n] = 0;
    if (n == 0) strcpy(out, "/");
    return true;
}

// Whether the OLED picker would offer this file in the current drive mode. Mirrors the checks in
// assembleDirectoryContents() (uiFilePicker.cpp): extension, hidden name, and the DC42 header or raw size.
static bool imageCompatible(File32& f, const char* name) {
    const char* ext = strrchr(name, '.');
    if (!ext || (strcasecmp(ext, ".dc42") && strcasecmp(ext, ".image") && strcasecmp(ext, ".img"))) return false;
    if (name[0] == '.') return false;
    uint8_t sector[512];
    if (!f.seekSet(0) || f.read(sector, sizeof sector) < (int)sizeof sector) return false;
    DC42Header h;
    memcpy(&h, sector, sizeof h);
    uint32_t dataSize = __builtin_bswap32(h.dataSize), tagSize = __builtin_bswap32(h.tagSize);
    bool twiggy = twiggyMode();
    if (__builtin_bswap16(h.dc42Magic) == 0x0100) {
        if (f.fileSize() < sizeof(DC42Header) + dataSize + tagSize) return false;
        if (h.diskEncoding == DC42_400K_ENCODING && dataSize == DATA_SIZE_400K && !twiggy)
            return tagSize == TAG_SIZE_400K || tagSize == 0;
        if (h.diskEncoding == DC42_800K_ENCODING && dataSize == DATA_SIZE_800K && !twiggy)
            return tagSize == TAG_SIZE_800K || tagSize == 0;
        if (h.diskEncoding == DC42_TWIGGY_ENCODING && dataSize == DATA_SIZE_TWIGGY && twiggy)
            return tagSize == TAG_SIZE_TWIGGY || tagSize == 0;
        return false;
    }
    uint64_t sz = f.fileSize();
    return twiggy ? sz == DATA_SIZE_TWIGGY : (sz == DATA_SIZE_400K || sz == DATA_SIZE_800K);
}

static void handle(uint8_t cmd, const uint8_t* p, size_t n) {
    char path[256];
    switch (cmd) {
    case CMD_DRIVE_STATUS: {
        begin(ST_OK);
        put8(1);
        put8(configSettings.emulMode);
        put8((twiggyMode() ? 1 : 0) | (currentScreen != &statusScreen ? 2 : 0));
        for (uint8_t d = 0; d < 2; d++) {
            bool in = driveExists(d) && diskMetadataPointers[d]->diskInserted;
            bool ej = driveExists(d) && trackParams(d)->ejectRequested != EjectNone;
            put8((driveExists(d) ? 1 : 0) | (in ? 2 : 0) | (ej ? 4 : 0));
            putStr(in ? driveFilenames[d] : "", 255);
        }
        putStr("ESFloppy " FIRMWARE_VERSION " + LisaNet floppy remote 0.5", 64);
        break;
    }
    case CMD_DRIVE_LIST: {
        if (n < 2 || !getPath(p + 2, n - 2, path, sizeof path)) { begin(ST_BAD_REQUEST); return; }
        uint16_t start = rd16(p), index = 0;
        File32 dir, e;
        if (!dir.open(path, O_RDONLY) || !dir.isDir()) { begin(ST_NOT_FOUND); return; }
        begin(ST_OK);
        size_t nextAt = respLen;
        put16(0xFFFF);
        char name[256];
        while (e.openNext(&dir, O_RDONLY)) {
            e.getName(name, sizeof name);
            bool isDir = e.isDir();
            bool show = name[0] && name[0] != '.' && (isDir || imageCompatible(e, name));
            uint64_t size = e.fileSize();
            e.close();
            if (!show) continue;
            if (index++ < start) continue;
            size_t nl = strlen(name);
            if (respLen + 1 + 8 + 1 + nl > DRV_MAX_RESP) {               // full: tell the client where to resume
                resp[nextAt] = (index - 1) & 0xFF; resp[nextAt + 1] = (index - 1) >> 8;
                break;
            }
            put8(isDir ? 1 : 0); put64(isDir ? 0 : size); putStr(name, 255);
        }
        dir.close();
        break;
    }
    case CMD_DRIVE_INSERT: {
        if (n < 2 || !getPath(p + 1, n - 1, path, sizeof path) || !plainPath(path)) { begin(ST_BAD_REQUEST); return; }
        uint8_t d = p[0];
        if (!driveExists(d)) { begin(ST_BAD_REQUEST); return; }
        if (currentScreen != &statusScreen) { begin(ST_UI_BUSY); return; }       // the OLED picker may be choosing
        if (diskMetadataPointers[d]->diskInserted || trackParams(d)->ejectRequested != EjectNone) { begin(ST_EXISTS); return; }
        if (diskMetadataPointers[1 - d]->diskInserted && strcasecmp(path, driveFilenames[1 - d]) == 0) { begin(ST_IN_USE); return; }
        {
            File32 f;
            if (!f.open(path, O_RDONLY) || f.isDir()) { begin(ST_NOT_FOUND); return; }
            const char* base = strrchr(path, '/');
            bool ok = imageCompatible(f, base ? base + 1 : path);
            f.close();
            if (!ok) { begin(ST_BAD_IMAGE); return; }
        }
        OpenResult r = openImage(path, &disk[d], diskMetadataPointers[d]);   // as the OLED picker does
        if (r == ResultSuccess) {
            diskMetadataPointers[d]->diskInserted = true;
            strncpy(driveFilenames[d], path, sizeof(driveFilenames[d]));
            Serial.printf("[lisanet] remote: inserted %s in drive %u\r\n", path, (unsigned)d);
            begin(ST_OK);
        } else {
            Serial.printf("[lisanet] remote: could not insert %s (open result %d)\r\n", path, (int)r);
            begin(r == ResultNotContiguous ? ST_NO_CONTIGUOUS : r == ResultFailedOpen ? ST_IO : ST_BAD_IMAGE);
        }
        break;
    }
    case CMD_DRIVE_EJECT: {
        if (n != 2 || !driveExists(p[0])) { begin(ST_BAD_REQUEST); return; }
        uint8_t d = p[0];
        if (!diskMetadataPointers[d]->diskInserted) { begin(ST_NOT_FOUND); return; }
        trackParams(d)->ejectRequested = (p[1] || !twiggyMode()) ? EjectForce : EjectNormal;
        Serial.printf("[lisanet] remote: %s eject of drive %u\r\n", trackParams(d)->ejectRequested == EjectForce ? "force" : "normal",
                      (unsigned)d);
        begin(ST_OK);
        break;
    }
    case CMD_WIFI_NOTICE:
        lisanetWifiNotice(p, n);
        begin(ST_OK);
        break;
    case CMD_UPLOAD_OPEN:
        begin(uploadOpen(p, n));
        break;
    case CMD_UPLOAD_WRITE: {
        if (n < 8 || n - 8 > UPLOAD_CHUNK) { begin(ST_BAD_REQUEST); return; }
        if (!uploading) { begin(ST_NO_HANDLE); return; }
        uint64_t off = rd64(p);
        size_t len = n - 8;
        if (off != upNext || off + len > upSize) { begin(ST_BAD_REQUEST); return; }
        upLastMs = millis();
        if (!upFile.seekSet(off) || upFile.write(p + 8, len) != len) { begin(ST_IO); return; }
        upNext += len;
        begin(ST_OK);
        put16(len);
        break;
    }
    case CMD_UPLOAD_CLOSE:
        begin(uploadClose(n >= 1 && p[0] == 1));
        break;
    default:
        begin(ST_UNKNOWN_CMD);     // never sent back: see frame() -- a drive stays silent to the SD server's commands
    }
}

// Frame receiver (as in sdServer.cpp)
static uint8_t rx[6 + DRV_MAX_REQ + 4];
static size_t have = 0, need = 0;
static uint32_t lastByte = 0;

static void frame() {
    uint16_t len = rd16(rx + 4);
    uint32_t got = rx[6 + len] | (uint32_t)rx[7 + len] << 8 | (uint32_t)rx[8 + len] << 16 | (uint32_t)rx[9 + len] << 24;
    if ((crcUpdate(0xFFFFFFFFu, rx + 2, 4 + len) ^ 0xFFFFFFFFu) != got) return;
    uint8_t cmd = rx[2], seq = rx[3];
    // Only the drive commands are answered. The SD server's commands (HELLO, LIST, ...) get no reply, so the WiFi board
    // still sees "no SD server" in NORMAL mode and never mistakes the drive for one.
    if (cmd < CMD_DRIVE_STATUS || cmd > CMD_UPLOAD_CLOSE) return;
    handle(cmd, rx + 6, len);
    uint8_t hdr[6] = {0xA5, 0x5A, (uint8_t)(cmd | 0x80), seq, (uint8_t)respLen, (uint8_t)(respLen >> 8)};
    uint32_t c = crcUpdate(crcUpdate(0xFFFFFFFFu, hdr + 2, 4), resp, respLen) ^ 0xFFFFFFFFu;
    uint8_t tail[4] = {(uint8_t)c, (uint8_t)(c >> 8), (uint8_t)(c >> 16), (uint8_t)(c >> 24)};
    Link.write(hdr, 6);
    Link.write(resp, respLen);
    Link.write(tail, 4);
}

void lisanetDrivePoll() {
    if (!linkUp) {
        // Start the UART only once the link line has idled high for 200 ms: an older FPGA build (or no WiFi board) holds
        // it low, and then this ESP32's TX pin is never driven at all.
        if (digitalRead(LISANET_LINK_RX_PIN) == LOW) { rxHighSince = 0; return; }
        if (!rxHighSince) { rxHighSince = millis() | 1; return; }
        if (millis() - rxHighSince < 200) return;
        crcInit();
        Link.setRxBufferSize(DRV_RX_BUF);
        Link.setTxBufferSize(DRV_MAX_RESP + 16);
        Link.begin(LISANET_LINK_BAUD, SERIAL_8N1, LISANET_LINK_RX_PIN, LISANET_LINK_TX_PIN);
        linkUp = true;
        SDCard.remove(UPLOAD_TEMP);                            // a download cut short by a restart
        Serial.println("[lisanet] floppy remote control: link up");
        return;
    }
    if (uploading && millis() - upLastMs > UPLOAD_IDLE_MS) {   // the WiFi board gave up or restarted mid-download
        uploadAbandon();
        Serial.println("[lisanet] remote: upload timed out; discarded");
    }
    if (have && millis() - lastByte > 100) have = 0;          // abandon a frame that stopped arriving
    while (Link.available()) {
        uint8_t b = Link.read();
        lastByte = millis();
        lisanetMenuByte(b);                                    // the FPGA's menu frames (lisanetMenu.cpp)
        if (have == 0 && b != 0xA5) continue;
        if (have == 1 && b != 0x5A) { have = (b == 0xA5) ? 1 : 0; continue; }
        rx[have++] = b;
        if (have == 6) {
            uint16_t len = rd16(rx + 4);
            if (len > DRV_MAX_REQ) { have = 0; continue; }      // longer than any drive command: not for us
            need = 6 + len + 4;
        }
        if (have >= 6 && have == need) { frame(); have = 0; }
    }
}
