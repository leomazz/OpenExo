/**
 * @file SdDownload.h
 * @brief Download the SD-card logs through the Teensy USB cable.
 *
 * Text commands on the USB serial port (any baud rate), one per line:
 *   OEX LS            -> "OEXF <name> <bytes>" per file, then "OEXLSEND"
 *   OEX GET <name> [<offset> <length>]
 *                     -> "OEXDATA <name> <bytes> <offset>", the raw bytes,
 *                        then "OEXEND <crc32 hex>" of those bytes
 *                        (or "OEXERR transfer_failed"); the PC fetches
 *                        large files in chunks and retries a bad chunk
 *   OEX DEL <name>    -> "OEXDELOK <name>" (only LOG*.BIN files)
 * Errors are answered with "OEXERR <reason>".
 *
 * Commands are accepted only while no log file is open and all motors are
 * disabled (trial stopped in the app). A transfer blocks the control loop.
 * Host side: tools/oex_sd_download.py.
 */
#ifndef SD_DOWNLOAD_H
#define SD_DOWNLOAD_H

#if defined(ARDUINO_TEENSY41)
#include "ExoData.h"

namespace sd_download
{
    /** Call once per control cycle; reads the USB serial port. */
    void poll(ExoData* data);
}
#endif

#endif
