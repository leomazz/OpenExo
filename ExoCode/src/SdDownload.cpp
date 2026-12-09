#include "SdDownload.h"

#if defined(ARDUINO_TEENSY41)

#include <SD.h>
#include "SdOnce.h"
#include "DataLoggerSD.h"
#include "ParamsFromSD.h"   // SD_SELECT

#ifndef SD_SELECT
#define SD_SELECT BUILTIN_SDCARD
#endif

namespace sd_download
{
    static char _line[96];
    DMAMEM static uint8_t buf[8192];   //RAM2: RAM1 is nearly full
    static uint8_t _len = 0;

    static uint32_t _crc32_update(uint32_t crc, const uint8_t* buf, size_t n)
    {
        for (size_t k = 0; k < n; k++)
        {
            crc ^= buf[k];
            for (int b = 0; b < 8; b++)
            {
                crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
            }
        }
        return crc;
    }

    static bool _motors_off(ExoData* data)
    {
        bool any_on = false;
        data->for_each_joint([&any_on](JointData* j, float* args)
        {
            (void)args;
            if (j->is_used && j->motor.enabled) any_on = true;
        });
        return !any_on;
    }

    static bool _is_log_name(const char* name)
    {
        return strncmp(name, "LOG", 3) == 0 && strstr(name, ".BIN") != nullptr && strchr(name, '/') == nullptr;
    }

    static void _list()
    {
        FsFile root, f;
        root = SD.sdfs.open("/");
        if (!root) { Serial.println("OEXERR no_root"); return; }
        char name[64];
        while (f.openNext(&root, O_RDONLY))
        {
            if (!f.isDir())
            {
                f.getName(name, sizeof(name));
                Serial.print("OEXF "); Serial.print(name); Serial.print(' ');
                Serial.println((unsigned long)f.fileSize());
            }
            f.close();
        }
        root.close();
        Serial.println("OEXLSEND");
    }

    /* Write all n bytes to the USB serial port. The Teensy USB serial drops
     * data when the PC does not read for ~120 ms (TX timeout of the core):
     * write only what fits in the USB buffer and wait for room, up to 2 s. */
    static bool _write_all(const uint8_t* p, int n)
    {
        uint32_t t0 = millis();
        while (n > 0)
        {
            int room = Serial.availableForWrite();
            if (room <= 0)
            {
                if (millis() - t0 > 2000) return false;
                yield();
                continue;
            }
            const int k = room < n ? room : n;
            const int w = Serial.write(p, k);
            if (w > 0) { p += w; n -= w; t0 = millis(); }
            else if (millis() - t0 > 2000) return false;
        }
        return true;
    }

    /* OEX GET <name> [<offset> <length>]: sends the whole file, or only a
     * range, so the PC can fetch a large file in chunks and retry a bad one. */
    static void _get(const char* args)
    {
        char name[64];
        unsigned long off = 0, req = 0;
        const int nf = sscanf(args, "%63s %lu %lu", name, &off, &req);
        if (nf < 1) { Serial.println("OEXERR bad_args"); return; }

        FsFile f;
        if (!f.open(&SD.sdfs, name, O_RDONLY)) { Serial.println("OEXERR not_found"); return; }
        const uint64_t fsize = f.fileSize();
        if (off > fsize) off = fsize;
        uint64_t len = fsize - off;
        if (nf == 3 && req < len) len = req;
        if (off > 0 && !f.seekSet(off)) { f.close(); Serial.println("OEXERR seek"); return; }

        Serial.print("OEXDATA "); Serial.print(name); Serial.print(' ');
        Serial.print((unsigned long)len); Serial.print(' ');
        Serial.println((unsigned long)off);
        uint32_t crc = 0xFFFFFFFFUL;
        uint64_t left = len;
        bool ok = true;
        while (left > 0)
        {
            const int n = f.read(buf, left > sizeof(buf) ? sizeof(buf) : (size_t)left);
            if (n <= 0) { ok = false; break; }
            crc = _crc32_update(crc, buf, n);
            if (!_write_all(buf, n)) { ok = false; break; }
            left -= n;
        }
        f.close();
        Serial.flush();
        if (!ok)
        {
            Serial.println("\nOEXERR transfer_failed");
            return;
        }
        Serial.print("\nOEXEND ");
        Serial.println(crc ^ 0xFFFFFFFFUL, HEX);
    }

    static void _del(const char* name)
    {
        if (!_is_log_name(name)) { Serial.println("OEXERR only_LOG_files"); return; }
        if (SD.sdfs.remove(name)) { Serial.print("OEXDELOK "); Serial.println(name); }
        else Serial.println("OEXERR delete_failed");
    }

    static void _execute(ExoData* data)
    {
        if (strncmp(_line, "OEX ", 4) != 0) return;   //not for us
        const char* cmd = _line + 4;
        if (datalogger::is_open() || !_motors_off(data))
        {
            Serial.println("OEXERR stop_the_trial_first");
            return;
        }
        if (!oex_sd_begin(SD_SELECT)) { Serial.println("OEXERR no_sd"); return; }

        if (strcmp(cmd, "LS") == 0) _list();
        else if (strncmp(cmd, "GET ", 4) == 0) _get(cmd + 4);
        else if (strncmp(cmd, "DEL ", 4) == 0) _del(cmd + 4);
        else Serial.println("OEXERR unknown_command");
    }

    void poll(ExoData* data)
    {
        while (Serial.available() > 0)
        {
            const char c = (char)Serial.read();
            if (c == '\n' || c == '\r')
            {
                if (_len > 0)
                {
                    _line[_len] = '\0';
                    _execute(data);
                    _len = 0;
                }
            }
            else if (_len < sizeof(_line) - 1)
            {
                _line[_len++] = c;
            }
        }
    }
}

#endif
