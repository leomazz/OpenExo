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

    static void _get(const char* name)
    {
        FsFile f;
        if (!f.open(&SD.sdfs, name, O_RDONLY)) { Serial.println("OEXERR not_found"); return; }
        const uint64_t size = f.fileSize();
        Serial.print("OEXDATA "); Serial.print(name); Serial.print(' ');
        Serial.println((unsigned long)size);
        uint32_t crc = 0xFFFFFFFFUL;
        uint64_t left = size;
        while (left > 0)
        {
            const int n = f.read(buf, left > sizeof(buf) ? sizeof(buf) : (size_t)left);
            if (n <= 0) break;
            crc = _crc32_update(crc, buf, n);
            Serial.write(buf, n);
            left -= n;
        }
        f.close();
        Serial.flush();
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
