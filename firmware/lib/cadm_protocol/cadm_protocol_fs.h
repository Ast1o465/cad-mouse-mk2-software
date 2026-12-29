#pragma once

// LittleFS binding for the CADM v1 device handler (Arduino only).
// Included from main.cpp only when CADM_PROTOCOL_ENABLE is enabled.
#include "cadm_protocol.h"

#if CADM_PROTOCOL_ENABLE && defined(ARDUINO)

#include <LittleFS.h>

namespace Cadm {
class LittleFsStorage : public Storage {
public:
    bool exists(const char* path) override
    {
        return LittleFS.exists(path);
    }

    bool size(const char* path, uint32_t& out) override
    {
        out = 0;
        if (!LittleFS.exists(path)) {
            return true;
        }
        File file = LittleFS.open(path, "r");
        if (!file) {
            return false;
        }
        out = static_cast<uint32_t>(file.size());
        file.close();
        return true;
    }

    bool create(const char* path) override
    {
        File file = LittleFS.open(path, "w");
        if (!file) {
            return false;
        }
        file.flush();
        file.close();
        return true;
    }

    bool append(const char* path, const uint8_t* data, uint32_t len) override
    {
        File file = LittleFS.open(path, "a");
        if (!file) {
            return false;
        }
        const size_t written = file.write(data, len);
        file.flush();
        file.close();
        return written == len;
    }

    bool read(const char* path, uint32_t offset, uint8_t* out, uint32_t len) override
    {
        File file = LittleFS.open(path, "r");
        if (!file) {
            return false;
        }
        bool ok = file.seek(offset);
        if (ok) {
            ok = file.read(out, len) == len;
        }
        file.close();
        return ok;
    }

    bool flush(const char* path) override
    {
        File file = LittleFS.open(path, "r+");
        if (!file) {
            return false;
        }
        file.flush();
        file.close();
        return true;
    }

    bool remove(const char* path) override
    {
        if (!LittleFS.exists(path)) {
            return true;
        }
        return LittleFS.remove(path);
    }

    bool rename(const char* from, const char* to) override
    {
        if (LittleFS.exists(to)) {
            return false;
        }
        return LittleFS.rename(from, to);
    }
};
} // namespace Cadm

#endif // CADM_PROTOCOL_ENABLE && ARDUINO
