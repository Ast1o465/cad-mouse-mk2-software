#include "helpers.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "calibration.h"

void Helpers::print_raw_sensor_data(float rawSensorData[9])
{
    Serial.print("Raw Sensor Data: ");
    for (int i = 0; i < 9; ++i) {
        Serial.print(rawSensorData[i], 3);
        if (i < 8) {
            Serial.print(", ");
        }
    }
    Serial.println();
}

void Helpers::print_calibration_data(const CalibrationData& data)
{
    Serial.print("Calibration Data - Magnetic Moments: ");
    for (int i = 0; i < 3; ++i) {
        Serial.print(data.magnetic_moments[i], 6);
        if (i < 2) {
            Serial.print(", ");
        }
    }
    Serial.print(" | Offsets: ");
    for (int i = 0; i < 6; ++i) {
        Serial.print(data.offsets[i], 6);
        if (i < 5) {
            Serial.print(", ");
        }
    }
    Serial.println();
}

void Helpers::print_condensed_estimated_state(float estimated_state[12])
{
    Serial.print("Estimated State: ");
    for (int i = 0; i < 12; ++i) {
        Serial.print(estimated_state[i], 3);
        if (i < 11) {
            Serial.print(", ");
        }
    }
    Serial.println();
}

void Helpers::print_estimated_state(float estimated_state[12])
{
    Serial.println("Estimated State:");
    Serial.print("Position (x, y, z): ");
    for (int i = 0; i < 3; ++i) {
        Serial.print(estimated_state[i], 3);
        if (i < 2) {
            Serial.print(", ");
        }
    }
    Serial.println();

    Serial.print("Orientation (rx, ry, rz): ");
    for (int i = 3; i < 6; ++i) {
        Serial.print(estimated_state[i], 3);
        if (i < 5) {
            Serial.print(", ");
        }
    }
    Serial.println();

    Serial.print("Velocity (vx, vy, vz): ");
    for (int i = 6; i < 9; ++i) {
        Serial.print(estimated_state[i], 3);
        if (i < 8) {
            Serial.print(", ");
        }
    }
    Serial.println();

    Serial.print("Angular Velocity (vrx, vry, vrz): ");
    for (int i = 9; i < 12; ++i) {
        Serial.print(estimated_state[i], 3);
        if (i < 11) {
            Serial.print(", ");
        }
    }
    Serial.println();
}

void Helpers::print_sensor_temperatures(float temperatures[3])
{
    Serial.print("Sensor Temperatures (C): ");
    for (int i = 0; i < 3; ++i) {
        Serial.print(temperatures[i], 3);
        if (i < 2) {
            Serial.print(", ");
        }
    }
    Serial.println();
}

namespace {
    // Fixed-point formatting is used instead of printf "%f" because the RP2040
    // newlib-nano printf has no float support and would emit empty fields.
    bool append_text(char* out, size_t out_size, size_t& pos, const char* text)
    {
        const size_t length = strlen(text);
        if (pos + length >= out_size) {
            return false;
        }
        memcpy(out + pos, text, length);
        pos += length;
        out[pos] = '\0';
        return true;
    }

    bool append_fixed_3(char* out, size_t out_size, size_t& pos, float value)
    {
        if (!isfinite(value)) {
            return false;
        }
        const long milli = lroundf(value * 1000.0f);
        const bool negative = milli < 0;
        const unsigned long magnitude = negative
            ? static_cast<unsigned long>(-milli)
            : static_cast<unsigned long>(milli);
        char number[24];
        snprintf(number, sizeof(number), "%s%lu.%03lu", negative ? "-" : "", magnitude / 1000UL, magnitude % 1000UL);
        return append_text(out, out_size, pos, number);
    }

    bool append_values(char* out, size_t out_size, size_t& pos, const char* prefix, const float* values, size_t count)
    {
        if (!append_text(out, out_size, pos, prefix)) {
            return false;
        }
        for (size_t i = 0; i < count; ++i) {
            if (i > 0 && !append_text(out, out_size, pos, ", ")) {
                return false;
            }
            if (!append_fixed_3(out, out_size, pos, values[i])) {
                return false;
            }
        }
        return append_text(out, out_size, pos, "\n");
    }
}

int Helpers::format_debug_sample(char* out, size_t out_size, float rawSensorData[9], float temperatures[3], float estimated_state[12])
{
    if (out == nullptr || out_size == 0) {
        return 0;
    }
    out[0] = '\0';
    size_t pos = 0;

    const bool ok = append_values(out, out_size, pos, "Raw Sensor Data: ", rawSensorData, 9)
        && append_values(out, out_size, pos, "Sensor Temperatures (C): ", temperatures, 3)
        && append_text(out, out_size, pos, "Estimated State:\n")
        && append_values(out, out_size, pos, "Position (x, y, z): ", &estimated_state[0], 3)
        && append_values(out, out_size, pos, "Orientation (rx, ry, rz): ", &estimated_state[3], 3)
        && append_values(out, out_size, pos, "Velocity (vx, vy, vz): ", &estimated_state[6], 3)
        && append_values(out, out_size, pos, "Angular Velocity (vrx, vry, vrz): ", &estimated_state[9], 3);
    if (!ok) {
        return 0;
    }
    return static_cast<int>(pos);
}