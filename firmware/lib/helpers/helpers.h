#pragma once

#include <Arduino.h>
#include <stddef.h>

struct CalibrationData;

namespace Helpers {
    void print_raw_sensor_data(float rawSensorData[9]);
    void print_calibration_data(const CalibrationData& data);
    void print_condensed_estimated_state(float estimated_state[12]);
    void print_estimated_state(float estimated_state[12]);
    void print_sensor_temperatures(float temperatures[3]);

    /// Formats one debug stream sample (raw sensors, temperatures, estimated
    /// state) into `out` using the same line formats as the print_* helpers.
    /// Returns the number of bytes written (excluding NUL), or 0 if the buffer
    /// was too small.
    int format_debug_sample(char* out, size_t out_size, float rawSensorData[9], float temperatures[3], float estimated_state[12]);
}