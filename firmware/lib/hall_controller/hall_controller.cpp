#include "config.h"

#include "hall_controller.h"

HallSensorController::HallSensorController(TwoWire& wire, uint8_t sensor1PowerPin, uint8_t sensor2PowerPin, uint8_t sensor3PowerPin)
: m_scaleFactor(1.0f / 0.098f)
, m_wire(wire)
, m_sensor1PowerPin(sensor1PowerPin)
, m_sensor2PowerPin(sensor2PowerPin)
, m_sensor3PowerPin(sensor3PowerPin)
, m_sensor1(m_wire, TLx493D_IIC_ADDR_A0_e)
, m_sensor2(m_wire, TLx493D_IIC_ADDR_A0_e)
, m_sensor3(m_wire, TLx493D_IIC_ADDR_A0_e)
{
}

void HallSensorController::begin()
{
    // Keep the sensors powered off until they are initialized one at a time.
    digitalWrite(m_sensor1PowerPin, LOW);
    digitalWrite(m_sensor2PowerPin, LOW);
    digitalWrite(m_sensor3PowerPin, LOW);
    pinMode(m_sensor1PowerPin, OUTPUT);
    pinMode(m_sensor2PowerPin, OUTPUT);
    pinMode(m_sensor3PowerPin, OUTPUT);

    powerOff(m_sensor1PowerPin);
    powerOff(m_sensor2PowerPin);
    powerOff(m_sensor3PowerPin);
    delay(300); // Allow all sensors to fully power down before assigning addresses.

    // Initialize I2C communication
    m_wire.begin();
    m_wire.setClock(100000);

    // Power up and initialize sensors one by one to get unique I2C addresses
    powerOn(m_sensor1PowerPin);
    delay(100);
    m_sensor1.init(true, false, false, true);
    m_sensor1.setIICAddress(TLx493D_IIC_ADDR_A2_e);

    powerOn(m_sensor2PowerPin);
    delay(100);
    m_sensor2.init(true, false, false, true);
    m_sensor2.setIICAddress(TLx493D_IIC_ADDR_A1_e);

    powerOn(m_sensor3PowerPin);
    delay(100);
    m_sensor3.init(true, false, false, true);
    m_sensor3.setIICAddress(TLx493D_IIC_ADDR_A0_e);

    delay(10); // Wait for all sensors to stabilize

    m_in_low_power_mode = false;
}

bool HallSensorController::isInLowPowerMode()
{
    return m_in_low_power_mode;
}

bool HallSensorController::enterLowPowerMode()
{
    if (!m_in_low_power_mode) {
        m_in_low_power_mode = setPowerMode(TLx493D_LOW_POWER_MODE_e);

    }
    return m_in_low_power_mode;
}

bool HallSensorController::enterFastMode()
{
    if (m_in_low_power_mode) {
        m_in_low_power_mode = !setPowerMode(TLx493D_FAST_MODE_e);
    }
    return m_in_low_power_mode;
}

bool HallSensorController::setPowerMode(TLx493D_PowerModeType_t mode)
{
    // Attempt all three writes even if an earlier sensor fails.
    const bool s1 = m_sensor1.setPowerMode(mode);
    const bool s2 = m_sensor2.setPowerMode(mode);
    const bool s3 = m_sensor3.setPowerMode(mode);
    return s1 && s2 && s3;
}

void HallSensorController::powerOff(uint8_t pin)
{
    digitalWrite(pin, LOW);
}

void HallSensorController::powerOn(uint8_t pin)
{
    digitalWrite(pin, HIGH);
    delay(5);
}

uint8_t HallSensorController::readRaw(int16_t out[9])
{
    // TODO: Original code uses getRawMagneticFieldAndTemperature,
    // but don't know why temperature is needed.
    // For now, just read magnetic field values.

    // Use the A1B6 library getter so its register parsing and validity checks stay consistent.

    uint8_t status = HALL_STATUS_OK;
    int16_t x = INT16_MIN, y = INT16_MIN, z = INT16_MIN;

    // Attempt to read sensor 1, only write to out if successful
    if (readSingleSensorRaw(m_sensor1, &x, &y, &z)) {
        out[0] = x;
        out[1] = y;
        out[2] = z;
    }
    else {
        status |= HALL_STATUS_S1_FAIL;
    }

    // Reset
    x = INT16_MIN;
    y = INT16_MIN;
    z = INT16_MIN;

    // Attempt to read sensor 2, only write to out if successful
    if (readSingleSensorRaw(m_sensor2, &x, &y, &z)) {
        out[3] = x;
        out[4] = y;
        out[5] = z;
    }
    else {
        status |= HALL_STATUS_S2_FAIL;
    }

    // Reset
    x = INT16_MIN;
    y = INT16_MIN;
    z = INT16_MIN;

    // Attempt to read sensor 3, only write to out if successful
    if (readSingleSensorRaw(m_sensor3, &x, &y, &z)) {
        out[6] = x;
        out[7] = y;
        out[8] = z;
    }
    else {
        status |= HALL_STATUS_S3_FAIL;
    }

    return status;
}

uint8_t HallSensorController::read(float out[9])
{
    int16_t raw[9];
    const uint8_t status = readRaw(raw);

    // Per sensor: convert to float on success, NaN on failure, guided by the readRaw status mask.
    for (int sensorIdx = 0; sensorIdx < 3; ++sensorIdx) {
        const uint8_t failMask = 1u << sensorIdx;
        const int base = sensorIdx * 3;
        if (status & failMask) {
            out[base] = NAN;
            out[base + 1] = NAN;
            out[base + 2] = NAN;
        }
        else {
            out[base] = static_cast<float>(raw[base]) / m_scaleFactor;
            out[base + 1] = static_cast<float>(raw[base + 1]) / m_scaleFactor;
            out[base + 2] = static_cast<float>(raw[base + 2]) / m_scaleFactor;
        }
    }

    return status;
}

uint8_t HallSensorController::readTemperatures(float out[3])
{
    const uint8_t status = readSingleSensorTemperature(m_sensor1, &out[0])
        ? HALL_STATUS_OK
        : HALL_STATUS_S1_FAIL;
    const uint8_t status2 = readSingleSensorTemperature(m_sensor2, &out[1])
        ? HALL_STATUS_OK
        : HALL_STATUS_S2_FAIL;
    const uint8_t status3 = readSingleSensorTemperature(m_sensor3, &out[2])
        ? HALL_STATUS_OK
        : HALL_STATUS_S3_FAIL;
    return status | status2 | status3;
}

bool HallSensorController::readSingleSensorRaw(TLx493D_A1B6& sensor, int16_t* outX, int16_t* outY, int16_t* outZ)
{
    return sensor.getRawMagneticField(outX, outY, outZ);
}

bool HallSensorController::readSingleSensorTemperature(TLx493D_A1B6& sensor, float* outTemperature)
{
    double temperature = 0.0;
    if (!sensor.getTemperature(&temperature)) {
        *outTemperature = NAN;
        return false;
    }
    *outTemperature = static_cast<float>(temperature);
    return true;
}

void HallSensorController::printControlRegisters(uint8_t sensorID)
{
    ifx::tlx493d::TLx493D_A1B6* sensor = nullptr;
    if (sensorID == 1) {
        sensor = &m_sensor1;
    }
    else if (sensorID == 2) {
        sensor = &m_sensor2;
    }
    else if (sensorID == 3) {
        sensor = &m_sensor3;
    }
    else {
        Serial.println("Invalid sensor ID. Please provide a value between 1 and 3.");
    }
    if (sensor) {
        sensor->readRegisters();
        const uint8_t* map = sensor->getRegisterMap();
        const auto size = sensor->getRegisterMapSize();

        // Print A1B6 MOD1 (map index 0x0B) and MOD2 (map index 0x0D) registers in binary format
        for (size_t i = 0; i < size; ++i) {
            if (i == 0x0B || i == 0x0D) {
                Serial.print("Register 0x");
                Serial.print(i, HEX);
                Serial.print(": ");
                for (int bit = 7; bit >= 0; --bit) {
                    Serial.print((map[i] >> bit) & 1);
                }
                Serial.println();
            }
        }
    }
}

void HallSensorController::printControlRegisters()
{
    Serial.println("Sensor 1 Control Registers:");
    printControlRegisters(1);
    Serial.println("Sensor 2 Control Registers:");
    printControlRegisters(2);
    Serial.println("Sensor 3 Control Registers:");
    printControlRegisters(3);
}
