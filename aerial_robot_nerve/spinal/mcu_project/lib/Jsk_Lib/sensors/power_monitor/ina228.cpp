#include "sensors/power_monitor/ina228.h"

namespace
{
constexpr uint8_t REG_CONFIG = 0x00;
constexpr uint8_t REG_ADC_CONFIG = 0x01;
constexpr uint8_t REG_VSHUNT = 0x04;
constexpr uint8_t REG_VBUS = 0x05;
constexpr uint8_t REG_DIAG_ALRT = 0x0B;
constexpr uint8_t REG_MANUFACTURER_ID = 0x3E;
constexpr uint8_t REG_DEVICE_ID = 0x3F;

constexpr uint16_t CONFIG_VALUE = 0x0010; // ADCRANGE = 1
constexpr uint16_t ADC_CONFIG_VALUE = 0xB6EA; // Continuous bus and shunt, 280 us each, average 16
constexpr uint16_t DIAG_ALATCH = 0x8000;
constexpr uint16_t DIAG_CNVRF = 0x0002;
constexpr uint16_t DIAG_MEMSTAT = 0x0001;
constexpr uint16_t DIAG_VALID = DIAG_ALATCH | DIAG_MEMSTAT;
constexpr uint32_t I2C_TIMEOUT_MS = 2;
}

INA228::InitResult INA228::init()
{
  uint16_t manufacturer_id, device_id;
  if (!readRegister(REG_MANUFACTURER_ID, manufacturer_id) || !readRegister(REG_DEVICE_ID, device_id))
    return InitResult::NoResponse;
  if (manufacturer_id != 0x5449 || (device_id >> 4) != 0x228)
    return InitResult::UnsupportedDevice;

  uint16_t diag;
  if (!writeRegister(REG_CONFIG, CONFIG_VALUE) ||
      !writeRegister(REG_DIAG_ALRT, DIAG_ALATCH) ||
      !writeRegister(REG_ADC_CONFIG, ADC_CONFIG_VALUE) ||
      !configurationMatches() ||
      !readRegister(REG_DIAG_ALRT, diag) || (diag & DIAG_VALID) != DIAG_VALID)
    return InitResult::ConfigurationError;

  return InitResult::Ready;
}

bool INA228::configurationMatches()
{
  uint16_t config, adc_config;
  return readRegister(REG_CONFIG, config) && config == CONFIG_VALUE &&
         readRegister(REG_ADC_CONFIG, adc_config) && adc_config == ADC_CONFIG_VALUE;
}

INA228::SampleResult INA228::read(float& voltage, float& current)
{
  uint16_t diag;
  if (!readRegister(REG_DIAG_ALRT, diag) || (diag & DIAG_VALID) != DIAG_VALID)
    return SampleResult::Fault;
  if (!(diag & DIAG_CNVRF))
    return SampleResult::NoSample;

  uint32_t shunt_code, bus_code;
  if (!readConversion(REG_VSHUNT, shunt_code) || !readConversion(REG_VBUS, bus_code) ||
      !readRegister(REG_DIAG_ALRT, diag) || (diag & DIAG_VALID) != DIAG_VALID)
    return SampleResult::Fault;

  // The first DIAG read cleared CNVRF. If set again, conversion crossed the pair.
  if ((diag & DIAG_CNVRF) || shunt_code == 0x7FFFFU || shunt_code == 0x80000U || (bus_code & 0x80000U))
    return SampleResult::NoSample;

  const int32_t shunt_counts = (shunt_code & 0x80000U) ? int32_t(shunt_code) - 0x100000 : int32_t(shunt_code);
  const float shunt_voltage = float(shunt_counts) * 78.125e-9f;
  voltage = float(bus_code) * 195.3125e-6f;
  current = shunt_voltage / shunt_resistance_; // Positive from shunt IN+ to IN-
  return SampleResult::Fresh;
}

bool INA228::readRegister(uint8_t reg, uint16_t& value)
{
  uint8_t data[2];
  if (HAL_I2C_Mem_Read(hi2c_, hal_address_, reg, I2C_MEMADD_SIZE_8BIT, data, sizeof(data), I2C_TIMEOUT_MS) != HAL_OK)
    return false;

  value = (uint16_t(data[0]) << 8) | data[1];
  return true;
}

bool INA228::writeRegister(uint8_t reg, uint16_t value)
{
  uint8_t data[2] = {uint8_t(value >> 8), uint8_t(value)};
  return HAL_I2C_Mem_Write(hi2c_, hal_address_, reg, I2C_MEMADD_SIZE_8BIT, data, sizeof(data), I2C_TIMEOUT_MS) == HAL_OK;
}

bool INA228::readConversion(uint8_t reg, uint32_t& code)
{
  uint8_t data[3];
  if (HAL_I2C_Mem_Read(hi2c_, hal_address_, reg, I2C_MEMADD_SIZE_8BIT, data, sizeof(data), I2C_TIMEOUT_MS) != HAL_OK)
    return false;

  const uint32_t raw = (uint32_t(data[0]) << 16) | (uint32_t(data[1]) << 8) | uint32_t(data[2]);
  code = raw >> 4;
  return true;
}
