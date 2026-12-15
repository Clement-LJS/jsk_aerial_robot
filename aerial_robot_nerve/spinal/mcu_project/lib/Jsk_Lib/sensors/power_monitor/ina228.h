#ifndef INA228_H
#define INA228_H

#include "config.h"

class INA228
{
public:
  enum class InitResult { Ready, NoResponse, UnsupportedDevice, ConfigurationError };
  enum class SampleResult { Fresh, NoSample, Fault };

  INA228(I2C_HandleTypeDef* hi2c, uint8_t address, float shunt_resistance)
    : hi2c_(hi2c), hal_address_(uint16_t(address) << 1), shunt_resistance_(shunt_resistance)
  {
  }

  InitResult init();
  bool configurationMatches();
  SampleResult read(float& voltage, float& current);

private:
  bool readRegister(uint8_t reg, uint16_t& value);
  bool writeRegister(uint8_t reg, uint16_t value);
  bool readConversion(uint8_t reg, uint32_t& code);

  I2C_HandleTypeDef* hi2c_;
  uint16_t hal_address_;
  float shunt_resistance_;
};

#endif
