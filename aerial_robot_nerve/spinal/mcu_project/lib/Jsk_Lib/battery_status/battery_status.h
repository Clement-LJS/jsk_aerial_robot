/*
******************************************************************************
* File Name          : electromagnet.h
* Description        : electronic meganet device to pick up object in task3
******************************************************************************
*/

#ifndef __cplusplus
#error "Please define __cplusplus, because this is a c++ based file "
#endif

#ifndef __BATTERY_STATUS_H
#define __BATTERY_STATUS_H

#include <config.h>
#include "flashmemory/flashmemory.h"
#include "dshot_esc/dshot.h"

/* ros */
#include <ros.h>
#include <std_msgs/Float32.h>

#define VOLTAGE_CHECK_INTERVAL 20 // ms
#define ROS_PUB_INTERVAL 100 //ms

/* https://www.sparkfun.com/datasheets/Sensors/DC%20Voltage%20and%20Current%20Sense%20PCB%20Spec%20Sheet.pdf */

class BatteryStatus
{
public:
  BatteryStatus():  voltage_status_pub_("battery_voltage_status", &voltage_status_msg_),
                    adc_scale_sub_("set_adc_scale", &BatteryStatus::adcScaleCallback, this)
#if STM32H7_V2 && !DSHOT
                    , saw_esc_voltage_pub_("saw_esc_voltage", &saw_esc_voltage_msg_),
                    saw_esc_current_pub_("saw_esc_current", &saw_esc_current_msg_),
                    saw_esc_power_pub_("saw_esc_power", &saw_esc_power_msg_)
#endif
  {
  }

  ~BatteryStatus(){}


  void init(ADC_HandleTypeDef *hadc, ros::NodeHandle* nh, bool is_adc_measure=true)
  {
    nh_ = nh;
    nh_->advertise(voltage_status_pub_);
    nh_->subscribe(adc_scale_sub_);
    hadc_ = hadc;

    voltage_ = -1;
    is_adc_measure_ = is_adc_measure;
    ros_pub_last_time_ = HAL_GetTick();

    FlashMemory::addValue(&adc_scale_, sizeof(float));

#if STM32H7_V2 && !DSHOT
    if (is_adc_measure_)
      {
        nh_->advertise(saw_esc_voltage_pub_);
        nh_->advertise(saw_esc_current_pub_);
        nh_->advertise(saw_esc_power_pub_);
      }
    // voltageTask owns synchronous conversions; do not start one here.
#else
    HAL_ADC_Start(hadc_);
#endif
  }

  void adcScaleCallback(const std_msgs::Float32& cmd_msg)
  {
    adc_scale_ = cmd_msg.data;
    voltage_ = -1; // reset
    FlashMemory::erase();
    FlashMemory::write();
    nh_->loginfo("overwrite adc scale");
  }

  void update(float voltage = -1)
  {
#if STM32H7_V2 && !DSHOT
    bool voltage_valid = true;
#endif
    if (voltage == -1) //no new data
      {
        if (!is_adc_measure_)
          return;
#if STM32H7_V2 && !DSHOT
        uint32_t raw_voltage, raw_current;
        voltage_valid = readAdcChannel(ADC_CHANNEL_15, raw_voltage);
        const bool current_valid = readAdcChannel(ADC_CHANNEL_18, raw_current);

        // ADC15 must remain a suitable source for flight-battery compensation.
        if (voltage_valid) voltage = adc_scale_ * raw_voltage;

        if (voltage_valid && current_valid)
          {
            const float adc_reference = 3.3f;
            const float adc_full_scale = 4095.0f;
            const float voltage_divider_ratio = 11.0f; // (33 kOhm + 3.3 kOhm) / 3.3 kOhm
            // Provisional PRO III scale inferred from meter scale 200; calibrate both values.
            const float current_sensitivity = 0.020f; // V/A
            const float current_zero_offset = 0.0f; // V

            saw_esc_voltage_msg_.data = raw_voltage * adc_reference / adc_full_scale * voltage_divider_ratio;
            const float current_signal_voltage = raw_current * adc_reference / adc_full_scale;
            saw_esc_current_msg_.data = (current_signal_voltage - current_zero_offset) / current_sensitivity;
            saw_esc_power_msg_.data = saw_esc_voltage_msg_.data * saw_esc_current_msg_.data;
            saw_esc_voltage_pub_.publish(&saw_esc_voltage_msg_);
            saw_esc_current_pub_.publish(&saw_esc_current_msg_);
            saw_esc_power_pub_.publish(&saw_esc_power_msg_);
          }
#else
        if(HAL_ADC_PollForConversion(hadc_, 10) == HAL_OK)
          adc_value_ = HAL_ADC_GetValue(hadc_);
        
        HAL_ADC_Start(hadc_);
        
        voltage = adc_scale_ * adc_value_;
#endif
      }
    else
      {
        voltage = TELE_VOLTAGE_SCALE * voltage;
      }

#if STM32H7_V2 && !DSHOT
    if (voltage_valid)
#endif
      {
        if(voltage_ < 0) voltage_ = voltage;

        /* filtering */
        if(voltage  > 0) voltage_ = 0.99 * voltage_  + 0.01 * voltage;
      }

    if(HAL_GetTick() - ros_pub_last_time_ > ROS_PUB_INTERVAL)
      {
        ros_pub_last_time_ = HAL_GetTick();
        voltage_status_msg_.data = voltage_;
        voltage_status_pub_.publish(&voltage_status_msg_);
      }
  }

  ros::Publisher voltage_status_pub_;
  ros::Subscriber<std_msgs::Float32, BatteryStatus> adc_scale_sub_;
  std_msgs::Float32 voltage_status_msg_;

  bool is_adc_measure_;

  inline float getVoltage() {return voltage_;}

private:
#if STM32H7_V2 && !DSHOT
  bool readAdcChannel(uint32_t channel, uint32_t& value)
  {
    // Also recover a previous failed stop before changing rank or single-ended mode.
    if (HAL_ADC_Stop(hadc_) != HAL_OK || LL_ADC_IsEnabled(hadc_->Instance)) return false;

    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = channel;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    // Allow more acquisition time for the divider/sensor impedance after switching channels.
    sConfig.SamplingTime = ADC_SAMPLETIME_64CYCLES_5;
    sConfig.SingleDiff = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    if (HAL_ADC_ConfigChannel(hadc_, &sConfig) != HAL_OK) return false;

    const bool valid = HAL_ADC_Start(hadc_) == HAL_OK && HAL_ADC_PollForConversion(hadc_, 1) == HAL_OK;
    if (valid) value = HAL_ADC_GetValue(hadc_);
    // Stop even after start/poll failure; never reuse an earlier conversion.
    if (HAL_ADC_Stop(hadc_) != HAL_OK) return false;
    return valid;
  }

  ros::Publisher saw_esc_voltage_pub_;
  ros::Publisher saw_esc_current_pub_;
  ros::Publisher saw_esc_power_pub_;
  std_msgs::Float32 saw_esc_voltage_msg_;
  std_msgs::Float32 saw_esc_current_msg_;
  std_msgs::Float32 saw_esc_power_msg_;
#endif

  ros::NodeHandle* nh_;
  ADC_HandleTypeDef *hadc_;

  float adc_value_;
  float adc_scale_;
  float voltage_;

  uint32_t ros_pub_last_time_;
};

#endif
