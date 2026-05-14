#ifndef DRV8245_H
#define DRV8245_H

#include "main.h"

#define DRV8245_DEVICE_ID_ADDRESS 0x00
#define DRV8245_FAULT_SUMMARY_ADDRESS 0x01
#define DRV8245_STATUS1_ADDRESS 0x02
#define DRV8245_STATUS2_ADDRESS 0x03
#define DRC8245_COMMAND_ADDRESS 0x08
#define DRV8245_SPI_IN_ADDRESS 0x09
#define DRV8245_CONFIG1_ADDRESS 0x0A
#define DRV8245_CONFIG2_ADDRESS 0x0B
#define DRV8245_CONFIG3_ADDRESS 0x0C
#define DRV8245_CONFIG4_ADDRESS 0x0D

#define DRV8245_IPROPI_SCALING 6400.0f // Scaling factor from input current to IROPI current
#define DRV8245_IPROPI_RESISTANCE 1400.0f // Resistance value in ohms for the IROPI current sensing
#define DRV8245_ADC_REF_VOLTAGE 3.3f // Reference voltage for the ADC
#define DRV8245_ADC_MAX_VALUE 16383.0f // 14-bit ADC


enum class DRV8245_Fault : uint8_t {
  DRV8245_SPI_ERR = 7,
  DRV8245_POR = 6,
  DRV8245_FAULT = 5,
  DRV8245_VMOV = 4,
  DRV8245_VMUV = 3,
  DRV8245_OCP = 2,
  DRV8245_TSD = 1,
  DRV8245_OLA = 0,
};

class DRV8245 {
  public:
    // Function to initialize the DRV8245 motor driver with
    void init(
      SPI_HandleTypeDef* hspi,
      GPIO_TypeDef* spi_cs_port,
      uint16_t spi_cs_pin,
      uint16_t* adc_buffer,
      TIM_HandleTypeDef* htim,
      uint32_t out_1_channel,
      uint32_t out_2_channel
    );

    uint8_t getDeviceID(void) {
      return readRegister(DRV8245_DEVICE_ID_ADDRESS);
    }

    uint8_t getFaultSummary(void) {
      return readRegister(DRV8245_FAULT_SUMMARY_ADDRESS);
    }

    bool checkFault(void);
    void clearFaultsAndUnlockSPI(void);
    void lockSPI(void);

    void configureLogicCombo(bool drvoff, bool in1, bool in2);
    void setPWMMode(void);

    void driveOn(void);
    void driveOff(void);

    void drive(float duty_cycle);

    float getCurrent(void) {
      // Dereference the ADC buffer to get the raw ADC value
      uint16_t raw_value = *(adc_buffer_);

      // Convert raw ADC value to current using the scaling factor and resistance
      return ((raw_value / DRV8245_ADC_MAX_VALUE) *  DRV8245_ADC_REF_VOLTAGE) / DRV8245_IPROPI_RESISTANCE * DRV8245_IPROPI_SCALING;
    }

    uint8_t readRegister(uint8_t reg_address);
    void writeRegister(uint8_t reg_address, uint8_t data);

    static bool extractFaultBit(uint8_t fault_summary, DRV8245_Fault fault) {
      return (fault_summary & (1 << static_cast<uint8_t>(fault))) != 0;
    }

    static void printFaults(uint8_t fault_summary) {
      printf("DRV8245 Fault Summary: 0b%b\r\n", fault_summary);
      printf("  SPI Error: %s\r\n", extractFaultBit(fault_summary, DRV8245_Fault::DRV8245_SPI_ERR) ? "Yes" : "No");
      printf("  Power-On Reset: %s\r\n", extractFaultBit(fault_summary, DRV8245_Fault::DRV8245_POR) ? "Yes" : "No");
      printf("  Fault: %s\r\n", extractFaultBit(fault_summary, DRV8245_Fault::DRV8245_FAULT) ? "Yes" : "No");
      printf("  VMOV: %s\r\n", extractFaultBit(fault_summary, DRV8245_Fault::DRV8245_VMOV) ? "Yes" : "No");
      printf("  VMUV: %s\r\n", extractFaultBit(fault_summary, DRV8245_Fault::DRV8245_VMUV) ? "Yes" : "No");
      printf("  OCP: %s\r\n", extractFaultBit(fault_summary, DRV8245_Fault::DRV8245_OCP) ? "Yes" : "No");
      printf("  TSD: %s\r\n", extractFaultBit(fault_summary, DRV8245_Fault::DRV8245_TSD) ? "Yes" : "No");
      printf("  OLA: %s\r\n", extractFaultBit(fault_summary, DRV8245_Fault::DRV8245_OLA) ? "Yes" : "No");
    }
    

  private:
    SPI_HandleTypeDef* hspi_;
    GPIO_TypeDef* spi_cs_port_;
    uint16_t spi_cs_pin_;

    uint16_t* adc_buffer_;

    TIM_HandleTypeDef* htim_;
    uint32_t out_1_channel_;
    uint32_t out_2_channel_;
};

#endif /* DRV8245_H */
