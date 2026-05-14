#include "drv8245.h"

void DRV8245::init(
    SPI_HandleTypeDef* hspi,
    GPIO_TypeDef* spi_cs_port,
    uint16_t spi_cs_pin,
    uint16_t* adc_buffer,
    TIM_HandleTypeDef* htim,
    uint32_t out_1_channel,
    uint32_t out_2_channel
) {
  // Store the SPI and TIM handles for later use (if needed)
  hspi_ = hspi;
  spi_cs_port_ = spi_cs_port;
  spi_cs_pin_ = spi_cs_pin;

  adc_buffer_ = adc_buffer;

  htim_ = htim;
  out_1_channel_ = out_1_channel;
  out_2_channel_ = out_2_channel;

  // Start with CS high (inactive)
  HAL_GPIO_WritePin(spi_cs_port_, spi_cs_pin_, GPIO_PIN_SET);

//  // Initialize PWM channels for motor control
//  HAL_TIM_PWM_Start(htim_, out_1_channel_);
//  HAL_TIM_PWM_Start(htim_, out_2_channel_);

  // Set the initial duty cycle to 0 (motor stopped)
  __HAL_TIM_SET_COMPARE(htim_, out_1_channel_, 0);
  __HAL_TIM_SET_COMPARE(htim_, out_2_channel_, 0);
}

bool DRV8245::checkFault(void) {
  uint8_t fault_summary = getFaultSummary();
  return (fault_summary & 1 << static_cast<uint8_t>(DRV8245_Fault::DRV8245_FAULT)) != 0; // Check if a fault is present
}

void DRV8245::clearFaultsAndUnlockSPI(void) {
  uint8_t command_value = (uint8_t)0b10010001; // Unlock the SPI interface and clear faults
  writeRegister(DRC8245_COMMAND_ADDRESS, command_value);

  // Verify that faults are cleared
  uint8_t fault_summary = getFaultSummary();
  if (extractFaultBit(fault_summary, DRV8245_Fault::DRV8245_FAULT)) {
    printf("Failed to clear faults. Current Fault Summary: 0b%b\r\n", fault_summary);
  } else {
    printf("Faults cleared successfully.\r\n");
  }
}

void DRV8245::lockSPI(void) {
  uint8_t command_value = (uint8_t)0b00000001; // Lock the SPI interface
  writeRegister(DRC8245_COMMAND_ADDRESS, command_value);
}

void DRV8245::configureLogicCombo(bool drvoff, bool in1, bool in2) {
  uint8_t command;
  command = readRegister(DRV8245_CONFIG4_ADDRESS); // Read the current value of CONFIG4
  
  command |= (drvoff ? 1 : 0) << 2; // DRVOFF is bit 2
  command |= (in1 ? 1 : 0) << 1;    // IN1 is bit 1
  command |= (in2 ? 1 : 0) << 0;    // IN2 is bit 0

  writeRegister(DRV8245_CONFIG4_ADDRESS, command);
}

void DRV8245::setPWMMode(void) {
  uint8_t command;
  command = readRegister(DRV8245_CONFIG3_ADDRESS); // Read the current value of CONFIG4
  
  command |= 0b10 << 0;

  writeRegister(DRV8245_CONFIG3_ADDRESS, command);
}

void DRV8245::driveOn(void) {
  uint8_t command;
  command = readRegister(DRV8245_SPI_IN_ADDRESS); // Read the current value of CONFIG4
  
  command |= 0 << 3; // S_DRVOFF
  command |= 0 << 2; // S_DRVOFF2

  writeRegister(DRV8245_SPI_IN_ADDRESS, command);
}

void DRV8245::driveOff(void) {
  uint8_t command;
  command = readRegister(DRV8245_SPI_IN_ADDRESS); // Read the current value of CONFIG4
  
  command |= 1 << 3; // S_DRVOFF
  command |= 1 << 2; // S_DRVOFF2

  writeRegister(DRV8245_SPI_IN_ADDRESS, command);
}

void DRV8245::drive(float duty_cycle) {
  // Clamp duty cycle to [-1.0, 1.0]
  if (duty_cycle > 1.0f) duty_cycle = 1.0f;
  if (duty_cycle < -1.0f) duty_cycle = -1.0f;

  uint32_t max_pwm_value = __HAL_TIM_GET_AUTORELOAD(htim_);
  uint32_t pwm_value = static_cast<uint32_t>(fabs(duty_cycle) * max_pwm_value);

  if (duty_cycle >= 0) {
    // Forward direction
    __HAL_TIM_SET_COMPARE(htim_, out_1_channel_, pwm_value);
    __HAL_TIM_SET_COMPARE(htim_, out_2_channel_, 0);
  } else {
    // Reverse direction
    __HAL_TIM_SET_COMPARE(htim_, out_1_channel_, 0);
    __HAL_TIM_SET_COMPARE(htim_, out_2_channel_, pwm_value);
  }
}

uint8_t DRV8245::readRegister(uint8_t reg_address) {
  uint8_t tx_buffer[2];
  tx_buffer[0] = reg_address | 0b01000000; // Unset MSB for standard frame, MSB-1 set for read
  tx_buffer[1] = 0; // Initialize the second byte

  uint8_t rx_buffer[2] = {0};
  

  // Pull CS low to start communication
  HAL_GPIO_WritePin(spi_cs_port_, spi_cs_pin_, GPIO_PIN_RESET);

  HAL_Delay(1);

  // Transmit the register address and read the response
  HAL_SPI_TransmitReceive(hspi_, tx_buffer, rx_buffer, 2, HAL_MAX_DELAY);

  HAL_Delay(1);

  // Pull CS high to end communication 
  HAL_GPIO_WritePin(spi_cs_port_, spi_cs_pin_, GPIO_PIN_SET);

  // The second byte of the response contains the register value
  return rx_buffer[1];
}

void DRV8245::writeRegister(uint8_t reg_address, uint8_t data) {
  uint8_t tx_buffer[2];
  tx_buffer[0] = reg_address | 0b00000000; // Unset MSB for standard frame, MSB-1 unset for write
  tx_buffer[1] = data;

  uint8_t rx_buffer[2] = {0};

  // Pull CS low to start communication
  HAL_GPIO_WritePin(spi_cs_port_, spi_cs_pin_, GPIO_PIN_RESET);

  HAL_Delay(1);

  // Transmit the register address and data
  HAL_SPI_TransmitReceive(hspi_, tx_buffer, rx_buffer, 2, HAL_MAX_DELAY);

  HAL_Delay(1);

  // Pull CS high to end communication
  HAL_GPIO_WritePin(spi_cs_port_, spi_cs_pin_, GPIO_PIN_SET);
}
