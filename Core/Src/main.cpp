/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drv8245.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LOOP_TIME_MS 10
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_NodeTypeDef Node_GPDMA1_Channel2;
DMA_QListTypeDef List_GPDMA1_Channel2;
DMA_HandleTypeDef handle_GPDMA1_Channel2;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart1;
DMA_HandleTypeDef handle_GPDMA1_Channel0;
DMA_HandleTypeDef handle_GPDMA1_Channel1;

/* USER CODE BEGIN PV */
DRV8245 motor1;
DRV8245 motor2;

static const uint16_t UART_RX_BUFFER_SIZE = 32;

uint8_t vcpBuffer[UART_RX_BUFFER_SIZE];
uint16_t vcpBufferSize = 0;
volatile bool vcpDataReady = false;

uint8_t rs485Buffer[UART_RX_BUFFER_SIZE];
uint16_t rs485BufferSize = 0;
volatile bool rs485DataReady = false;

uint16_t adcBuffer[2];

static bool pingBlinkActive = false;
static bool pingBlinkLedOn = false;
static uint32_t pingBlinkStartMs = 0;
static uint32_t pingBlinkLastToggleMs = 0;
static const uint32_t pingBlinkDurationMs = 400;
static const uint32_t pingBlinkIntervalMs = 100;

static bool blueBlinkLedOn = false;
static uint32_t blueBlinkLastToggleMs = 0;
static const uint32_t blueBlinkIntervalMs = 250;

enum class DriveState {
  Startup,
  Idle,
  Forward,
  Reverse,
  Fault
};

enum class DriveCommand {
  None,
  Forward,
  Reverse,
  Idle,
  Fault,
  Reset,
  Unknown
};

static DriveState drive_state = DriveState::Startup;
static float requested_power = 0.0f;
static float current_power = 0.0f;

static float rampTargetPower = 0.0f;
static float rampStartPower = 0.0f;
static uint32_t rampStartMs = 0;

static const uint32_t powerRampDurationMs = 1000;
static const float powerRampStopThreshold = 0.0001f;

static DriveCommand pendingDriveCommand = DriveCommand::None;
static float pending_power = 0.0f;

// LARS
static const float overcurrentThresholdAmps = 2.25f;
static const uint32_t overcurrentDurationMs = 10;
static uint32_t overcurrentStartMs = 0;
static DriveState overcurrentTriggeredInState = DriveState::Idle;

//// Reel
//static const float overcurrentThresholdAmps = 6.00f;
//static const uint32_t overcurrentDurationMs = 10;
//static uint32_t overcurrentStartMs = 0;
//static DriveState overcurrentTriggeredInState = DriveState::Idle;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_GPDMA1_Init(void);
static void MX_ADC1_Init(void);
static void MX_UART4_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size) {
  if (huart->Instance == UART4) {
    vcpDataReady = true;
    vcpBufferSize = size;
  } else if (huart->Instance == USART1) {
    rs485DataReady = true;
    rs485BufferSize = size;
  }
}

static const char* getStateName(DriveState state) {
  switch (state) {
    case DriveState::Startup: return "Startup";
    case DriveState::Idle: return "Idle";
    case DriveState::Forward: return "Forward";
    case DriveState::Reverse: return "Reverse";
    case DriveState::Fault: return "Fault";
    default: return "Unknown";
  }
}

static bool isWhitespace(char c) {
  return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\f' || c == '\v';
}

static void trimWhitespace(char* str) {
  char* start = str;
  while (*start && isWhitespace(*start)) {
    start++;
  }

  if (start != str) {
    memmove(str, start, strlen(start) + 1);
  }

  char* end = str + strlen(str) - 1;
  while (end >= str && isWhitespace(*end)) {
    *end-- = '\0';
  }
}

static float absFloat(float value) {
  return (value < 0.0f) ? -value : value;
}

static void startPowerRamp(float target_power) {
  rampStartPower = current_power;
  rampTargetPower = target_power;
  rampStartMs = HAL_GetTick();
}

static void updatePowerRamp(void) {
  if (absFloat(current_power - rampTargetPower) < powerRampStopThreshold) {
    current_power = rampTargetPower;
    return;
  }

  uint32_t now = HAL_GetTick();
  uint32_t elapsed = (now >= rampStartMs) ? (now - rampStartMs) : 0;
  float progress = (powerRampDurationMs == 0) ? 1.0f : ((float)elapsed / (float)powerRampDurationMs);

  if (progress >= 1.0f) {
    current_power = rampTargetPower;
  } else {
    current_power = rampStartPower + (rampTargetPower - rampStartPower) * progress;
  }

  if (absFloat(current_power) <= powerRampStopThreshold && absFloat(rampTargetPower) <= powerRampStopThreshold) {
    current_power = 0.0f;
  }
}

static void setLedColor(bool redOn, bool greenOn, bool blueOn) {
  HAL_GPIO_WritePin(GPIOC, LED_R_Pin, redOn ? GPIO_PIN_RESET : GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOC, LED_G_Pin, greenOn ? GPIO_PIN_RESET : GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOC, LED_B_Pin, blueOn ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void updateLedIndicators(void) {
  uint32_t now = HAL_GetTick();

  if (drive_state == DriveState::Fault) {
    pingBlinkActive = false;
    pingBlinkLedOn = false;
    setLedColor(true, false, false);
    return;
  }

  bool greenOn = false;
  if (drive_state == DriveState::Idle) {
    greenOn = true;
  } else if (drive_state == DriveState::Forward || drive_state == DriveState::Reverse) {
    greenOn = false;
  }

  if (pingBlinkActive) {
    if ((now - pingBlinkLastToggleMs) >= pingBlinkIntervalMs) {
      pingBlinkLedOn = !pingBlinkLedOn;
      pingBlinkLastToggleMs = now;
    }

    if ((now - pingBlinkStartMs) >= pingBlinkDurationMs) {
      pingBlinkActive = false;
      pingBlinkLedOn = false;
    }

    greenOn = pingBlinkLedOn;
  }

  bool blueOn = false;
  if (drive_state == DriveState::Forward) {
    blueOn = true;
  } else if (drive_state == DriveState::Reverse) {
    if ((now - blueBlinkLastToggleMs) >= blueBlinkIntervalMs) {
      blueBlinkLedOn = !blueBlinkLedOn;
      blueBlinkLastToggleMs = now;
    }
    blueOn = blueBlinkLedOn;
  }

  setLedColor(false, greenOn, blueOn);
}

static void stopPowerImmediately(void) {
  current_power = 0.0f;
  rampTargetPower = 0.0f;
  rampStartPower = 0.0f;
  rampStartMs = 0;
}

static void setState(DriveState next_state) {
  if (drive_state == next_state) {
    return;
  }

  drive_state = next_state;
  printf("State changed to %s\r\n", getStateName(next_state));
}

static void processPendingDriveCommand(void) {
  if (pendingDriveCommand == DriveCommand::None) {
    return;
  }

  if (drive_state != DriveState::Idle) {
    return;
  }

  if (absFloat(current_power) > powerRampStopThreshold) {
    return;
  }

  current_power = 0.0f;

  if (pendingDriveCommand == DriveCommand::Forward) {
    requested_power = pending_power;
    pendingDriveCommand = DriveCommand::None;
    setState(DriveState::Forward);
    startPowerRamp(requested_power);
  } else if (pendingDriveCommand == DriveCommand::Reverse) {
    requested_power = pending_power;
    pendingDriveCommand = DriveCommand::None;
    setState(DriveState::Reverse);
    startPowerRamp(-requested_power);
  }
}

static bool startsWith(const char* str, const char* prefix) {
  while (*prefix != '\0') {
    if (*str != *prefix) {
      return false;
    }
    str++;
    prefix++;
  }
  return true;
}

static bool parsePowerArgument(const char* text, float* out_power) {
  while (*text && isWhitespace(*text)) {
    text++;
  }

  if (sscanf(text, "%f", out_power) != 1) {
    return false;
  }

  return (*out_power >= 0.0f && *out_power <= 1.0f);
}

static void restartUartReception(UART_HandleTypeDef* huart, uint8_t* buffer, volatile bool& readyFlag) {
  memset(buffer, 0, UART_RX_BUFFER_SIZE);
  readyFlag = false;
  HAL_UARTEx_ReceiveToIdle_DMA(huart, buffer, UART_RX_BUFFER_SIZE);
}

static DriveCommand parseDriveCommand(const char* command, float* out_power) {
  *out_power = 0.0f;

  if (startsWith(command, "forward")) {
    if (parsePowerArgument(command + strlen("forward"), out_power)) {
      return DriveCommand::Forward;
    }
    return DriveCommand::Unknown;
  }

  if (startsWith(command, "reverse")) {
    if (parsePowerArgument(command + strlen("reverse"), out_power)) {
      return DriveCommand::Reverse;
    }
    return DriveCommand::Unknown;
  }

  if (startsWith(command, "idle")) {
    return DriveCommand::Idle;
  }

  if (startsWith(command, "reset")) {
    return DriveCommand::Reset;
  }

  if (startsWith(command, "fault")) {
    return DriveCommand::Fault;
  }

  return DriveCommand::Unknown;
}

static DriveCommand parseUartCommandBuffer(const char* source, uint8_t* buffer, uint16_t size, float* out_power,
                                           UART_HandleTypeDef* huart, volatile bool& readyFlag, uint16_t& sizeVar) {
  char command[UART_RX_BUFFER_SIZE + 1] = {0};
  uint16_t len = (size < (UART_RX_BUFFER_SIZE - 1)) ? size : (UART_RX_BUFFER_SIZE - 1);
  memcpy(command, buffer, len);
  trimWhitespace(command);

  printf("Received %s Command: %s\r\n", source, command);

  if (strcmp(command, "ping") == 0) {
    const char reply[] = "pong\r\n";
    HAL_UART_Transmit(huart, (uint8_t*)reply, strlen(reply), HAL_MAX_DELAY);
    pingBlinkActive = true;
    pingBlinkLedOn = true;
    pingBlinkStartMs = HAL_GetTick();
    pingBlinkLastToggleMs = pingBlinkStartMs;
    restartUartReception(huart, buffer, readyFlag);
    sizeVar = 0;
    return DriveCommand::None;
  }

  DriveCommand parsed = parseDriveCommand(command, out_power);
  restartUartReception(huart, buffer, readyFlag);
  sizeVar = 0;
  return parsed;
}

static DriveCommand readUartCommand(float* out_power) {
  if (vcpDataReady) {
    return parseUartCommandBuffer("UART4", vcpBuffer, vcpBufferSize, out_power, &huart4, vcpDataReady, vcpBufferSize);
  }

  if (rs485DataReady) {
    return parseUartCommandBuffer("USART1", rs485Buffer, rs485BufferSize, out_power, &huart1, rs485DataReady, rs485BufferSize);
  }

  return DriveCommand::None;
}

static void handleDriveCommand(DriveCommand command, float power) {
  switch (command) {
    case DriveCommand::Forward:
      if (drive_state == DriveState::Fault) {
        printf("Cannot accept forward command while in Fault state. Use reset.\r\n");
      } else if (overcurrentTriggeredInState == DriveState::Forward) {
        printf("Cannot accept forward command after overcurrent in forward state.\r\n");
      } else if (drive_state == DriveState::Reverse) {
        pendingDriveCommand = DriveCommand::Forward;
        pending_power = power;
        requested_power = 0.0f;
        setState(DriveState::Idle);
        stopPowerImmediately();
      } else {
        pendingDriveCommand = DriveCommand::None;
        requested_power = power;
        overcurrentTriggeredInState = DriveState::Idle;
        setState(DriveState::Forward);
        startPowerRamp(requested_power);
      }
      break;

    case DriveCommand::Reverse:
      if (drive_state == DriveState::Fault) {
        printf("Cannot accept reverse command while in Fault state. Use reset.\r\n");
      } else if (overcurrentTriggeredInState == DriveState::Reverse) {
        printf("Cannot accept reverse command after overcurrent in reverse state.\r\n");
      } else if (drive_state == DriveState::Forward) {
        pendingDriveCommand = DriveCommand::Reverse;
        pending_power = power;
        requested_power = 0.0f;
        setState(DriveState::Idle);
        stopPowerImmediately();
      } else {
        pendingDriveCommand = DriveCommand::None;
        requested_power = power;
        overcurrentTriggeredInState = DriveState::Idle;
        setState(DriveState::Reverse);
        startPowerRamp(-requested_power);
      }
      break;

    case DriveCommand::Idle:
      if (drive_state == DriveState::Fault) {
        printf("Cannot change to idle while in Fault state. Use reset.\r\n");
      } else {
        pendingDriveCommand = DriveCommand::None;
        requested_power = 0.0f;
        overcurrentTriggeredInState = DriveState::Idle;
        setState(DriveState::Idle);
        stopPowerImmediately();
      }
      break;

    case DriveCommand::Fault:
      if (drive_state == DriveState::Fault) {
        printf("Drive is already in Fault state.\r\n");
      } else {
        printf("Fault command received. Entering Fault state.\r\n");
        requested_power = 0.0f;
        pendingDriveCommand = DriveCommand::None;
        pending_power = 0.0f;
        overcurrentStartMs = 0;
        setState(DriveState::Fault);
        stopPowerImmediately();
      }
      break;

    case DriveCommand::Reset:
      if (drive_state != DriveState::Fault) {
        printf("Reset command ignored because drive is not in Fault state.\r\n");
      } else {
        motor1.clearFaultsAndUnlockSPI();
        motor2.clearFaultsAndUnlockSPI();
        motor1.lockSPI();
        motor2.lockSPI();
        pendingDriveCommand = DriveCommand::None;
        pending_power = 0.0f;
        requested_power = 0.0f;
        overcurrentTriggeredInState = DriveState::Idle;
        setState(DriveState::Idle);
        stopPowerImmediately();
      }
      break;

    case DriveCommand::Unknown:
      printf("Unknown command. Available: forward, reverse, idle, reset\r\n");
      break;

    case DriveCommand::None:
      break;
  }
}

static void setMotorPower(float power) {
  motor1.drive(power);
  motor2.drive(power);
}

static void updateMotorOutputs(void) {
  updatePowerRamp();
  setMotorPower(current_power);
}

static void checkForFaults(void) {
  if (drive_state == DriveState::Fault) {
    return;
  }

  bool motor1_fault = motor1.checkFault();
  bool motor2_fault = motor2.checkFault();
  if (motor1_fault || motor2_fault) {
    printf("Fault detected on one or both motors.\r\n");
    uint8_t fault_summary1 = motor1.getFaultSummary();
    uint8_t fault_summary2 = motor2.getFaultSummary();
    DRV8245::printFaults(fault_summary1);
    DRV8245::printFaults(fault_summary2);
    requested_power = 0.0f;
    pendingDriveCommand = DriveCommand::None;
    pending_power = 0.0f;
    overcurrentStartMs = 0;
    setState(DriveState::Fault);
    stopPowerImmediately();
    return;
  }

  if (drive_state == DriveState::Forward || drive_state == DriveState::Reverse) {
    float current1 = motor1.getCurrent();
    float current2 = motor2.getCurrent();
    bool overcurrent = (current1 > overcurrentThresholdAmps) || (current2 > overcurrentThresholdAmps);
    if (overcurrent) {
      if (overcurrentStartMs == 0) {
        overcurrentStartMs = HAL_GetTick();
      } else if ((HAL_GetTick() - overcurrentStartMs) >= overcurrentDurationMs) {
        printf("Overcurrent sustained: motor1=%.2f A, motor2=%.2f A. Returning to Idle.\r\n",
               current1, current2);
        overcurrentTriggeredInState = drive_state;
        requested_power = 0.0f;
        pendingDriveCommand = DriveCommand::None;
        pending_power = 0.0f;
        overcurrentStartMs = 0;
        setState(DriveState::Idle);
        stopPowerImmediately();
      }
    } else {
      overcurrentStartMs = 0;
    }
  } else {
    overcurrentStartMs = 0;
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_GPDMA1_Init();
  MX_ADC1_Init();
  MX_UART4_Init();
  MX_USART1_UART_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_TIM4_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  // Start UART4 and USART1 RX DMA
  HAL_UARTEx_ReceiveToIdle_DMA(&huart4, vcpBuffer, UART_RX_BUFFER_SIZE);
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rs485Buffer, UART_RX_BUFFER_SIZE);

  // Start the timers
  // Set all the timer counters to 0 before starting to ensure they are in sync
  __HAL_TIM_SET_COUNTER(&htim3, 0);
  __HAL_TIM_SET_COUNTER(&htim4, 0);

  // Start the slave timer first
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);

  HAL_Delay(500);
  
  // Start the slave timer
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

  // Start the current sense ADC in DMA mode with a buffer of 2 since we have 2 channels configured
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adcBuffer, 2);

  // Initialize Motors
  motor1.init(&hspi2, SPI2_CS_GPIO_Port, SPI2_CS_Pin, adcBuffer + 1, &htim4, TIM_CHANNEL_3, TIM_CHANNEL_4);
  motor2.init(&hspi1, SPI1_CS_GPIO_Port, SPI1_CS_Pin, adcBuffer, &htim3, TIM_CHANNEL_3, TIM_CHANNEL_4);

  requested_power = 0.0f;
  setState(DriveState::Idle);
  updateMotorOutputs();

  // Read the device ID from the DRV8245 and print it over UART
  uint8_t device_id = motor1.getDeviceID();
  printf("DRV8245 1 Device ID: 0x%02X\r\n", device_id);

  device_id = motor2.getDeviceID();
  printf("DRV8245 2 Device ID: 0x%02X\r\n", device_id);

  // Check for faults and print the fault summary
  uint8_t fault_summary = motor1.getFaultSummary();
  DRV8245::printFaults(fault_summary);

  fault_summary = motor2.getFaultSummary();
  DRV8245::printFaults(fault_summary);

  // Clear faults and verify they are cleared
  motor1.clearFaultsAndUnlockSPI();
  motor2.clearFaultsAndUnlockSPI();

  // Configure the logic combo to enable the motor outputs
  motor1.configureLogicCombo(false, false, false); // DRVOFF=OR, IN1=OR, IN2=OR, DRVOFF is hardcoded to 0 on board
  motor2.configureLogicCombo(false, false, false); // DRVOFF=OR, IN1=OR, IN2=OR, DRVOFF is hardcoded to 0 on board

  // Set PWM mode
  motor1.setPWMMode();
  motor2.setPWMMode();

  // Lock the SPI interface to prevent accidental changes
  motor1.lockSPI();
  motor2.lockSPI();

  // // Set the motor to 50%
  // motor1.drive(-0.1f);
  // motor2.drive(-0.1f);
  uint8_t print_counter = 0;
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
     float command_power = 0.0f;
     DriveCommand uart_command = readUartCommand(&command_power);
     if (uart_command != DriveCommand::None) {
       handleDriveCommand(uart_command, command_power);
     }

     checkForFaults();
     updateMotorOutputs();
     processPendingDriveCommand();
     updateLedIndicators();

     float current1 = motor1.getCurrent();
     float current2 = motor2.getCurrent();

     // Print every 5 loops (~100ms) for visibility into the current readings and state
      if (print_counter++ >= 100 / LOOP_TIME_MS) {
       printf("State: %s, Motor 1 Current: %.2f A, Motor 2 Current: %.2f A\r\n",
            getStateName(drive_state), current1, current2);
       print_counter = 0;
     }

     HAL_Delay(LOOP_TIME_MS);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMBOOST = RCC_PLLMBOOST_DIV2;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 48;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 4;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLLVCIRANGE_0;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_14B;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T4_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_5CYCLE;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_17;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief GPDMA1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPDMA1_Init(void)
{

  /* USER CODE BEGIN GPDMA1_Init 0 */

  /* USER CODE END GPDMA1_Init 0 */

  /* Peripheral clock enable */
  __HAL_RCC_GPDMA1_CLK_ENABLE();

  /* GPDMA1 interrupt Init */
    HAL_NVIC_SetPriority(GPDMA1_Channel0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel0_IRQn);
    HAL_NVIC_SetPriority(GPDMA1_Channel1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);
    HAL_NVIC_SetPriority(GPDMA1_Channel2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel2_IRQn);

  /* USER CODE BEGIN GPDMA1_Init 1 */

  /* USER CODE END GPDMA1_Init 1 */
  /* USER CODE BEGIN GPDMA1_Init 2 */

  /* USER CODE END GPDMA1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  SPI_AutonomousModeConfTypeDef HAL_SPI_AutonomousMode_Cfg_Struct = {0};

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x7;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  hspi1.Init.ReadyMasterManagement = SPI_RDY_MASTER_MANAGEMENT_INTERNALLY;
  hspi1.Init.ReadyPolarity = SPI_RDY_POLARITY_HIGH;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerState = SPI_AUTO_MODE_DISABLE;
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerSelection = SPI_GRP1_GPDMA_CH0_TCF_TRG;
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerPolarity = SPI_TRIG_POLARITY_RISING;
  if (HAL_SPIEx_SetConfigAutonomousMode(&hspi1, &HAL_SPI_AutonomousMode_Cfg_Struct) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  SPI_AutonomousModeConfTypeDef HAL_SPI_AutonomousMode_Cfg_Struct = {0};

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 0x7;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi2.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi2.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi2.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi2.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi2.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi2.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi2.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  hspi2.Init.ReadyMasterManagement = SPI_RDY_MASTER_MANAGEMENT_INTERNALLY;
  hspi2.Init.ReadyPolarity = SPI_RDY_POLARITY_HIGH;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerState = SPI_AUTO_MODE_DISABLE;
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerSelection = SPI_GRP1_GPDMA_CH0_TCF_TRG;
  HAL_SPI_AutonomousMode_Cfg_Struct.TriggerPolarity = SPI_TRIG_POLARITY_RISING;
  if (HAL_SPIEx_SetConfigAutonomousMode(&hspi2, &HAL_SPI_AutonomousMode_Cfg_Struct) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED2;
  htim3.Init.Period = 29999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC1;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TOGGLE;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_OC_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim4.Init.Period = 29999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_ITR2;
  if (HAL_TIM_SlaveConfigSynchro(&htim4, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC1;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TOGGLE;
  sConfigOC.Pulse = 29999;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_OC_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_RS485Ex_Init(&huart1, UART_DE_POLARITY_HIGH, 1, 1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, LED_R_Pin|LED_G_Pin|LED_B_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPI2_CS_GPIO_Port, SPI2_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : LED_R_Pin LED_G_Pin LED_B_Pin */
  GPIO_InitStruct.Pin = LED_R_Pin|LED_G_Pin|LED_B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : SPI1_CS_Pin */
  GPIO_InitStruct.Pin = SPI1_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SPI1_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SPI2_CS_Pin */
  GPIO_InitStruct.Pin = SPI2_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SPI2_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LIM1_Pin LIM2_Pin LIM3_Pin LIM4_Pin */
  GPIO_InitStruct.Pin = LIM1_Pin|LIM2_Pin|LIM3_Pin|LIM4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
extern "C" {
  /**
    * @brief Overrides the standard _write function used by printf
    */
  int _write(int file, char *ptr, int len) {
    HAL_UART_Transmit(&huart4, (uint8_t*)ptr, len, HAL_MAX_DELAY);
    // HAL_UART_Transmit(&huart1, (uint8_t*)ptr, len, HAL_MAX_DELAY);
    return len;
  }
}

// Handle a uart error and restart the reception
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == UART4) {
    printf("UART4 Error: 0x%08lX\r\n", huart->ErrorCode);
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UARTEx_ReceiveToIdle_DMA(huart, vcpBuffer, UART_RX_BUFFER_SIZE);
  } else if (huart->Instance == USART1) {
    printf("USART1 Error: 0x%08lX\r\n", huart->ErrorCode);
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UARTEx_ReceiveToIdle_DMA(huart, rs485Buffer, UART_RX_BUFFER_SIZE);
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
