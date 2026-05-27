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
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */
#define MAX_CAPACITY_REG RTC->BKP0R
#define FLASH_USER_ADDR       0x0803FFF8    // Adjust this based on your MCU's flash size
#define FLASH_USER_PAGE_START 0x0803F800
#define FLASH_SAVE_ADDR       0x0803FFF8    // 8-byte aligned, cuối trang cuối cùng
#define FLASH_PAGE_SIZE       2048  
/* ================= DEFINE ================= */
#define INA219_ADDR        (0x40 << 1)   // HAL dùng 8-bit address
#define INA219_REG_CONFIG       0x00
#define INA219_REG_SHUNT_VOLT   0x01
#define INA219_REG_BUS_VOLTAGE  0x02
#define INA219_REG_POWER        0x03
#define INA219_REG_CURRENT      0x04
#define INA219_REG_CALIB        0x05

#define RSHUNT                0.1f       // 0.1 Ohm shunt resistor
#define CURRENT_LSB           0.0001f    // 100uA/bit (for 3.2A max with 0.1Ω shunt)
#define POWER_LSB             (CURRENT_LSB * 20.0f)
/* ============= LCD1602 DEFINES ============= */
#define LCD_ADDR            (0x27 << 1)   // I2C address for PCF8574
#define LCD_RS              0x01          // Register Select
#define LCD_RW              0x02          // Read/Write
#define LCD_EN              0x04          // Enable
#define LCD_BL              0x08          // Backlight

/* LCD Commands */
#define LCD_CLEAR           0x01

// ========== BMS PARAMETERS ==========
#define BATTERY_CAPACITY_AH     2.0f    // 6800mAh (3S2P)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c3;

RTC_HandleTypeDef hrtc;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
int e1 = 0, e2 = 0, e3 = 0, v[3] = {0, 0, 0}, err_flag = 0;
uint8_t last_charge_state = 0xFF, time_cnt = 0, display_vol_cnt = 0; 
uint16_t adc_value[4];
uint32_t voltage_mv[4] = {0, 0, 0, 0}, flash_data = 120000;
float bus_voltage, shunt_voltage, current, power, used_capacity = 0, v_bat, v_charge;
char err_1[64], err_2[64], temp[64];
volatile uint8_t cv1_flag = 0, cv2_flag = 0, charge_flag = 0, lcd_flag = 0, lcd_cnt = 2;

// Biến toàn cục mới
float integrated_ah = 0, soc = 0;



/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C3_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_RTC_Init(void);
/* USER CODE BEGIN PFP */

HAL_StatusTypeDef Flash_WriteFloat(float value);
float Flash_ReadFloat(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ============= LCD1602 FUNCTIONS ============= */
void LCD_WriteByte(uint8_t data)
{
  HAL_I2C_Master_Transmit(&hi2c1, LCD_ADDR, &data, 1, 500);
}

void LCD_WriteNibble(uint8_t nibble, uint8_t mode)
{
  uint8_t byte = (nibble & 0xF0) | mode | LCD_BL;
  
  // Pulse EN (high)
  LCD_WriteByte(byte | LCD_EN);
  HAL_Delay(1);
  
  // Pulse EN (low)
  LCD_WriteByte(byte & ~LCD_EN);
  HAL_Delay(1);
}

void LCD_SendByte(uint8_t data, uint8_t mode)
{
  uint8_t high = data & 0xF0;
  uint8_t low  = (data << 4) & 0xF0;
  
  LCD_WriteNibble(high, mode);
  LCD_WriteNibble(low, mode);
}

void LCD_SendCmd(uint8_t cmd)
{
  LCD_SendByte(cmd, 0);  // Mode = 0 (command)
  HAL_Delay(2);
}

void LCD_SendData(uint8_t data)
{
  LCD_SendByte(data, LCD_RS);  // Mode = RS (data)
  HAL_Delay(1);
}

void LCD_Init(void)
{
  HAL_Delay(20);
  
  // Initialize in 4-bit mode
  LCD_WriteNibble(0x30, 0);
  HAL_Delay(5);
  
  LCD_WriteNibble(0x30, 0);
  HAL_Delay(5);
  
  LCD_WriteNibble(0x30, 0);
  HAL_Delay(5);
  
  LCD_WriteNibble(0x20, 0);  // 4-bit mode
  HAL_Delay(5);
  
  // Function set: 4-bit, 2 lines, 5x8 font
  LCD_SendCmd(0x28);
  HAL_Delay(2);
  
  // Display control: display ON, cursor OFF, blink OFF
  LCD_SendCmd(0x0C);
  HAL_Delay(2);
  
  // Entry mode set: increment, no shift
  LCD_SendCmd(0x06);
  HAL_Delay(2);
  
  // Clear display
  LCD_SendCmd(0x01);
  HAL_Delay(2);
}

void LCD_SetCursor(uint8_t row, uint8_t col)
{
  uint8_t addr = (row == 0) ? (0x80 + col) : (0xC0 + col);
  LCD_SendCmd(addr);
  HAL_Delay(1);
}

void LCD_SendString(const char *str)
{
  int i = 0;
  // Send max 16 chars per line, pad with spaces
  while (*str && i < 16)
  {
    LCD_SendData(*str++);
    i++;
  }
  // Pad remaining with spaces
  while (i < 16)
  {
    LCD_SendData(' ');
    i++;
  }
}

/* ================= LOW LEVEL ================= */

HAL_StatusTypeDef INA219_WriteReg(uint8_t reg, uint16_t value)
{
    uint8_t data[2];

    data[0] = (value >> 8) & 0xFF;
    data[1] = value & 0xFF;

    return HAL_I2C_Mem_Write(
        &hi2c3,
        INA219_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        2,
        100
    );
}

HAL_StatusTypeDef INA219_ReadReg(uint8_t reg, uint16_t *value)
{
    uint8_t data[2];
    HAL_StatusTypeDef ret = HAL_I2C_Mem_Read(
        &hi2c3,
        INA219_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        2,
        100
    );
    *value = ((uint16_t)data[0] << 8) | data[1];
    return ret;
}

HAL_StatusTypeDef INA219_ReadReg_Signed(uint8_t reg, int16_t *value) {
    uint8_t data[2];
    HAL_StatusTypeDef ret = HAL_I2C_Mem_Read(&hi2c3, INA219_ADDR, reg, I2C_MEMADD_SIZE_8BIT, data, 2, 100);
    *value = (int16_t)((data[0] << 8) | data[1]);
    return ret;
}

/* ================= INIT ================= */

void INA219_Init(void)
{
    /*
        CONFIG = 0x399F

        BRNG = 32V
        PGA  = /8 (320mV)
        ADC  = 12bit
        MODE = Shunt + Bus Continuous
    */
    INA219_WriteReg(INA219_REG_CONFIG, 0x399F);
    uint16_t config_val;
    if (INA219_ReadReg(INA219_REG_CONFIG, &config_val) == HAL_OK) {
        char buf[64];
        sprintf(buf, "Config=0x%04X\r\n", config_val);
        HAL_UART_Transmit(&huart2, (uint8_t*)buf, strlen(buf), 100);
    }
    INA219_WriteReg(INA219_REG_CALIB, 4096);
}

float INA219_ReadBusVoltage(void) {
    uint16_t raw;
    if (INA219_ReadReg(INA219_REG_BUS_VOLTAGE, &raw) != HAL_OK) return 0;
    // char dbg[64];
    // sprintf(dbg, "Raw bus: 0x%04X\r\n", raw);
    // HAL_UART_Transmit(&huart2, (uint8_t*)dbg, strlen(dbg), 100);
    raw >>= 3;
    return raw * 0.004f;
}


float INA219_ReadShuntVoltage(void)
{
    int16_t raw;
    if (INA219_ReadReg_Signed(INA219_REG_SHUNT_VOLT, &raw) != HAL_OK)
        return 0;
    return raw * 0.00001f;   // Volt
}


float INA219_ReadCurrent(void)
{
    int16_t raw;
    if (INA219_ReadReg_Signed(INA219_REG_CURRENT, &raw) != HAL_OK)
        return 0;
    return raw * CURRENT_LSB;   // Ampere
}


float INA219_ReadPower(void)
{
    uint16_t raw;
    if (INA219_ReadReg(INA219_REG_POWER, &raw) != HAL_OK)
        return 0;
    return raw * POWER_LSB;   // Watt
}

void INA219_ReadAll(
    float *bus_voltage,
    float *shunt_voltage,
    float *current,
    float *power
)
{
    *bus_voltage   = INA219_ReadBusVoltage();
    *shunt_voltage = INA219_ReadShuntVoltage();
    *current       = INA219_ReadCurrent();
    *power         = INA219_ReadPower();
}

uint32_t read_adc_single_channel(uint32_t adc_channel) {
  uint32_t adc_value;
  ADC_ChannelConfTypeDef sConfig = {0};
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.Channel = adc_channel;

  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
    char err[] = "ADC Config failed!\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t*)err, strlen(err), 100);
  }

  HAL_ADC_Start(&hadc1);
  if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK) {
    adc_value = HAL_ADC_GetValue(&hadc1);
  } else {
    char err[] = "ADC Poll failed!\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t*)err, strlen(err), 100);
    adc_value = 0;
  }
  HAL_ADC_Stop(&hadc1); 
  return adc_value;
}

void read_adc_all_channels(uint16_t adc[4]) {
  adc[0] = read_adc_single_channel(ADC_CHANNEL_6);
  adc[1] = read_adc_single_channel(ADC_CHANNEL_8);
  adc[2] = read_adc_single_channel(ADC_CHANNEL_9);
  adc[3] = read_adc_single_channel(ADC_CHANNEL_10);
}

void scale_adc_value(uint16_t adc[4], uint32_t vol[4]) {
  vol[0] = (uint32_t)((uint64_t)adc[0] * 3300 / 4095) / (2.935f/12.15f);
  vol[1] = (uint32_t)((uint64_t)adc[1] * 3300 / 4095) / (2.611f/8.07f);
  vol[2] = (uint32_t)((uint64_t)adc[2] * 3300 / 4095) / (3.083f/4.034f);
  vol[3] = (uint32_t)((uint64_t)adc[3] * 3300 / 4095) / (2.946f/12.27f);
}

void display_on_lcd(uint32_t vol[4]) {
    char msg_0[32], msg_1[32], dbg[128];
    v_bat = vol[0]/1000.0f;
    v_charge = vol[3] / 1000.0f;
    if(lcd_flag && !err_flag) {
        sprintf(msg_0, "   Charging      ");
        sprintf(msg_1, (last_charge_state ? "     ON        " : "     OFF       "));
        sprintf(dbg, "c0\r\n");
    }
    else if(err_flag) {
        sprintf(msg_0, "     Error!     ");
        if (e1 && e2 && e3) {
          sprintf(msg_1, "E1 E2 E3 Low");
          sprintf(dbg, "c1\r\n");
        }
        else if (e1 && e2) {
          sprintf(msg_1, "E1 E2 Low");
          sprintf(dbg, "c2\r\n");
        }        
        else if (e2 && e3) {
          sprintf(msg_1, "E2 E3 Low");
          sprintf(dbg, "c3\r\n");
        }
        else if (e1 && e3) {
          sprintf(msg_1, "E1 E3 Low");
          sprintf(dbg, "c4\r\n");
        }
        else if (e1) {
          sprintf(msg_1, "E1 Low");
          sprintf(dbg, "c5\r\n");
        }
        else if (e2) {
          sprintf(msg_1, "E2 Low");
          sprintf(dbg, "c6\r\n");
        }
        else if (e3) {
          sprintf(msg_1, "E3 Low");
          sprintf(dbg, "c7\r\n");
        }
      HAL_UART_Transmit(&huart2, (uint8_t*)dbg, strlen(dbg), 100);
    }
    else if(time_cnt > 8 && last_charge_state == 0 && current > 0.001f){
      float t = ((soc * BATTERY_CAPACITY_AH / 100.0f) / current) * 60.0f;
      if(t >= 60)
      {
        sprintf(msg_1, " %.1f hrs ", t/60.0f);
      }
      else
      {
        sprintf(msg_1, " %.0f mins ", t);
      }
      HAL_UART_Transmit(&huart2, (uint8_t*)"time", strlen("time"), 100);
      sprintf(msg_0, " Estimate time: ");
      LCD_SetCursor(0, 0);
      LCD_SendString(msg_0);
      LCD_SetCursor(1, 0);
      LCD_SendString(msg_1);
    }
    else {
      if (display_vol_cnt <= 2) {
        sprintf(msg_0, "SOC:%.0f%% I:%.2fA", soc, current);
        if(current > 0.001f && last_charge_state == 0) {
          sprintf(msg_1, "State: Loading  ");
        }
        else if(current < -0.001f && last_charge_state == 1) {
          sprintf(msg_1, "State: Charging ");
        }
        else {
          sprintf(msg_1, "State: Idle     ");
        }
      }
      // else if (display_vol_cnt > 2 && display_vol_cnt <= 5) {
      //   sprintf(msg_0, "V1:%.1fV V2:%.1fV", v[0]/1000.0f, v[1]/1000.0f);
      //   sprintf(msg_1, "V3:%.1fV V4:%.1fV", v[2]/1000.0f, voltage_mv[3]/1000.0f);
      // }
      else {
        sprintf(msg_0, "V1:%.1fV V2:%.1fV", v[0]/1000.0f, v[1]/1000.0f);
        sprintf(msg_1, "V3:%.1fV V4:%.1fV", v[2]/1000.0f, voltage_mv[3]/1000.0f);
      }
      display_vol_cnt++;
      if (display_vol_cnt > 5) {
        display_vol_cnt = 0;
      }
    }
    LCD_SetCursor(0, 0);
    LCD_SendString(msg_0);
    LCD_SetCursor(1, 0);
    LCD_SendString(msg_1);
}

void load_itr(uint32_t voltage_mV) {
    uint8_t new_charge_flag;
    char dbg[128];
    if (voltage_mV > 13000 || voltage_mV < 10000) {
        new_charge_flag = 0;
        HAL_GPIO_WritePin(Charge_ITR_GPIO_Port, Charge_ITR_Pin, GPIO_PIN_SET);
        // sprintf(dbg, "Dont charge\r\n");
    } else {
        new_charge_flag = 1;   // trong vùng an toàn (đang sạc)
        HAL_GPIO_WritePin(Charge_ITR_GPIO_Port, Charge_ITR_Pin, GPIO_PIN_RESET);
        // sprintf(dbg, "charge\r\n");
    }

    if(last_charge_state == 0xFF) {
        last_charge_state = new_charge_flag;   // lần đầu
    }
    else if(new_charge_flag != last_charge_state) {
        last_charge_state = new_charge_flag;
        lcd_cnt = 2;      // hiển thị 2 giây
        lcd_flag = 1;
    }
  HAL_UART_Transmit(&huart2, (uint8_t*)dbg, strlen(dbg), 100);

}

void check_bat() {
  v[2] = voltage_mv[0] - voltage_mv[1];
  v[1] = voltage_mv[1] - voltage_mv[2];
  v[0] = voltage_mv[2];

  
  e1 = (v[0] < 3000) ? 1 : 0;
  e2 = (v[1] < 3000) ? 1 : 0;
  e3 = (v[2] < 3000) ? 1 : 0;

  if (e1 || e2 || e3) {
    // Có lỗi → ngắt tải (RESET)
    HAL_GPIO_WritePin(load_ctl_GPIO_Port, load_ctl_Pin, GPIO_PIN_RESET);
    err_flag = 1;
  }
  else if (!e1 && !e2 && !e3) {
    // Hết lỗi → cho phép tải (SET)
    HAL_GPIO_WritePin(load_ctl_GPIO_Port, load_ctl_Pin, GPIO_PIN_SET);
    err_flag = 0;
  }
}

void foreign_task(uint32_t vol[4], uint16_t adc[4], float bus_voltage, float current, float power) {
  char data_send[100];
  display_on_lcd(vol);
  //  sprintf(data_send,
  //    "CH1: %5lu | CH2: %4lu | CH3: %4lu | CH4: %4lu\r\n",
  //    (unsigned long)vol[0],
  //    (unsigned long)vol[1],
  //    (unsigned long)vol[2],
  //    (unsigned long)vol[3]
  //  );
  //  HAL_UART_Transmit(&huart2, (uint8_t*)data_send, strlen(data_send), 100);

  // sprintf(data_send,
  //   "CH1: %4u | CH2: %4u | CH3: %4u | CH4: %4u\r\n",
  //   adc[0],
  //   adc[1],
  //   adc[2],
  //   adc[3]
  // );
  // HAL_UART_Transmit(&huart2, (uint8_t*)data_send, strlen(data_send), 100);
  float cap = Flash_ReadFloat();
  float cap_tjk = cap * BATTERY_CAPACITY_AH / 100.0f;
  sprintf(data_send,
    "V1:%.2fV V2:%.2fV V3:%.2fV VC:%.2fV I:%.3fA SOC:%.0f\r\n",
    v[0]/1000.0f,
    v[1]/1000.0f,
    v[2]/1000.0f,
    voltage_mv[3]/1000.0f,
    current,
    soc
  );
  HAL_UART_Transmit(&huart2, (uint8_t*)data_send, strlen(data_send), 100);
}

typedef struct
{
    float value;
    uint32_t reserved;
} FlashData_t;

HAL_StatusTypeDef Flash_WriteFloat(float value)
{
    HAL_StatusTypeDef status;
    uint64_t data;

    FlashData_t flashData = {
        .value = value,
        .reserved = 0xFFFFFFFF
    };

    memcpy(&data, &flashData, sizeof(data));

    FLASH_EraseInitTypeDef erase = {0};
    uint32_t pageError = 0;

    uint32_t page_index =
        (FLASH_USER_PAGE_START - FLASH_BASE) / FLASH_PAGE_SIZE;

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = page_index;
    erase.NbPages = 1;

    HAL_FLASH_Unlock();

    status = HAL_FLASHEx_Erase(&erase, &pageError);

    if (status == HAL_OK)
    {
        status = HAL_FLASH_Program(
            FLASH_TYPEPROGRAM_DOUBLEWORD,
            FLASH_SAVE_ADDR,
            data
        );
    }

    HAL_FLASH_Lock();

    return status;
}

/**
 * @brief Reads a float value from the reserved Flash memory address.
 * @return The float value stored in Flash.
 */
float Flash_ReadFloat(void)
{
    FlashData_t flashData;

    memcpy(&flashData,
           (void*)FLASH_SAVE_ADDR,
           sizeof(flashData));

    return flashData.value;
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
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_I2C3_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_RTC_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start_IT(&htim1);
  HAL_TIM_Base_Start_IT(&htim2);
  HAL_UART_Transmit(&huart2, (uint8_t*)"STM32 Init\n", strlen("STM32 Init\n"), 100);
  LCD_Init();
  INA219_Init();
  
  // Flash_WriteFloat(49.8);
  soc = Flash_ReadFloat();
  sprintf(temp, (uint8_t*)"SOC: %.5f\r\n", soc);
  HAL_UART_Transmit(&huart2, (uint8_t*)temp, strlen(temp), 100);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if(cv2_flag) {
        cv2_flag = 0;
        read_adc_all_channels(adc_value);
        scale_adc_value(adc_value, voltage_mv);
        check_bat();
        load_itr(voltage_mv[3]);
        INA219_ReadAll(&bus_voltage, &shunt_voltage, &current, &power);
        foreign_task(voltage_mv, adc_value, bus_voltage, current, power);
    }
    if (cv1_flag) {
        cv1_flag = 0;
        HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
        
        if (last_charge_state == 1) {
          // used_capacity += (current / 3600.0f);   // Ah
          soc += (fabsf(current) / (3600.0f * BATTERY_CAPACITY_AH)) * 100.0f;
          if soc > 100.0f {
            soc = 100.0f;
          }
          Flash_WriteFloat(soc);
        }
        else if (last_charge_state == 0) {
          // used_capacity -= (current / 3600.0f);   // Ah
          soc -= (fabsf(current) / (3600.0f * BATTERY_CAPACITY_AH)) * 100.0f;
          if soc < 0.0f {
            soc = 0.0f;
          }
          Flash_WriteFloat(soc);
        }
    }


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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10707DBC;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.Timing = 0x10707DBC;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 63999;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 63999;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 499;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Charge_ITR_GPIO_Port, Charge_ITR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD3_Pin|load_ctl_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : Charge_ITR_Pin */
  GPIO_InitStruct.Pin = Charge_ITR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Charge_ITR_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD3_Pin */
  GPIO_InitStruct.Pin = LD3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : load_ctl_Pin */
  GPIO_InitStruct.Pin = load_ctl_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(load_ctl_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : bt_Pin */
  GPIO_InitStruct.Pin = bt_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(bt_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    char msg_0[32], msg_1[32];
    if(htim->Instance == TIM1)
    {
      if(lcd_flag && !err_flag) {
        lcd_cnt--;
        lcd_flag = (lcd_cnt == 0) ?  0 : 1;
      }
      cv1_flag = 1;
     time_cnt ++;
     if(time_cnt >= 10){
        time_cnt = 0;
     }
    }
    if(htim->Instance == TIM2)
    {
      cv2_flag = 1;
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
