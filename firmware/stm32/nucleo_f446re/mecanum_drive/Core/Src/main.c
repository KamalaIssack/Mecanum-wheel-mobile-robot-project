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
#include <stdlib.h>
#include <string.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* One IMU sample in raw counts, as the chip sends it. Kept as one struct so
 * all seven fields always come from the same burst read. */
typedef struct
{
  int16_t ax, ay, az;   /* 8192 counts/g at +-4 g */
  int16_t temp;         /* unused, but sits between accel and gyro in the burst */
  int16_t gx, gy, gz;   /* 65.5 counts/(deg/s) at +-500 deg/s */
} imu_raw_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 11 PPR x 4 (quadrature) x 21.3 gear ratio */
#define COUNTS_PER_REV   937.2f
/* Must match the TIM6 interrupt rate (50 Hz) */
#define TICK_SECONDS     0.02f
#define TWO_PI           6.283185f



/* Development duty ceiling out of the 999 ARR full scale: a wrong sign or a
 * runaway command crawls instead of bolting. Raised deliberately once closed
 * loop is trusted. */
#define DUTY_CEILING 300

/* Open-loop feedforward gain: ~41.9 rad/s (400 RPM no-load) maps to the 999
 * full-duty count, so 999 / 41.89 = 23.85. A first guess the PID corrects. */
#define DUTY_PER_RAD_S 23.85f

/* Largest accepted wheel command: the motor's no-load top speed. Anything
 * beyond is a malformed command and is rejected, not clamped. */
#define MAX_CMD_RAD_S 42.0f


/* Largest gain the K command accepts. Covers the tuning sweep with room to
 * probe the instability edge (around 55 to 80 for FL), and rejects a dropped
 * decimal point (300 meant as 30.0). Rejected, not clamped, like
 * MAX_CMD_RAD_S: a clamped typo would still run a gain never intended. */
#define KP_MAX 80.0f

/* Largest integral gain the I command accepts, duty counts per (rad/s x s).
 * Twice the top of the tuning sweep (Ki 200), and rejects a dropped decimal
 * point (1000 meant as 100.0). Rejected, not clamped, like KP_MAX. */
#define KI_MAX 400.0f

/* Anti-windup clamp on each wheel's integral term, in duty counts. Covers
 * every legitimate need with margin (worst case about 42: FR at low speed,
 * cold, low battery; FR needs about -30 at 12 rad/s, hence symmetric), while
 * a wheel that cannot reach its target can add at most 60 counts of wound-up
 * duty instead of hundreds. */
#define I_LIMIT 60.0f

/* Per-wheel forward-drive sign, order {FL, FR, RL, RR}.
 * Left wheels mount mirror-imaged to the right, so their encoders count the
 * opposite way and read negative when rolled forward. Corrected here in
 * firmware, never by swapping Hall wires, to keep the wiring uniform.
 * Bench-measured on a forward roll: FL -, FR +, RL -, RR +. */
#define DIR_FL (-1)
#define DIR_FR (+1)
#define DIR_RL (-1)
#define DIR_RR (+1)
/* ---- MPU-9250 on I2C2 (RM-MPU-9250A-00) ---- */

/* HAL takes the 8-bit address: 7-bit 0x68 (AD0 low on the GY-9250) << 1.
 * Passing plain 0x68 would address 0x34. */
#define MPU9250_I2C_ADDR        (0x68 << 1)

#define MPU9250_CONFIG          0x1A
#define MPU9250_GYRO_CONFIG     0x1B
#define MPU9250_ACCEL_CONFIG    0x1C
/* Accel low-pass has its own register on the 9250; CONFIG filters gyro only. */
#define MPU9250_ACCEL_CONFIG2   0x1D
#define MPU9250_ACCEL_XOUT_H    0x3B
#define MPU9250_PWR_MGMT_1      0x6B
#define MPU9250_PWR_MGMT_2      0x6C
#define MPU9250_WHO_AM_I        0x75

#define MPU6500_ID              0x70   /* this board's chip; no magnetometer, not needed */
#define MPU9250_ID              0x71
#define MPU9255_ID              0x73
#define PWR1_H_RESET            0x80
#define PWR1_CLK_AUTO           0x01   /* awake, clocked from the gyro PLL */
#define PWR2_ALL_AXES_ON        0x00
/* Both filters sit below the 25 Hz Nyquist limit of the 50 Hz reads, so motor
 * shaft vibration (~43 Hz at the duty ceiling) is cut before it can alias. */
#define CONFIG_DLPF_20HZ        0x04   /* gyro 20 Hz, 9.9 ms delay */
#define ACCEL_DLPF_21HZ         0x04   /* accel 21.2 Hz, 8.87 ms delay */
/* +-500 deg/s: ~2.9x headroom over the ~174 deg/s top yaw rate at the duty
 * ceiling. FCHOICE_B bits stay 00 so the gyro filter is used. */
#define GYRO_FS_500DPS          0x08
#define ACCEL_FS_4G             0x08   /* headroom for wheel impacts */

#define IMU_BURST_LEN           14     /* accel x3, temp, gyro x3, 2 bytes each */
/* Applied by HAL per waiting stage, so a failing call can take a few times
 * this. Measure the real worst case on the bench. */
#define IMU_I2C_TIMEOUT_MS      2u
#define IMU_RESET_WAIT_MS       100u
#define IMU_STARTUP_WAIT_MS     50u    /* gyro start-up before the first read */

/* ---- Independent watchdog (IWDG): resets a hung board ---- */
#define IWDG_START              0xCCCCu
#define IWDG_UNLOCK             0x5555u
#define IWDG_REFRESH            0xAAAAu
#define IWDG_DIV_32             3u     /* 32 kHz LSI / 32 = 1 count per ms */
/* 250 counts = 250 ms nominal. The LSI may run anywhere from 17 to 47 kHz, so
 * really 170 to 470 ms, against a refresh every 20 ms in normal running. */
#define IWDG_RELOAD             249u


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim8;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */


/* Live encoder counts - global so the debugger's Live Expressions
 * panel can watch them. Raw CNT register values, updated each loop. */
volatile uint32_t enc_fl = 0;   /* M1 front left  - TIM1 */
volatile uint32_t enc_fr = 0;   /* M2 front right - TIM8 */
volatile uint32_t enc_rl = 0;   /* M3 rear left   - TIM5 */
volatile uint32_t enc_rr = 0;   /* M4 rear right  - TIM2 */



/* Previous-tick counts, used to compute per-tick deltas */
volatile uint32_t enc_fl_prev = 0;
volatile uint32_t enc_fr_prev = 0;
volatile uint32_t enc_rl_prev = 0;
volatile uint32_t enc_rr_prev = 0;

/* Wheel velocities in rad/s, updated each TIM6 tick */
volatile float vel_fl = 0.0f;
volatile float vel_fr = 0.0f;
volatile float vel_rl = 0.0f;
volatile float vel_rr = 0.0f;



/* Raised by the TIM6 ISR when a fresh velocity sample exists, cleared by the
 * main loop once it has sent one line. volatile: crosses the ISR/main-loop
 * boundary. Single byte, so the load/store is atomic on Cortex-M4. */
volatile uint8_t tx_ready = 0;



/* ---- Command receive (USART2 RX) ---- */

/* One-byte landing slot HAL fills on each interrupt receive. */
uint8_t rx_byte = 0;

/* Ring buffer: ISR writes bytes at head, main loop reads at tail. Decouples the
 * fast interrupt from the slow line parsing. Power-of-two size so the wrap is a
 * bitmask, not a divide. Single-writer-per-index (ISR owns head, main owns
 * tail) makes it lock-free on Cortex-M4. */
#define RX_RING_SIZE 128
volatile uint8_t  rx_ring[RX_RING_SIZE];
volatile uint16_t rx_head = 0;
volatile uint16_t rx_tail = 0;

/* Commanded wheel velocities in rad/s, order FL FR RL RR. Written only by a
 * validated C,... line (atomically, see parse_command) and cleared on disarm.
 * Read by TIM6, which maps them to PWM via apply_velocity_control(). */

volatile float target_fl = 0.0f;
volatile float target_fr = 0.0f;
volatile float target_rl = 0.0f;
volatile float target_rr = 0.0f;

/* Proportional gain, duty counts per rad/s of error. Boots at 0 so a fresh
 * board reproduces the verified open loop until a K command is acknowledged.
 * No PRIMASK needed, unlike the targets: one aligned 32-bit store is atomic
 * on the M4. Survives disarm; only reset or a new K command changes it. */
volatile float kp = 0.0f;

/* Integral gain. Boots at 0, and at ki = 0 the integrals stay at 0, so a
 * fresh board runs exactly the P law of 3c0b9ff. Same rules as kp: changed
 * only while disarmed, survives disarm, atomic 32-bit store. */
volatile float ki = 0.0f;

/* Per-wheel integral term in duty counts: the controller's only memory.
 * Written by TIM6 (wheel_duty) and cleared by motors_disarm(); read by the
 * main loop for the D,... line. */
volatile float integ_fl = 0.0f;
volatile float integ_fr = 0.0f;
volatile float integ_rl = 0.0f;
volatile float integ_rr = 0.0f;

/* Watchdog: ms timestamp of the last valid velocity command. Compared against
 * HAL_GetTick() to detect a dead control link. */
volatile uint32_t last_cmd_ms = 0;

/* If armed and no valid C,... arrives within this many ms, the watchdog
 * disarms. 300 ms: a dead link stops the wheels in about a third of a
 * second. The host must command faster than this (console heartbeat 100 ms). */
#define CMD_TIMEOUT_MS 300u

/* State-change event to emit from the main loop (never transmit from an ISR).
 * 0 = nothing pending. */
volatile uint8_t status_event = 0;
#define STATUS_ARMED     1
#define STATUS_DISARMED  2
#define STATUS_TIMEOUT   3



/* Master motion permission. Starts disarmed so the board boots inert; only an
 * explicit motors_arm() permits motion. volatile: the Step 5 watchdog clears it
 * from interrupt context while the main loop reads it. */
volatile uint8_t motors_armed = 0;
/* IMU state. Main-loop only (never touched by an ISR), so not volatile. */
imu_raw_t imu_raw = {0};         /* last good sample; kept when a read fails */
uint8_t  imu_ok = 0;             /* reads only run after a full init */
uint8_t  imu_who_am_i = 0;       /* 0 after boot = the chip never answered */
uint8_t  imu_init_fail_step = 0; /* 0 = OK, else the failed step 1..8 */
uint8_t  imu_sample_valid = 0;   /* this tick's read succeeded (8C sends M only then) */
uint32_t imu_read_errors = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM8_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */
void motor_set(TIM_HandleTypeDef *htim, uint32_t rpwm_ch, uint32_t lpwm_ch,
               GPIO_TypeDef *en_port, uint16_t ren_pin, uint16_t len_pin,
               int16_t speed);
void mecanum_drive(int16_t vx, int16_t vy, int16_t omega);


void encoders_read_raw(void);

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

void motors_disarm(void);
void motors_arm(void);
void hang_watchdog_start(void);







void process_rx(void);
static void parse_enable(const char *s);
static void parse_command(const char *s);
static int16_t wheel_duty(float target, float measured, volatile float *integ);
void apply_velocity_control(void);
static void parse_gain(const char *s);
uint8_t mpu9250_init(void);
void    mpu9250_read(void);
static HAL_StatusTypeDef mpu9250_write_reg(uint8_t reg, uint8_t value);
static int16_t be16_to_int16(const uint8_t *bytes);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  /* Start PWM on all 8 channels */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);


  /* Turn on hardware quadrature counting for all four encoders.
   * Without these calls the CNT registers stay frozen at 0 no
   * matter how the shafts turn. TIM_CHANNEL_ALL enables both the
   * A and B input channels together. */
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);



  /* Before TIM6 starts, so the ~150 ms of waits cannot stall the tick. No
   * Error_Handler() on failure: a missing IMU must not stop motor control. */
  mpu9250_init();
  /* _IT enables the interrupt; plain Start would never fire the callback */
  HAL_TIM_Base_Start_IT(&htim6);

  /* Arm the first interrupt receive. Each byte re-arms the next inside
   * HAL_UART_RxCpltCallback, so this one call starts a self-sustaining chain. */
  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);

  /* Last, so the ~150 ms of IMU waits above cannot trip it. */
  hang_watchdog_start();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* One telemetry line per fresh TIM6 sample. The flag paces this at
     * 50 Hz, so no HAL_Delay is needed. */
    if (tx_ready)
    {
      /* Refreshed only here: TIM6 sets tx_ready and the main loop consumes it,
       * so this line proves both are alive. A stall in either resets the
       * board, which boots disarmed. */
      IWDG->KR = IWDG_REFRESH;

      tx_ready = 0;   /* clear before the send: a sample arriving during
                       * transmit stays pending rather than being dropped */

      /* Before the sends: V, D and M take up to ~10 ms, so reading first keeps
       * the IMU sample within ~0.5 ms of this tick's encoder sample. */
      mpu9250_read();

      /* Snapshot the volatile velocities so all four fields in a line come
       * from one instant, even if the ISR updates them mid-format. */
      float fl = vel_fl;
      float fr = vel_fr;
      float rl = vel_rl;
      float rr = vel_rr;
      float i_fl = integ_fl;
      float i_fr = integ_fr;
      float i_rl = integ_rl;
      float i_rr = integ_rr;

      char buf[64];
      int n = snprintf(buf, sizeof(buf),
                       "V,%+7.2f,%+7.2f,%+7.2f,%+7.2f\n",
                       fl, fr, rl, rr);
      if (n > 0)
      {
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, HAL_MAX_DELAY);
      }

      /* Integrals on their own line so V keeps exactly 5 fields and existing
       * host tools are unaffected. V, D and M together use up to about half of
       * the link (9.7 of every 20 ms). */
      n = snprintf(buf, sizeof(buf),
                   "D,%+7.2f,%+7.2f,%+7.2f,%+7.2f\n",
                   i_fl, i_fr, i_rl, i_rr);
      if (n > 0)
      {
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, HAL_MAX_DELAY);
      }

      /* Raw IMU counts: scaling and bias removal live in nucleo_bridge.
       * Skipped when this tick's read failed, because imu_raw then still
       * holds the previous sample and would pass for a fresh one. */
      if (imu_sample_valid)
      {
        n = snprintf(buf, sizeof(buf), "M,%d,%d,%d,%d,%d,%d\n",
                     imu_raw.gx, imu_raw.gy, imu_raw.gz,
                     imu_raw.ax, imu_raw.ay, imu_raw.az);
        if (n > 0)
        {
          HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, HAL_MAX_DELAY);
        }
      }
    }


    /* Assemble and parse any received command bytes. */
    process_rx();

    /* Report any state change once, from the main loop (not the ISR). */
    if (status_event)
    {
      uint8_t e = status_event;
      status_event = 0;
      const char *msg = (e == STATUS_ARMED)    ? "S,ARMED\n"    :
                        (e == STATUS_DISARMED) ? "S,DISARMED\n" :
                                                 "S,TIMEOUT\n";
      HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
    }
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 15;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 15;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 15;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 15;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 89;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 89;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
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
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 15;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 15;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8999;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 199;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 15;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 15;
  if (HAL_TIM_Encoder_Init(&htim8, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, M1_REN_Pin|M1_LEN_Pin|M2_REN_Pin|M2_LEN_Pin
                          |M3_REN_Pin|M3_LEN_Pin|M4_REN_Pin|M4_LEN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : M1_REN_Pin M1_LEN_Pin M2_REN_Pin M2_LEN_Pin
                           M3_REN_Pin M3_LEN_Pin M4_REN_Pin M4_LEN_Pin */
  GPIO_InitStruct.Pin = M1_REN_Pin|M1_LEN_Pin|M2_REN_Pin|M2_LEN_Pin
                          |M3_REN_Pin|M3_LEN_Pin|M4_REN_Pin|M4_LEN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* Cut all motor output and forbid motion. Zero the duty BEFORE dropping the
 * enables: the timers keep running, so a channel left with a stale compare value
 * would resume that speed the instant something re-armed. */
void motors_disarm(void)
{

	motors_armed = 0;

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);


    HAL_GPIO_WritePin(GPIOC, M1_REN_Pin|M1_LEN_Pin|M2_REN_Pin|M2_LEN_Pin
                            |M3_REN_Pin|M3_LEN_Pin|M4_REN_Pin|M4_LEN_Pin,
                            GPIO_PIN_RESET);

    /* Forget commanded intent so a later arm can never inherit stale motion. */
    target_fl = 0.0f;
    target_fr = 0.0f;
    target_rl = 0.0f;
    target_rr = 0.0f;
    /* Safe against a concurrent TIM6 tick: motors_armed is already 0, so the
     * ISR clears these too. This clear is what makes every arm start clean,
     * since motors_arm() may set armed again before TIM6 next runs. */
    integ_fl = 0.0f;
    integ_fr = 0.0f;
    integ_rl = 0.0f;
    integ_rr = 0.0f;


    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);   /* LED off */
}

/* Permit motion. Disarms first so arming can never inherit a stale duty. */
void motors_arm(void)
{
    motors_disarm();


    HAL_GPIO_WritePin(GPIOC, M1_REN_Pin|M1_LEN_Pin|M2_REN_Pin|M2_LEN_Pin
                            |M3_REN_Pin|M3_LEN_Pin|M4_REN_Pin|M4_LEN_Pin,
                            GPIO_PIN_SET);

    last_cmd_ms = HAL_GetTick();   /* fresh timer so we do not instant-trip */
    motors_armed = 1;
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);   /* LED on */
}

void motor_set(TIM_HandleTypeDef *htim, uint32_t rpwm_ch, uint32_t lpwm_ch,
               GPIO_TypeDef *en_port, uint16_t ren_pin, uint16_t len_pin,
               int16_t speed)
{
    /* Gate here, not at the call site, so every caller inherits it. */
    if (!motors_armed)
    {
        __HAL_TIM_SET_COMPARE(htim, rpwm_ch, 0);
        __HAL_TIM_SET_COMPARE(htim, lpwm_ch, 0);
        return;
    }
    uint16_t duty = (uint16_t)(speed < 0 ? -speed : speed);
    if (duty > DUTY_CEILING) duty = DUTY_CEILING;

    if (speed > 0)
    {
        __HAL_TIM_SET_COMPARE(htim, rpwm_ch, duty);
        __HAL_TIM_SET_COMPARE(htim, lpwm_ch, 0);
    }
    else if (speed < 0)
    {
        __HAL_TIM_SET_COMPARE(htim, rpwm_ch, 0);
        __HAL_TIM_SET_COMPARE(htim, lpwm_ch, duty);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(htim, rpwm_ch, 0);
        __HAL_TIM_SET_COMPARE(htim, lpwm_ch, 0);
    }
}

void mecanum_drive(int16_t vx, int16_t vy, int16_t omega)
{
    int16_t fl = vx - vy - omega;
    int16_t fr = vx + vy + omega;
    int16_t rl = vx + vy - omega;
    int16_t rr = vx - vy + omega;

    motor_set(&htim3, TIM_CHANNEL_1, TIM_CHANNEL_2, GPIOC, M1_REN_Pin, M1_LEN_Pin, fl);
    motor_set(&htim3, TIM_CHANNEL_3, TIM_CHANNEL_4, GPIOC, M2_REN_Pin, M2_LEN_Pin, fr);
    motor_set(&htim4, TIM_CHANNEL_1, TIM_CHANNEL_2, GPIOC, M3_REN_Pin, M3_LEN_Pin, rl);
    motor_set(&htim4, TIM_CHANNEL_3, TIM_CHANNEL_4, GPIOC, M4_REN_Pin, M4_LEN_Pin, rr);
}


/* Feedforward plus P plus I for one wheel. Target, measured speed and duty
 * must share the forward-positive sign convention (DIR_* on the encoder
 * side); a flip on any wheel turns the feedback positive.
 *
 * Clamps in float BEFORE the int16_t cast: an out-of-range float-to-int
 * conversion is undefined, and on this target it keeps the low 16 bits, so
 * 40000.0 becomes -25536, a full reverse that motor_set()'s own clamp cannot
 * undo. A corrupted encoder delta alone can reach that range. */
static int16_t wheel_duty(float target, float measured, volatile float *integ)
{
    float e = target - measured;

    /* The controller runs every tick, armed or not: P is stateless, but the
     * integral would wind up against a wheel that cannot move. A zero target
     * means stop; without this reset the integral holds its last value on a
     * stopped wheel (standing current, sitting just under breakaway), while
     * P still does the braking. Zero is exact here: never computed, only
     * parsed or cleared. A reversal is deliberately not a reset: its large
     * error flips the integral's sign within two ticks. */
    if (!motors_armed || target == 0.0f)
    {
        *integ = 0.0f;
    }
    else
    {
        /* Stored in duty counts (Ki x e x dt), and the stored value itself is
         * clamped: limiting only its contribution would let a hidden value
         * keep growing and still lurch the wheel while it unwound. */
        float i = *integ + ki * e * TICK_SECONDS;
        if (i >  I_LIMIT) i =  I_LIMIT;
        if (i < -I_LIMIT) i = -I_LIMIT;
        *integ = i;
    }

    float d = DUTY_PER_RAD_S * target + kp * e + *integ;

    if (d >  (float)DUTY_CEILING) d =  (float)DUTY_CEILING;
    if (d < -(float)DUTY_CEILING) d = -(float)DUTY_CEILING;

    return (int16_t)d;
}

/* At kp = ki = 0 this yields exactly the open-loop duty; at ki = 0 exactly
 * the P law of 3c0b9ff, which is what makes those bench runs baselines. With
 * kp > 0 a zero target actively holds the wheel (brief reverse pulse when
 * stopping); only disarm freewheels. motor_set() owns the arm gate. Channel
 * mapping matches mecanum_drive(): M1=FL, M2=FR on TIM3; M3=RL, M4=RR on
 * TIM4. Each wheel keeps its own integral: they need different values. */
void apply_velocity_control(void)
{
    int16_t d_fl = wheel_duty(target_fl, vel_fl, &integ_fl);
    int16_t d_fr = wheel_duty(target_fr, vel_fr, &integ_fr);
    int16_t d_rl = wheel_duty(target_rl, vel_rl, &integ_rl);
    int16_t d_rr = wheel_duty(target_rr, vel_rr, &integ_rr);

    motor_set(&htim3, TIM_CHANNEL_1, TIM_CHANNEL_2, GPIOC, M1_REN_Pin, M1_LEN_Pin, d_fl);
    motor_set(&htim3, TIM_CHANNEL_3, TIM_CHANNEL_4, GPIOC, M2_REN_Pin, M2_LEN_Pin, d_fr);
    motor_set(&htim4, TIM_CHANNEL_1, TIM_CHANNEL_2, GPIOC, M3_REN_Pin, M3_LEN_Pin, d_rl);
    motor_set(&htim4, TIM_CHANNEL_3, TIM_CHANNEL_4, GPIOC, M4_REN_Pin, M4_LEN_Pin, d_rr);
}

/* Reads the live count out of each encoder timer's CNT register.
 * __HAL_TIM_GET_COUNTER just peeks the current value - it does not
 * reset anything. Updates the four global enc_* variables so the
 * debugger's Live Expressions panel can watch them change. */
void encoders_read_raw(void)
{
    enc_fl = __HAL_TIM_GET_COUNTER(&htim1);
    enc_fr = __HAL_TIM_GET_COUNTER(&htim8);
    enc_rl = __HAL_TIM_GET_COUNTER(&htim5);
    enc_rr = __HAL_TIM_GET_COUNTER(&htim2);
}


/* Fires every 20ms via TIM6. Guarded on TIM6 because this HAL callback
 * is shared by all period-elapsed timers. Signed-width casts must match
 * each timer's register width so counter wraparound resolves correctly:
 * int16_t for TIM1/TIM8 (16-bit), int32_t for TIM5/TIM2 (32-bit). */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        encoders_read_raw();


        /* Cast to the timer's signed width before applying DIR_* so a counter
         * wrap unwraps correctly (int16 TIM1/TIM8, int32 TIM5/TIM2). */
        int16_t d_fl = DIR_FL * (int16_t)(enc_fl - enc_fl_prev);
        int16_t d_fr = DIR_FR * (int16_t)(enc_fr - enc_fr_prev);
        int32_t d_rl = DIR_RL * (int32_t)(enc_rl - enc_rl_prev);
        int32_t d_rr = DIR_RR * (int32_t)(enc_rr - enc_rr_prev);

        vel_fl = (float)d_fl * TWO_PI / COUNTS_PER_REV / TICK_SECONDS;
        vel_fr = (float)d_fr * TWO_PI / COUNTS_PER_REV / TICK_SECONDS;
        vel_rl = (float)d_rl * TWO_PI / COUNTS_PER_REV / TICK_SECONDS;
        vel_rr = (float)d_rr * TWO_PI / COUNTS_PER_REV / TICK_SECONDS;


        enc_fl_prev = enc_fl;
        enc_fr_prev = enc_fr;
        enc_rl_prev = enc_rl;
        enc_rr_prev = enc_rr;


        tx_ready = 1;

        /* Command watchdog. Only meaningful while armed. Unsigned subtraction
         * is wrap-safe. On timeout, disarm (which latches) and flag the event
         * for the main loop to report. */
        if (motors_armed && (HAL_GetTick() - last_cmd_ms > CMD_TIMEOUT_MS))
        {
            motors_disarm();
            status_event = STATUS_TIMEOUT;
        }

        /* Runs after the watchdog on purpose: if it disarmed this tick,
         * motor_set() already sees motors_armed == 0 and writes zero. */
        apply_velocity_control();

    }
}


/* One byte arrived on USART2. Kept tiny: stash and re-arm. No parsing here;
 * float parsing in an ISR would stall and risk dropping the next byte (this
 * UART has no RX FIFO). */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        uint16_t next = (rx_head + 1u) & (RX_RING_SIZE - 1u);
        if (next != rx_tail)          /* store only if not full */
        {
            rx_ring[rx_head] = rx_byte;
            rx_head = next;
        }
        /* If full, drop the byte; newline framing resyncs on the next line. */

        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);   /* re-arm */
    }
}

/* A latched UART error (e.g. overrun) can stop interrupt reception dead.
 * Re-arming clears it and keeps RX alive for the rest of the session. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    }
}

/* Parse "C,<fl>,<fr>,<rl>,<rr>" into the four targets, then echo "A,..." so the
 * host sees exactly what we understood. Any deviation (wrong tag, missing
 * number or comma) drops the line silently; the next newline resyncs. strtof
 * (not sscanf) avoids pulling in scanf-float support. */
static void parse_command(const char *s)
{
    if (s[0] != 'C' || s[1] != ',')
        return;

    const char *p = s + 2;
    char *end;
    float v[4];

    for (int i = 0; i < 4; i++)
    {
        v[i] = strtof(p, &end);
        if (end == p)                 /* no digits consumed => malformed */
            return;
        p = end;
        if (i < 3)
        {
            if (*p != ',')
                return;
            p++;
        }
    }



    /* Reject the whole command if any value is non-finite or beyond what the
     * motor can physically do. A rejected command does not feed the watchdog,
     * so a sender streaming garbage cannot keep the robot armed. */
    for (int i = 0; i < 4; i++)
    {
        if (!isfinite(v[i]) || fabsf(v[i]) > MAX_CMD_RAD_S)
            return;
    }

    /* TIM6 reads these targets, so publish all four plus the watchdog stamp
     * with interrupts masked: the ISR sees all-old or all-new, never a mix.
     * Restore PRIMASK rather than force-enable, so this is safe to nest. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    target_fl = v[0];
    target_fr = v[1];
    target_rl = v[2];
    target_rr = v[3];
    last_cmd_ms = HAL_GetTick();
    __set_PRIMASK(primask);


    char buf[64];
    int n = snprintf(buf, sizeof(buf), "A,%+7.2f,%+7.2f,%+7.2f,%+7.2f\n",
                     v[0], v[1], v[2], v[3]);
    if (n > 0)
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, HAL_MAX_DELAY);
}


/* "E,1" arms (clears the latch), "E,0" disarms. Only this path can arm; a
 * velocity command never can, which is what makes the stop latch hold. */
static void parse_enable(const char *s)
{
    if (s[1] != ',') return;
    if (s[2] == '1')      { motors_arm();    status_event = STATUS_ARMED;    }
    else if (s[2] == '0') { motors_disarm(); status_event = STATUS_DISARMED; }
}



/* "K,<kp>" or "I,<ki>" sets that gain and replies "A,K,<kp>" or "A,I,<ki>".
 * One parser because every rule is shared; only the limit, the variable and
 * the ack letter come from the tag. Accepted only while disarmed, so a gain
 * change never steps the duty under a spinning wheel or mixes two gains in
 * one log. No race between the check and the store: only the main loop can
 * arm; the ISR can only disarm. Trailing characters are rejected because
 * strtof would read "K,3O" as 3. Rejections are silent; the host detects the
 * missing ack. */
static void parse_gain(const char *s)
{
    if (s[1] != ',')
        return;
    if (motors_armed)
        return;

    const char tag = s[0];                       /* 'K' or 'I', see process_rx */
    const float limit = (tag == 'K') ? KP_MAX : KI_MAX;

    const char *p = s + 2;
    char *end;
    float v = strtof(p, &end);

    if (end == p || *end != '\0')
        return;
    if (!isfinite(v) || v < 0.0f || v > limit)
        return;

    if (tag == 'K')
        kp = v;
    else
        ki = v;

    char buf[24];
    int n = snprintf(buf, sizeof(buf), "A,%c,%.2f\n", tag, v);
    if (n > 0)
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, HAL_MAX_DELAY);
}

/* Drain the ring, assembling bytes into a line until '\n', then parse it. Runs
 * in the main loop where slow work is safe. line[]/idx are static: one command
 * can arrive spread across several loop iterations. */
void process_rx(void)
{
    static char     line[64];
    static uint16_t idx = 0;

    while (rx_tail != rx_head)
    {
        char c = (char)rx_ring[rx_tail];
        rx_tail = (rx_tail + 1u) & (RX_RING_SIZE - 1u);



        if (c == '\n')
        {
            line[idx] = '\0';
            if (line[0] == 'E')
                parse_enable(line);
            else if (line[0] == 'K' || line[0] == 'I')
                parse_gain(line);
            else
                parse_command(line);
            idx = 0;
        }


        else if (c == '\r')
        {
            /* ignore CR (tolerate CRLF) */
        }
        else if (idx < sizeof(line) - 1)
        {
            line[idx++] = c;
        }
        else
        {
            idx = 0;   /* overlong line: discard, resync on next newline */
        }
    }
}


/* ---- MPU-9250 driver: blocking I2C, main loop only ----
 * Never call from an ISR: SysTick shares TIM6's priority, so inside the TIM6
 * callback HAL_GetTick() stops and the I2C timeout could never expire. */

static HAL_StatusTypeDef mpu9250_write_reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c2, MPU9250_I2C_ADDR, reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1,
                             IMU_I2C_TIMEOUT_MS);
}

/* The chip sends each value high byte first. */
static int16_t be16_to_int16(const uint8_t *bytes)
{
    return (int16_t)(uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

/* Returns 1 on success. On failure records the step in imu_init_fail_step and
 * leaves imu_ok = 0, so the main loop skips the IMU instead of paying a
 * failing transfer every tick. */
uint8_t mpu9250_init(void)
{
    imu_ok = 0;
    imu_init_fail_step = 0;

    /* Step 1: identify the chip before writing anything to it. */
    if (HAL_I2C_Mem_Read(&hi2c2, MPU9250_I2C_ADDR, MPU9250_WHO_AM_I,
                         I2C_MEMADD_SIZE_8BIT, &imu_who_am_i, 1,
                         IMU_I2C_TIMEOUT_MS) != HAL_OK
        || (imu_who_am_i != MPU6500_ID     /* all three share the accel/gyro */
            && imu_who_am_i != MPU9250_ID  /* register map this driver uses  */
            && imu_who_am_i != MPU9255_ID))
    {
        imu_init_fail_step = 1;
        return 0;
    }

    /* Step 2: known state even if only the Nucleo was reset. */
    if (mpu9250_write_reg(MPU9250_PWR_MGMT_1, PWR1_H_RESET) != HAL_OK)
    {
        imu_init_fail_step = 2;
        return 0;
    }
    HAL_Delay(IMU_RESET_WAIT_MS);

    if (mpu9250_write_reg(MPU9250_PWR_MGMT_1, PWR1_CLK_AUTO) != HAL_OK)
    {
        imu_init_fail_step = 3;
        return 0;
    }
    if (mpu9250_write_reg(MPU9250_PWR_MGMT_2, PWR2_ALL_AXES_ON) != HAL_OK)
    {
        imu_init_fail_step = 4;
        return 0;
    }
    if (mpu9250_write_reg(MPU9250_CONFIG, CONFIG_DLPF_20HZ) != HAL_OK)
    {
        imu_init_fail_step = 5;
        return 0;
    }
    if (mpu9250_write_reg(MPU9250_GYRO_CONFIG, GYRO_FS_500DPS) != HAL_OK)
    {
        imu_init_fail_step = 6;
        return 0;
    }
    if (mpu9250_write_reg(MPU9250_ACCEL_CONFIG, ACCEL_FS_4G) != HAL_OK)
    {
        imu_init_fail_step = 7;
        return 0;
    }
    if (mpu9250_write_reg(MPU9250_ACCEL_CONFIG2, ACCEL_DLPF_21HZ) != HAL_OK)
    {
        imu_init_fail_step = 8;
        return 0;
    }

    HAL_Delay(IMU_STARTUP_WAIT_MS);
    imu_ok = 1;
    return 1;
}

/* One 14-byte burst from 0x3B: the chip refreshes its output registers only
 * while the bus is idle, so one burst is one instant. */
void mpu9250_read(void)
{
    uint8_t buf[IMU_BURST_LEN];

    if (!imu_ok)
    {
        imu_sample_valid = 0;
        return;
    }

    if (HAL_I2C_Mem_Read(&hi2c2, MPU9250_I2C_ADDR, MPU9250_ACCEL_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT, buf, IMU_BURST_LEN,
                         IMU_I2C_TIMEOUT_MS) != HAL_OK)
    {
        imu_read_errors++;
        imu_sample_valid = 0;
        return;
    }

    imu_raw.ax   = be16_to_int16(&buf[0]);
    imu_raw.ay   = be16_to_int16(&buf[2]);
    imu_raw.az   = be16_to_int16(&buf[4]);
    imu_raw.temp = be16_to_int16(&buf[6]);
    imu_raw.gx   = be16_to_int16(&buf[8]);
    imu_raw.gy   = be16_to_int16(&buf[10]);
    imu_raw.gz   = be16_to_int16(&buf[12]);
    imu_sample_valid = 1;
}

/* Last-resort motor cut for a crashed program. Direct register writes only:
 * after a fault the HAL handles in RAM cannot be trusted, and no interrupt
 * runs any more, so the command watchdog in TIM6 is dead too. The enables act
 * at once; a new duty waits up to 1 ms for the next PWM period. */
void motors_emergency_off(void)
{
    __disable_irq();

    GPIOC->BSRR = (uint32_t)(M1_REN_Pin | M1_LEN_Pin | M2_REN_Pin | M2_LEN_Pin
                           | M3_REN_Pin | M3_LEN_Pin | M4_REN_Pin | M4_LEN_Pin) << 16;

    TIM3->CCR1 = 0;
    TIM3->CCR2 = 0;
    TIM3->CCR3 = 0;
    TIM3->CCR4 = 0;
    TIM4->CCR1 = 0;
    TIM4->CCR2 = 0;
    TIM4->CCR3 = 0;
    TIM4->CCR4 = 0;

    GPIOA->BSRR = (uint32_t)LD2_Pin << 16;   /* LD2 off = not armed */
}

/* Starts the independent watchdog. It has its own clock and, once started,
 * only a reset stops it, so no software fault can switch it off. */
void hang_watchdog_start(void)
{
    /* Without this, every debugger breakpoint would reset the board. */
    __HAL_DBGMCU_FREEZE_IWDG();

    IWDG->KR  = IWDG_START;
    IWDG->KR  = IWDG_UNLOCK;
    IWDG->PR  = IWDG_DIV_32;
    IWDG->RLR = IWDG_RELOAD;
    while (IWDG->SR != 0u)   /* settings cross into the LSI clock domain */
    {
    }
    IWDG->KR  = IWDG_REFRESH;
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
#ifdef USE_FULL_ASSERT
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
