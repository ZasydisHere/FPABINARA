/* USER CODE BEGIN Header */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "math.h"
#include "stdbool.h" // Digunakan untuk tipe data boolean dalam FSM
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
// =========================================================
// SENSOR ULTRASONIC VARS (USER'S ORIGINAL)
// =========================================================
#define TRIG_PIN GPIO_PIN_13
#define TRIG_PORT GPIOC
uint32_t IC_Val1 = 0;
uint32_t IC_Val2 = 0;
uint32_t Difference = 0;
uint8_t Is_First_Captured = 0;
volatile uint8_t Distance = 0; // Jarak dalam cm (Updated by IC Callback)

// =========================================================
// PWM TARGET VARS (BARU: Disesuaikan dengan Joint Mapping)
// =========================================================
// Nilai ini akan diubah oleh FSM dan ditulis ke CCR di while(1)
volatile uint32_t PWM_J2_BASE = 1000;  // Mapping ke SP1
volatile uint32_t PWM_J3_SHLD = 1000;  // Mapping ke SP2
volatile uint32_t PWM_J4_ELBOW = 1000; // Mapping ke SP3
volatile uint32_t PWM_J5_WRIST = 1000; // Mapping ke SP4
volatile uint32_t PWM_J61_GRIP = 1000; // Mapping ke SPC

// =========================================================
// FSM & KINEMATIKA VARS (DARI C CODE)
// =========================================================

// Dimensi Robot (Meter)
#define L3 0.130f
#define L4 0.115f
#define L5 0.090f

// Batas Gerak Servo (Radian)
#define MAX_LIMIT_JOINT 3.142f
#define MAX_LIMIT_GRIP  1.571f

// Kecepatan (Dikonversi ke step per loop)
#define SPEED_SCAN_J2   0.005f
#define SPEED_FAST      0.015f
#define SPEED_GRIP      0.020f
#define SPEED_APPROACH  0.002f

// SENSOR Jarak
#define GRIP_DISTANCE_CM 5.0f // Jarak (cm) untuk menutup gripper

// Joint Positions (Sudut saat ini, dalam Radian)
float joint_pos[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}; // J1, J2, J3, J4, J5, J61

// Target Posisi (Hasil Hitungan IK)
float target_pose[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

// State Machine
typedef enum {
    INIT_POSE,
    SCAN_ROTATE_ONLY,
    CALCULATE_TARGET_XYZ,
    MOVE_TO_PICK,
    APPROACH_OBJECT,
    GRIP_CLOSE,
    LIFT_J3,
    RETRACT_BASE,
    RESET_ARM,
    LOWER_J3,
    GRIP_OPEN,
    FINISHED
} Mode;

Mode current_mode = INIT_POSE;

// Variabel Kontrol
float current_reach_m = 0.0f; // Jangkauan lengan saat ini (meter)
// current_dist_cm sekarang diwakili oleh global 'Distance'
float calc_target_angle_j2 = 0.0f;

// TARGET OBJEK (Disesuaikan untuk target yang mudah dijangkau dengan J1=0)
float target_obj_x = 0.20f;  
float target_obj_y = 0.00f;  
float target_obj_z = -0.10f; // 10cm di bawah Bahu (lantai)

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// =========================================================
// FUNGSI KONVERSI & UTILITY
// =========================================================

/**
 * Konversi nilai Radian (0 - 3.14) ke nilai kontrol STM32 (1000 - 5000)
 */
int convert_radian_to_stm32_value(float radian) {
    float angle_degree = radian * (180.0f / M_PI);
    
    if (angle_degree > 180.0f) angle_degree = 180.0f;
    if (angle_degree < 0.0f) angle_degree = 0.0f;

    // Nilai STM32 = 1000 + (Derajat / 180) * 4000
    int stm32_value = (int)(1000.0f + (angle_degree / 180.0f) * 4000.0f);
    
    if (stm32_value > 5000) return 5000;
    if (stm32_value < 1000) return 1000;
    
    return stm32_value;
}

// Menulis nilai PWM ke variabel global (Bukan langsung ke CCR)
void set_servo_position(int joint_index, float radian) {
    uint32_t stm32_output = (uint32_t)convert_radian_to_stm32_value(radian);
    
    // MAPPING OUTPUT KE VARIABEL GLOBAL PWM (CCR akan di update di while(1))
    switch(joint_index) {
        case 1: PWM_J2_BASE = stm32_output; break;
        case 2: PWM_J3_SHLD = stm32_output; break;
        case 3: PWM_J4_ELBOW = stm32_output; break;
        case 4: PWM_J5_WRIST = stm32_output; break;
        case 5: PWM_J61_GRIP = stm32_output; break;
        default: break;
    }
}

// Logika Gerak Halus
bool move_toward(float *current, float target, float step) {
    float diff = target - *current;
    if (fabsf(diff) <= step) {
        *current = target;
        set_servo_position(current - joint_pos, target);
        return true;
    }
    *current += (diff > 0.0f) ? step : -step;
    set_servo_position(current - joint_pos, *current);
    return false;
}

// Batas aman
float clampJointPositive(float x, float max_limit) {
    if (x < 0.0f) return 0.0f; 
    if (x > max_limit) return max_limit;
    return x;
}

// IK Calculation (Symmetric Bend)
bool calculateIK(float reach_dist) {
    
    float R_needed = reach_dist - L3; 
    float a = 2.0f * L5;
    float b = L4;
    float c = -(R_needed + L5);

    float discriminant = b*b - 4.0f*a*c;
    if (discriminant < 0.0f) return false;
    
    float cos_theta = (-b + sqrtf(discriminant)) / (2.0f * a);
    if (cos_theta > 1.0f) cos_theta = 1.0f;
    if (cos_theta < -1.0f) cos_theta = -1.0f;
    
    float theta = acosf(cos_theta);
    
    target_pose[2] = 0.0f;
    target_pose[3] = clampJointPositive(theta, 2.5f);
    target_pose[4] = clampJointPositive(theta, 2.5f);
    
    return true;
}

// FSM Update Logic
void robot_fsm_update(float dt) 
{
    float *j1 = &joint_pos[0];
    float *j2 = &joint_pos[1];
    float *j3 = &joint_pos[2];
    float *j4 = &joint_pos[3];
    float *j5 = &joint_pos[4];
    float *jGrip = &joint_pos[5];
    
    *j1 = 0.0f; 
    
    switch (current_mode) {
        case INIT_POSE:
            if (move_toward(j2, 0.0f, SPEED_FAST) &&
                move_toward(j3, 0.0f, SPEED_FAST) && move_toward(j4, 0.0f, SPEED_FAST) &&
                move_toward(j5, 0.0f, SPEED_FAST) && move_toward(jGrip, 0.0f, SPEED_FAST)) {
                printf("1. Ready. Starting Scan...\n");
                current_mode = SCAN_ROTATE_ONLY;
            }
            break;

        case SCAN_ROTATE_ONLY:
            if (fabsf(*j2 - calc_target_angle_j2) < 0.05f) {
                printf("[EVENT] Target Angle Matched! Stopping.\n");
                current_mode = CALCULATE_TARGET_XYZ;
                break;
            }

            if (move_toward(j2, MAX_LIMIT_JOINT, SPEED_SCAN_J2)) {
                printf("Scan Finish (180 deg). No Object Found. Resetting.\n");
                current_mode = INIT_POSE;
            }
            break;

        case CALCULATE_TARGET_XYZ:
            {
                float r_planar = sqrtf(target_obj_x*target_obj_x + target_obj_y*target_obj_y);
                current_reach_m = sqrtf(r_planar*r_planar + target_obj_z*target_obj_z);
                
                // Reset simulasi sensor
                // current_dist_cm = 20.0f; 

                if (calculateIK(current_reach_m)) {
                    printf("IK OK. Moving Arm...\n");
                    current_mode = MOVE_TO_PICK;
                } else {
                    printf("IK Failed. Resetting.\n");
                    current_mode = INIT_POSE;
                }
            }
            break;

        case MOVE_TO_PICK:
            {
                bool j2 = move_toward(j2, target_pose[1], SPEED_FAST);
                bool j3 = move_toward(j3, target_pose[2], SPEED_FAST);
                bool j4 = move_toward(j4, target_pose[3], SPEED_FAST);
                bool j5 = move_toward(j5, target_pose[4], SPEED_FAST);
                
                if (j2 && j3 && j4 && j5) {
                    printf("Positioned. Approaching Object...\n");
                    current_mode = APPROACH_OBJECT;
                }
            }
            break;

        case APPROACH_OBJECT:
            {
                // BACA ULTRASONIC DARI VARIABEL GLOBAL
                float current_distance = (float)Distance; 

                if (current_distance > 0.0f && current_distance <= GRIP_DISTANCE_CM) {
                    printf(">>> GRIPPING! (Dist: %.1f) <<<\n", current_distance);
                    current_mode = GRIP_CLOSE;
                    break;
                }

                // --- SERVOING LOGIC ---
                // Karena tidak ada input sensor jarak X Y Z, kita hanya bisa
                // menyimulasikan gerak maju/mundur dengan menggerakkan J4 dan J5
                current_reach_m += 0.002f; // Maju 2mm per loop
                
                if (calculateIK(current_reach_m)) {
                    move_toward(j4, target_pose[3], SPEED_APPROACH);
                    move_toward(j5, target_pose[4], SPEED_APPROACH);
                } else {
                    printf("Max Reach Limit. Stopping.\n");
                    current_mode = GRIP_CLOSE;
                }
            }
            break;

        case GRIP_CLOSE:
            if (move_toward(jGrip, MAX_LIMIT_GRIP, SPEED_GRIP)) current_mode = LIFT_J3;
            break;

        case LIFT_J3:
            if (move_toward(j3, 0.5f, SPEED_FAST)) current_mode = RETRACT_BASE;
            break;

        case RETRACT_BASE:
            if (move_toward(j2, 0.0f, SPEED_FAST)) current_mode = RESET_ARM;
            break;

        case RESET_ARM:
            if (move_toward(j4, 0.0f, SPEED_FAST) && move_toward(j5, 0.0f, SPEED_FAST)) current_mode = LOWER_J3;
            break;

        case LOWER_J3:
            if (move_toward(j3, 0.0f, SPEED_FAST)) current_mode = GRIP_OPEN;
            break;

        case GRIP_OPEN:
            if (move_toward(jGrip, 0.0f, SPEED_GRIP)) current_mode = FINISHED;
            break;

        case FINISHED:
            break;
    }
    
    *j3 = clampJointPositive(*j3, MAX_LIMIT_JOINT);
    *j4 = clampJointPositive(*j4, MAX_LIMIT_JOINT);
    *j5 = clampJointPositive(*j5, MAX_LIMIT_JOINT);
}

// Sensor callback (Perlu penyesuaian di main.c)
void hcsr05_Read(void); // Deklarasi fungsi di luar block (ada di main.c)

// User's original sensor implementation
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        if (Is_First_Captured == 0) {
            IC_Val1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            Is_First_Captured = 1; 
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
        } else if (Is_First_Captured == 1) {
            IC_Val2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            __HAL_TIM_SET_COUNTER(htim, 0); 
            if (IC_Val2 > IC_Val1) {
                Difference = IC_Val2 - IC_Val1;
            } else if (IC_Val1 > IC_Val2) {
                Difference = (0xffff - IC_Val1) + IC_Val2;
            }
            // UPDATE NILAI GLOBAL DISTANCE YANG DIGUNAKAN FSM
            Distance = Difference * 0.034f / 2.0f; // Konversi ke cm
            Is_First_Captured = 0; 
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
            __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_CC1);
        }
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
    // Konfigurasi target J2 awal (Dipanggil sekali)
    calc_target_angle_j2 = fabsf(atan2f(target_obj_y, target_obj_x));
    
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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
    // Start PWM Timers (Diambil dari kode Anda)
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); // Servo 1 (Unused in this J1-broken mode)
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); // Servo J2 (Base)
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); // Servo J3 (Shoulder)
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3); // Servo J4 (Elbow) - User had commented line, but using this
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4); // Servo J4/J5 (Conflict, will use only one)
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4); // Servo J5 (Wrist)
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); // Servo J61 (Grip)

    // Start Ultrasonic Sensor
    hcsr05_init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1) {
        
        // PANGGIL FSM SETIAP 20ms (50Hz)
        robot_fsm_update(0.02f); 

        // Panggil pembacaan sensor setiap loop (trigger ping)
        hcsr05_Read();
        
        // --- TULIS NILAI PWM DARI FSM KE CCR REGISTERS ---
        // (Ini adalah bagian yang menghubungkan FSM ke hardware PWM)
        htim3.Instance->CCR2 = PWM_J2_BASE; // J2
        htim2.Instance->CCR2 = PWM_J3_SHLD; // J3
        htim3.Instance->CCR4 = PWM_J4_ELBOW; // J4 (Menggunakan TIM3, CH4 berdasarkan user input)
        htim2.Instance->CCR4 = PWM_J5_WRIST; // J5 
        htim3.Instance->CCR1 = PWM_J61_GRIP; // J61 (Grip)
        
        // Beri jeda 20ms (agar FSM 50Hz)
        HAL_Delay(20);

  /* USER CODE END WHILE */

  /* USER CODE BEGIN 3 */

  /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
// ... (SystemClock_Config body remains the same) ...
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM1_Init 1 */
  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 83;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65534;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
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
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */
  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 41;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 39999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */
  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
  htim3.Init.Prescaler = 41;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 39999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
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
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */
  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2|GPIO_PIN_10, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB2 PB10 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  * where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */