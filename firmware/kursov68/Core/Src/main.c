/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Управление на автомобилно огледало (STM32G474RE)
  *
  * Свързване на пиновете (само с 2-та налични бутона + NPN транзистор):
  *  - Бутон 1 (PC13, синият бутон B1 на платката):
  *      * 1x натискане и задържане   -> НАДЯСНО
  *      * 2x натискане и задържане   -> НАЛЯВО
  *      * 3x натискане (и задържане) -> СПИРА мигача
  *  - Бутон 2 (PA8 / D7, външният бутон на бредборда, Pull-up):
  *      * 1x натискане и задържане   -> НАГОРЕ
  *      * 2x натискане и задържане   -> НАДОЛУ
  *      * 3x натискане (и задържане) -> ПУСКА мигача (мига през 500 ms)
  *  - Мигач (NPN транзистор BD139 + 10 kOhm резистор):
  *      * Изход PB4 (D5) -> 10 kOhm -> База (B) на NPN транзистора
  *      * Паралелно мига и вграденият зелен светодиод PA5 (LD2) на Nucleo
  *  - Драйвер VNH7070AS Канал 1 (Ляво/Дясно): PB5 (INA/D4), PA10 (INB/D2), PB3 (PWM/D3)
  *  - Драйвер VNH7070AS Канал 2 (Нагоре/Надолу): PA9 (INA/D8), PC7 (INB/D9), PB6 (PWM/D10)
  *  - Потенциометри за Home позиция (ADC2, делител 12V -> 330 Ohm към GND):
  *      * PC0 (A5 / ADC2_IN6)        -> Потенциометър X (огледало пин 9, Ляво/Дясно)
  *      * PC3 (CN7 pin37 / ADC2_IN9) -> Потенциометър Y (огледало пин 10, Нагоре/Надолу)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Четене на двата бутона (1 = натиснат, 0 = пуснат) */
#define BTN1_DOWN()        (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET)   /* Синият бутон (PC13) */
#define BTN2_DOWN()        (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8)  == GPIO_PIN_RESET) /* Бредборд бутон (PA8, Pull-up) */

/* Настройки за начална (Home) позиция по потенциометрите (PC0 = X, PC3 = Y).
 * При старт огледалото се мести докрай НАДЯСНО и най-ДОЛУ, като спира веднага
 * щом показанието на съответния потенциометър спре да се променя. */
#define MOVE_DELTA_X       18U    /* Минимална промяна на pot_x, за да отчетем движение */
#define MOVE_DELTA_Y       14U    /* Минимална промяна на pot_y, за да отчетем движение */
#define STALL_TIME_MS      300U   /* Ако позицията не се промени 300 ms -> стигнало е докрай */
#define HOME_TIMEOUT_MS    4000U  /* Максимално време на ос (защита) */

/* Времена за бутоните и мигача (в милисекунди) */
#define DEBOUNCE_MS        15U    /* Кратък филтър за трептене на бутоните (не изпуска бързи кликове) */
#define HOLD_WAIT_MS       220U   /* Изчакване за различаване на задържане от 2x/3x клик */
#define DOUBLE_CLICK_MS    650U   /* Удобен прозорец за 2-ро и 3-то натискане */
#define BLINK_TIME_MS      500U   /* Период на мигане на мигача (500 ms светнато / 500 ms изгасено) */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc2;

/* USER CODE BEGIN PV */

/* Текущи стойности от потенциометрите (виждат се в Live Expressions) */
uint16_t pot_x = 0;       /* Сурова стойност от ADC2 за X (PC0 / A5): 0..4095 */
uint16_t pot_y = 0;       /* Сурова стойност от ADC2 за Y (PC3 / CN7-37): 0..4095 */
uint16_t pot_x_mV = 0;    /* Напрежение за X в миливолти: 0..3300 mV */
uint16_t pot_y_mV = 0;    /* Напрежение за Y в миливолти: 0..3300 mV */
uint8_t adc_ok = 0;       /* 1 = ADC2 е инициализиран успешно */

/* Текуща посока на движение: 0=Стоп, 1=Надясно, 2=Наляво, 3=Нагоре, 4=Надолу */
uint8_t current_dir = 0;

/* Променливи за двойно натискане на Бутон 1 (PC13) и Бутон 2 (PA8) */
uint8_t btn1_clicks = 0;
uint32_t btn1_last_release = 0;

uint8_t btn2_clicks = 0;
uint32_t btn2_last_release = 0;

/* Променливи за мигача (PB4 / D5 -> NPN транзистор и паралелно LD2 / PA5) */
uint8_t blinker_on = 0;      /* 1 = мигачът е включен, 0 = изключен */
uint8_t blinker_state = 0;   /* Текущо ниво на мигача (1 = свети, 0 = не свети) */
uint32_t blinker_timer = 0;  /* Таймер за мигането */
uint32_t adc_timer = 0;      /* Таймер за периодично четене на ADC в main цикъла */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC2_Init(void);
/* USER CODE BEGIN PFP */
void Stop_All(void);
void Move_Right(void);
void Move_Left(void);
void Move_Up(void);
void Move_Down(void);
void Set_Blinker_Output(uint8_t on);
void Update_Blinker(void);
void Start_Blinker(void);
void Stop_Blinker(void);
void Read_Potentiometers(void);
void Go_Home_ADC(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief Собствена реализация на HAL_GetTick() чрез хардуерния брояч DWT->CYCCNT.
  *        Работи винаги точно в милисекунди БЕЗ да зависи от SysTick прекъсванията,
  *        така че HAL_Delay() и таймерите никога няма да забият.
  */
uint32_t HAL_GetTick(void)
{
  static uint8_t dwt_ready = 0U;
  static uint32_t last_cyc = 0U;
  static uint32_t ms_count = 0U;

  if (dwt_ready == 0U)
  {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    last_cyc = DWT->CYCCNT;
    dwt_ready = 1U;
  }

  uint32_t now_cyc = DWT->CYCCNT;
  uint32_t diff = now_cyc - last_cyc;
  uint32_t ticks_per_ms = SystemCoreClock / 1000U;
  if (ticks_per_ms == 0U)
  {
    ticks_per_ms = 16000U;
  }

  if (diff >= ticks_per_ms)
  {
    uint32_t add = diff / ticks_per_ms;
    ms_count += add;
    last_cyc += add * ticks_per_ms;
  }

  return ms_count;
}

/* Спира напълно и двата двигателя (INA=0, INB=0, PWM=0 -> Hi-Z, освобождава общия кабел) */
void Stop_All(void)
{
  /* Платка 1 (Ляво / Дясно) */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3,  GPIO_PIN_RESET); /* P1 PWM (D3)  = 0 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5,  GPIO_PIN_RESET); /* P1 INA (D4)  = 0 */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET); /* P1 INB (D2)  = 0 */

  /* Платка 2 (Нагоре / Надолу) */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6,  GPIO_PIN_RESET); /* P2 PWM (D10) = 0 */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9,  GPIO_PIN_RESET); /* P2 INA (D8)  = 0 */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7,  GPIO_PIN_RESET); /* P2 INB (D9)  = 0 */

  current_dir = 0U;

  /* Ако мигачът е изключен, гасим индикаторния диод LD2 при спиране на моторите */
  if (blinker_on == 0U)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
  }
}

/* Движение НАДЯСНО (Платка 1: INA=0, INB=1, PWM=1) */
void Move_Right(void)
{
  if (current_dir == 1U) return;

  Stop_All();
  HAL_Delay(2); /* Кратка пауза за безопасно освобождаване на общия кабел */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5,  GPIO_PIN_RESET); /* P1 INA (D4) = 0 */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);   /* P1 INB (D2) = 1 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3,  GPIO_PIN_SET);   /* P1 PWM (D3) = 1 */
  current_dir = 1U;

  if (blinker_on == 0U)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);  /* Индикация на LD2, че моторът работи */
  }
}

/* Движение НАЛЯВО (Платка 1: INA=1, INB=0, PWM=1) */
void Move_Left(void)
{
  if (current_dir == 2U) return;

  Stop_All();
  HAL_Delay(2);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5,  GPIO_PIN_SET);   /* P1 INA (D4) = 1 */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET); /* P1 INB (D2) = 0 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3,  GPIO_PIN_SET);   /* P1 PWM (D3) = 1 */
  current_dir = 2U;

  if (blinker_on == 0U)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
  }
}

/* Движение НАГОРЕ (Платка 2: INA=1, INB=0, PWM=1) */
void Move_Up(void)
{
  if (current_dir == 3U) return;

  Stop_All();
  HAL_Delay(2);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9,  GPIO_PIN_SET);   /* P2 INA (D8)  = 1 */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7,  GPIO_PIN_RESET); /* P2 INB (D9)  = 0 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6,  GPIO_PIN_SET);   /* P2 PWM (D10) = 1 */
  current_dir = 3U;

  if (blinker_on == 0U)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
  }
}

/* Движение НАДОЛУ (Платка 2: INA=0, INB=1, PWM=1) */
void Move_Down(void)
{
  if (current_dir == 4U) return;

  Stop_All();
  HAL_Delay(2);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9,  GPIO_PIN_RESET); /* P2 INA (D8)  = 0 */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7,  GPIO_PIN_SET);   /* P2 INB (D9)  = 1 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6,  GPIO_PIN_SET);   /* P2 PWM (D10) = 1 */
  current_dir = 4U;

  if (blinker_on == 0U)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
  }
}

/* Включва или изключва изхода към NPN транзистора (PB4 / D5) и диода LD2 (PA5) */
void Set_Blinker_Output(uint8_t on)
{
  GPIO_PinState pin_state = (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
  blinker_state = (on != 0U) ? 1U : 0U;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, pin_state); /* База на NPN транзистора (D5) */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, pin_state); /* Зелен LED LD2 на Nucleo */
}

/* Обновява мигането на мигача през 500 ms (работи и докато местим огледалото) */
void Update_Blinker(void)
{
  if (blinker_on == 1U)
  {
    if ((HAL_GetTick() - blinker_timer) >= BLINK_TIME_MS)
    {
      blinker_timer = HAL_GetTick();
      Set_Blinker_Output((blinker_state == 0U) ? 1U : 0U);
    }
  }
}

/* Включва мигача (извиква се при 3x натискане на бутона на бредборда PA8) */
void Start_Blinker(void)
{
  blinker_on = 1U;
  blinker_timer = HAL_GetTick();
  Set_Blinker_Output(1U); /* Светва веднага */
}

/* Изключва мигача (извиква се при 3x натискане на синия бутон PC13) */
void Stop_Blinker(void)
{
  blinker_on = 0U;
  Set_Blinker_Output(0U); /* Гасне веднага */
}

/* Чете двата потенциометъра на огледалото през ADC2 (PC0 = X, PC3 = Y) с усредняване */
void Read_Potentiometers(void)
{
  uint32_t sum_x = 0U;
  uint32_t sum_y = 0U;

  if (adc_ok == 0U)
  {
    return;
  }

  for (uint8_t i = 0U; i < 4U; i++)
  {
    HAL_ADC_Start(&hadc2);

    if (HAL_ADC_PollForConversion(&hadc2, 5) == HAL_OK)
    {
      sum_x += HAL_ADC_GetValue(&hadc2); /* Rank 1: PC0 (ADC2_IN6) - X */
    }
    if (HAL_ADC_PollForConversion(&hadc2, 5) == HAL_OK)
    {
      sum_y += HAL_ADC_GetValue(&hadc2); /* Rank 2: PC3 (ADC2_IN9) - Y */
    }

    HAL_ADC_Stop(&hadc2);
  }

  pot_x = (uint16_t)(sum_x / 4U);
  pot_y = (uint16_t)(sum_y / 4U);

  /* Преобразуваме в миливолти за по-лесно следене в Live Expressions */
  pot_x_mV = (uint16_t)(((uint32_t)pot_x * 3300UL) / 4095UL);
  pot_y_mV = (uint16_t)(((uint32_t)pot_y * 3300UL) / 4095UL);
}

/* При подаване на захранване / рестарт мести огледалото в крайно НАДЯСНО и най-ДОЛУ,
 * като чете данните от потенциометрите (PC0 = X, PC3 = Y) и спира веднага щом
 * стойността спре да се променя (достигнато крайно положение). */
void Go_Home_ADC(void)
{
  uint32_t start_time;
  uint32_t last_move_time;
  uint16_t last_val;

  if (adc_ok == 0U)
  {
    return;
  }

  Stop_All();
  HAL_Delay(150);

  /* --- Стъпка 1: Движение докрай НАДЯСНО (следим pot_x от PC0 / ADC2_IN6) --- */
  Read_Potentiometers();
  last_val = pot_x;
  Move_Right();
  HAL_Delay(150); /* Кратко време за развъртане на двигателя */

  start_time = HAL_GetTick();
  last_move_time = start_time;

  while ((HAL_GetTick() - start_time) < HOME_TIMEOUT_MS)
  {
    Read_Potentiometers();

    if (((pot_x > last_val) && ((pot_x - last_val) >= MOVE_DELTA_X)) ||
        ((last_val > pot_x) && ((last_val - pot_x) >= MOVE_DELTA_X)))
    {
      /* Потенциометърът се мени -> огледалото още се движи */
      last_val = pot_x;
      last_move_time = HAL_GetTick();
    }
    else if ((HAL_GetTick() - last_move_time) >= STALL_TIME_MS)
    {
      /* Стойността спря да се променя -> стигнало е крайно НАДЯСНО! */
      break;
    }

    HAL_Delay(25);
  }
  Stop_All();
  HAL_Delay(200); /* Пауза преди смяна на канала заради общия кабел */

  /* --- Стъпка 2: Движение докрай НАДОЛУ (следим pot_y от PC3 / ADC2_IN9) --- */
  Read_Potentiometers();
  last_val = pot_y;
  Move_Down();
  HAL_Delay(150); /* Кратко време за развъртане на двигателя */

  start_time = HAL_GetTick();
  last_move_time = start_time;

  while ((HAL_GetTick() - start_time) < HOME_TIMEOUT_MS)
  {
    Read_Potentiometers();

    if (((pot_y > last_val) && ((pot_y - last_val) >= MOVE_DELTA_Y)) ||
        ((last_val > pot_y) && ((last_val - pot_y) >= MOVE_DELTA_Y)))
    {
      /* Потенциометърът се мени -> огледалото още се движи */
      last_val = pot_y;
      last_move_time = HAL_GetTick();
    }
    else if ((HAL_GetTick() - last_move_time) >= STALL_TIME_MS)
    {
      /* Стойността спря да се променя -> стигнало е най-ДОЛУ! */
      break;
    }

    HAL_Delay(25);
  }
  Stop_All();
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
  MX_ADC2_Init();
  /* USER CODE BEGIN 2 */

  /* Калибрираме ADC2 (ако е наред) */
  if (adc_ok == 1U)
  {
    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
  }

  /* Изключваме мигача при старт и примигваме 3 пъти с LD2 (доказателство, че таймерът и кодът работят) */
  Set_Blinker_Output(0U);
  for (uint8_t i = 0U; i < 3U; i++)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    HAL_Delay(150);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_Delay(150);
  }

  /* При подаване на захранване отиваме в запаметената позиция по данни от потенциометрите */
  Go_Home_ADC();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* 1. Обновяваме показанията на потенциометрите само през 150 ms (за да не бави бутоните и мигача) */
    if ((HAL_GetTick() - adc_timer) >= 150U)
    {
      adc_timer = HAL_GetTick();
      Read_Potentiometers();
    }

    /* 2. Обновяваме мигача (ако е включен) */
    Update_Blinker();

    /* 3. Нулираме броячите за многократно натискане, ако времето е изтекло */
    if ((btn1_clicks > 0U) && ((HAL_GetTick() - btn1_last_release) >= DOUBLE_CLICK_MS))
    {
      btn1_clicks = 0U;
    }
    if ((btn2_clicks > 0U) && ((HAL_GetTick() - btn2_last_release) >= DOUBLE_CLICK_MS))
    {
      btn2_clicks = 0U;
    }

    /* ================= БУТОН 1 (PC13): 1x=НАДЯСНО, 2x=НАЛЯВО, 3x=СТОП МИГАЧ ================= */
    if (BTN1_DOWN())
    {
      HAL_Delay(DEBOUNCE_MS);

      if (BTN1_DOWN())
      {
        btn2_clicks = 0U;

        if (btn1_clicks == 2U)
        {
          /* 3-то натискане -> СПИРА мигача (без да мести огледалото) */
          btn1_clicks = 0U;
          Stop_Blinker();
          while (BTN1_DOWN())
          {
            Update_Blinker();
          }
          HAL_Delay(DEBOUNCE_MS);
        }
        else if (btn1_clicks == 1U)
        {
          /* 2-ро натискане: чакаме кратко дали е цъкане (за 3x) или задържане (за НАЛЯВО) */
          uint32_t t_start = HAL_GetTick();
          while (BTN1_DOWN() && ((HAL_GetTick() - t_start) < HOLD_WAIT_MS))
          {
            Update_Blinker();
          }

          if (!BTN1_DOWN())
          {
            /* 2-ро кратко цъкане -> чакаме евентуално 3-то натискане за СТОП на мигача */
            btn1_clicks = 2U;
            btn1_last_release = HAL_GetTick();
            HAL_Delay(DEBOUNCE_MS);
          }
          else
          {
            /* 2-ро натискане и задържане -> движим НАЛЯВО докато се държи */
            btn1_clicks = 0U;
            Move_Left();
            while (BTN1_DOWN())
            {
              Read_Potentiometers();
              Update_Blinker();
            }
            Stop_All();
            HAL_Delay(DEBOUNCE_MS);
          }
        }
        else
        {
          /* 1-во натискане: чакаме кратко дали е цъкане или задържане (за НАДЯСНО) */
          uint32_t t_start = HAL_GetTick();
          while (BTN1_DOWN() && ((HAL_GetTick() - t_start) < HOLD_WAIT_MS))
          {
            Update_Blinker();
          }

          if (!BTN1_DOWN())
          {
            /* 1-во кратко цъкане -> чакаме евентуално 2-ро натискане */
            btn1_clicks = 1U;
            btn1_last_release = HAL_GetTick();
            HAL_Delay(DEBOUNCE_MS);
          }
          else
          {
            /* 1-во натискане и задържане -> движим НАДЯСНО докато се държи */
            Move_Right();
            while (BTN1_DOWN())
            {
              Read_Potentiometers();
              Update_Blinker();
            }
            Stop_All();
            HAL_Delay(DEBOUNCE_MS);
          }
        }
      }
    }

    /* ================= БУТОН 2 (PA8 / D7): 1x=НАГОРЕ, 2x=НАДОЛУ, 3x=СТАРТ МИГАЧ ================= */
    else if (BTN2_DOWN())
    {
      HAL_Delay(DEBOUNCE_MS);

      if (BTN2_DOWN())
      {
        btn1_clicks = 0U;

        if (btn2_clicks == 2U)
        {
          /* 3-то натискане -> ПУСКА мигача (без да мести огледалото) */
          btn2_clicks = 0U;
          Start_Blinker();
          while (BTN2_DOWN())
          {
            Update_Blinker();
          }
          HAL_Delay(DEBOUNCE_MS);
        }
        else if (btn2_clicks == 1U)
        {
          /* 2-ро натискане: чакаме кратко дали е цъкане (за 3x) или задържане (за НАДОЛУ) */
          uint32_t t_start = HAL_GetTick();
          while (BTN2_DOWN() && ((HAL_GetTick() - t_start) < HOLD_WAIT_MS))
          {
            Update_Blinker();
          }

          if (!BTN2_DOWN())
          {
            /* 2-ро кратко цъкане -> чакаме евентуално 3-то натискане за СТАРТ на мигача */
            btn2_clicks = 2U;
            btn2_last_release = HAL_GetTick();
            HAL_Delay(DEBOUNCE_MS);
          }
          else
          {
            /* 2-ро натискане и задържане -> движим НАДОЛУ докато се държи */
            btn2_clicks = 0U;
            Move_Down();
            while (BTN2_DOWN())
            {
              Read_Potentiometers();
              Update_Blinker();
            }
            Stop_All();
            HAL_Delay(DEBOUNCE_MS);
          }
        }
        else
        {
          /* 1-во натискане: чакаме кратко дали е цъкане или задържане (за НАГОРЕ) */
          uint32_t t_start = HAL_GetTick();
          while (BTN2_DOWN() && ((HAL_GetTick() - t_start) < HOLD_WAIT_MS))
          {
            Update_Blinker();
          }

          if (!BTN2_DOWN())
          {
            /* 1-во кратко цъкане -> чакаме евентуално 2-ро натискане */
            btn2_clicks = 1U;
            btn2_last_release = HAL_GetTick();
            HAL_Delay(DEBOUNCE_MS);
          }
          else
          {
            /* 1-во натискане и задържане -> движим НАГОРЕ докато се държи */
            Move_Up();
            while (BTN2_DOWN())
            {
              Read_Potentiometers();
              Update_Blinker();
            }
            Stop_All();
            HAL_Delay(DEBOUNCE_MS);
          }
        }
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC2 Initialization Function (PC0 = ADC2_IN6, PC3 = ADC2_IN9)
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /* Включваме такта на ADC12 и аналоговите пинове PC0 и PC3 директно тук,
   * за да работи ADC2 дори ако копираш само main.c без stm32g4xx_hal_msp.c! */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC12;
  PeriphClkInit.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
  HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);
  __HAL_RCC_ADC12_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV16;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 2;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;

  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    adc_ok = 0U;
    return;
  }

  /* Канал 1: PC0 / A5 (ADC2_IN6 -> Потенциометър X, Ляво/Дясно) */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    adc_ok = 0U;
    return;
  }

  /* Канал 2: PC3 / CN7-37 (ADC2_IN9 -> Потенциометър Y, Нагоре/Надолу) */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    adc_ok = 0U;
    return;
  }

  adc_ok = 1U;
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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5|GPIO_PIN_9|GPIO_PIN_10, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 (Бутон 1 - Надясно / Наляво) */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : LPUART1_TX_Pin LPUART1_RX_Pin */
  GPIO_InitStruct.Pin = LPUART1_TX_Pin|LPUART1_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF12_LPUART1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PA5 PA9 PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PC7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA8 (Бутон 2 - Нагоре / Надолу) */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB3 PB4 PB5 PB6 (PB4/D5 = Изход към NPN транзистора за мигача) */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6;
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
