/* USER CODE BEGIN Header */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    float    Kp_high;
    float    Kp_low;
    float    Ki;
    float    Kd;
    int32_t  integral;
    int16_t  lastError;
    float    deriv;
} PID_TypeDef;
typedef enum
{
    ST_MAIN = 0,        /* 主线循迹 */
    ST_IN_LOOP,         /* 进环 */
    ST_INSIDE,          /* 环内循迹 */
    ST_CROSS_LOCK,      /* 交叉点锁向 */
    ST_EXIT             /* 出环回主线 */
} CarStage;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define IN1_Pin      GPIO_PIN_12
#define IN1_GPIO     GPIOA
#define IN2_Pin      GPIO_PIN_3
#define IN2_GPIO     GPIOB
#define IN3_Pin      GPIO_PIN_4
#define IN3_GPIO     GPIOB
#define IN4_Pin      GPIO_PIN_5
#define IN4_GPIO     GPIOB

/* ------------------------ 5 路光电 -------------------------------- */
/* 车朝前进方向，左 -> 右：S1 最左 PA5，S2 偏左 PA4，S3 中间 PC13，
   S4 右二 PC14，S5 最右 PC15 */
#define S1_Pin       GPIO_PIN_5
#define S1_GPIO      GPIOA
#define S2_Pin       GPIO_PIN_4
#define S2_GPIO      GPIOA
#define S3_Pin       GPIO_PIN_13
#define S3_GPIO      GPIOC
#define S4_Pin       GPIO_PIN_14
#define S4_GPIO      GPIOC
#define S5_Pin       GPIO_PIN_15
#define S5_GPIO      GPIOC


#define KEY1_Pin     GPIO_PIN_12
#define KEY1_GPIO    GPIOB
#define KEY2_Pin     GPIO_PIN_13
#define KEY2_GPIO    GPIOB
#define KEY3_Pin     GPIO_PIN_14
#define KEY3_GPIO    GPIOB
#define KEY4_Pin     GPIO_PIN_15
#define KEY4_GPIO    GPIOB


/* ------------------------ 现场调参区 ------------------------------ */
#define LINE_LEVEL     GPIO_PIN_SET
#define BASE_SPEED     75
#define MAX_SPEED      99
#define MIN_DUTY       55
#define TURN_FULL_ERR  2
#define INNER_MIN_DUTY 0
#define LOSE_LIMIT     180
#define LINE_STOP_ALL  5                /* 截止线 5 路全压线 */
#define STOP_CONFIRM_FRAMES 20          /* 全压连续确认帧数，10ms/帧；20=0.2s，早点刹车 */
#define START_DELAY_MS 0                /* 上电后延时多久进循迹；0=上电立刻循迹，需要放车缓冲再调大 */
#define START_MODE_KEY 0                /* 1=按键 KEY1(PB12) 待命启动；0=上电直接进循迹（无开关用这个） */
#define BRAKE_SPEED    80               /* 截止线反拖倒车占空比 */
#define WHITE_HOLD_MS  500              /* 全黑后离开全黑(部分压/全白)持续多久判截止线 ms；500=0.5s */
#define REVERSE_MS     800              /* 判截止线后反拖倒车时长 ms；800=0.8s */
#define STOP_ARM_MS    31000           /* 上电满 35s 后才允许判截止线停车；此前一律不刹车 */

#define FORK_ENABLE        1
#define FORK_WIN_START_MS  20000        /* 识别窗口起点 ms（HAL_GetTick 上电起算） */
#define FORK_WIN_END_MS    31000        /* 识别窗口终点 ms */
#define FORK_MAX_TRIG     2            /* 双环各触发一次，到次数不再识别 */
#define FORK_DELAY_MS     1000         /* S1 亮后前 1s 抑制，出现四路也不反应 */
#define FORK_S1_WIN_MS    5000         /* S1 亮后 1~5s 内等到四路才进冲刺；超时放弃 */
#define FORK_DASH_MS       2200         /* 判全黑后往前冲直行时长 ms；0.9s */
#define FORK_TURN_MS       350         /* 冲完右拐摆正时长 ms（可改） */
#define FORK_DASH_SPEED    99          /* 冲刺直行占空比 */
#define FORK_TURN_OUT      99          /* 掰轮：前进满速轮占空比 */
#define FORK_TURN_BACK    99          /* 掰轮：后退满速轮占空比（上车实测方向对调左右） */
#define START_KP       20.0f        /* 起步前 8s 恒定增益，不分误差大小 */
#define START_KP_MS    12000         /* 起步恒定增益时长 ms；8s 后切分段 Kp */
#define KP_LOW         6.0f        /* 8s 后：|error|<=1 直线/小偏增益，防蛇形 */
#define KP_HIGH        10.5f        /* 8s 后：|error|>=2 弯道增益，贴内圈 */
#define PID_KI         0.0f
#define PID_KD         3.5f
#define START_KD       7.5f        /* 起步前 12s 微分增益，之后回落到 PID_KD */

#define DEBUG_ENC      1                /* 1 = 串口每秒打编码器，上车调完改 0 */

#define JOY_DEADZONE   10

#define SLIDER_MAX     100


#define ODOM_ENTER_LOOP    0
#define ODOM_CROSS_POINT   0
#define ODOM_EXIT_LOOP     0
#define LOCK_DIR_LEFT      1
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
uint8_t  rx_ch;                     /* 蓝牙单字节中断接收（ISR 内中转，不加 volatile） */
uint8_t  rx_buf[40];
volatile uint8_t rx_idx = 0;

volatile uint8_t follow_mode = 0;   /* 1 自主循迹  0 手动/待命 */
volatile uint8_t dbg_en = DEBUG_ENC;/* 调试打印运行期开关，蓝牙 DBG:1/0 */


PID_TypeDef pid;

uint8_t  line[5];                   /* 1 = 压线 */
int16_t  last_error = 0;
uint16_t lose_cnt   = 0;
uint16_t all_cnt    = 0;            /* 五路全压连续计数（截止线确认） */
uint8_t  black_seen  = 0;            /* 本阶段是否出现过全黑（一瞬间即可） */
uint16_t away_cnt   = 0;            /* 离开全黑连续帧计数 */
uint32_t away_tick  = 0;            /* 首次离开全黑毫秒戳 */
uint16_t fork_cnt   = 0;            /* 调试计数保留 */
uint8_t  fork_stage = 0;            /* 0=待触发 1=检测中(等全黑) 2=冲刺直行 3=右拐摆正 */
uint32_t fork_timer = 0;            /* 动作阶段起点毫秒戳 HAL_GetTick */
uint8_t  fork_used  = 0;            /* 已触发次数，到 FORK_MAX_TRIG 不再识别 */
uint32_t edge_tick  = 0;            /* S1 检测起点毫秒戳 */

int16_t  enc_left    = 0;           /* 本帧编码器增量 */
int16_t  enc_right   = 0;
int32_t  odom_l      = 0;           /* 累计里程脉冲（左），方向符号待架空核对 */
int32_t  odom_r      = 0;

/* ---- 环岛状态机骨架：阈值待场地推车实测后填，暂不接入主循环 ---- */
volatile uint8_t car_stage = ST_MAIN;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
void   Motor_SetDir(uint8_t motor, uint8_t dir);
void   Motor_SetSpeed(uint8_t motor, uint8_t speed);
void   Motor_SetSpeedRaw(uint8_t motor, uint8_t speed);
void   Servo_SetAngle(uint8_t num, uint8_t angle);
void   Sensor_Read(uint8_t *s);
int16_t Calc_Error(uint8_t *s);
int16_t PID_Calc(PID_TypeDef *p, int16_t error);
int16_t Encoder_Read(TIM_HandleTypeDef *htim);
void   Encoder_Poll(void);
void   Odom_Reset(void);
void   Stage_Reset(void);
void   Stop_All(void);
void   Brake_Stop(uint16_t reverse_ms);
void   Follow_Line(void);
void   Debug_Print(const char *fmt, ...);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Motor_SetDir(uint8_t motor, uint8_t dir)
{
    if (motor == 1)
    {
        if (dir == 1)
        {
            HAL_GPIO_WritePin(IN1_GPIO, IN1_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(IN2_GPIO, IN2_Pin, GPIO_PIN_RESET);
        }
        else if (dir == 2)
        {
            HAL_GPIO_WritePin(IN1_GPIO, IN1_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(IN2_GPIO, IN2_Pin, GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(IN1_GPIO, IN1_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(IN2_GPIO, IN2_Pin, GPIO_PIN_RESET);
        }
    }
    else
    {
        if (dir == 1)
        {
            HAL_GPIO_WritePin(IN3_GPIO, IN3_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(IN4_GPIO, IN4_Pin, GPIO_PIN_RESET);
        }
        else if (dir == 2)
        {
            HAL_GPIO_WritePin(IN3_GPIO, IN3_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(IN4_GPIO, IN4_Pin, GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(IN3_GPIO, IN3_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(IN4_GPIO, IN4_Pin, GPIO_PIN_RESET);
        }
    }
}

/* motor = 1 / 2 ;  speed = 0~99 */
void Motor_SetSpeed(uint8_t motor, uint8_t speed)
{
    if (speed > MAX_SPEED) speed = MAX_SPEED;
    if (speed != 0 && speed < MIN_DUTY) speed = MIN_DUTY;

    if (motor == 1)
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, speed);
    else
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, speed);
}

/* 急弯内侧轮专用：只限上限，不抬 MIN_DUTY，允许压到停转 */
void Motor_SetSpeedRaw(uint8_t motor, uint8_t speed)
{
    if (speed > MAX_SPEED) speed = MAX_SPEED;

    if (motor == 1)
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, speed);
    else
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, speed);
}

/* num = 1~4 ;  angle = 0~180 ; ARR=199 -> 0.5ms~2.5ms */
void Servo_SetAngle(uint8_t num, uint8_t angle)
{
    uint16_t compare;

    if (angle > 180) angle = 180;
    compare = (uint16_t)(5 + (uint16_t)angle * 20 / 180);

    if (num == 1)
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, compare);
    else if (num == 2)
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, compare);
    else if (num == 3)
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, compare);
    else if (num == 4)
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, compare);
}

/* 读 5 路光电，s[i] = 1 表示压线 */
void Sensor_Read(uint8_t *s)
{
    s[0] = (HAL_GPIO_ReadPin(S1_GPIO, S1_Pin) == LINE_LEVEL) ? 1 : 0;
    s[1] = (HAL_GPIO_ReadPin(S2_GPIO, S2_Pin) == LINE_LEVEL) ? 1 : 0;
    s[2] = (HAL_GPIO_ReadPin(S3_GPIO, S3_Pin) == LINE_LEVEL) ? 1 : 0;
    s[3] = (HAL_GPIO_ReadPin(S4_GPIO, S4_Pin) == LINE_LEVEL) ? 1 : 0;
    s[4] = (HAL_GPIO_ReadPin(S5_GPIO, S5_Pin) == LINE_LEVEL) ? 1 : 0;
}

/* 加权求偏差 -2~+2 ;  999 表示丢线 */
int16_t Calc_Error(uint8_t *s)
{
    int16_t e;
    uint8_t n;
    uint8_t i;
    int8_t  weight[5];

    weight[0] = -2;
    weight[1] = -1;
    weight[2] =  0;
    weight[3] =  1;
    weight[4] =  2;

    e = 0;
    n = 0;

    for (i = 0; i < 5; i++)
    {
        if (s[i] == 1)
        {
            e = e + weight[i];
            n++;
        }
    }

    if (n == 0) return 999;

    return e;
}

/* 位置式 PID，积分限幅 */
int16_t PID_Calc(PID_TypeDef *p, int16_t error)
{
    float output;
    float kp;
    float kd;
    int16_t d;

    p->integral = p->integral + error;

    if (p->integral > 200)  p->integral = 200;
    if (p->integral < -200) p->integral = -200;

    d = error - p->lastError;
    if (d > 5)  d = 5;                     /* 微分尖峰限幅，防出弯尖峰 */
    if (d < -5) d = -5;

    p->deriv = p->deriv + 0.5f * ((float)d - p->deriv);   /* 一阶低通，削高频快颤 */

    if ((uint32_t)HAL_GetTick() < START_KP_MS)
    {
        kp = START_KP;                                   /* 起步阶段恒定 KP */
        kd = START_KD;                                   /* 起步阶段微分增益 */
    }
    else
    {
        kp = p->Kp_high;                                /* 之后统一固定 KP */
        kd = p->Kd;
    }

    output = kp * (float)error
           + p->Ki * (float)p->integral
           + kd * p->deriv;

    p->lastError = error;

    return (int16_t)output;
}

/* 读编码器并清零计数器 */
int16_t Encoder_Read(TIM_HandleTypeDef *htim)
{
    int16_t cnt;

    cnt = (int16_t)__HAL_TIM_GET_COUNTER(htim);
    __HAL_TIM_SET_COUNTER(htim, 0);

    return cnt;
}

/* 每帧调用：读两路帧增量并累加到累计里程；帧增量存 enc_left/right 供调试 */
void Encoder_Poll(void)
{
    enc_left  = Encoder_Read(&htim2);
    enc_right = Encoder_Read(&htim4);

    odom_l += enc_left;
    odom_r += enc_right;
}

/* 里程基准清零（进环/重新计圈时调用） */
void Odom_Reset(void)
{
    odom_l = 0;
    odom_r = 0;
}

/* 状态机回到主线（占位：上车实现环岛切换时补具体逻辑） */
void Stage_Reset(void)
{
    car_stage = ST_MAIN;
    fork_stage = 0;
    fork_timer = 0;
    fork_cnt   = 0;
    fork_used  = 0;
    edge_tick  = 0;
    Odom_Reset();
}

/* 断电滑行停车 */
void Stop_All(void)
{
    Motor_SetDir(1, 0);
    Motor_SetDir(2, 0);
    Motor_SetSpeed(1, 0);
    Motor_SetSpeed(2, 0);
}

/* 截止线停车：反拖倒车 reverse_ms 毫秒后断电停；reverse_ms=0 直接断电 */
void Brake_Stop(uint16_t reverse_ms)
{
    if (reverse_ms > 0)
    {
        Motor_SetDir(1, 2);
        Motor_SetDir(2, 2);
        Motor_SetSpeed(1, BRAKE_SPEED);
        Motor_SetSpeed(2, BRAKE_SPEED);
        HAL_Delay(reverse_ms);
    }
    Stop_All();
}

/* 循迹任务：主循环 10ms 调一次 */
void Follow_Line(void)
{
    int16_t error;
    int16_t turn;
    int16_t left;
    int16_t right;
    int16_t base;
    uint8_t cnt;
    uint8_t i;
    uint16_t tick;
    uint8_t  any4;
    uint32_t fork_el;
    int16_t  ae2;

    Sensor_Read(line);

    /* 截止线：全黑后离开全黑持续 WHITE_HOLD_MS -> 反拖倒车 REVERSE_MS 再停；全压持续确认作兜底 */
    cnt = 0;
    for (i = 0; i < 5; i++)
    {
        if (line[i] == 1) cnt++;
    }

    if ((uint32_t)HAL_GetTick() >= STOP_ARM_MS)   /* 35s 后才武装截止线停车 */
    {
        if (cnt >= LINE_STOP_ALL)            /* 全黑：出现一瞬间即可 */
        {
            black_seen = 1;
            away_cnt   = 0;
            all_cnt++;
            if (all_cnt >= STOP_CONFIRM_FRAMES)
            {
                Brake_Stop(REVERSE_MS); /* 全压持续确认：同样倒车 0.8s 后停 */
                follow_mode = 0;        /* 切手动，等插蓝牙 */
                all_cnt = 0;
                black_seen = 0;
                away_cnt = 0;
                return;
            }
        }
        else                                  /* 部分压或全白：离开全黑，持续 WHITE_HOLD_MS 触发 */
        {
            if (black_seen)
            {
                if (away_cnt == 0) away_tick = HAL_GetTick();
                away_cnt++;
                if ((uint32_t)(HAL_GetTick() - away_tick) >= WHITE_HOLD_MS)
                {
                    Brake_Stop(REVERSE_MS); /* 倒车 0.8s 后断电停 */
                    follow_mode = 0;
                    all_cnt = 0;
                    black_seen = 0;
                    away_cnt = 0;
                    return;
                }
            }
            all_cnt = 0;
        }
    }
    else                                  /* 35s 内不判截止线，清掉计数，避免到点瞬间误刹 */
    {
        all_cnt    = 0;
        black_seen = 0;
        away_cnt   = 0;
    }

#if FORK_ENABLE
    /* 八字动作机：2=冲刺直行；3=右拐摆正（左轮停/慢、右轮满速）；左右架空核对后对调 */
    if (fork_stage == 2 || fork_stage == 3)
    {
        if (fork_stage == 2)
        {
            Motor_SetDir(1, 1);
            Motor_SetSpeed(1, FORK_DASH_SPEED);
            Motor_SetDir(2, 1);
            Motor_SetSpeed(2, FORK_DASH_SPEED);
            if (HAL_GetTick() - fork_timer >= FORK_DASH_MS)
            {
                fork_stage = 3;
                fork_timer = HAL_GetTick();
            }
        }
        else
        {
            Motor_SetDir(1, 2);
            Motor_SetSpeed(1, FORK_TURN_BACK);
            Motor_SetDir(2, 1);
            Motor_SetSpeed(2, FORK_TURN_OUT);
            if (HAL_GetTick() - fork_timer >= FORK_TURN_MS)
            {
                fork_stage   = 0;
                fork_used++;
                fork_cnt     = 0;
                pid.integral = 0;
                Motor_SetDir(1, 1);            /* 退出：两轮方向复位回前进 */
                Motor_SetDir(2, 1);
            }
        }
        return;
    }

    tick = HAL_GetTick();

    if (fork_used < FORK_MAX_TRIG && tick >= FORK_WIN_START_MS && tick <= FORK_WIN_END_MS)
    {
        any4 = (uint8_t)(line[0] + line[1] + line[2] + line[3] + line[4] >= 4);

        if (fork_stage == 1)
        {
            fork_el = HAL_GetTick() - edge_tick;
            /* 前 1s 抑制不反应；1~5s 内等到任意四路进冲刺；超 5s 放弃回待触发 */
            if (any4 && fork_el >= FORK_DELAY_MS && fork_el <= FORK_S1_WIN_MS)
            {
                fork_stage = 2;
                fork_timer = HAL_GetTick();
            }
            else if (fork_el > FORK_S1_WIN_MS)
            {
                fork_stage = 0;
            }
        }
        else if (fork_stage == 0)
        {
            if (!any4 && line[0])
            {
                fork_stage = 1;
                edge_tick  = HAL_GetTick();
            }
        }
    }
#endif

    error = Calc_Error(line);

    if (error == 999)
    {
        lose_cnt++;

        if (lose_cnt > LOSE_LIMIT)
        {
            Stop_All();
            return;
        }

        error = last_error;
    }
    else
    {
        last_error = error;
        lose_cnt   = 0;
    }

    turn = PID_Calc(&pid, error);

    base = BASE_SPEED;

    left  = base - turn;
    right = base + turn;

    if (left  > MAX_SPEED) left  = MAX_SPEED;
    if (right > MAX_SPEED) right = MAX_SPEED;

    ae2 = error < 0 ? (int16_t)-error : error;

    if (ae2 >= TURN_FULL_ERR)
    {
        /* 急弯：允许负转，负值轮后退；前进轮不托底拉满速比，后退轮托底防堵转 */
        if (left > 0)
        {
            Motor_SetDir(1, 1);
            Motor_SetSpeedRaw(1, (uint8_t)left);
        }
        else if (left < 0)
        {
            Motor_SetDir(1, 2);
            Motor_SetSpeed(1, (uint8_t)(-left));
        }
        else
        {
            Motor_SetDir(1, 0);
            Motor_SetSpeed(1, 0);
        }

        if (right > 0)
        {
            Motor_SetDir(2, 1);
            Motor_SetSpeedRaw(2, (uint8_t)right);
        }
        else if (right < 0)
        {
            Motor_SetDir(2, 2);
            Motor_SetSpeed(2, (uint8_t)(-right));
        }
        else
        {
            Motor_SetDir(2, 0);
            Motor_SetSpeed(2, 0);
        }
    }
    else
    {
        /* 直道：负值钳 0，只前进，托底防堵转 */
        if (left  < 0) left  = 0;
        if (right < 0) right = 0;
        Motor_SetDir(1, 1);
        Motor_SetDir(2, 1);
        Motor_SetSpeed(1, (uint8_t)left);
        Motor_SetSpeed(2, (uint8_t)right);
    }
}

/* 调试打印（走蓝牙 USART2，波特率 9600；DBG:0 可关） */
void Debug_Print(const char *fmt, ...)
{
    char    buf[64];
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)strlen(buf), 100);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	uint16_t dbg_cnt = 0;

	    int32_t  dbg_acc_l = 0;
	    int32_t  dbg_acc_r = 0;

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
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

      /* 4 路舵机 PWM */
      HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
      HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
      HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
      HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

      /* 编码器启动 */
      HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
      HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

      Stop_All();

      /* 舵机初始角度（对应滑杆 ch1=75 / ch2=36 / ch3=33，0~100 映射到 0~180°） */
      Servo_SetAngle(1, 135);   /* ch1=75 -> 135° */
      Servo_SetAngle(2, 45);    /* 2号反向跟随 180-135 */
      Servo_SetAngle(3, 64);    /* ch2=36 -> 64° */
      Servo_SetAngle(4, 59);    /* ch3=33 -> 59° */

      /* PID 初始化 */
      pid.Kp_high   = KP_HIGH;
      pid.Kp_low    = KP_LOW;
      pid.Ki        = PID_KI;
      pid.Kd        = PID_KD;
      pid.integral  = 0;
      pid.lastError = 0;
      pid.deriv     = 0.0f;

      /* 蓝牙接收启动 */
      HAL_UART_Receive_IT(&huart2, &rx_ch, 1);

      Debug_Print("Car Ready\r\n");
      HAL_Delay(START_DELAY_MS);
          follow_mode = 1;

          lose_cnt = 0;
          all_cnt  = 0;
          black_seen = 0;
          away_cnt   = 0;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  Sensor_Read(line);

	          if (follow_mode == 1)
	          {
	              Follow_Line();
	          }

	          Encoder_Poll();
	          if (dbg_en)
	                  {
	                      dbg_acc_l += enc_left;
	                      dbg_acc_r += enc_right;

	                      dbg_cnt++;
	                      if (dbg_cnt >= 50)                  /* 50 * 10ms = 500ms */
	                      {
	                          dbg_cnt = 0;
	                          /* O: 累计里程脉冲（标定用）；E: 近 500ms 增量（看正负/左右用） */
	                          Debug_Print("O:%d,%d E:%d,%d S:%d%d%d%d%d F:%d,%d,%d T:%d\r\n",
	                                      (int)odom_l, (int)odom_r,
	                                      (int)dbg_acc_l, (int)dbg_acc_r,
	                                      line[0], line[1], line[2], line[3], line[4],
	                                      (int)fork_cnt, (int)fork_used, (int)fork_stage,
	                                      (int)HAL_GetTick());
	                          dbg_acc_l = 0;
	                          dbg_acc_r = 0;
	                      }
	                  }
	      HAL_Delay(10);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 99;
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
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 7199;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 199;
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
  sConfigOC.Pulse = 20;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_LOW;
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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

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
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  huart2.Init.BaudRate = 9600;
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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10|GPIO_PIN_11, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC13 PC14 PC15 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA4 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB10 PB11 PB3 PB4
                           PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA12 */
  GPIO_InitStruct.Pin = GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    char    *cmd;
    char    *colon;
    char    *p;
    char     tx_buf[40];
    int      val;
    uint8_t  dir;
    int      jx1, jy1, jx2, jy2;
    int16_t  j_sp, j_turn, j_l, j_r;
    uint8_t  j_dir;
    int      joy_ok;
    int      sid, sval, ang, slider_ok;

    if (huart->Instance == USART2)
    {
        if (rx_ch == '\n' || rx_ch == '\r' || rx_ch == ']')
        {
            if (rx_idx > 0)
            {
                rx_buf[rx_idx] = '\0';

                /* 双摇杆帧：[joystick,x1,y1,x2,y2]，范围 ±100，仅手动模式响应 */
                joy_ok = (sscanf((char *)rx_buf, "[joystick,%d,%d,%d,%d",
                                 &jx1, &jy1, &jx2, &jy2) == 4);

                if (joy_ok)
                {
                    if (follow_mode == 0)
                    {
                        if (abs(jy1) < JOY_DEADZONE) jy1 = 0;
                        if (abs(jx1) < JOY_DEADZONE) jx1 = 0;

                        j_sp   = (int16_t)(abs(jy1) * MAX_SPEED / 100);
                        j_turn = (int16_t)(jx1 * MAX_SPEED / 100);

                        j_l = j_sp - j_turn;
                        j_r = j_sp + j_turn;

                        if (j_l < 0) j_l = 0;
                        if (j_l > MAX_SPEED) j_l = MAX_SPEED;
                        if (j_r < 0) j_r = 0;
                        if (j_r > MAX_SPEED) j_r = MAX_SPEED;

                        if (j_sp == 0) j_dir = 0;
                        else j_dir = (jy1 > 0) ? 1 : 2;

                        Motor_SetDir(1, j_dir);
                        Motor_SetSpeed(1, (uint8_t)j_l);
                        Motor_SetDir(2, j_dir);
                        Motor_SetSpeed(2, (uint8_t)j_r);
                    }
                }
                else
                {
                    /* 滑杆帧：[slider,ch,val]；1->舵机1/2联动，2->舵机3，3->舵机4 */
                    slider_ok = (sscanf((char *)rx_buf, "[slider,%d,%d",
                                        &sid, &sval) == 2);

                    if (slider_ok)
                    {
                        if (sval < 0)   sval = 0;
                        if (sval > SLIDER_MAX) sval = SLIDER_MAX;
                        ang = sval * 180 / SLIDER_MAX;

                        if (sid == 1)
                        {
                            Servo_SetAngle(1, (uint8_t)ang);
                            Servo_SetAngle(2, (uint8_t)(180 - ang));   /* 2号反向跟随 */
                        }
                        else if (sid == 2)
                        {
                            Servo_SetAngle(3, (uint8_t)ang);
                        }
                        else if (sid == 3)
                        {
                            Servo_SetAngle(4, (uint8_t)ang);
                        }
                    }
                    else
                    {
                colon = strchr((char *)rx_buf, ':');

                if (colon != NULL)
                {
                    *colon = '\0';
                    cmd    = (char *)rx_buf;
                    val    = atoi(colon + 1);

                    if (strcmp(cmd, "M1") == 0 || strcmp(cmd, "M2") == 0)
                    {
                        uint8_t motor;

                        motor = (strcmp(cmd, "M1") == 0) ? 1 : 2;
                        dir   = 1;
                        p     = colon + 1;

                        if (*p == 'B' || *p == 'b')      { dir = 2; p++; }
                        else if (*p == 'F' || *p == 'f') { dir = 1; p++; }

                        val = atoi(p);
                        if (val == 0) dir = 0;
                        if (val > MAX_SPEED) val = MAX_SPEED;

                        Motor_SetDir(motor, dir);
                        Motor_SetSpeed(motor, (uint8_t)val);

                        sprintf(tx_buf, "Motor%d: %s%d\r\n",
                                motor,
                                (dir == 2) ? "B" : ((dir == 0) ? "S" : "F"),
                                val);
                    }
                    else if (strcmp(cmd, "MODE") == 0)
                    {
                        follow_mode = (val != 0) ? 1 : 0;

                        if (follow_mode == 0)
                        {
                            Stop_All();
                        }
                        else
                        {
                            lose_cnt = 0;            /* 回循迹清丢线计数 */
                            all_cnt  = 0;
                            black_seen = 0;
                            away_cnt   = 0;
                        }

                        sprintf(tx_buf, "Mode: %s\r\n",
                                follow_mode ? "Follow" : "Manual");
                    }
                    else if (strcmp(cmd, "DBG") == 0)
                    {
                        dbg_en = (val != 0) ? 1 : 0;
                        sprintf(tx_buf, "Dbg: %s\r\n", dbg_en ? "On" : "Off");
                    }
                    else if (strcmp(cmd, "ODO") == 0)
                    {
                        Odom_Reset();
                        sprintf(tx_buf, "Odom: Reset\r\n");
                    }
                    else if (strcmp(cmd, "L1") == 0)
                    {
                        if (val < 0)   val = 0;
                        if (val > 180) val = 180;
                        Servo_SetAngle(1, (uint8_t)val);
                        Servo_SetAngle(2, (uint8_t)(180 - val));   /* 2号反向跟随 */
                        sprintf(tx_buf, "S1: %d S2: %d\r\n", val, 180 - val);
                    }
                    else if (strcmp(cmd, "L2") == 0)
                    {
                        if (val < 0)   val = 0;
                        if (val > 180) val = 180;
                        Servo_SetAngle(2, (uint8_t)val);
                        Servo_SetAngle(1, (uint8_t)(180 - val));   /* 1号反向跟随 */
                        sprintf(tx_buf, "S2: %d S1: %d\r\n", val, 180 - val);
                    }
                    else if (strcmp(cmd, "L3") == 0)
                    {
                        Servo_SetAngle(3, (uint8_t)val);
                        sprintf(tx_buf, "S3: %d\r\n", val);
                    }
                    else if (strcmp(cmd, "L4") == 0)
                    {
                        Servo_SetAngle(4, (uint8_t)val);
                        sprintf(tx_buf, "S4: %d\r\n", val);
                    }
                    else
                    {
                        sprintf(tx_buf, "Error\r\n");
                    }

                    HAL_UART_Transmit(&huart2, (uint8_t *)tx_buf,
                                      (uint16_t)strlen(tx_buf), 100);
                }
                }
                }
            }

            rx_idx = 0;
        }
        else
        {
            if (rx_ch == '[') rx_idx = 0;          /* 包头到来，清掉上一帧残留 */
            if (rx_idx < 39)
            {
                rx_buf[rx_idx] = rx_ch;
                rx_idx++;
            }
        }

        HAL_UART_Receive_IT(&huart2, &rx_ch, 1);
    }
}


/* 串口出错（溢出/噪声/帧错误）时，先清标志再重启接收，
   否则 ORE 不清干净，接收会一直哑掉 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;

        rx_idx = 0;
        HAL_UART_Receive_IT(huart, &rx_ch, 1);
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
