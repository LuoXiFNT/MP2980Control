/**
 * @file basic_function.c
 * @brief Top-level application functions implementation for MP2980.
 * @author LuoXiFNT
 * @date 2026-06-19
 * @lastModified 2026-06-19
 */

#include "basic_function.h"

#include <stdio.h>

#include "gpio.h"
#include "mp2980.h"
#include "mp2980_i2c_dma_port.h"
#include "oled_ssd1306.h"
#include "tim.h"

/** @brief Key identifier for menu navigation. */
typedef enum
{
    KEY_BACK = 0,
    KEY_NEXT,
    KEY_DONE,
    KEY_PREV,
    KEY_MAX
} KEY_id_t;

/** @brief OLED display page selection. */
typedef enum
{
    OLED_Page_Voltage = 0,  /**< Voltage selection menu. */
    OLED_Page_Monitor       /**< Monitoring display. */
} OLED_Page_t;

/** @brief Fault type detected from MP2980 interrupt. */
typedef enum
{
    FAULT_NONE = 0,         /**< No fault. */
    FAULT_PENDING,          /**< Interrupt received, reading status. */
    FAULT_OTP,              /**< Overtemperature protection. */
    FAULT_OVP,              /**< Overvoltage protection. */
    FAULT_OCP,              /**< Overcurrent protection. */
    FAULT_PNG,              /**< Power not good. */
    FAULT_MAX               /**< Sentinel value. */
} Fault_Type_t;

/** @brief Fault recovery strategy. */
typedef enum
{
    FAULT_RECOVERY_LATCH = 0,       /**< Latch off, requires power cycle. */
    FAULT_RECOVERY_AUTO_RETRY       /**< Auto-retry when fault clears. */
} Fault_Recovery_Mode_t;

/** @brief MP2980 real-time monitoring data. */
typedef struct
{
    float vin_v;            /**< Input voltage in V. */
    float target_vout_v;    /**< Target output voltage in V. */
    float iout_a;           /**< Output current in A. */
} MP2980_Monitor_t;

/** @brief Voltage selection menu state. */
typedef struct
{
    OLED_Page_t page;       /**< Current display page. */
    uint8_t cursor;         /**< Current cursor position. */
    uint16_t set_voltage_mv; /**< Currently set output voltage in mV. */
} Voltage_Menu_t;

/** @brief Fan tachometer state. */
typedef struct
{
    volatile uint32_t tach_pulses;  /**< Accumulated tach pulses. */
    uint16_t tach_timer_ms;         /**< Accumulated measurement time in ms. */
    uint16_t rpm;                   /**< Calculated fan speed in RPM. */
} Fan_State_t;

/** @brief Top-level application state structure. */
typedef struct
{
    uint16_t led_counter_ms;                /**< LED toggle counter in ms. */
    uint16_t key_counter_ms[KEY_MAX];       /**< Key debounce counters in ms. */
    MP2980_Monitor_t monitor;               /**< MP2980 monitoring data. */
    Voltage_Menu_t voltage_menu;            /**< Voltage selection menu state. */
    Fan_State_t fan;                        /**< Fan tachometer state. */
    volatile Fault_Type_t fault;            /**< Current fault state. */
    uint8_t fault_power_off_done;           /**< Power-off completed flag. */
} Basic_Function_State_t;


/** @brief Key debounce time in ms. */
#define DEBOUNCE_TIME_MS          (20U)

#define ADC_FULL_SCALE_COUNTS     (4096.0f)   /**< 12-bit ADC full scale. */
#define ADC_VREF                  (3.3f)      /**< ADC reference voltage in V. */
#define UNIT_MILLI_SCALE          (1000.0f)   /**< Milli-unit scaling factor. */

/** @name VIN Voltage Divider */
/** @{ */
#define VIN_DIVIDER_UPPER_K       (10.0f)     /**< Upper divider resistor in kOhm. */
#define VIN_DIVIDER_LOWER_K       (1.0f)      /**< Lower divider resistor in kOhm. */
/** @} */

/** @name Voltage Selection Menu */
/** @{ */
#define VOLTAGE_TABLE_COUNT       (5U)        /**< Number of selectable voltages. */
#define VOLTAGE_VISIBLE_ROWS      (3U)        /**< Visible rows on the menu. */
#define VOLTAGE_LABEL_SIZE        (16U)       /**< Buffer size for voltage label. */
/** @} */

/** @name OLED Display */
/** @{ */
#define OLED_WIDTH                (128)       /**< OLED width in pixels. */
#define OLED_LINE_HEIGHT          (16)        /**< OLED line height in pixels. */
/** @} */

/** @name Fan Control */
/** @{ */
#define FAN_PWM_ARR               (5999U)     /**< PWM auto-reload value. */
#define FAN_PWM_MIN_COMPARE       (2400U)     /**< Minimum PWM compare for fan start. */
#define FAN_PWM_COMPARE_RANGE     (FAN_PWM_ARR - FAN_PWM_MIN_COMPARE) /**< PWM range. */
#define FAN_CURRENT_MIN_A         (5.0f)      /**< Output current for min fan speed in A. */
#define FAN_CURRENT_MAX_A         (11.0f)     /**< Output current for max fan speed in A. */
#define FAN_TACH_WINDOW_MS        (100U)      /**< Tachometer measurement window in ms. */
#define FAN_PULSES_PER_REV        (2U)        /**< Tach pulses per revolution. */
/** @} */

/** @name IMON Calibration Coefficients */
/** @{ */
#define IMON_CAL_ZERO_MA          (800U)      /**< Zero-current reading in mA. */
#define IMON_CAL_BYPASS_MA        (12021U)    /**< Bypass threshold in mA. */
#define IMON_CAL_OFFSET_A         (0.8f)      /**< Quadratic offset in A. */
#define IMON_CAL_LINEAR_GAIN      (1.1035f)   /**< Linear correction gain. */
#define IMON_CAL_QUADRATIC_GAIN   (0.003037f) /**< Quadratic correction coefficient. */
/** @} */


/** Voltage selection table in mV. */
static const uint16_t s_voltage_table_mv[VOLTAGE_TABLE_COUNT] = {
    5000U,
    12000U,
    19000U,
    19500U,
    20000U
};

/** Fault name strings for display. */
static const char *const s_fault_names[FAULT_MAX] = {
    "",
    "",
    "OTP",
    "OVP",
    "OCP",
    "PNG"
};

/** Global application state (zero-initialized with defaults). */
static Basic_Function_State_t s_basic = {
    0U,
    {0U, 0U, 0U, 0U},
    {0.0f, 0.0f, 0.0f},
    {OLED_Page_Monitor, 0U, MP2980_DEFAULT_OUTPUT_MV},
    {0U, 0U, 0U},
    FAULT_NONE,
    0U
};

/** @brief Current fault recovery mode. */
static Fault_Recovery_Mode_t s_fault_recovery_mode = FAULT_RECOVERY_AUTO_RETRY;


static uint8_t Key_Debounce(KEY_id_t key_id, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
static uint32_t IMON_Calibrate_Quadratic(uint32_t imon_ma);
static uint8_t Voltage_Window_Top(void);
static void Voltage_Format_Label(uint16_t mv, uint16_t current_mv, char *buf);
static void Voltage_Select_Update(void);
static Fault_Type_t Fault_From_Status(const mp2980_interrupt_status_t *status);
static void Fault_Drain_Busy_Read(void);
static uint8_t Fault_Read_Current(Fault_Type_t *fault);
static void Fault_Recover_To_Monitor(void);
static void Fault_Display_Update(void);
static void Fault_Latch_Task(void);
static void Fault_AutoRetry_Task(void);

/**
 * @brief Debounce and detect a key press.
 * @param key_id Key identifier.
 * @param GPIOx GPIO port of the key.
 * @param GPIO_Pin GPIO pin of the key.
 * @return uint8_t 1 if key is pressed and debounced, 0 otherwise.
 */
static uint8_t Key_Debounce(KEY_id_t key_id, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    if ((uint8_t)key_id >= (uint8_t)KEY_MAX)
    {
        return 0U;
    }

    if (s_basic.key_counter_ms[key_id] == 0U)
    {
        return 0U;
    }

    s_basic.key_counter_ms[key_id]--;
    if (s_basic.key_counter_ms[key_id] != 0U)
    {
        return 0U;
    }

    return (HAL_GPIO_ReadPin(GPIOx, GPIO_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
}

/**
 * @brief Apply quadratic calibration to raw IMON current reading.
 * @param imon_ma Raw IMON current in mA.
 * @return uint32_t Calibrated current in mA.
 */
static uint32_t IMON_Calibrate_Quadratic(uint32_t imon_ma)
{
    float i_raw_a;
    float z;
    float i_cal_a;

    if (imon_ma <= IMON_CAL_ZERO_MA)
    {
        return 0U;
    }

    if (imon_ma > IMON_CAL_BYPASS_MA)
    {
        return imon_ma;
    }

    i_raw_a = (float)imon_ma / UNIT_MILLI_SCALE;
    z = i_raw_a - IMON_CAL_OFFSET_A;

    i_cal_a = IMON_CAL_LINEAR_GAIN * z - IMON_CAL_QUADRATIC_GAIN * z * z;
    if (i_cal_a <= 0.0f)
    {
        return 0U;
    }

    return (uint32_t)(i_cal_a * UNIT_MILLI_SCALE + 0.5f);
}

/**
 * @brief Calculate the top index of the visible voltage selection window.
 * @return uint8_t Top index for the scrolling window.
 */
static uint8_t Voltage_Window_Top(void)
{
    uint8_t cursor = s_basic.voltage_menu.cursor;

    if (cursor <= 1U)
    {
        return 0U;
    }

    if (cursor >= (VOLTAGE_TABLE_COUNT - (VOLTAGE_VISIBLE_ROWS - 1U)))
    {
        return (uint8_t)(VOLTAGE_TABLE_COUNT - VOLTAGE_VISIBLE_ROWS);
    }

    return (uint8_t)(cursor - 1U);
}

/**
 * @brief Format a voltage label string with selection marker.
 * @param mv Voltage value in mV.
 * @param current_mv Currently active voltage in mV.
 * @param buf Output buffer for the formatted string.
 */
static void Voltage_Format_Label(uint16_t mv, uint16_t current_mv, char *buf)
{
    const char *selected = (mv == current_mv) ? "*" : " ";

    if ((mv % 1000U) == 0U)
    {
        (void)sprintf(buf, "%s%2u.0V", selected, mv / 1000U);
    }
    else
    {
        (void)sprintf(buf, "%s%2u.%uV", selected, mv / 1000U, (mv % 1000U) / 100U);
    }
}

/**
 * @brief Update the OLED with the voltage selection menu.
 */
static void Voltage_Select_Update(void)
{
    uint8_t i;
    uint8_t top = Voltage_Window_Top();
    uint8_t voltage_index;
    uint16_t current_mv = s_basic.voltage_menu.set_voltage_mv;
    char buf[VOLTAGE_LABEL_SIZE];

    OLED_Clear();
    OLED_Printf(0, 0, OLED_8X16, "MP2980 %5urpm  ", s_basic.fan.rpm);

    for (i = 0U; i < VOLTAGE_VISIBLE_ROWS; i++)
    {
        voltage_index = (uint8_t)(top + i);

        Voltage_Format_Label(s_voltage_table_mv[voltage_index], current_mv, buf);
        OLED_ShowString(0, (int16_t)(OLED_LINE_HEIGHT + (i * OLED_LINE_HEIGHT)), buf, OLED_8X16);
    }

    OLED_ReverseArea(0,
                     (int16_t)(OLED_LINE_HEIGHT +
                               ((s_basic.voltage_menu.cursor - top) * OLED_LINE_HEIGHT)),
                     OLED_WIDTH,
                     OLED_LINE_HEIGHT);

    OLED_Update();
}

/**
 * @brief Convert interrupt status structure to a Fault_Type_t enum.
 * @param status Pointer to the interrupt status structure.
 * @return Fault_Type_t Detected fault type, or FAULT_NONE.
 */
static Fault_Type_t Fault_From_Status(const mp2980_interrupt_status_t *status)
{
    if (status->otp)
    {
        return FAULT_OTP;
    }
    if (status->ovp)
    {
        return FAULT_OVP;
    }
    if (status->ocp)
    {
        return FAULT_OCP;
    }
    if (status->png)
    {
        return FAULT_PNG;
    }

    return FAULT_NONE;
}

/**
 * @brief Drain pending async MP2980 reads to unblock subsequent operations.
 */
static void Fault_Drain_Busy_Read(void)
{
    uint16_t vout_mv;

    (void)mp2980_get_output_voltage_mv(&mp2980, &vout_mv);
    (void)mp2980_task(&mp2980);
}

/**
 * @brief Read the current MP2980 interrupt status and determine fault type.
 * @param fault Pointer to store the detected fault type.
 * @return uint8_t 1 if status was read successfully, 0 if busy.
 */
static uint8_t Fault_Read_Current(Fault_Type_t *fault)
{
    mp2980_interrupt_status_t sts;
    mp2980_status_t st;

    st = mp2980_get_interrupt_status(&mp2980, &sts);
    if (st == MP2980_OK)
    {
        *fault = Fault_From_Status(&sts);
        return 1U;
    }

    if (st == MP2980_BUSY)
    {
        Fault_Drain_Busy_Read();
    }

    return 0U;
}

/**
 * @brief Clear fault state and return to monitoring page.
 */
static void Fault_Recover_To_Monitor(void)
{
    s_basic.fault = FAULT_NONE;
    s_basic.voltage_menu.page = OLED_Page_Monitor;
    s_basic.fault_power_off_done = 0U;
}

/**
 * @brief Update the OLED with the current fault display.
 */
static void Fault_Display_Update(void)
{
    Fault_Type_t fault = s_basic.fault;
    const char *fault_name = "?";

    OLED_Clear();

    if (fault == FAULT_PENDING)
    {
        OLED_ShowString(0, 24, "FAULT: ...", OLED_8X16);
    }
    else
    {
        if ((uint8_t)fault < (uint8_t)FAULT_MAX)
        {
            fault_name = s_fault_names[fault];
        }

        OLED_ShowString(0, 24, "FAULT:", OLED_8X16);
        OLED_ShowString(48, 24, (char *)fault_name, OLED_8X16);
    }

    OLED_Update();
}

/**
 * @brief Fault recovery in latch mode: disable power and wait.
 */
static void Fault_Latch_Task(void)
{
    mp2980_status_t st;

    if (s_basic.fault_power_off_done != 0U)
    {
        return;
    }

    st = mp2980_disable_power(&mp2980);
    if (st == MP2980_OK)
    {
        s_basic.fault_power_off_done = 1U;
    }
    else if (st == MP2980_BUSY)
    {
        Fault_Drain_Busy_Read();
    }
}

/**
 * @brief Fault recovery in auto-retry mode: poll until fault clears.
 */
static void Fault_AutoRetry_Task(void)
{
    Fault_Type_t fault;

    if (Fault_Read_Current(&fault) == 0U)
    {
        return;
    }

    if (fault == FAULT_NONE)
    {
        Fault_Recover_To_Monitor();
    }
    else
    {
        s_basic.fault = fault;
        (void)mp2980_clear_interrupt_status(&mp2980);
    }
}

/* Toggle the RUN LED at a given interval (call periodically from main loop). */
void LED_RUN(uint16_t time_ms)
{
    if (++s_basic.led_counter_ms > time_ms)
    {
        HAL_GPIO_TogglePin(LED_RUN_GPIO_Port, LED_RUN_Pin);
        s_basic.led_counter_ms = 0U;
    }
}

/* Register a key press event (call from GPIO EXTI interrupt handler). */
void Key_Get(uint16_t GPIO_Pin)
{
    KEY_id_t id = (GPIO_Pin == KEY_BACK_Pin) ? KEY_BACK :
                  (GPIO_Pin == KEY_NEXT_Pin) ? KEY_NEXT :
                  (GPIO_Pin == KEY_DONE_Pin) ? KEY_DONE :
                  (GPIO_Pin == KEY_PREV_Pin) ? KEY_PREV : KEY_MAX;

    if ((id != KEY_MAX) && (s_basic.key_counter_ms[id] == 0U))
    {
        s_basic.key_counter_ms[id] = DEBOUNCE_TIME_MS;
    }
}

/* Periodic key debounce and menu navigation. Call from main loop. */
void Key_Task(void)
{
    uint8_t i;

    if (s_basic.fault != FAULT_NONE)
    {
        return;
    }

    if (Key_Debounce(KEY_BACK, KEY_BACK_GPIO_Port, KEY_BACK_Pin) != 0U)
    {
        if (s_basic.voltage_menu.page == OLED_Page_Voltage)
        {
            s_basic.voltage_menu.page = OLED_Page_Monitor;
        }
        else
        {
            s_basic.voltage_menu.page = OLED_Page_Voltage;
            s_basic.voltage_menu.cursor = 0U;

            for (i = 0U; i < VOLTAGE_TABLE_COUNT; i++)
            {
                if (s_voltage_table_mv[i] == s_basic.voltage_menu.set_voltage_mv)
                {
                    s_basic.voltage_menu.cursor = i;
                    break;
                }
            }
        }
    }

    if (Key_Debounce(KEY_NEXT, KEY_NEXT_GPIO_Port, KEY_NEXT_Pin) != 0U)
    {
        if ((s_basic.voltage_menu.page == OLED_Page_Voltage) &&
            (s_basic.voltage_menu.cursor < (VOLTAGE_TABLE_COUNT - 1U)))
        {
            s_basic.voltage_menu.cursor++;
        }
    }

    if (Key_Debounce(KEY_DONE, KEY_DONE_GPIO_Port, KEY_DONE_Pin) != 0U)
    {
        if (s_basic.voltage_menu.page == OLED_Page_Voltage)
        {
            s_basic.voltage_menu.set_voltage_mv = s_voltage_table_mv[s_basic.voltage_menu.cursor];
            (void)MP2980_I2C_DMA_SetOutputVoltageMv(s_basic.voltage_menu.set_voltage_mv);
            s_basic.voltage_menu.page = OLED_Page_Monitor;
        }
    }

    if (Key_Debounce(KEY_PREV, KEY_PREV_GPIO_Port, KEY_PREV_Pin) != 0U)
    {
        if ((s_basic.voltage_menu.page == OLED_Page_Voltage) &&
            (s_basic.voltage_menu.cursor > 0U))
        {
            s_basic.voltage_menu.cursor--;
        }
    }
}

/* Update VIN and IMON readings from ADC raw values. Call after ADC conversion. */
void Analog_Read_Update(uint16_t vin_adc, uint16_t imon_adc)
{
    uint16_t imon_mv;
    uint16_t iout_ma;

    /* VIN ADC raw -> input voltage after divider. */
    s_basic.monitor.vin_v = (float)vin_adc / ADC_FULL_SCALE_COUNTS * ADC_VREF
                          * (VIN_DIVIDER_UPPER_K + VIN_DIVIDER_LOWER_K) / VIN_DIVIDER_LOWER_K;

    /* IMON ADC raw -> mV -> mA -> calibrated output current. */
    s_basic.monitor.iout_a = 0.0f;
    imon_mv = (uint16_t)((float)imon_adc / ADC_FULL_SCALE_COUNTS * ADC_VREF * UNIT_MILLI_SCALE);
    if (mp2980_convert_imon_mv_to_ma(&mp2980, imon_mv, &iout_ma) == MP2980_OK)
    {
        s_basic.monitor.iout_a = (float)IMON_Calibrate_Quadratic(iout_ma) / UNIT_MILLI_SCALE;
    }
}

/* Refresh the OLED display with current system state. Call from main loop. */
void Display_Update(void)
{
    uint16_t vout_mv;

    if (s_basic.fault != FAULT_NONE)
    {
        Fault_Display_Update();
        return;
    }

    if (s_basic.voltage_menu.page == OLED_Page_Voltage)
    {
        Voltage_Select_Update();
        return;
    }

    if (mp2980_get_output_voltage_mv(&mp2980, &vout_mv) == MP2980_OK)
    {
        s_basic.monitor.target_vout_v = (float)vout_mv / UNIT_MILLI_SCALE;
    }

    OLED_Clear();

    OLED_Printf(0, 0,  OLED_8X16, "MP2980 %5urpm  ", s_basic.fan.rpm);
    OLED_Printf(0, 16, OLED_8X16, "Vin: %7.4fV", s_basic.monitor.vin_v);
    OLED_Printf(0, 32, OLED_8X16, "Iout:%7.4fA", s_basic.monitor.iout_a);
    OLED_Printf(0, 48, OLED_8X16, "Vout:%7.4fV", s_basic.monitor.target_vout_v);

    OLED_Update();
}

/* Adjust fan PWM duty cycle based on output current. Call from main loop. */
void Fan_Duty_Update(void)
{
    float iout_a;
    float t;

    if (s_basic.fault != FAULT_NONE)
    {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, FAN_PWM_ARR);
        return;
    }

    iout_a = s_basic.monitor.iout_a;

    if (iout_a <= FAN_CURRENT_MIN_A)
    {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, FAN_PWM_MIN_COMPARE);
    }
    else if (iout_a >= FAN_CURRENT_MAX_A)
    {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, FAN_PWM_ARR);
    }
    else
    {
        t = (iout_a - FAN_CURRENT_MIN_A) / (FAN_CURRENT_MAX_A - FAN_CURRENT_MIN_A);
        __HAL_TIM_SET_COMPARE(&htim3,
                              TIM_CHANNEL_1,
                              FAN_PWM_MIN_COMPARE +
                              (uint16_t)(t * t * (float)FAN_PWM_COMPARE_RANGE));
    }
}

/* Update fan RPM from tachometer input capture. Call from main loop. */
void Fan_Tach_Update(void)
{
    uint32_t rpm;

    while (__HAL_TIM_GET_FLAG(&htim3, TIM_FLAG_CC2) != RESET)
    {
        __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_CC2);
        s_basic.fan.tach_pulses++;
    }

    if (++s_basic.fan.tach_timer_ms >= FAN_TACH_WINDOW_MS)
    {
        rpm = s_basic.fan.tach_pulses * 60000U /
              (FAN_PULSES_PER_REV * FAN_TACH_WINDOW_MS);

        s_basic.fan.tach_timer_ms = 0U;
        s_basic.fan.rpm = (rpm > 65535U) ? 65535U : (uint16_t)rpm;
        s_basic.fan.tach_pulses = 0U;
    }
}

/* MP2980 interrupt handler. Call from EXTI ISR when nINT pin asserts. */
void MP2980_Int_Handler(void)
{
    if (s_basic.fault == FAULT_NONE)
    {
        s_basic.fault = FAULT_PENDING;
        s_basic.fault_power_off_done = 0U;
    }
}

/* Periodic fault detection and recovery state machine. Call from main loop. */
void Fault_Task(void)
{
    Fault_Type_t fault;

    if (s_basic.fault == FAULT_NONE)
    {
        return;
    }

    if (s_basic.fault == FAULT_PENDING)
    {
        if (Fault_Read_Current(&fault) == 0U)
        {
            return;
        }

        s_basic.fault = fault;
        if (s_basic.fault == FAULT_NONE)
        {
            Fault_Recover_To_Monitor();
        }
        else
        {
            (void)mp2980_clear_interrupt_status(&mp2980);
        }
        return;
    }

    switch (s_fault_recovery_mode)
    {
    case FAULT_RECOVERY_AUTO_RETRY:
        Fault_AutoRetry_Task();
        break;

    case FAULT_RECOVERY_LATCH:
    default:
        Fault_Latch_Task();
        break;
    }
}
