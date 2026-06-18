/**
 * @file basic_function.h
 * @brief Top-level application functions for MP2980 OLED display and control.
 * @author LuoXiFNT
 * @date 2026-06-19
 * @lastModified 2026-06-19
 */

#ifndef BASIC_FUNCTION_H
#define BASIC_FUNCTION_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Toggle the RUN LED at a given interval (call from timer ISR). */
void LED_RUN(uint16_t time_ms);
/** @brief Register a key press event (call from GPIO EXTI ISR). */
void Key_Get(uint16_t GPIO_Pin);
/** @brief Periodic key debounce and menu navigation task. */
void Key_Task(void);
/** @brief Update VIN and current readings from ADC raw values. */
void Analog_Read_Update(uint16_t vin_adc, uint16_t imon_adc);
/** @brief Refresh the OLED display with current system state. */
void Display_Update(void);
/** @brief Adjust fan PWM duty cycle based on output current. */
void Fan_Duty_Update(void);
/** @brief Update fan RPM measurement from tachometer input capture. */
void Fan_Tach_Update(void);
/** @brief MP2980 interrupt handler (call from EXTI ISR on nINT pin). */
void MP2980_Int_Handler(void);
/** @brief Periodic fault detection and recovery state machine. */
void Fault_Task(void);

#ifdef __cplusplus
}
#endif

#endif /* BASIC_FUNCTION_H */
