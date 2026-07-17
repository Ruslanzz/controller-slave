/**
  ******************************************************************************
  * @file    config.h
  * @brief   Центральная конфигурация прошивки — ВЕДОМЫЙ узел (slave).
  *
  *          Ведомый управляет катушками заднего редуктора и реле
  *          светотехники по CAN-командам ведущего (device_id 0x01).
  *          Собственных органов управления и мотора складывания у него нет.
  *
  *          Роль узла задаётся составом сборки: ведущий и ведомый собираются
  *          из отдельных репозиториев (controller-master / controller-slave).
  ******************************************************************************
  */

#ifndef __CONFIG_H
#define __CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ===== Идентификация узла на шине CAN ====================================== */
extern uint8_t device_id;            /* этот узел: 0x02                        */
#define MASTER_DEVICE_ID 0x01        /* ведущий узел — источник команд         */

/* ===== Катушки поворота (ШИМ на TIM4) ===================================== */
#define PWM_PERIOD     20000 /* период ШИМ катушек (отсчёты TIM4)            */

/* ===== Датчики тока катушек (ACS724LLCTR-20AU, питание 3.3 В) ============ */
/* Нулевой ток: Vout = VCC/2 = 1.65 В → ADC = 4095×1.65/3.3 ≈ 2047.       */
/* Чувствительность при 3.3 В: 66 мВ/А (100 мВ/А × 3.3/5).                 */
/* Пороги рассчитаны по формуле: ADC = (1.65 ± I × 0.066) / 3.3 × 4095.    */
#define ACS724_ZERO_ADC         2047  /* АЦП при нулевом токе               */
#define ACS724_ZERO_BAND_ADC     100  /* зона нуля (±1.2 А — шум + запас)   */
#define COIL_OVERCURRENT_ADC_HI 2868  /* +10 А → аварийное отключение ШИМ   */
#define COIL_OVERCURRENT_ADC_LO 1228  /* −10 А → аварийное отключение ШИМ   */

/* Индексы в ADS_RES_BUFFER для датчиков тока (ADC CH5/CH6 = PA5/PA6).      */
#define DRV1_CURRENT_IDX  4
#define DRV2_CURRENT_IDX  5

/* ===== Защита при потере связи с ведущим ================================== */
/* Если кадр BASE_CONTROL от ведущего не приходит дольше таймаута — катушки
 * отключаются (свободный ход заднего борта), реле поворотников гасятся.
 * Ведущий шлёт цикл из 4 кадров с тиком TIM1 CH3 (20 мс) → период кадра
 * control ≈ 80 мс; таймаут 500 мс покрывает ~6 пропусков подряд.           */
#define CAN_CONTROL_TIMEOUT_MS 500

/* ===== Адресация прикладных CAN-сообщений ================================= */
/* StdId = (device_id << 8) | (BASE_* + index).                              */
#define BASE_RELAY      0x00
#define BASE_ADC1       0x10
#define BASE_ADC2       0x20
#define BASE_CONTROL    0x30
#define BASE_COMP       0x40
#define BASE_RELAY_OUT  0x50
#define BASE_AKPP       0x60

#define RELAY_COUNT     5
#define ADC1_COUNT      2
#define ADC2_COUNT      2
#define CONTROL_COUNT   1
#define COMP_COUNT      1
#define RELAY_OUT_COUNT 1
#define AKPP_COUNT      1

/* ===== Назначение реле ведомого узла ====================================== */
/* Индексы массива relay[] (см. io.c). Семантика — светотехника задней части. */
#define RELAY_TURN_LEFT   0  /* левый указатель поворота                     */
#define RELAY_TURN_RIGHT  1  /* правый указатель поворота                    */
#define RELAY_REVERSE     2  /* фонарь заднего хода (селектор 'R')           */
#define RELAY_STOP        3  /* стоп-сигнал (оба рычага нажаты)              */
#define RELAY_POWER       4  /* общее реле питания (включается при старте)   */

#ifdef __cplusplus
}
#endif

#endif /* __CONFIG_H */
