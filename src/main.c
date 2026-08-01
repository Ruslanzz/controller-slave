/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Точка входа и главный цикл — ВЕДОМЫЙ узел (slave).
  *
  *  Ведомый управляет катушками заднего редуктора и реле светотехники по
  *  CAN-командам ведущего (device_id 0x01). Собственных органов управления,
  *  автомата режимов и мотора складывания у него нет. Периодически шлёт
  *  телеметрию своих дискретных входов.
  *
  *  Модули: bsp, io, steering, can_bus.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "bsp.h"
#include "config.h"
#include "io.h"
#include "steering.h"
#include "thermal.h"
#include "can_bus.h"

/**
  * @brief  The application entry point.
  */
int main(void)
{
  BSP_Init();

  HAL_ADCEx_Calibration_Start(&hadc1);

  /* Вывести трансивер CAN из режима ожидания и запустить шину с приёмом. */
  HAL_GPIO_WritePin(GPIOA, CAN_STB_Pin, GPIO_PIN_RESET);
  CanBus_Start();

  /* ПОРЯДОК ЗДЕСЬ ПРИНЦИПИАЛЕН, и причина — в особенности каскада
   * (DRV_OUTPUT_STAGE.md, раздел про ловушку с EN):
   *
   *   1) Steering_Init выставляет значения сравнения в «закрыто» — ДО того,
   *      как ШИМ попадёт на ноги, иначе на плечи ушли бы значения по
   *      умолчанию, а ноль на верхнем плече означает полный ток в катушке;
   *   2) ШИМ запускается;
   *   3) и только теперь поднимается EN — один раз за всё время работы.
   *
   * Обратного порядка быть не может: EN нельзя поднимать раньше, чем на плечах
   * окажутся рабочие значения сравнения, и нельзя снимать после — снятие EN
   * открывает верхний P-канальный ключ ПОЛНОСТЬЮ, а записи в регистры
   * сравнения перестают на что-либо влиять.                                  */
  Steering_Init();
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
  Steering_EnableDrivers();
  period_left  = PWM_PERIOD;
  period_right = PWM_PERIOD;

  /* TIM1: база + канал CH3 — периодический тик отправки телеметрии. */
  HAL_TIM_Base_Start(&htim1);
  HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_3);

  /* Запуск непрерывного измерения АЦП по DMA (8 каналов): датчики тока
   * катушек (NSM2012 на CH5/CH6) и температуры. */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)ADS_RES_BUFFER, 8);

  /* Ноль датчиков тока снимается при ПОДНЯТОМ EN и закрытых верхних плечах:
   * тока через катушки нет. Ждать «снятия EN», как это делается на узлах с
   * обычным мостом, здесь нельзя — снятый EN означает открытый ключ. */
  Steering_CalibrateCurrentSensors();

  /* Тепловая защита платы по двум датчикам. Пороги отсюда — только начальные:
   * действующие лежат в temp_trip_adc/temp_clear_adc и меняются на ходу. */
  Thermal_Init();

  /* Общее реле питания. */
  IO_RelayOn(RELAY_POWER);

  while (1)
  {
    CanBus_CheckTimeout();          /* потеря связи -> катушки в свободный ход */
    Thermal_Update();               /* перегрев платы -> зажать ток удержания  */
    Steering_CheckOvercurrent();    /* переток -> аварийный сброс ШИМ          */
    Steering_CheckCurrentDecay();   /* досрочное снятие дедтайма по спаду тока */
    Steering_Update();              /* профиль "рывок-удержание" катушек       */
  }
}

/* ==========================================================================
 * Колбэки и обработчики прерываний прикладного уровня.
 * ========================================================================== */

/** Прерывание сравнения TIM1. */
void TIM1_CC_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim1);
}

/** Диспетчер событий Output Compare TIM1 по каналам. */
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM1) {
    return;
  }

  switch (htim->Channel) {
    case HAL_TIM_ACTIVE_CHANNEL_1:
    case HAL_TIM_ACTIVE_CHANNEL_2:
      Steering_OnOcElapsed(htim);
      break;

    case HAL_TIM_ACTIVE_CHANNEL_3:
      /* Периодическая отправка телеметрии и перепланирование тика. */
      CanBus_TxTask();
      BSP_TimerAdvanceCompare(&htim1, TIM_CHANNEL_3, tim1_ch3_pulse);
      break;

    default:
      /* CH4 ведомым не используется. */
      break;
  }
}
