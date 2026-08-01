/**
  ******************************************************************************
  * @file    can_bus.c
  * @brief   Обмен по шине CAN — ведомый узел.
  *
  *          Приём (FIFO0) кадров ведущего (device_id 0x01):
  *            BASE_CONTROL — интенсивности катушек заднего борта;
  *            BASE_COMP    — рычаги ведущего → реле указателей поворота/стопа;
  *            BASE_AKPP    — селектор → реле фонаря заднего хода.
  *          Расширенные (29-бит) кадры — трафик VESC, игнорируются.
  *
  *          Передача: периодический кадр BASE_COMP с состоянием собственных
  *          дискретных входов (телеметрия для диагностики).
  ******************************************************************************
  */

#include "can_bus.h"
#include "config.h"
#include "bsp.h"
#include "io.h"
#include "steering.h"
#include "thermal.h"

/* Заголовки и буферы передачи/приёма. */
static CAN_TxHeaderTypeDef TxHeader_Std;
static uint8_t  TxData_Std[8];

volatile CAN_Debug_t can_debug = {0};
volatile uint32_t    can_last_control_tick = 0;

/* ========================================================================== */
void CanBus_Start(void)
{
  HAL_CAN_Start(&hcan);
  HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}

uint32_t CanBus_GenerateStdId(uint8_t dev_id, uint8_t base_index,
                              uint8_t parameter_index)
{
  return ((uint32_t)dev_id << 8) | (uint32_t)(base_index + parameter_index);
}

void CanBus_SendStd(uint32_t std_id, uint8_t *data, uint8_t length)
{
  TxHeader_Std.StdId = std_id;
  TxHeader_Std.ExtId = 0x00;
  TxHeader_Std.IDE   = CAN_ID_STD;
  TxHeader_Std.RTR   = CAN_RTR_DATA;
  TxHeader_Std.DLC   = length;

  for (uint8_t i = 0; i < length; i++) {
    TxData_Std[i] = data[i];
  }
  for (uint8_t i = length; i < 8; i++) {
    TxData_Std[i] = 0x00;
  }

  uint32_t mailbox;
  HAL_StatusTypeDef result = HAL_CAN_AddTxMessage(&hcan, &TxHeader_Std, TxData_Std, &mailbox);

  switch (result) {
    case HAL_OK:
      can_debug.hal_ok++;
      break;
    case HAL_ERROR:
      can_debug.hal_error++;
      can_debug.last_error_code = result;
      can_debug.last_error_mailbox = mailbox;
      break;
    case HAL_BUSY:
      can_debug.hal_busy++;
      can_debug.last_error_code = result;
      break;
    case HAL_TIMEOUT:
      can_debug.hal_timeout++;
      can_debug.last_error_code = result;
      break;
  }
}

/* --------------------------------------------------------------------------
 * Периодическая отправка своего состояния: кадр comp (дискретные входы) и,
 * через тик, телеметрия тока катушек.
 *
 * Телеметрия тока нужна не для красоты: защита по току может честно отключить
 * себя (неправдоподобный ноль датчика либо порог, не помещающийся под потолок
 * измерения), и узнать об этом можно только отсюда — молча незащищённый канал
 * выглядит точно так же, как защищённый.
 *
 * Кадры BASE_DEBUG, все слова LE16:
 *   0x2A1 — левый борт (L1):  ток мА, ноль АЦП, действующий порог мА,
 *                             флаги, срабатываний;
 *   0x2A2 — правый борт (L2): то же;
 *   0x2A3 — тепловая защита: температуры обоих датчиков и ДЕЙСТВУЮЩИЕ пороги.
 * Байт флагов: бит 0 — ноль откалиброван, бит 1 — защита включена,
 * бит 2 — показание упирается в потолок АЦП.
 * -------------------------------------------------------------------------- */
static void CanBus_SendCoilCurrentFrame(uint8_t index)
{
  CoilCurrentStatus st = {0};

  Steering_GetCurrentStatus(index, &st);

  uint8_t flags = (uint8_t)((st.zero_valid ? 0x01 : 0) |
                            (st.oc_enabled ? 0x02 : 0) |
                            (st.saturated  ? 0x04 : 0));

  uint8_t data[8] = {
    (uint8_t)(st.ma_meas    & 0xFF), (uint8_t)(st.ma_meas    >> 8),
    (uint8_t)(st.zero_adc   & 0xFF), (uint8_t)(st.zero_adc   >> 8),
    (uint8_t)(st.oc_peak_ma & 0xFF), (uint8_t)(st.oc_peak_ma >> 8),
    flags,
    (uint8_t)((st.trips > 255) ? 255 : st.trips)
  };

  CanBus_SendStd(CanBus_GenerateStdId(device_id, BASE_DEBUG, (uint8_t)(index + 1)),
                 data, 8);
}

/* Тепловая защита: температуры обоих датчиков и ДЕЙСТВУЮЩИЕ пороги.
 *
 * Пороги передаются потому, что они переменные: их можно менять на ходу
 * (Thermal_SetTripC), и без телеметрии нельзя было бы узнать, какой порог
 * сейчас реально действует. Байты:
 *   [0] температура датчика 1, °C (знаковая; -127 — датчик негоден);
 *   [1] температура датчика 2, °C;
 *   [2] порог срабатывания, °C;      [3] порог возврата, °C;
 *   [4] флаги: бит 0/1 — датчик 1/2 годен, бит 2/3 — датчик 1/2 подтвердил
 *       перегрев, бит 4 — ограничение по перегреву активно, бит 5 — оба
 *       датчика негодны (защищать нечем);
 *   [5] счётчик восстановлений испорченной пары порогов.
 */
static void CanBus_SendThermalFrame(void)
{
  ThermalStatus th = {0};

  Thermal_GetStatus(&th);

  uint8_t flags = (uint8_t)((th.valid[0]  ? 0x01 : 0) |
                            (th.valid[1]  ? 0x02 : 0) |
                            (th.over[0]   ? 0x04 : 0) |
                            (th.over[1]   ? 0x08 : 0) |
                            (th.limit     ? 0x10 : 0) |
                            (th.no_sensor ? 0x20 : 0));

  uint8_t data[6] = {
    (uint8_t)(int8_t)th.temp_c[0],
    (uint8_t)(int8_t)th.temp_c[1],
    (uint8_t)(int8_t)th.trip_c,
    (uint8_t)(int8_t)th.clear_c,
    flags,
    (uint8_t)((th.bad_writes > 255) ? 255 : th.bad_writes)
  };

  CanBus_SendStd(CanBus_GenerateStdId(device_id, BASE_DEBUG,
                                      (uint8_t)(COIL_COUNT + 1)), data, 6);
}

void CanBus_TxTask(void)
{
  static uint8_t phase = 0;

  if (phase == 0) {
    uint8_t data_comp[8];
    for (uint8_t i = 0; i < 8; i++) {
      data_comp[i] = IO_ReadPin(comp[i]);
    }
    CanBus_SendStd(CanBus_GenerateStdId(device_id, BASE_COMP, COMP_COUNT), data_comp, 8);
  } else if (phase <= COIL_COUNT) {
    CanBus_SendCoilCurrentFrame((uint8_t)(phase - 1));
  } else {
    CanBus_SendThermalFrame();
  }

  phase = (uint8_t)((phase + 1) % (2 + COIL_COUNT));
}

/* --------------------------------------------------------------------------
 * Приём кадров ведущего.
 * -------------------------------------------------------------------------- */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr)
{
  CAN_RxHeaderTypeDef RxHeader;
  uint8_t RxData[8];

  if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK) {
    return;
  }
  if (RxHeader.IDE == CAN_ID_EXT) {
    return;  /* расширенные кадры — обмен ведущего с VESC, не наш трафик */
  }

  uint32_t stdid           = RxHeader.StdId;
  uint8_t  std_device_id   = (stdid >> 8) & 0xFF;
  uint8_t  parameter_index = stdid & 0xFF;

  if (std_device_id != MASTER_DEVICE_ID) {
    return;
  }

  /* Интенсивности катушек: кадр {f_r, f_l, b_r, b_l}. Ведомый берёт задние
   * борта b_r/b_l. Соответствие каналов сохранено как в исходной прошивке
   * povorot: b_r -> левый канал ведомого, b_l -> правый (задний редуктор
   * установлен зеркально относительно переднего).                            */
  if (parameter_index == BASE_CONTROL + CONTROL_COUNT) {
    period_left  = Steering_CalcPeriod(RxData[2]);   /* b_r */
    period_right = Steering_CalcPeriod(RxData[3]);   /* b_l */
    can_last_control_tick = HAL_GetTick();
  }

  /* Рычаги ведущего -> светотехника: comp[0] — левый, comp[1] — правый.
   * Оба нажаты — стоп-сигнал (поворотники гасятся).                          */
  else if (parameter_index == BASE_COMP + COMP_COUNT) {
    uint8_t left_turn  = RxData[0];
    uint8_t right_turn = RxData[1];

    if (left_turn && right_turn) {
      IO_RelayOn(RELAY_STOP);
      IO_RelayOff(RELAY_TURN_LEFT);
      IO_RelayOff(RELAY_TURN_RIGHT);
    } else {
      IO_RelayOff(RELAY_STOP);
      if (left_turn)  { IO_RelayOn(RELAY_TURN_LEFT);  } else { IO_RelayOff(RELAY_TURN_LEFT);  }
      if (right_turn) { IO_RelayOn(RELAY_TURN_RIGHT); } else { IO_RelayOff(RELAY_TURN_RIGHT); }
    }
  }

  /* Селектор АКПП ведущего -> фонарь заднего хода. */
  else if (parameter_index == BASE_AKPP + AKPP_COUNT) {
    if (RxData[0] == 'R') {
      IO_RelayOn(RELAY_REVERSE);
    } else {
      IO_RelayOff(RELAY_REVERSE);
    }
  }
}

/* --------------------------------------------------------------------------
 * Защита от потери связи с ведущим.
 * -------------------------------------------------------------------------- */
void CanBus_CheckTimeout(void)
{
  if ((HAL_GetTick() - can_last_control_tick) > CAN_CONTROL_TIMEOUT_MS) {
    /* Катушки — в свободный ход (значение "выключено" = PWM_PERIOD),
     * дальше их штатно погасит автомат Steering_Update.                     */
    period_left  = PWM_PERIOD;
    period_right = PWM_PERIOD;

    IO_RelayOff(RELAY_TURN_LEFT);
    IO_RelayOff(RELAY_TURN_RIGHT);
  }
}
