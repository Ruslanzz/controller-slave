/**
  ******************************************************************************
  * @file    steering.c
  * @brief   Реализация управления катушками бортового поворота.
  *
  *          Профиль тока «рывок-удержание»: при необходимости включить катушку
  *          сначала подаётся полный ШИМ (рывок) на время tim1_chX_pulse, затем
  *          ток снижается до удержания (period_left/period_right). Состояние
  *          фазы хранится в coil.l/coil.r.
  *
  *          Полярность плеч встречная (DRV_OUTPUT_STAGE.md, проверено на
  *          железе): на IN_A сравнение 0 — верхний ключ открыт ПОЛНОСТЬЮ,
  *          PWM_PERIOD — закрыт. Поэтому «выключено» здесь всегда означает
  *          «сравнение верхнего плеча = PWM_PERIOD», а EN после старта не
  *          трогается: его снятие открывает верхний ключ на полную.
  ******************************************************************************
  */

#include "steering.h"
#include "config.h"
#include "bsp.h"
#include "thermal.h"

struct coil_status coil = {0, 0};

volatile int period_left  = 0;
volatile int period_right = 0;

volatile uint16_t oc_trips_left  = 0;
volatile uint16_t oc_trips_right = 0;

/* ===== Привязка каналов к железу ==========================================
 * Левый борт — DRV1: TIM4 CH1 = IN_A (верхнее плечо), CH2 = IN_B (нижнее),
 * ток на ADC CH5 (PA5). Правый борт — DRV2: CH3/CH4, ток на ADC CH6 (PA6).  */
typedef struct {
  uint32_t ch_a;      /* канал TIM4: верхнее плечо (задаёт ток)              */
  uint32_t ch_b;      /* канал TIM4: нижнее плечо                            */
  uint8_t  adc_idx;   /* индекс датчика тока в ADS_RES_BUFFER                */
} CoilHw;

static const CoilHw coil_hw[COIL_COUNT] = {
  { TIM_CHANNEL_1, TIM_CHANNEL_2, DRV1_CURRENT_IDX },
  { TIM_CHANNEL_3, TIM_CHANNEL_4, DRV2_CURRENT_IDX }
};

/* ===== Состояние измерения и защиты по току =============================== */
typedef struct {
  uint32_t zero_adc;    /* ноль датчика: измеренный или номинальный          */
  uint8_t  zero_valid;  /* 1 — калибровка прошла                             */
  uint32_t ceiling_ma;  /* потолок измерения при этом нуле, мА               */
  uint32_t oc_peak_ma;  /* действующий порог, мА                             */
  uint8_t  oc_enabled;  /* 0 — порог не помещается под потолок               */
  uint32_t ma_meas;     /* последний измеренный ток, мА (телеметрия)         */
  uint8_t  saturated;   /* показание упирается в потолок АЦП                 */
  uint32_t hits[COIL_OC_WINDOW_HITS];  /* кольцо отметок превышений          */
  uint8_t  head;
  uint8_t  count;
} CoilCurrent;

static CoilCurrent coil_i[COIL_COUNT];

uint32_t Steering_CalcPeriod(uint8_t value)
{
  uint32_t percentage = 100 - value;
  return (uint32_t)((PWM_PERIOD / 100) * percentage);
}

/* --------------------------------------------------------------------------
 * Тепловое ограничение тока УДЕРЖАНИЯ.
 *
 * Применяется в момент записи значения сравнения, а не при пересчёте команды:
 * так ограничение действует непрерывно и не зависит от того, когда с шины
 * пришла очередная интенсивность борта.
 *
 * Значение сравнения обратно интенсивности (PWM_PERIOD — выключено, 0 —
 * полный ток), поэтому «зажать» здесь означает НЕ ОПУСКАТЬ сравнение ниже
 * уровня, соответствующего COIL_THERMAL_LIMIT_PCT. Выключенное состояние
 * (PWM_PERIOD) ограничение не трогает — оно и так холодное.
 *
 * Фаза рывка проходит мимо этой функции намеренно (см. config.h): рывок
 * длится единицы миллисекунд и плату не греет, а без него муфта не входит
 * в зацепление.
 * -------------------------------------------------------------------------- */
static uint32_t Steering_HoldCompare(int period)
{
  uint32_t compare = (uint32_t)period;

  if (!Thermal_Limit()) {
    return compare;
  }

  uint32_t floor_cmp = Steering_CalcPeriod(COIL_THERMAL_LIMIT_PCT);
  return (compare < floor_cmp) ? floor_cmp : compare;
}

/* --------------------------------------------------------------------------
 * Безопасное исходное состояние и разрешение драйверов.
 *
 * ПОРЯДОК ПРИНЦИПИАЛЕН (DRV_OUTPUT_STAGE.md): сначала значения сравнения
 * выставляются в «закрыто» — до того, как ШИМ попадёт на ноги, иначе на плечи
 * ушли бы значения по умолчанию (ноль на верхнем плече = полный ток), — затем
 * запускается ШИМ, и только потом поднимается EN. Обратного порядка быть не
 * может: снятие EN открывает верхний ключ полностью, поэтому EN поднимается
 * ровно один раз за всё время работы прошивки.
 * -------------------------------------------------------------------------- */
void Steering_Init(void)
{
  for (uint8_t i = 0; i < COIL_COUNT; i++) {
    __HAL_TIM_SET_COMPARE(&htim4, coil_hw[i].ch_a, PWM_PERIOD);  /* закрыто   */
    __HAL_TIM_SET_COMPARE(&htim4, coil_hw[i].ch_b, 0);           /* закрыто   */

    coil_i[i].zero_adc   = DRV_ZERO_NOMINAL_ADC;
    coil_i[i].zero_valid = 0;
    coil_i[i].ceiling_ma = 0;
    coil_i[i].oc_peak_ma = COIL_OC_PEAK_MA;
    coil_i[i].oc_enabled = 0;
    coil_i[i].ma_meas    = 0;
    coil_i[i].saturated  = 0;
    coil_i[i].head       = 0;
    coil_i[i].count      = 0;
  }
}

void Steering_EnableDrivers(void)
{
  /* РОВНО ОДИН РАЗ за всё время работы прошивки — обратной операции нет. */
  HAL_GPIO_WritePin(GPIOA, DRV1_EN_A_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, DRV1_EN_B_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, DRV2_EN_A_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, DRV2_EN_B_Pin, GPIO_PIN_SET);
}

/* Отсчёты АЦП от нуля датчика -> миллиамперы. Масштаб выводится из
 * ИЗМЕРЕННОГО нуля (датчик ратиометричный), поэтому пересчёт верен и при
 * питании датчика 5 В, и при 3.3 В, и при делителе на выходе — вывод в
 * config.h.                                                                  */
static uint32_t Coil_AdcToMa(uint8_t i, uint32_t adc_delta)
{
  if (coil_i[i].zero_adc == 0) {
    return 0;
  }
  return (adc_delta * (uint32_t)DRV_ADC_FULL_SCALE_MA) / coil_i[i].zero_adc;
}

void Steering_CalibrateCurrentSensors(void)
{
  uint32_t sum[COIL_COUNT] = {0};

  /* Катушки в этот момент выключены (верхние плечи закрыты), EN уже поднят —
   * тока через датчики нет, и они показывают собственный ноль. Ждать «снятия
   * EN», как на узлах с обычным мостом, здесь нельзя: снятый EN означает
   * открытый верхний ключ, то есть запитанную катушку.                       */
  HAL_Delay(50);
  for (uint8_t s = 0; s < ACS_CAL_SAMPLES; s++) {
    for (uint8_t i = 0; i < COIL_COUNT; i++) {
      sum[i] += ADS_RES_BUFFER[coil_hw[i].adc_idx];
    }
    HAL_Delay(2);
  }

  for (uint8_t i = 0; i < COIL_COUNT; i++) {
    uint32_t zero = sum[i] / ACS_CAL_SAMPLES;

    if (zero >= ACS_CAL_MIN_ADC && zero <= ACS_CAL_MAX_ADC) {
      coil_i[i].zero_adc   = zero;
      coil_i[i].zero_valid = 1;
    } else {
      /* Датчик неисправен или не подключён: берём номинальный ноль, защиту
       * этого канала отключаем. Держать порог на сигнале, который мы сами
       * объявили недостоверным, значит гасить исправную катушку по неисправ-
       * ности измерения — а обездвиженный борт опаснее незащищённого КЗ,
       * которое ловит предохранитель.                                        */
      coil_i[i].zero_adc   = DRV_ZERO_NOMINAL_ADC;
      coil_i[i].zero_valid = 0;
    }

    /* Потолок измерения: выше 4095 отсчётов АЦП не видит ничего. */
    coil_i[i].ceiling_ma = (coil_i[i].zero_adc < 4095u)
                             ? Coil_AdcToMa(i, 4095u - coil_i[i].zero_adc) : 0u;

    coil_i[i].oc_peak_ma = COIL_OC_PEAK_MA;
    coil_i[i].oc_enabled = (uint8_t)(coil_i[i].zero_valid &&
                                     coil_i[i].ceiling_ma >=
                                       ((uint32_t)COIL_OC_PEAK_MA +
                                        (uint32_t)COIL_OC_MIN_HEADROOM_MA));
  }
}

/* --------------------------------------------------------------------------
 * Левый борт: TIM4 CH1/CH2, тайминг TIM1 CH1.
 * -------------------------------------------------------------------------- */
static void Steering_UpdateLeft(void)
{
  if (__HAL_TIM_GET_IT_SOURCE(&htim1, TIM_IT_CC1) != RESET) {
    return;  /* тайминг катушки уже активен */
  }

  if ((HAL_TIM_ReadCapturedValue(&htim4, TIM_CHANNEL_2) == 0) &&
      (period_left < PWM_PERIOD) && (coil.l == 0)) {
    /* Старт рывка: полный ток по второй полуобмотке. */
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, PWM_PERIOD);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
    coil.l = 1;
    BSP_TimerAdvanceCompare(&htim1, TIM_CHANNEL_1, tim1_ch1_pulse);
    HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_1);
  }

  if ((HAL_TIM_ReadCapturedValue(&htim4, TIM_CHANNEL_2) > 0) && (coil.l == 0)) {
    if (period_left == PWM_PERIOD) {
      /* Рывок в обратную сторону при полном запросе. */
      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, PWM_PERIOD);
      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
      coil.l = 2;
      BSP_TimerAdvanceCompare(&htim1, TIM_CHANNEL_1, tim1_ch1_pulse);
      HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_1);
    }
    if (period_left < PWM_PERIOD) {
      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, Steering_HoldCompare(period_left));
    }
  }
}

/* --------------------------------------------------------------------------
 * Правый борт: TIM4 CH3/CH4, тайминг TIM1 CH2.
 * -------------------------------------------------------------------------- */
static void Steering_UpdateRight(void)
{
  if (__HAL_TIM_GET_IT_SOURCE(&htim1, TIM_IT_CC2) != RESET) {
    return;
  }

  if ((HAL_TIM_ReadCapturedValue(&htim4, TIM_CHANNEL_4) == 0) &&
      (period_right < PWM_PERIOD) && (coil.r == 0)) {
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, PWM_PERIOD);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
    coil.r = 1;
    BSP_TimerAdvanceCompare(&htim1, TIM_CHANNEL_2, tim1_ch2_pulse);
    HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_2);
  }

  if ((HAL_TIM_ReadCapturedValue(&htim4, TIM_CHANNEL_4) > 0) && (coil.r == 0)) {
    if (period_right == PWM_PERIOD) {
      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, PWM_PERIOD);
      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);
      coil.r = 2;
      BSP_TimerAdvanceCompare(&htim1, TIM_CHANNEL_2, tim1_ch2_pulse);
      HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_2);
    }
    if (period_right < PWM_PERIOD) {
      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, Steering_HoldCompare(period_right));
    }
  }
}

/* --------------------------------------------------------------------------
 * Защита по току: только ВЕРХНИЙ порог, счёт превышений в окне.
 *
 * Обоснование обоих решений — в config.h. Коротко: ток однонаправленный,
 * поэтому нижний порог ловил бы не переток, а неисправность измерения (и
 * обездвиживал исправный борт по оборванному проводу к датчику); а выборки
 * АЦП садятся в случайные точки пульсации ШИМ, поэтому считать надо число
 * превышений в окне, а не валить канал по первой же выборке.
 * -------------------------------------------------------------------------- */

/* Зарегистрировать превышение и проверить, набралось ли их достаточно в окне.
 * Кольцо из COIL_OC_WINDOW_HITS отметок: после записи новой head указывает на
 * САМУЮ СТАРУЮ, поэтому условие срабатывания — «кольцо заполнено и самая
 * старая отметка не старше COIL_OC_WINDOW_MS».                               */
static uint8_t Coil_RegisterOverCurrent(uint8_t i, uint32_t now)
{
  coil_i[i].hits[coil_i[i].head] = now;
  coil_i[i].head = (uint8_t)((coil_i[i].head + 1) % COIL_OC_WINDOW_HITS);
  if (coil_i[i].count < COIL_OC_WINDOW_HITS) {
    coil_i[i].count++;
  }

  if (coil_i[i].count < COIL_OC_WINDOW_HITS) {
    return 0;
  }
  return ((now - coil_i[i].hits[coil_i[i].head]) <= COIL_OC_WINDOW_MS) ? 1 : 0;
}

static void Coil_Trip(uint8_t i)
{
  /* Штатное «выключено»: верхнее плечо ЗАКРЫТО (PWM_PERIOD), нижнее закрыто.
   * Записать сюда ноль нельзя — ноль на верхнем плече открывает ключ полностью
   * и подаёт на катушку полный ток вместо того, чтобы её обесточить.
   *
   * EN при этом не трогаем: его снятие даёт тот же полный ток (см. config.h).
   * Дедтайм-окно TIM1 продолжает отсчитываться, Steering_OnOcElapsed сбросит
   * coil.l/r штатно, и канал сам включится снова; при сохраняющемся замыкании
   * защита сработает опять.                                                  */
  __HAL_TIM_SET_COMPARE(&htim4, coil_hw[i].ch_a, PWM_PERIOD);
  __HAL_TIM_SET_COMPARE(&htim4, coil_hw[i].ch_b, 0);

  coil_i[i].head  = 0;
  coil_i[i].count = 0;

  if (i == 0) {
    if (oc_trips_left  < 0xFFFF) { oc_trips_left++;  }
  } else {
    if (oc_trips_right < 0xFFFF) { oc_trips_right++; }
  }
}

void Steering_CheckOvercurrent(void)
{
  static uint32_t sample_tick = 0;

  uint32_t now = HAL_GetTick();

  /* Собственный тик выборки: без него одно и то же значение буфера АЦП
   * попадало бы в счётчики защиты сотни раз (см. COIL_I_SAMPLE_MS).          */
  if ((now - sample_tick) < COIL_I_SAMPLE_MS) {
    return;
  }
  sample_tick = now;

  for (uint8_t i = 0; i < COIL_COUNT; i++) {
    uint32_t raw_u = ADS_RES_BUFFER[coil_hw[i].adc_idx];
    int32_t  diff  = (int32_t)raw_u - (int32_t)coil_i[i].zero_adc;

    /* Показание упёрлось в потолок АЦП: истинный ток больше измеренного. */
    coil_i[i].saturated = (uint8_t)(raw_u >= 4090u);
    coil_i[i].ma_meas   = (diff > 0) ? Coil_AdcToMa(i, (uint32_t)diff) : 0u;

    /* Канал проверяется, только пока он реально питает катушку: нижнее плечо
     * открыто (сравнение > 0) — так же определяет «включено» сам автомат.    */
    if (!coil_i[i].oc_enabled ||
        __HAL_TIM_GET_COMPARE(&htim4, coil_hw[i].ch_b) == 0) {
      coil_i[i].head  = 0;
      coil_i[i].count = 0;
      continue;
    }

    if (coil_i[i].ma_meas > coil_i[i].oc_peak_ma) {
      if (Coil_RegisterOverCurrent(i, now)) {
        Coil_Trip(i);
      }
    }
  }
}

void Steering_CheckCurrentDecay(void)
{
  /* Дедтайм активен (IT_CCx взведён) и рывок завершён (coil.x == 0): если ток
   * уже спал — снять блокировку досрочно. Ноль датчика берётся ИЗМЕРЕННЫЙ, а
   * зона задана в миллиамперах: с номинальными отсчётами смещение конкретного
   * датчика читалось бы как остаточный ток и дедтайм не снимался бы никогда.
   *
   * Порог односторонний по той же причине, что и в защите: отрицательное
   * отклонение означает неисправность измерения, а не ток в катушке.         */
  static const uint32_t it_flag[COIL_COUNT] = { TIM_IT_CC1, TIM_IT_CC2 };
  static const uint32_t tim1_ch[COIL_COUNT] = { TIM_CHANNEL_1, TIM_CHANNEL_2 };

  const int coil_phase[COIL_COUNT] = { coil.l, coil.r };

  for (uint8_t i = 0; i < COIL_COUNT; i++) {
    if (__HAL_TIM_GET_IT_SOURCE(&htim1, it_flag[i]) == RESET || coil_phase[i] != 0) {
      continue;
    }

    int32_t  diff = (int32_t)ADS_RES_BUFFER[coil_hw[i].adc_idx] -
                    (int32_t)coil_i[i].zero_adc;
    uint32_t ma   = (diff > 0) ? Coil_AdcToMa(i, (uint32_t)diff) : 0u;

    if (ma < (uint32_t)COIL_DECAY_BAND_MA) {
      HAL_TIM_OC_Stop_IT(&htim1, tim1_ch[i]);
      __HAL_TIM_CLEAR_IT(&htim1, it_flag[i]);
    }
  }
}

/* ========================================================================== */
void Steering_GetCurrentStatus(uint8_t index, CoilCurrentStatus *out)
{
  if (index >= COIL_COUNT || out == 0) {
    return;
  }

  out->ma_meas    = (uint16_t)((coil_i[index].ma_meas > 0xFFFFu)
                               ? 0xFFFFu : coil_i[index].ma_meas);
  out->zero_adc   = (uint16_t)coil_i[index].zero_adc;
  out->ceiling_ma = (uint16_t)((coil_i[index].ceiling_ma > 0xFFFFu)
                               ? 0xFFFFu : coil_i[index].ceiling_ma);
  out->oc_peak_ma = (uint16_t)(coil_i[index].oc_enabled
                               ? coil_i[index].oc_peak_ma : 0u);
  out->zero_valid = coil_i[index].zero_valid;
  out->oc_enabled = coil_i[index].oc_enabled;
  out->saturated  = coil_i[index].saturated;
  out->trips      = (index == 0) ? oc_trips_left : oc_trips_right;
}

void Steering_Update(void)
{
  Steering_UpdateLeft();
  Steering_UpdateRight();
}

void Steering_OnOcElapsed(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM1) {
    return;
  }

  if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
    __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_CC1);
    if (coil.l == 1) {
      /* Конец рывка -> переход на удержание. */
      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, Steering_HoldCompare(period_left));
      coil.l = 0;
      HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_1);
    } else if (coil.l == 2) {
      coil.l = 0;
      HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_1);
    }
  }

  if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2) {
    __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_CC2);
    if (coil.r == 1) {
      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, Steering_HoldCompare(period_right));
      coil.r = 0;
      HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_2);
    } else if (coil.r == 2) {
      coil.r = 0;
      HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_2);
    }
  }
}
