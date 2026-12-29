/* Everything that touches the STM32G474. See hw.h.
 *
 *   PA8  PWM_H     HRTIM output TA1     PA1  VOUT_SNS  ADC1 channel 2 and comparator 1 (overvoltage)
 *   PA9  PWM_L     HRTIM output TA2     PA7  ISENSE    ADC2 channel 4 and comparator 2 (overcurrent)
 *   PA10 DRV_EN                         PA0  VIN_SNS   ADC2 channel 1
 *   PC6  run LED, PC7 fault LED         PC0  TEMP      ADC2 channel 6
 *   PC10, PC11     serial console       PC12 USB voltage present
 *   PA4, PA5, PB0  debug outputs        PF0, PF1  24 MHz crystal
 *
 * PB10, PB11, PB13 and PB14 are not connected and are held low: toggling them disturbs the 2.9 V reference
 * (ST errata sheet ES0430, 2.8.1).
 */
#include "hw.h"
#include "buffers.h"
#include "design_params.h"
#include "stm32g4xx.h"
#include "stm32g4xx_ll_adc.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_comp.h"
#include "stm32g4xx_ll_dac.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_hrtim.h"
#include "stm32g4xx_ll_iwdg.h"
#include "stm32g4xx_ll_pwr.h"
#include "stm32g4xx_ll_rcc.h"
#include "stm32g4xx_ll_system.h"
#include "stm32g4xx_ll_usart.h"

#define SYSCLK   170000000u
#define VREF_MV  2900u
#define OUTPUTS  (LL_HRTIM_OUTPUT_TA1 | LL_HRTIM_OUTPUT_TA2)
#define FLT_OC   LL_HRTIM_FAULT_1              /* comparator 2 (RM0440, HRTIM fault inputs) */
#define FLT_OV   LL_HRTIM_FAULT_4              /* comparator 1 */
#define STEP_NS_NUM 1000u                      /* HRTIM counts to ns: x 1000 / 5440 */
#define STEP_NS_DEN 5440u

loop_t loop;

static volatile sums_t sums;
static volatile uint32_t fast_trip;
static volatile uint32_t worst_counts, late;
static record_t record;
static volatile uint8_t dac_signal[2] = { 0, 1 };
static uint32_t ref_ppt, rail_mv, reset_flags, crash_pc, crash_cfsr;
static uint8_t crystal_lost;
static uint8_t crystal;

volatile uint32_t hw_ms;

/* Survives a reset: where the last crash happened. */
static __attribute__((section(".noinit"))) struct { uint32_t magic, pc, cfsr; } crash;
#define CRASHED 0xDEADC0DEu
#define NO_CRYSTAL 0xDEADC10Cu

/* ---------------------------------------------------------------- clocks */

static int wait_for(uint32_t (*ready)(void), uint32_t loops)
{
  while (!ready()) if (loops-- == 0) return 0;
  return 1;
}

static void delay_us(uint32_t us)
{
  uint32_t t = DWT->CYCCNT;
  while (DWT->CYCCNT - t < us * (SYSCLK / 1000000u)) { }
}

/* 170 MHz from the 24 MHz crystal. If the crystal does not start, use the internal 16 MHz clock, so that
 * a board with a bad crystal can still be debugged. (Sequence from ST's STM32CubeG4 examples.) */
static void clock_init(void)
{
  LL_FLASH_EnablePrefetch();
  LL_FLASH_SetLatency(LL_FLASH_LATENCY_4);
  while (LL_FLASH_GetLatency() != LL_FLASH_LATENCY_4) { }
  LL_PWR_EnableRange1BoostMode();

  LL_RCC_HSE_Enable();
  crystal = (uint8_t)wait_for(LL_RCC_HSE_IsReady, 400000u);          /* about 0.1 s at 16 MHz; it needs a few ms */
  if (crystal) {
    LL_RCC_HSE_EnableCSS();                    /* losing the clock shuts the PWM outputs off */
    LL_RCC_PLL_ConfigDomain_SYS(LL_RCC_PLLSOURCE_HSE, LL_RCC_PLLM_DIV_6, 85, LL_RCC_PLLR_DIV_2);
  } else {
    LL_RCC_HSE_Disable();
    LL_RCC_PLL_ConfigDomain_SYS(LL_RCC_PLLSOURCE_HSI, LL_RCC_PLLM_DIV_4, 85, LL_RCC_PLLR_DIV_2);
  }
  LL_RCC_PLL_EnableDomain_SYS();
  LL_RCC_PLL_Enable();
  while (!LL_RCC_PLL_IsReady()) { }
  LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_2);                       /* step up in two stages, at least 1 us */
  LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL);
  while (LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PLL) { }
  for (volatile uint32_t i = 0; i < 200; i++) { }
  LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
  LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_1);
  LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);
}

/* ------------------------------------------------------------------ pins */

static void pin(GPIO_TypeDef *port, uint32_t mask, uint32_t mode, uint32_t af)
{
  for (uint32_t i = 0; i < 16; i++) {
    uint32_t p = 1u << i;
    if (!(mask & p)) continue;
    LL_GPIO_SetPinPull(port, p, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinSpeed(port, p, LL_GPIO_SPEED_FREQ_HIGH);
    LL_GPIO_SetPinOutputType(port, p, LL_GPIO_OUTPUT_PUSHPULL);
    if (mode == LL_GPIO_MODE_ALTERNATE) {
      if (i < 8) LL_GPIO_SetAFPin_0_7(port, p, af);
      else LL_GPIO_SetAFPin_8_15(port, p, af);
    }
    LL_GPIO_SetPinMode(port, p, mode);
  }
}

static void pins_init(void)
{
  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA | LL_AHB2_GRP1_PERIPH_GPIOB | LL_AHB2_GRP1_PERIPH_GPIOC);
  LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_10);
  pin(GPIOA, LL_GPIO_PIN_10, LL_GPIO_MODE_OUTPUT, 0);                /* gate driver off, first of all */
  pin(GPIOA, LL_GPIO_PIN_0 | LL_GPIO_PIN_1 | LL_GPIO_PIN_4 | LL_GPIO_PIN_5 | LL_GPIO_PIN_7, LL_GPIO_MODE_ANALOG, 0);
  pin(GPIOC, LL_GPIO_PIN_0, LL_GPIO_MODE_ANALOG, 0);
  LL_GPIO_ResetOutputPin(GPIOC, LL_GPIO_PIN_6 | LL_GPIO_PIN_7);
  pin(GPIOC, LL_GPIO_PIN_6 | LL_GPIO_PIN_7, LL_GPIO_MODE_OUTPUT, 0);
  pin(GPIOC, LL_GPIO_PIN_12, LL_GPIO_MODE_INPUT, 0);
  pin(GPIOB, LL_GPIO_PIN_0, LL_GPIO_MODE_OUTPUT, 0);
  LL_GPIO_ResetOutputPin(GPIOB, LL_GPIO_PIN_10 | LL_GPIO_PIN_11 | LL_GPIO_PIN_13 | LL_GPIO_PIN_14);
  pin(GPIOB, LL_GPIO_PIN_10 | LL_GPIO_PIN_11 | LL_GPIO_PIN_13 | LL_GPIO_PIN_14, LL_GPIO_MODE_OUTPUT, 0);
  pin(GPIOC, LL_GPIO_PIN_10 | LL_GPIO_PIN_11, LL_GPIO_MODE_ALTERNATE, LL_GPIO_AF_7);
  LL_GPIO_SetPinPull(GPIOC, LL_GPIO_PIN_11, LL_GPIO_PULL_UP);        /* an open serial input must stay quiet */
}

/* ---------------------------------------------------------------- serial */

#define TX_LEN 4096u
static char tx[TX_LEN];
static volatile uint32_t tx_in, tx_out;
static rx_t rx;

static void serial_init(void)
{
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_USART3);
  LL_USART_SetBaudRate(USART3, SYSCLK, LL_USART_PRESCALER_DIV1, LL_USART_OVERSAMPLING_16, 115200);
  LL_USART_SetTransferDirection(USART3, LL_USART_DIRECTION_TX_RX);
  LL_USART_Enable(USART3);
  LL_USART_EnableIT_RXNE_RXFNE(USART3);
  NVIC_SetPriority(USART3_IRQn, 8);
  NVIC_EnableIRQ(USART3_IRQn);
}

void USART3_IRQHandler(void)
{
  if (LL_USART_IsActiveFlag_RXNE_RXFNE(USART3)) rx_put(&rx, (char)LL_USART_ReceiveData8(USART3));
  if (LL_USART_IsActiveFlag_ORE(USART3)) { LL_USART_ClearFlag_ORE(USART3); rx.lost = 1; }    /* the next one was lost */
  if (LL_USART_IsEnabledIT_TXE_TXFNF(USART3) && LL_USART_IsActiveFlag_TXE_TXFNF(USART3)) {
    if (tx_in != tx_out) { LL_USART_TransmitData8(USART3, (uint8_t)tx[tx_out % TX_LEN]); tx_out++; }
    else LL_USART_DisableIT_TXE_TXFNF(USART3);
  }
}

void hw_putc(char c)
{
  if (tx_in - tx_out >= TX_LEN) return;
  tx[tx_in % TX_LEN] = c;
  tx_in++;
  __disable_irq();
  LL_USART_EnableIT_TXE_TXFNF(USART3);
  __enable_irq();
}

int hw_getc(void) { return rx_get(&rx); }

int hw_tx_room(void) { return (int)(TX_LEN - (tx_in - tx_out)); }

/* ---------------------------------------------------- reference and ADCs */

static void adc_on(ADC_TypeDef *adc)
{
  LL_ADC_DisableDeepPowerDown(adc);
  LL_ADC_EnableInternalRegulator(adc);
  delay_us(100);
  LL_ADC_StartCalibration(adc, LL_ADC_SINGLE_ENDED);
  while (LL_ADC_IsCalibrationOnGoing(adc)) { }
  delay_us(10);
  LL_ADC_ClearFlag_ADRDY(adc);
  LL_ADC_Enable(adc);
  while (!LL_ADC_IsActiveFlag_ADRDY(adc)) { }
}

static uint32_t measure(uint32_t channel)
{
  uint32_t sum = 0;
  LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, channel);
  LL_ADC_SetChannelSamplingTime(ADC1, channel, LL_ADC_SAMPLINGTIME_640CYCLES_5);
  for (int i = 0; i < 17; i++) {
    LL_ADC_REG_StartConversion(ADC1);
    while (!LL_ADC_IsActiveFlag_EOC(ADC1)) { }
    uint32_t v = LL_ADC_REG_ReadConversionData12(ADC1);
    if (i) sum += v;                           /* the first one after switching channels is thrown away */
  }
  return sum;                                  /* 16 readings */
}

/* The 2.9 V reference comes from the chip's own buffer and is checked against its band gap, using the
 * factory reading. A short from VREF+ to the 3.3 V pin beside it would shift every voltage by 14 %. */
static void analog_init(void)
{
  LL_VREFBUF_SetVoltageScaling(LL_VREFBUF_VOLTAGE_SCALE2);
  LL_VREFBUF_DisableHIZ();
  LL_VREFBUF_Enable();
  int ok = wait_for(LL_VREFBUF_IsVREFReady, 1000000u);
  delay_us(2000);

  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_ADC12);
  LL_ADC_SetCommonClock(ADC12_COMMON, LL_ADC_CLOCK_SYNC_PCLK_DIV4);  /* 42.5 MHz */
  LL_ADC_SetCommonPathInternalCh(ADC12_COMMON, LL_ADC_PATH_INTERNAL_VREFINT | LL_ADC_PATH_INTERNAL_VBAT);
  adc_on(ADC1);
  adc_on(ADC2);
  LL_ADC_REG_SetTriggerSource(ADC1, LL_ADC_REG_TRIG_SOFTWARE);
  LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_DISABLE);
  uint32_t code = measure(LL_ADC_CHANNEL_VREFINT);                   /* x 16 */
  if (ok && code > 1000u) ref_ppt = (uint32_t)(*VREFINT_CAL_ADDR) * VREFINT_CAL_VREF * 160u / (code * (VREF_MV / 100u));
  rail_mv = measure(LL_ADC_CHANNEL_VBAT) * 3u * VREF_MV / 65536u;    /* VBAT is wired to 3.3 V; one third is measured */
  LL_ADC_SetCommonPathInternalCh(ADC12_COMMON, LL_ADC_PATH_INTERNAL_NONE);

  /* ADC1 takes the output voltage alone. ADC2 starts one conversion earlier with the input voltage, so that the
   * current is sampled at the same instant as the output and all three are ready for this step. */
  LL_ADC_INJ_SetQueueMode(ADC1, LL_ADC_INJ_QUEUE_DISABLE);
  LL_ADC_INJ_SetQueueMode(ADC2, LL_ADC_INJ_QUEUE_DISABLE);
  LL_ADC_INJ_SetTriggerSource(ADC1, LL_ADC_INJ_TRIG_EXT_HRTIM_TRG2);
  LL_ADC_INJ_SetTriggerSource(ADC2, LL_ADC_INJ_TRIG_EXT_HRTIM_TRG4);
  LL_ADC_INJ_SetTriggerEdge(ADC1, LL_ADC_INJ_TRIG_EXT_RISING);
  LL_ADC_INJ_SetTriggerEdge(ADC2, LL_ADC_INJ_TRIG_EXT_RISING);
  LL_ADC_INJ_SetSequencerLength(ADC1, LL_ADC_INJ_SEQ_SCAN_DISABLE);
  LL_ADC_INJ_SetSequencerRanks(ADC1, LL_ADC_INJ_RANK_1, LL_ADC_CHANNEL_2);
  LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_2, LL_ADC_SAMPLINGTIME_12CYCLES_5);
  LL_ADC_INJ_SetSequencerLength(ADC2, LL_ADC_INJ_SEQ_SCAN_ENABLE_3RANKS);
  LL_ADC_INJ_SetSequencerRanks(ADC2, LL_ADC_INJ_RANK_1, LL_ADC_CHANNEL_1);
  LL_ADC_INJ_SetSequencerRanks(ADC2, LL_ADC_INJ_RANK_2, LL_ADC_CHANNEL_4);
  LL_ADC_INJ_SetSequencerRanks(ADC2, LL_ADC_INJ_RANK_3, LL_ADC_CHANNEL_6);
  LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_4, LL_ADC_SAMPLINGTIME_12CYCLES_5);
  LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_1, LL_ADC_SAMPLINGTIME_24CYCLES_5);
  LL_ADC_SetChannelSamplingTime(ADC2, LL_ADC_CHANNEL_6, LL_ADC_SAMPLINGTIME_24CYCLES_5);
}

/* ------------------------------------------------------------ protection */

static void protection_init(void)
{
  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_DAC3 | LL_AHB2_GRP1_PERIPH_DAC1);
  LL_DAC_SetHighFrequencyMode(DAC3, LL_DAC_HIGH_FREQ_MODE_ABOVE_160MHZ);
  LL_DAC_SetHighFrequencyMode(DAC1, LL_DAC_HIGH_FREQ_MODE_ABOVE_160MHZ);
  static const uint32_t ch[2] = { LL_DAC_CHANNEL_1, LL_DAC_CHANNEL_2 };
  for (int i = 0; i < 2; i++) {
    LL_DAC_ConfigOutput(DAC3, ch[i], LL_DAC_OUTPUT_MODE_NORMAL, LL_DAC_OUTPUT_BUFFER_DISABLE, LL_DAC_OUTPUT_CONNECT_INTERNAL);
    LL_DAC_ConfigOutput(DAC1, ch[i], LL_DAC_OUTPUT_MODE_NORMAL, LL_DAC_OUTPUT_BUFFER_ENABLE, LL_DAC_OUTPUT_CONNECT_GPIO);
    LL_DAC_Enable(DAC3, ch[i]);
    LL_DAC_Enable(DAC1, ch[i]);
  }
  hw_limits(0, 0);                             /* tripped until the application sets real limits */

  /* No hysteresis: the PWM timer latches the fault, so chatter cannot restart the outputs. */
  LL_COMP_ConfigInputs(COMP1, LL_COMP_INPUT_MINUS_DAC3_CH1, LL_COMP_INPUT_PLUS_IO1);   /* PA1 */
  LL_COMP_ConfigInputs(COMP2, LL_COMP_INPUT_MINUS_DAC3_CH2, LL_COMP_INPUT_PLUS_IO1);   /* PA7 */
  LL_COMP_SetInputHysteresis(COMP1, LL_COMP_HYSTERESIS_NONE);
  LL_COMP_SetInputHysteresis(COMP2, LL_COMP_HYSTERESIS_NONE);
  LL_COMP_SetOutputPolarity(COMP1, LL_COMP_OUTPUTPOL_NONINVERTED);
  LL_COMP_SetOutputPolarity(COMP2, LL_COMP_OUTPUTPOL_NONINVERTED);
  LL_COMP_Enable(COMP1);
  LL_COMP_Enable(COMP2);
  delay_us(100);
}

void hw_limits(int32_t ovp_code, int32_t ocp_code)
{
  LL_DAC_ConvertData12RightAligned(DAC3, LL_DAC_CHANNEL_1, (uint32_t)clamp(ovp_code, 0, 4095));
  LL_DAC_ConvertData12RightAligned(DAC3, LL_DAC_CHANNEL_2, (uint32_t)clamp(ocp_code, 0, 4095));
}

/* ------------------------------------------------------------------- PWM */

static uint32_t dll_ready(void) { return LL_HRTIM_IsActiveFlag_DLLRDY(HRTIM1); }

static void hrtim_init(void)
{
  LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_HRTIM1);
  LL_DBGMCU_APB2_GRP1_FreezePeriph(LL_DBGMCU_APB2_GRP1_HRTIM1_STOP); /* halting in the debugger shuts the outputs off */
  LL_DBGMCU_APB1_GRP1_FreezePeriph(LL_DBGMCU_APB1_GRP1_IWDG_STOP);
  LL_HRTIM_StartDLLCalibration(HRTIM1);
  if (!wait_for(dll_ready, 1000000u)) return;  /* no timer, so no ADC samples: every start is then refused */
  LL_HRTIM_ConfigDLLCalibration(HRTIM1, LL_HRTIM_DLLCALIBRATION_MODE_CONTINUOUS, LL_HRTIM_DLLCALIBRATION_RATE_3);

  /* The master timer spans two switching periods. It triggers the ADC in the first one and loads the new
   * duty at its own end, so the duty changes 1.1 periods after the sample, as in the simulation. */
  LL_HRTIM_TIM_SetPrescaler(HRTIM1, LL_HRTIM_TIMER_MASTER, LL_HRTIM_PRESCALERRATIO_MUL32);
  LL_HRTIM_TIM_SetCounterMode(HRTIM1, LL_HRTIM_TIMER_MASTER, LL_HRTIM_MODE_CONTINUOUS);
  LL_HRTIM_TIM_SetPeriod(HRTIM1, LL_HRTIM_TIMER_MASTER, LOOP_PERIOD);
  LL_HRTIM_TIM_SetRepetition(HRTIM1, LL_HRTIM_TIMER_MASTER, 0);
  LL_HRTIM_TIM_SetCompare1(HRTIM1, LL_HRTIM_TIMER_MASTER, LOOP_SAMPLE);
  LL_HRTIM_TIM_SetCompare2(HRTIM1, LL_HRTIM_TIMER_MASTER, LOOP_SAMPLE_VIN);

  LL_HRTIM_TIM_SetPrescaler(HRTIM1, LL_HRTIM_TIMER_A, LL_HRTIM_PRESCALERRATIO_MUL32);
  LL_HRTIM_TIM_SetCounterMode(HRTIM1, LL_HRTIM_TIMER_A, LL_HRTIM_MODE_CONTINUOUS);
  LL_HRTIM_TIM_SetPeriod(HRTIM1, LL_HRTIM_TIMER_A, PWM_PERIOD);
  LL_HRTIM_TIM_SetCompare1(HRTIM1, LL_HRTIM_TIMER_A, DUTY_MIN);

  /* High side on at the period start, off at compare 1. The dead-time unit makes the low side. */
  LL_HRTIM_OUT_SetOutputSetSrc(HRTIM1, LL_HRTIM_OUTPUT_TA1, LL_HRTIM_OUTPUTSET_TIMPER);
  LL_HRTIM_OUT_SetOutputResetSrc(HRTIM1, LL_HRTIM_OUTPUT_TA1, LL_HRTIM_OUTPUTRESET_TIMCMP1);
  LL_HRTIM_TIM_EnableDeadTime(HRTIM1, LL_HRTIM_TIMER_A);
  LL_HRTIM_DT_Config(HRTIM1, LL_HRTIM_TIMER_A, LL_HRTIM_DT_PRESCALER_MUL8 | LL_HRTIM_DT_RISING_POSITIVE | LL_HRTIM_DT_FALLING_POSITIVE);
  LL_HRTIM_DT_SetRisingValue(HRTIM1, LL_HRTIM_TIMER_A, DEADTIME_TICKS);
  LL_HRTIM_DT_SetFallingValue(HRTIM1, LL_HRTIM_TIMER_A, DEADTIME_TICKS);
  /* Locked until reset: the gate driver has no protection of its own against both MOSFETs being on. */
  LL_HRTIM_DT_LockRising(HRTIM1, LL_HRTIM_TIMER_A);
  LL_HRTIM_DT_LockRisingSign(HRTIM1, LL_HRTIM_TIMER_A);
  LL_HRTIM_DT_LockFalling(HRTIM1, LL_HRTIM_TIMER_A);
  LL_HRTIM_DT_LockFallingSign(HRTIM1, LL_HRTIM_TIMER_A);

  for (int i = 0; i < 2; i++) {
    uint32_t out = i ? LL_HRTIM_OUTPUT_TA2 : LL_HRTIM_OUTPUT_TA1;
    LL_HRTIM_OUT_SetPolarity(HRTIM1, out, LL_HRTIM_OUT_POSITIVE_POLARITY);
    LL_HRTIM_OUT_SetIdleLevel(HRTIM1, out, LL_HRTIM_OUT_IDLELEVEL_INACTIVE);
    LL_HRTIM_OUT_SetFaultState(HRTIM1, out, LL_HRTIM_OUT_FAULTSTATE_INACTIVE);
  }
  static const uint32_t faults[2] = { FLT_OC, FLT_OV };
  for (int i = 0; i < 2; i++) {
    LL_HRTIM_FLT_SetSrc(HRTIM1, faults[i], LL_HRTIM_FLT_SRC_INTERNAL);
    LL_HRTIM_FLT_SetPolarity(HRTIM1, faults[i], LL_HRTIM_FLT_POLARITY_HIGH);
    LL_HRTIM_FLT_SetFilter(HRTIM1, faults[i], LL_HRTIM_FLT_FILTER_3);                  /* 8 samples, 47 ns */
    LL_HRTIM_FLT_Enable(HRTIM1, faults[i]);
  }
  LL_HRTIM_TIM_EnableFault(HRTIM1, LL_HRTIM_TIMER_A, FLT_OC | FLT_OV);
  LL_SYSCFG_SetTIMBreakInputs(LL_SYSCFG_TIMBREAK_LOCKUP);            /* a locked-up CPU shuts the outputs off too */

  LL_HRTIM_ConfigADCTrig(HRTIM1, LL_HRTIM_ADCTRIG_2, LL_HRTIM_ADCTRIG_UPDATE_MASTER, LL_HRTIM_ADCTRIG_SRC24_MCMP1);
  LL_HRTIM_ConfigADCTrig(HRTIM1, LL_HRTIM_ADCTRIG_4, LL_HRTIM_ADCTRIG_UPDATE_MASTER, LL_HRTIM_ADCTRIG_SRC24_MCMP2);
  LL_HRTIM_TIM_SetUpdateTrig(HRTIM1, LL_HRTIM_TIMER_MASTER, LL_HRTIM_UPDATETRIG_REPETITION);
  LL_HRTIM_TIM_SetUpdateTrig(HRTIM1, LL_HRTIM_TIMER_A, LL_HRTIM_UPDATETRIG_MASTER);
  LL_HRTIM_TIM_EnablePreload(HRTIM1, LL_HRTIM_TIMER_MASTER);
  LL_HRTIM_TIM_EnablePreload(HRTIM1, LL_HRTIM_TIMER_A);
  LL_HRTIM_ForceUpdate(HRTIM1, LL_HRTIM_TIMER_MASTER | LL_HRTIM_TIMER_A);
  delay_us(1);

  /* Hand the pins over only now, when the timer is already holding both outputs low. */
  pin(GPIOA, LL_GPIO_PIN_8 | LL_GPIO_PIN_9, LL_GPIO_MODE_ALTERNATE, LL_GPIO_AF_13);
  LL_HRTIM_TIM_CounterEnable(HRTIM1, LL_HRTIM_TIMER_MASTER | LL_HRTIM_TIMER_A);        /* same write: in step */
}

/* Is the PWM timer in step with the master? If not, the sample would fall in the wrong place. */
static int in_step(void)
{
  delay_us(50);
  int32_t best = PWM_PERIOD;
  for (int i = 0; i < 20; i++) {
    __disable_irq();
    int32_t m = (int32_t)HRTIM1->sMasterRegs.MCNTR;
    int32_t a = (int32_t)HRTIM1->sTimerxRegs[0].CNTxR;
    __enable_irq();
    int32_t diff = (a - m + 2 * PWM_PERIOD) % PWM_PERIOD;            /* the second read is a little later */
    if (diff < best) best = diff;
    delay_us(3);
  }
  return best < PWM_PERIOD / 20;
}

RAMFUNC void hw_outputs(int on)
{
  /* In this order: a control step in between would take "loop on, outputs off" for a shutdown. */
  if (on) { HRTIM1->sCommonRegs.OENR = OUTPUTS; record.frozen = 0; }
  else HRTIM1->sCommonRegs.ODISR = OUTPUTS;
}

int hw_outputs_on(void)
{
  return LL_HRTIM_IsEnabledOutput(HRTIM1, LL_HRTIM_OUTPUT_TA1) || LL_HRTIM_IsEnabledOutput(HRTIM1, LL_HRTIM_OUTPUT_TA2);
}

void hw_driver(int on)
{
  if (on) LL_GPIO_SetOutputPin(GPIOA, LL_GPIO_PIN_10);
  else LL_GPIO_ResetOutputPin(GPIOA, LL_GPIO_PIN_10);
}

void hw_loop_mode(int mode)
{
  if (mode == LOOP_IDLE && loop.mode != LOOP_IDLE) record.frozen = 1;       /* any stop keeps the record */
  loop.mode = mode;
}

uint32_t hw_trips(void)
{
  return (LL_HRTIM_IsActiveFlag_FLT1(HRTIM1) ? TRIP_OVERCURRENT : 0u) | (LL_HRTIM_IsActiveFlag_FLT4(HRTIM1) ? TRIP_OVERVOLTAGE : 0u);
}

uint32_t hw_live_trips(void)
{
  return (LL_COMP_ReadOutputLevel(COMP2) == LL_COMP_OUTPUT_LEVEL_HIGH ? TRIP_OVERCURRENT : 0u) |
         (LL_COMP_ReadOutputLevel(COMP1) == LL_COMP_OUTPUT_LEVEL_HIGH ? TRIP_OVERVOLTAGE : 0u);
}

void hw_clear_trips(void)
{
  LL_HRTIM_ClearFlag_FLT1(HRTIM1);
  LL_HRTIM_ClearFlag_FLT4(HRTIM1);
  fast_trip = 0;
}

uint32_t hw_fast_trips(void)
{
  __disable_irq();
  uint32_t t = fast_trip;
  fast_trip = 0;
  __enable_irq();
  return t;
}

/* ----------------------------------------------- control interrupt, 125 kHz */

static inline __attribute__((always_inline)) uint32_t signal(int which, int32_t vout, int32_t il)
{
  int32_t v;
  if (which == 0) v = vout;
  else if (which == 1) v = il;
  else if (which == 2) v = 2048 + ((loop.ref_q8 >> 8) - vout) * 8;   /* 28 mV of output error per volt/10 */
  else if (which == 3) v = (loop.duty * 771) >> 12;                  /* 0 to 100 % */
  else v = loop.ref_q8 >> 8;
  return (uint32_t)clamp(v, 0, 4095);
}

RAMFUNC void ADC1_2_IRQHandler(void)
{
  GPIOB->BSRR = LL_GPIO_PIN_0;                 /* J5 pin IO: high while this runs */
  ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
  int32_t vout = (int32_t)ADC1->JDR1;
  int32_t vin = (int32_t)ADC2->JDR1;
  int32_t il;

  HRTIM1->sTimerxRegs[0].CMP1xR = (uint32_t)loop_step(&loop, vout, vin);
  uint32_t now = HRTIM1->sMasterRegs.MCNTR;    /* written before the master timer ends? */
  il = (int32_t)ADC2->JDR2;                    /* ready by now: it ends together with the output reading */

  if (HRTIM1->sCommonRegs.OENR & OUTPUTS) {
    int bad = loop_check(&loop, vout, vin);
    if (bad != LOOP_FINE) {
      hw_outputs(0);
      GPIOA->BRR = LL_GPIO_PIN_10;
      fast_trip = bad == LOOP_BAD_INPUT ? TRIP_INPUT : TRIP_NO_CONTROL;
    }
  }

  uint32_t took = now >= LOOP_SAMPLE ? now - LOOP_SAMPLE : now + LOOP_PERIOD - LOOP_SAMPLE;
  if (took > LOOP_PERIOD - LOOP_SAMPLE) late++;
  if (took > worst_counts) worst_counts = took;

  sums.vout += (uint32_t)vout;
  sums.vin += (uint32_t)vin;
  sums.il += (uint32_t)il;
  sums.temp += ADC2->JDR3;
  sums.n++;
  record_step(&record, (rec_t){ (uint16_t)vout, (uint16_t)vin, (uint16_t)il, (uint16_t)loop.duty }, loop.mode != LOOP_IDLE,
              (HRTIM1->sCommonRegs.OENR & OUTPUTS) != 0);
  DAC1->DHR12RD = signal(dac_signal[0], vout, il) | signal(dac_signal[1], vout, il) << 16;
  GPIOB->BRR = LL_GPIO_PIN_0;
}

void hw_take(sums_t *s)
{
  __disable_irq();
  *s = sums;
  sums = (sums_t){ 0 };
  __enable_irq();
}

int hw_record(int i, rec_t *r) { return record_get(&record, i, r); }

void hw_timing(uint32_t *worst_ns, uint32_t *late_steps)
{
  __disable_irq();
  *worst_ns = worst_counts * STEP_NS_NUM / STEP_NS_DEN;
  *late_steps = late;
  worst_counts = late = 0;
  __enable_irq();
}

/* ---------------------------------------------------------- small things */

void hw_leds(int run, int fault)
{
  GPIOC->BSRR = (run ? LL_GPIO_PIN_6 : LL_GPIO_PIN_6 << 16) | (fault ? LL_GPIO_PIN_7 : LL_GPIO_PIN_7 << 16);
}

void hw_debug_dac(int channel, int which) { dac_signal[channel & 1] = (uint8_t)which; }
int hw_usb_present(void) { return LL_GPIO_IsInputPinSet(GPIOC, LL_GPIO_PIN_12) != 0; }
uint32_t hw_reference_ppt(void) { return ref_ppt; }
uint32_t hw_rail_mv(void) { return rail_mv; }
int hw_on_crystal(void) { return crystal; }
uint32_t hw_crash(uint32_t *cfsr) { *cfsr = crash_cfsr; return crash_pc; }

const char *hw_reset_cause(void)
{
  if (crystal_lost) return "CRYSTAL STOPPED, then watchdog";
  if (reset_flags & RCC_CSR_IWDGRSTF) return "WATCHDOG";
  if (reset_flags & RCC_CSR_SFTRSTF) return "software";
  if (reset_flags & RCC_CSR_BORRSTF) return "power-up or brown-out";
  return "reset pin";
}

void hw_watchdog_start(void)
{
  LL_IWDG_Enable(IWDG);
  LL_IWDG_EnableWriteAccess(IWDG);
  LL_IWDG_SetPrescaler(IWDG, LL_IWDG_PRESCALER_32);
  LL_IWDG_SetReloadCounter(IWDG, 1000);        /* about 1 s: long enough never to trip by accident */
  while (!LL_IWDG_IsReady(IWDG)) { }
  LL_IWDG_ReloadCounter(IWDG);
}

void hw_watchdog_feed(void) { LL_IWDG_ReloadCounter(IWDG); }

void SysTick_Handler(void) { hw_ms++; }

/* Both gates off, driver off, fault LED on; the watchdog then restarts the chip. */
static void __attribute__((noreturn)) dead(void)
{
  HRTIM1->sCommonRegs.ODISR = OUTPUTS;
  GPIOA->BRR = LL_GPIO_PIN_10;
  GPIOC->BSRR = LL_GPIO_PIN_7;
  LL_IWDG_Enable(IWDG);                        /* in case this happens before main starts it */
  while (1) { }
}

void __attribute__((used)) crashed(const uint32_t *frame)
{
  crash.pc = frame[6];
  crash.cfsr = SCB->CFSR;
  crash.magic = CRASHED;
  dead();
}

__attribute__((naked)) void HardFault_Handler(void)
{
  __asm volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n b crashed\n");
}
void MemManage_Handler(void) __attribute__((alias("HardFault_Handler")));
void BusFault_Handler(void) __attribute__((alias("HardFault_Handler")));
void UsageFault_Handler(void) __attribute__((alias("HardFault_Handler")));

/* Power lost while the calibration was being saved can leave a half-written page. Reading it raises an NMI. */
static volatile uint8_t reading_cal, cal_damaged;

void NMI_Handler(void)
{
  /* The error flags themselves may be wrong here (ST errata ES0430, 2.2.3), so they are cleared but not trusted. */
  if (reading_cal && !(RCC->CIFR & RCC_CIFR_CSSF)) {
    FLASH->ECCR |= FLASH_ECCR_ECCD | FLASH_ECCR_ECCD2;               /* written ones clear the flags */
    cal_damaged = 1;
    return;
  }
  if (RCC->CIFR & RCC_CIFR_CSSF) crash.magic = NO_CRYSTAL;
  dead();
}

/* ---------------------------------------------- calibration in flash */

/* The last 4 KB of the first 64 KB: whole pages whether the flash runs as one bank or as two. */
#define CAL_ADDR  0x0800F000u
#define CAL_MAGIC 0x43414C31u
typedef struct { uint32_t magic; int32_t gain, offset; uint32_t check; } store_t;

static uint32_t check_of(const store_t *s) { return ~(s->magic ^ (uint32_t)s->gain ^ ((uint32_t)s->offset << 8)); }

int hw_cal_load(cal_t *c)
{
  cal_damaged = 0;
  reading_cal = 1;
  __DSB();
  store_t s = *(const volatile store_t *)CAL_ADDR;
  __DSB();
  __ISB();
  (void)FLASH->ECCR;                           /* gives a late NMI time to arrive */
  __DSB();
  __ISB();
  reading_cal = 0;
  if (cal_damaged || s.magic != CAL_MAGIC || s.check != check_of(&s)) return 0;
  if (s.gain > 30000 || s.gain < -30000 || s.offset > 100 || s.offset < -100) return 0;
  *c = (cal_t){ s.gain, s.offset };
  return 1;
}

int hw_cal_save(const cal_t *c)
{
  store_t s = { CAL_MAGIC, c->gain_ppm, c->offset_mv, 0 };
  s.check = check_of(&s);
  const uint32_t *w = (const uint32_t *)&s;
  uint32_t page = (FLASH->OPTR & FLASH_OPTR_DBANK) ? 30u : 15u;      /* 2 KB pages with two banks, 4 KB with one */

  while (FLASH->SR & FLASH_SR_BSY) { }
  FLASH->KEYR = 0x45670123u;
  FLASH->KEYR = 0xCDEF89ABu;
  FLASH->SR = 0xC3FAu;                         /* clear old error flags */
  FLASH->CR = FLASH_CR_PER | page << FLASH_CR_PNB_Pos;
  FLASH->CR |= FLASH_CR_STRT;
  while (FLASH->SR & FLASH_SR_BSY) { }
  FLASH->CR = FLASH_CR_PG;
  for (uint32_t i = 0; i < 4; i += 2) {
    *(volatile uint32_t *)(CAL_ADDR + i * 4) = w[i];
    __ISB();
    *(volatile uint32_t *)(CAL_ADDR + i * 4 + 4) = w[i + 1];
    while (FLASH->SR & FLASH_SR_BSY) { }
  }
  FLASH->CR = FLASH_CR_LOCK;
  LL_FLASH_DisableDataCache();                 /* the cache may still hold the old page */
  LL_FLASH_EnableDataCacheReset();
  LL_FLASH_DisableDataCacheReset();
  LL_FLASH_EnableDataCache();
  cal_t back;
  return hw_cal_load(&back) && back.gain_ppm == c->gain_ppm && back.offset_mv == c->offset_mv;
}

/* --------------------------------------------------------------- start-up */

extern uint32_t g_pfnVectors[];

void SystemInit(void)                          /* called by startup.s before main */
{
  /* The USB boot loader can start a new program without a reset, with its own clock still running. Start clean.
   * After a reset the clock is always the internal one, so this happens once at most. (AN2606; RM0440, RCC) */
  if ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) NVIC_SystemReset();
  SCB->CPACR |= 0xFu << 20;                    /* floating-point unit on */
  SCB->VTOR = (uint32_t)g_pfnVectors;
}

void hw_init(void)
{
  reset_flags = RCC->CSR;
  LL_RCC_ClearResetFlags();
  if ((reset_flags & RCC_CSR_IWDGRSTF) && crash.magic == CRASHED) { crash_pc = crash.pc; crash_cfsr = crash.cfsr; }
  crystal_lost = (reset_flags & RCC_CSR_IWDGRSTF) && crash.magic == NO_CRYSTAL;
  crash.magic = 0;
  LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG);
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_PWR);
  NVIC_SetPriorityGrouping(3);                 /* 4 bits of priority, no sub-priority */
  pins_init();
  LL_PWR_DisableUCPDDeadBattery();
  clock_init();
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  SysTick_Config(SYSCLK / 1000u);
  serial_init();
  analog_init();
  protection_init();
  hrtim_init();

  if (!in_step()) return;                      /* no samples: the application then refuses to start */
  LL_ADC_EnableIT_JEOS(ADC1);
  NVIC_SetPriority(ADC1_2_IRQn, 0);
  NVIC_EnableIRQ(ADC1_2_IRQn);
  LL_ADC_INJ_StartConversion(ADC1);
  LL_ADC_INJ_StartConversion(ADC2);
}
