/* EEE3096S Practical 3: complete the four TODOs in this file.
 * See ../../../docs/prac_03.md and ST RM0091, ADC and DAC chapters.
 * Use CMSIS register names; clock, GPIO and startup helpers are supplied.
 */
#include "voltage_mirror.h"
#include "board_io.h"
#include "main.h"
#include <stddef.h>

/* Bounded EOC wait. One conversion at 239.5 cycles takes
 * (239.5 + 12.5) / 14 MHz = 18 us. Each poll costs at least ~4 CPU cycles
 * at 48 MHz, so 2000 polls is at least ~170 us: well above one conversion
 * and still well inside the 500 us sampling period.
 */
#define ADC_EOC_TIMEOUT_POLLS 2000u
#define ADC_STOP_TIMEOUT_POLLS 2000u
#define DAC_INITIAL_CODE 2048u
#define COARSE_MASK 0x0FC0u /* Keep bits 11..6, clear bits 5..0. */

bool voltage_mirror_init(void)
{
    if (!board_converters_prepare()) return false;

    /* ADC1 configuration (ADC still disabled after calibration).
     * RES = 00: 12-bit. ALIGN = 0: right aligned.
     * EXTEN = 00: software start only. CONT = 0: single conversion.
     * DISCEN, DMAEN, AUTOFF, WAIT, SCANDIR = 0.
     */
    ADC1->CFGR1 &= ~(ADC_CFGR1_RES | ADC_CFGR1_ALIGN | ADC_CFGR1_EXTEN
                   | ADC_CFGR1_CONT | ADC_CFGR1_DISCEN | ADC_CFGR1_DMAEN
                   | ADC_CFGR1_AUTOFF | ADC_CFGR1_WAIT | ADC_CFGR1_SCANDIR);

    /* Channel 5 (PA5) only. */
    ADC1->CHSELR = ADC_CHSELR_CHSEL5;

    /* SMP = 111: 239.5 ADC clock cycles sampling time. */
    ADC1->SMPR = (ADC1->SMPR & ~ADC_SMPR_SMP) | ADC_SMPR_SMP;

    /* DAC channel 1: BOFF1 = 0 (buffer on), TEN1 = 0 (no trigger, so DHR
     * moves to DOR one APB cycle after each write), no DMA.
     * Load mid-scale before enabling, then set EN1.
     */
    DAC->DHR12R1 = DAC_INITIAL_CODE;
    DAC->CR &= ~(DAC_CR_BOFF1 | DAC_CR_TEN1 | DAC_CR_TSEL1 | DAC_CR_DMAEN1);
    DAC->CR |= DAC_CR_EN1;

    return board_adc_enable();
}

bool voltage_mirror_read(uint16_t *code)
{
    if (code == NULL) return false;

    /* Clear stale flags: write one to clear, no read-modify-write. */
    ADC1->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;

    /* Start one software-triggered conversion. */
    ADC1->CR |= ADC_CR_ADSTART;

    for (uint32_t remaining = ADC_EOC_TIMEOUT_POLLS; remaining != 0u; --remaining)
    {
        if ((ADC1->ISR & ADC_ISR_EOC) != 0u)
        {
            uint32_t result = ADC1->DR; /* Reading DR clears EOC. */
            ADC1->ISR = ADC_ISR_EOS | ADC_ISR_OVR;
            if (result > MIRROR_MAX_CODE) result = MIRROR_MAX_CODE;
            *code = (uint16_t)result;
            return true;
        }
    }

    /* Timeout: stop the conversion if it is still running, bounded wait. */
    if ((ADC1->CR & ADC_CR_ADSTART) != 0u)
    {
        ADC1->CR |= ADC_CR_ADSTP;
        for (uint32_t remaining = ADC_STOP_TIMEOUT_POLLS; remaining != 0u; --remaining)
        {
            if ((ADC1->CR & ADC_CR_ADSTP) == 0u) break;
        }
    }
    return false;
}

void voltage_mirror_write(uint16_t code)
{
    if (code > MIRROR_MAX_CODE) code = MIRROR_MAX_CODE;
    DAC->DHR12R1 = code;
}

uint16_t voltage_mirror_map(uint16_t code, bool coarse)
{
    if (code > MIRROR_MAX_CODE) code = MIRROR_MAX_CODE;

    /* FULL12: D = C.
     * COARSE6: D = 64 * floor(C / 64), i.e. clear the six LSBs.
     * Result stays on the 12-bit DAC scale (0, 64, ..., 4032).
     */
    if (coarse) return (uint16_t)(code & COARSE_MASK);
    return code;
}
