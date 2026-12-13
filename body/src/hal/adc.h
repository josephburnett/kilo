// adc: the pack's voltage on A7 and the board's own supply, non-blocking.
//
// A conversion takes 13 ADC clocks at 125 kHz = 104 us. Rather than wait,
// the tick starts one (adc_start) and collects it on a later tick
// (adc_take): the result is 20 ms old, which does not matter for a battery
// that changes over minutes.
//
// Both are read against the supply (AVCC): A7 the pack through its divider,
// ADC_BANDGAP the 1.1 V bandgap, whose counts rise as the supply sags
// (core/battery.h). The input is switched (adc_select) a tick or more before
// the conversion starts, so the sample-and-hold and the bandgap have settled.
#ifndef KILO_HAL_ADC_H
#define KILO_HAL_ADC_H
#include <stdint.h>

#define ADC_PACK 7      // ADC7 = A7
#define ADC_BANDGAP 14  // MUX 1110: the 1.1 V bandgap

void adc_init(void);
void adc_select(uint8_t input);
void adc_start(void);
// True once, with the counts (0..1023), after a started conversion is done.
bool adc_take(uint16_t* counts);

#endif
