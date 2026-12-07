// Thermistor test - Read the NTC thermistor and convert to degrees C.
//
// Circuit:  3V3(OUT) -- 10k fixed resistor --+-- NTC -- AGND
//                                            |
//                                           GP27
//
// Model (this is one of the "models" the course asks for):
//   1) Voltage divider:  u = raw / 4096 = R_ntc / (R_fixed + R_ntc)
//                        => R_ntc = R_fixed * u / (1 - u)
//   2) Beta model:       1/T = 1/T0 + ln(R_ntc / R0) / B     (T in kelvin)
//      Kit datasheet:    R0 = 10 kohm at T0 = 25 C (298.15 K), B = 3950 K
//
// What to expect: pinch the thermistor head with your fingers -> temperature rises,
//                 raw value goes DOWN (NTC resistance drops when hot).

#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "pins.h"

#define R_FIXED 10000.0f
#define R0      10000.0f
#define T0_K    298.15f
#define BETA    3950.0f

// Returns NAN when the reading is at the rail (wire missing or shorted).
static float ntc_celsius(uint16_t raw) {
    if (raw < 20 || raw > ADC_MAX - 20) return NAN;
    float u = raw / (float)(ADC_MAX + 1);
    float r_ntc = R_FIXED * u / (1.0f - u);
    float inv_t = 1.0f / T0_K + logf(r_ntc / R0) / BETA;
    return 1.0f / inv_t - 273.15f;
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    adc_init();
    adc_gpio_init(TEMP_PIN);
    adc_select_input(TEMP_PIN - 26);

    printf("Thermistor test. Pinch the sensor head to warm it.\n");

    while (true) {
        uint16_t raw = adc_read();
        float t = ntc_celsius(raw);
        if (isnan(t)) {
            printf("temp_raw=%4u  temp=NA (check wiring)\n", raw);
        } else {
            printf("temp_raw=%4u  temp=%.1f C\n", raw, t);
        }
        sleep_ms(500);
    }
}
