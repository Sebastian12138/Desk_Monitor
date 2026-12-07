// Light sensor test - Read the photoresistor (LDR) with the ADC.
//
// Circuit:  3V3(OUT) -- 10k fixed resistor --+-- LDR -- AGND
//                                            |
//                                           GP28
//
// What to expect: cover the LDR -> raw value goes UP (darker = LDR resistance higher).
//                 shine a light  -> raw value goes DOWN.

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "pins.h"

int main(void) {
    stdio_init_all();
    sleep_ms(2000);  // Give you time to open the Serial Monitor.

    adc_init();                         // Turn on the ADC hardware.
    adc_gpio_init(LIGHT_PIN);           // Disconnect GP28's digital logic, use it as analog.
    adc_select_input(LIGHT_PIN - 26);   // GP26 -> input 0, GP27 -> 1, GP28 -> 2.

    printf("Light sensor test. Cover the sensor, then shine a light on it.\n");

    while (true) {
        uint16_t raw = adc_read();                   // 0 .. 4095
        float volts = raw * 3.3f / (ADC_MAX + 1);    // Convert to voltage at the divider node.
        printf("light_raw=%4u  voltage=%.2f V\n", raw, volts);
        sleep_ms(250);
    }
}
