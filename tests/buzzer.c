// Buzzer test - Buzzer through an S8050 NPN transistor, and find out which buzzer type you have.
//
// Circuit:  GP16 -- 1 kohm -- S8050 Base
//           S8050 Emitter -- GND
//           S8050 Collector -- buzzer (-)
//           buzzer (+) -- 3V3(OUT)
// The GPIO only switches the transistor; the transistor carries the buzzer current.
//
// The program repeats two tests:
//   Test A "DC":  pin held HIGH for 1 s. An ACTIVE buzzer beeps; a passive one only clicks.
//   Test B "PWM": 2.5 kHz square wave for 1 s. A PASSIVE buzzer beeps clearly.
// Result on our board: both tests beep, so the buzzer is ACTIVE and desk_monitor.c
// drives it with a plain gpio_put(). (A passive buzzer would need a PWM tone.)

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "pins.h"

int main(void) {
    stdio_init_all();
    sleep_ms(2000);
    printf("Buzzer test. Listen to A (DC) and B (PWM tone).\n");

    uint slice = pwm_gpio_to_slice_num(BUZZER_PIN);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, 150.0f);  // 150 MHz / 150 = 1 MHz counter.
    pwm_config_set_wrap(&cfg, 399);       // 1 MHz / 400 = 2.5 kHz tone.
    pwm_init(slice, &cfg, false);

    while (true) {
        // Test A: plain digital HIGH.
        gpio_init(BUZZER_PIN);
        gpio_set_dir(BUZZER_PIN, GPIO_OUT);
        printf("A: DC on\n");
        gpio_put(BUZZER_PIN, 1);
        sleep_ms(1000);
        gpio_put(BUZZER_PIN, 0);
        sleep_ms(1000);

        // Test B: hand the pin to the PWM hardware, 50% duty.
        gpio_set_function(BUZZER_PIN, GPIO_FUNC_PWM);
        pwm_set_gpio_level(BUZZER_PIN, 200);
        pwm_set_enabled(slice, true);
        printf("B: PWM tone on\n");
        sleep_ms(1000);
        pwm_set_enabled(slice, false);
        pwm_set_gpio_level(BUZZER_PIN, 0);
        printf("   off\n");
        sleep_ms(1000);
    }
}
