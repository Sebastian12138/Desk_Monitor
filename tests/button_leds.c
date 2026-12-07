// Button and LED test - Button input and two LED outputs.
//
// Circuit:  GP3  -- button -- GND                    (internal pull-up, pressed = LOW)
//           GP15 -- 220 ohm -- RED LED long leg,   short leg -- GND
//           GP14 -- 220 ohm -- GREEN LED long leg, short leg -- GND
//
// What to expect: released -> green on, red off.   pressed -> red on, green off.

#include <stdio.h>
#include "pico/stdlib.h"
#include "pins.h"

static void output_init(uint pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    gpio_init(BUTTON_PIN);
    gpio_set_dir(BUTTON_PIN, GPIO_IN);
    gpio_pull_up(BUTTON_PIN);  // Pin reads 1 when released, 0 when pressed.

    output_init(RED_LED_PIN);
    output_init(GREEN_LED_PIN);

    printf("Button and LED test: press and hold the button.\n");
    bool last = false;

    while (true) {
        bool pressed = !gpio_get(BUTTON_PIN);
        gpio_put(RED_LED_PIN, pressed);
        gpio_put(GREEN_LED_PIN, !pressed);

        if (pressed != last) {  // Only print when the state changes.
            printf(pressed ? "button DOWN -> red ON\n" : "button UP -> green ON\n");
            last = pressed;
        }
        sleep_ms(10);  // 10 ms polling is also a simple debounce.
    }
}
