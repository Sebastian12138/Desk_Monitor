// pins.h - one place for every pin used by the Desk Environment Monitor.
// "GP" numbers are GPIO names, NOT the physical pin numbers printed on the board.
// Physical pin numbers are given in the comments (USB port at the top).

#ifndef PINS_H
#define PINS_H

// ---- Analog inputs (voltage dividers powered from 3V3(OUT), pin 36) ----
#define LIGHT_PIN    28  // GP28 = ADC2, physical pin 34. Photoresistor (LDR) divider.
#define TEMP_PIN     27  // GP27 = ADC1, physical pin 32. NTC thermistor divider.

// ---- Digital input ----
#define BUTTON_PIN    3  // GP3, physical pin 5. Button to GND, internal pull-up.

// ---- Digital outputs ----
#define RED_LED_PIN  15  // GP15, physical pin 20. 220 ohm resistor -> LED -> GND.
#define GREEN_LED_PIN 14 // GP14, physical pin 19. 220 ohm resistor -> LED -> GND.
#define BUZZER_PIN   16  // GP16, physical pin 21. 1 kohm -> S8050 base. Never drive the buzzer directly.

// Set to 1 if step4_buzzer shows your buzzer only sounds with the PWM (tone) test.
// Active buzzer (sealed black bottom): 0.  Passive buzzer (green circuit board visible): 1.
#define BUZZER_IS_PASSIVE 0

// The Pico SDK ADC returns 12-bit values: 0 .. 4095.
#define ADC_MAX 4095

#endif
