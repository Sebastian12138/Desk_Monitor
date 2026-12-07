
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/adc.h"
#include "hardware/pwm.h"
#include "pins.h"

#define SAMPLE_PERIOD_MS 500 // sample period
#define DEBOUNCE_MS      20
#define BUTTON_BEEP_MS   150
#define CMD_MAX_LEN      48

// ---------------------------------------------------------------- sensors
static uint16_t read_adc(uint gpio) {
    adc_select_input(gpio - 26);
    (void)adc_read();
    return adc_read();
} 
// read the light or temperature ADC pin twice, discarding the first reading. 
//  The Pico ADC is slow to settle after switching channels, 
// so the first reading is often wrong.

static float ntc_celsius(uint16_t raw) {
    if (raw < 20 || raw > ADC_MAX - 20) return NAN;  // clear to 0 or 4095
    // means Wire missing or shorted.
    float u = raw / (float)(ADC_MAX + 1);
    float r_ntc = 10000.0f * u / (1.0f - u);
    return 1.0f / (1.0f / 298.15f + logf(r_ntc / 10000.0f) / 3950.0f) - 273.15f; 
    // Kelvin - 273 = Celsius 1/T = 1/T₀ + ln(R/R₀)/B
}

// ---------------------------------------------------------------- buzzer
static uint buzzer_slice;

static void buzzer_init(void) {
#if BUZZER_IS_PASSIVE
    gpio_set_function(BUZZER_PIN, GPIO_FUNC_PWM);
    buzzer_slice = pwm_gpio_to_slice_num(BUZZER_PIN);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, 150.0f);
    pwm_config_set_wrap(&cfg, 399);
    pwm_init(buzzer_slice, &cfg, true);
    pwm_set_gpio_level(BUZZER_PIN, 0);
#else
    gpio_init(BUZZER_PIN);
    gpio_set_dir(BUZZER_PIN, GPIO_OUT);
    gpio_put(BUZZER_PIN, 0);
#endif
}

static void buzzer_set(bool on) {
#if BUZZER_IS_PASSIVE
    pwm_set_gpio_level(BUZZER_PIN, on ? 200 : 0);
#else
    gpio_put(BUZZER_PIN, on);
#endif
}

static bool auto_mode = true;
static bool red_on = false;
static bool green_on = false;
static uint16_t dark_threshold = 2500;      // Raw ADC value; bigger raw = darker.
static absolute_time_t beep_until;          // Buzzer is on while now < beep_until.
static uint16_t last_light_raw = 0;

static void beep(uint32_t ms) { beep_until = make_timeout_time_ms(ms); }


static void print_help(void) {
    printf("# commands: help | status | red on|off | green on|off | auto | beep | thr <100-4000>\n");
}

static void handle_command(char *line) {
    for (char *p = line; *p; p++) {  
        if (*p >= 'A' && *p <= 'Z') *p = (char)(*p - 'A' + 'a');
    }
    char word[16] = "", arg[16] = "";
    int n = sscanf(line, "%15s %15s", word, arg);
    if (n <= 0) return;  // Empty line.

    if (strcmp(word, "help") == 0) {
        print_help();
        printf("ACK help\n");
    } else if (strcmp(word, "status") == 0) {
        printf("ACK status mode=%s thr=%u buzzer=%s\n", auto_mode ? "auto" : "manual",
               dark_threshold, BUZZER_IS_PASSIVE ? "passive" : "active");
    } else if ((strcmp(word, "red") == 0 || strcmp(word, "green") == 0) &&
               (strcmp(arg, "on") == 0 || strcmp(arg, "off") == 0)) {
        auto_mode = false;  // Manual control overrides the automatic LED rule.
        bool value = strcmp(arg, "on") == 0;
        if (word[0] == 'r') red_on = value; else green_on = value;
        printf("ACK %s %s (manual mode)\n", word, arg);
    } else if (strcmp(word, "auto") == 0) {
        auto_mode = true;
        printf("ACK auto\n");
    } else if (strcmp(word, "beep") == 0) {
        beep(300);
        printf("ACK beep\n");
    } else if (strcmp(word, "thr") == 0) {
        char *end;
        long v = strtol(arg, &end, 10);
        if (n == 2 && *end == '\0' && v >= 100 && v <= 4000) {
            dark_threshold = (uint16_t)v;
            printf("ACK thr %u\n", dark_threshold);
        } else {
            printf("ERR thr needs a number 100-4000\n");  // Bad value: keep the old setting.
        }
    } else {
        printf("ERR unknown command '%s' (type help)\n", word);
    }
}


#define CMD_IDLE_MS 300
static void poll_usb_input(void) {
    static char buf[CMD_MAX_LEN + 1];
    static size_t len = 0;
    static bool overflow = false;
    static absolute_time_t last_rx;

    for (int i = 0; i < 64; i++) {  // Limit work per loop so the rest keeps running.
        int c = getchar_timeout_us(0);
        if (c == PICO_ERROR_TIMEOUT) {
            if ((len > 0 || overflow) &&
                absolute_time_diff_us(last_rx, get_absolute_time()) > CMD_IDLE_MS * 1000) {
                c = '\n';  // Treat the quiet gap as the end of the command.
            } else {
                return;
            }
        } else {
            last_rx = get_absolute_time();
        }
        if (c == '\r' || c == '\n') {
            if (overflow) {
                printf("ERR command too long\n");
            } else if (len > 0) {
                buf[len] = '\0';
                handle_command(buf);
            }
            len = 0;
            overflow = false;
        } else if (len < CMD_MAX_LEN) {
            buf[len++] = (char)c;
        } else {
            overflow = true;  // Drop the rest of this line.
        }
    }
}


int main(void) {
    stdio_init_all();

    adc_init();
    adc_gpio_init(LIGHT_PIN);
    adc_gpio_init(TEMP_PIN);

    gpio_init(BUTTON_PIN);
    gpio_set_dir(BUTTON_PIN, GPIO_IN);
    gpio_pull_up(BUTTON_PIN);

    const uint leds[] = {RED_LED_PIN, GREEN_LED_PIN};
    for (int i = 0; i < 2; i++) {
        gpio_init(leds[i]);
        gpio_set_dir(leds[i], GPIO_OUT);
        gpio_put(leds[i], 0);
    }
    buzzer_init();
    beep_until = get_absolute_time();

    bool raw_prev = false, button_down = false;
    absolute_time_t raw_changed = get_absolute_time();
    absolute_time_t next_sample = get_absolute_time();
    bool banner_sent = false;

    while (true) {
        absolute_time_t now = get_absolute_time();

        // Print the banner each time a terminal opens the port.
        if (!stdio_usb_connected()) {
            banner_sent = false;
        } else if (!banner_sent) {
            printf("# desk_monitor M1 demo\n");
            printf("# DATA,Time_ms,light_raw,temp_raw,temp_c,button,red,green,buzzer\n");
            print_help();
            banner_sent = true;
        }

        // 1) Button with debounce: accept a new state only after it is stable for 20 ms.
        bool raw = !gpio_get(BUTTON_PIN);
        if (raw != raw_prev) {
            raw_prev = raw;
            raw_changed = now;
        }
        if (raw != button_down && absolute_time_diff_us(raw_changed, now) >= DEBOUNCE_MS * 1000) {
            button_down = raw;
            if (button_down) {
                beep(BUTTON_BEEP_MS);
                printf("EVENT,button\n");
            }
        }

        // 2) Commands from the computer.
        poll_usb_input();

        // 3) Sensors + report, every SAMPLE_PERIOD_MS.
        if (time_reached(next_sample)) {
            next_sample = delayed_by_ms(next_sample, SAMPLE_PERIOD_MS);
            last_light_raw = read_adc(LIGHT_PIN);
            uint16_t temp_raw = read_adc(TEMP_PIN);
            float temp_c = ntc_celsius(temp_raw);
            bool buzzing = !time_reached(beep_until);

            printf("DATA,%llu,%u,%u,", (unsigned long long)(to_us_since_boot(now) / 1000),
                   last_light_raw, temp_raw);
            if (isnan(temp_c)) printf("NA,"); else printf("%.1f,", temp_c);
            printf("%d,%d,%d,%d\n", button_down, red_on, green_on, buzzing);
        }

        // 4) Outputs.
        if (auto_mode) {
            bool dark = last_light_raw > dark_threshold;
            red_on = dark;
            green_on = !dark;
        }
        gpio_put(RED_LED_PIN, red_on);
        gpio_put(GREEN_LED_PIN, green_on);
        buzzer_set(!time_reached(beep_until));

        sleep_ms(1);
    }
}
