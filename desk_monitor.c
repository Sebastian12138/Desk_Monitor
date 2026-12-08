// desk_monitor.c - Desk Environment Monitor, MVP (Milestone 2).
//
// Inputs : photoresistor (GP28), thermistor (GP27), button (GP3)
// Outputs: red LED (GP15), green LED (GP14), active buzzer via S8050 (GP16)
// Comms  : Pico -> PC  "DATA,..." every 500 ms, "EVENT,..." when something happens
//          PC -> Pico  text commands, one per line (type "help")
//
// Two cores, connected by two queues:
//   core 0 = the real-time job: button, sensors, filter, alert state machine, LEDs,
//            buzzer. It owns every setting and never waits on the USB link.
//   core 1 = the talking job: prints the lines core 0 sends (out_queue), and reads
//            commands from the PC, checks their spelling and range, and passes them
//            to core 0 (cmd_queue).
// The cores share no variables, only the two queues (the SDK protects each queue
// with a lock), so they cannot corrupt each other's data. If the PC stops reading,
// printf on core 1 can wait up to 0.5 s, but core 0 keeps running: when out_queue
// is full, core 0 drops the line and counts it instead of waiting.
//
// Alert logic: a problem (too dark, too hot, too cold, or a broken temperature
// sensor) must last DWELL_MS before the alert starts, and must be gone for CLEAR_MS
// before the alert ends. Hysteresis stops the alert from flickering when a reading
// sits right at a threshold.
// Button: short press during an alert = mute the buzzer for 60 s.
//         long press (2 s) = calibrate: "the light right now is normal".

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pico/multicore.h"
#include "pico/util/queue.h"
#include "hardware/adc.h"
#include "pins.h"

// ---------------------------------------------------------------- timing
#define SAMPLE_PERIOD_MS 100    // read the sensors every 100 ms
#define REPORT_PERIOD_MS 500    // send one DATA line every 500 ms
#define AVG_N            8      // moving average over the last 8 samples (0.8 s)
#define DWELL_MS         5000   // a problem must last 5 s before the alert starts
#define CLEAR_MS         3000   // ...and must be gone for 3 s before the alert ends
#define MUTE_MS          60000  // a short press mutes the alert buzzer for 60 s
#define LONG_PRESS_MS    2000   // hold the button 2 s to calibrate
#define DEBOUNCE_MS      20
#define BUTTON_BEEP_MS   100    // short beep to confirm a button press
#define CMD_MAX_LEN      48
#define CMD_IDLE_MS      300

// ---------------------------------------------------------------- thresholds
#define LIGHT_HYST       300    // raw counts: "dark" clears only below threshold - 300
#define TEMP_HYST_C      1.0f   // "hot" clears only below hot - 1 C ("cold": above cold + 1 C)
#define CAL_MARGIN       800    // calibration: dark threshold = normal light + 800
#define TEMP_MIN_VALID_C -20.0f // temperatures outside this range are impossible on a desk:
#define TEMP_MAX_VALID_C  80.0f // treat them as a sensor fault (shown as NA)

// ---------------------------------------------------------------- queues between the cores
#define LINE_LEN         128    // longest text line core 0 can send
#define OUT_QUEUE_LEN    16     // lines waiting to be printed (16 x 128 bytes = 2 KB)
#define CMD_QUEUE_LEN    8      // commands waiting for core 0

// core 0 -> core 1: one finished text line, printed as it is.
typedef struct {
    char text[LINE_LEN];
} line_t;

// core 1 -> core 0: a command that is already spelled correctly and in range.
typedef enum {
    CMD_STATUS, CMD_RED, CMD_GREEN, CMD_AUTO, CMD_BEEP, CMD_MUTE,
    CMD_CAL, CMD_THR, CMD_HOT, CMD_COLD
} cmd_kind_t;

typedef struct {
    cmd_kind_t kind;
    long value;         // on/off (1/0) for red and green; the number for thr/hot/cold
} command_t;

static queue_t out_queue;   // core 0 adds, core 1 removes
static queue_t cmd_queue;   // core 1 adds, core 0 removes

// =========================================================================
// CORE 0: sensing, alert logic and outputs. Everything below, down to the
// CORE 1 section, runs only on core 0.
// =========================================================================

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
    float t = 1.0f / (1.0f / 298.15f + logf(r_ntc / 10000.0f) / 3950.0f) - 273.15f;
    // Kelvin - 273 = Celsius 1/T = 1/T₀ + ln(R/R₀)/B
    if (t < TEMP_MIN_VALID_C || t > TEMP_MAX_VALID_C) return NAN;
    // A desk is never below -20 C or above 80 C, so such a result means a wiring
    // fault. Testing showed a disconnected 10k resistor reads about 40-170 counts
    // (130-185 C), not 0, so checking the raw value alone was not enough.
    return t;
}

// ---------------------------------------------------------------- moving average
// Keeps the last AVG_N samples and their sum, so the average is cheap to update.
typedef struct {
    uint16_t samples[AVG_N];
    uint32_t sum;
    uint8_t next;     // slot where the next sample goes
    uint8_t count;    // how many slots are filled (up to AVG_N)
} moving_avg_t;

// Add one sample and return the average of the stored samples.
static uint16_t avg_add(moving_avg_t *a, uint16_t x) {
    if (a->count == AVG_N) {
        a->sum -= a->samples[a->next];   // the buffer is full: drop the oldest sample
    } else {
        a->count++;
    }
    a->samples[a->next] = x;
    a->sum += x;
    a->next = (a->next + 1) % AVG_N;
    return (uint16_t)(a->sum / a->count);
}

static moving_avg_t light_filter, temp_filter;

// ---------------------------------------------------------------- core 0 state
typedef enum { STATE_NORMAL, STATE_PENDING, STATE_ALERT, STATE_RECOVERING } alert_state_t;
static const char *STATE_NAME[] = {"NORMAL", "PENDING", "ALERT", "RECOVERING"};

// Settings: changed by commands or by calibration.
static uint16_t dark_threshold = 2500;   // light average above this = dark (bigger raw = darker)
static int hot_c  = 30;                  // temperature above this = too hot
static int cold_c = 18;                  // temperature below this = too cold

// Latest filtered readings.
static uint16_t light_avg = 0;
static uint16_t temp_raw_avg = 0;
static float temp_c = NAN;

// Which problems are active right now.
static bool dark = false, hot = false, cold = false, temp_fault = false;

// Alert state machine.
static alert_state_t state = STATE_NORMAL;
static absolute_time_t pending_since;    // when the current problem started
static absolute_time_t clear_since;      // when the problem went away during an alert
static absolute_time_t mute_until;       // alert buzzer is muted while now < mute_until
static absolute_time_t beep_until;       // short feedback beep while now < beep_until

// LEDs: AUTO follows the alert state; the computer can switch to manual ("red on").
static bool auto_mode = true;
static bool red_on = false;
static bool green_on = false;

// Lines that could not be sent because out_queue was full (shown by "status").
static uint32_t dropped_lines = 0;

static void beep(uint32_t ms) { beep_until = make_timeout_time_ms(ms); }
static bool is_muted(void) { return !time_reached(mute_until); }

// Core 0's printf: format one line and hand it to core 1. Never waits: if the
// queue is full (the PC is not reading), the line is dropped and counted.
static void send(const char *fmt, ...) {
    line_t line;
    va_list args;
    va_start(args, fmt);
    vsnprintf(line.text, sizeof line.text, fmt, args);
    va_end(args);
    if (!queue_try_add(&out_queue, &line)) dropped_lines++;
}

// ---------------------------------------------------------------- alert logic
// Each problem turns ON at its threshold, but only turns OFF after the reading
// moves back past the threshold by the hysteresis amount. A reading that wobbles
// around the threshold (for example, the red LED shining on the photoresistor)
// therefore cannot switch the problem on and off.
static void update_problems(void) {
    if (!dark && light_avg > dark_threshold) dark = true;
    else if (dark && light_avg < dark_threshold - LIGHT_HYST) dark = false;

    temp_fault = isnan(temp_c);          // thermistor wire missing or shorted
    if (temp_fault) {
        hot = false;
        cold = false;
        return;
    }
    if (!hot && temp_c > hot_c) hot = true;
    else if (hot && temp_c < hot_c - TEMP_HYST_C) hot = false;

    if (!cold && temp_c < cold_c) cold = true;
    else if (cold && temp_c > cold_c + TEMP_HYST_C) cold = false;
}

// Text like "dark+hot" for the DATA and EVENT lines ("none" if nothing is wrong).
// Uses one static buffer, which is safe because only core 0 calls it.
static const char *problem_text(void) {
    static char text[32];
    text[0] = '\0';
    if (dark) strcat(text, "dark+");
    if (hot) strcat(text, "hot+");
    if (cold) strcat(text, "cold+");
    if (temp_fault) strcat(text, "sensor+");
    size_t n = strlen(text);
    if (n == 0) return "none";
    text[n - 1] = '\0';                  // remove the last '+'
    return text;
}

// NORMAL -> PENDING when a problem appears; PENDING -> ALERT if it lasts DWELL_MS.
// ALERT -> RECOVERING when the problem goes away; RECOVERING -> NORMAL only if it
// stays away for CLEAR_MS. One short low reading (for example, the ADC shifting
// while the buzzer draws current) therefore cannot end the alert.
static void update_state(absolute_time_t now) {
    bool problem = dark || hot || cold || temp_fault;
    switch (state) {
    case STATE_NORMAL:
        if (problem) {
            state = STATE_PENDING;
            pending_since = now;
        }
        break;
    case STATE_PENDING:
        if (!problem) {
            state = STATE_NORMAL;        // it was only a short blip
        } else if (absolute_time_diff_us(pending_since, now) >= DWELL_MS * 1000) {
            state = STATE_ALERT;
            send("EVENT,alert,%s", problem_text());
        }
        break;
    case STATE_ALERT:
        if (!problem) {
            state = STATE_RECOVERING;
            clear_since = now;
        }
        break;
    case STATE_RECOVERING:
        if (problem) {
            state = STATE_ALERT;         // it came back: still the same alert
        } else if (absolute_time_diff_us(clear_since, now) >= CLEAR_MS * 1000) {
            state = STATE_NORMAL;
            mute_until = now;            // un-mute, so the next alert is heard
            send("EVENT,clear");
        }
        break;
    default:                             // should never happen: fail safe and warn
        state = STATE_ALERT;
        break;
    }
}

// Long press or the "cal" command: the light right now counts as normal,
// so "dark" starts CAL_MARGIN counts above it.
static void calibrate(void) {
    int thr = light_avg + CAL_MARGIN;
    if (thr > 4000) thr = 4000;
    dark_threshold = (uint16_t)thr;
}

// Carry out one command from core 1. Spelling and number ranges were already
// checked there; checks that need the current settings (hot must stay above
// cold) happen here, because only core 0 knows the settings.
static void apply_command(const command_t *cmd) {
    switch (cmd->kind) {
    case CMD_STATUS:
        send("ACK status state=%s problems=%s thr=%u hot=%d cold=%d muted=%d leds=%s dropped=%lu",
             STATE_NAME[state], problem_text(), dark_threshold, hot_c, cold_c, is_muted(),
             auto_mode ? "auto" : "manual", (unsigned long)dropped_lines);
        break;
    case CMD_RED:
    case CMD_GREEN:
        auto_mode = false;               // manual control overrides the automatic LED rule
        if (cmd->kind == CMD_RED) red_on = cmd->value; else green_on = cmd->value;
        send("ACK %s %s (manual mode)", cmd->kind == CMD_RED ? "red" : "green",
             cmd->value ? "on" : "off");
        break;
    case CMD_AUTO:
        auto_mode = true;
        send("ACK auto");
        break;
    case CMD_BEEP:
        beep(300);
        send("ACK beep");
        break;
    case CMD_MUTE:
        mute_until = make_timeout_time_ms(MUTE_MS);
        send("ACK mute 60s");
        break;
    case CMD_CAL:
        calibrate();
        send("ACK cal thr=%u", dark_threshold);
        break;
    case CMD_THR:
        dark_threshold = (uint16_t)cmd->value;
        send("ACK thr %u", dark_threshold);
        break;
    case CMD_HOT:
        if (cmd->value > cold_c + 2) {
            hot_c = (int)cmd->value;
            send("ACK hot %d", hot_c);
        } else {
            send("ERR hot must be above cold + 2 (cold is %d)", cold_c);
        }
        break;
    case CMD_COLD:
        if (cmd->value < hot_c - 2) {
            cold_c = (int)cmd->value;
            send("ACK cold %d", cold_c);
        } else {
            send("ERR cold must be below hot - 2 (hot is %d)", hot_c);
        }
        break;
    default:
        send("ERR internal: unknown command %d", (int)cmd->kind);
        break;
    }
}

// =========================================================================
// CORE 1: USB text in and out. Uses printf and getchar; touches none of the
// core 0 variables above, only the two queues.
// =========================================================================

static void print_help(void) {
    printf("# commands: help | status | red on|off | green on|off | auto | beep | mute | cal"
           " | thr <100-4000> | hot <15-50> | cold <0-35>\n");
}

// Turn text into a whole number. True only if the whole text is a number
// between lo and hi; otherwise false and *out is left unchanged.
static bool parse_int(const char *text, long lo, long hi, long *out) {
    char *end;
    long v = strtol(text, &end, 10);
    if (end == text || *end != '\0' || v < lo || v > hi) return false;
    *out = v;
    return true;
}

// Turn one typed line into a command for core 0. Mistakes are answered here
// with ERR and never reach core 0.
static void parse_command(char *line) {
    for (char *p = line; *p; p++) {
        if (*p >= 'A' && *p <= 'Z') *p = (char)(*p - 'A' + 'a');
    }
    char word[16] = "", arg[16] = "";
    int n = sscanf(line, "%15s %15s", word, arg);
    if (n <= 0) return;  // Empty line.

    command_t cmd = {0};
    if (strcmp(word, "help") == 0) {
        print_help();                    // needs no settings, so core 1 answers it alone
        printf("ACK help\n");
        return;
    } else if (strcmp(word, "status") == 0) {
        cmd.kind = CMD_STATUS;
    } else if ((strcmp(word, "red") == 0 || strcmp(word, "green") == 0) &&
               (strcmp(arg, "on") == 0 || strcmp(arg, "off") == 0)) {
        cmd.kind = (word[0] == 'r') ? CMD_RED : CMD_GREEN;
        cmd.value = strcmp(arg, "on") == 0;
    } else if (strcmp(word, "auto") == 0) {
        cmd.kind = CMD_AUTO;
    } else if (strcmp(word, "beep") == 0) {
        cmd.kind = CMD_BEEP;
    } else if (strcmp(word, "mute") == 0) {
        cmd.kind = CMD_MUTE;
    } else if (strcmp(word, "cal") == 0) {
        cmd.kind = CMD_CAL;
    } else if (strcmp(word, "thr") == 0) {
        if (!parse_int(arg, 100, 4000, &cmd.value)) {
            printf("ERR thr needs a number 100-4000\n");  // Bad value: keep the old setting.
            return;
        }
        cmd.kind = CMD_THR;
    } else if (strcmp(word, "hot") == 0) {
        if (!parse_int(arg, 15, 50, &cmd.value)) {
            printf("ERR hot needs a number 15-50\n");
            return;
        }
        cmd.kind = CMD_HOT;
    } else if (strcmp(word, "cold") == 0) {
        if (!parse_int(arg, 0, 35, &cmd.value)) {
            printf("ERR cold needs a number 0-35\n");
            return;
        }
        cmd.kind = CMD_COLD;
    } else {
        printf("ERR unknown command '%s' (type help)\n", word);
        return;
    }
    if (!queue_try_add(&cmd_queue, &cmd)) {
        printf("ERR busy, try again\n");  // core 0 has 8 commands waiting already
    }
}

static void poll_usb_input(void) {
    static char buf[CMD_MAX_LEN + 1];
    static size_t len = 0;
    static bool overflow = false;
    static absolute_time_t last_rx;

    for (int i = 0; i < 64; i++) {  // Limit work per loop so printing keeps going too.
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
                parse_command(buf);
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

static void core1_main(void) {
    bool banner_sent = false;
    line_t line;
    while (true) {
        // Print the banner each time a terminal opens the port.
        if (!stdio_usb_connected()) {
            banner_sent = false;
        } else if (!banner_sent) {
            printf("# desk_monitor MVP (dual core)\n");
            printf("# DATA,ms,light_avg,temp_raw_avg,temp_c,button,red,green,buzzer,state,problems\n");
            print_help();
            banner_sent = true;
        }

        // Print everything core 0 has sent. With no terminal open, printf
        // throws the text away, so the queue still empties.
        while (queue_try_remove(&out_queue, &line)) {
            printf("%s\n", line.text);
        }

        poll_usb_input();
        sleep_ms(1);
    }
}

// =========================================================================
// main: set up, start core 1, then run the core 0 loop.
// =========================================================================
int main(void) {
    stdio_init_all();

    adc_init();
    adc_gpio_init(LIGHT_PIN);
    adc_gpio_init(TEMP_PIN);

    gpio_init(BUTTON_PIN);
    gpio_set_dir(BUTTON_PIN, GPIO_IN);
    gpio_pull_up(BUTTON_PIN);

    const uint outputs[] = {RED_LED_PIN, GREEN_LED_PIN, BUZZER_PIN};
    for (int i = 0; i < 3; i++) {
        gpio_init(outputs[i]);
        gpio_set_dir(outputs[i], GPIO_OUT);
        gpio_put(outputs[i], 0);
    }

    // The queues must exist before core 1 starts using them.
    queue_init(&out_queue, sizeof(line_t), OUT_QUEUE_LEN);
    queue_init(&cmd_queue, sizeof(command_t), CMD_QUEUE_LEN);
    multicore_launch_core1(core1_main);

    absolute_time_t start = get_absolute_time();
    beep_until = mute_until = pending_since = clear_since = start;  // nothing beeping or muted

    bool raw_prev = false, button_down = false, long_press_done = false;
    absolute_time_t raw_changed = start, pressed_at = start;
    absolute_time_t next_sample = start, next_report = start;

    while (true) {
        absolute_time_t now = get_absolute_time();
        uint32_t ms = to_ms_since_boot(now);

        // 1) Button: debounce (stable for 20 ms), then short press or long press.
        bool raw = !gpio_get(BUTTON_PIN);
        if (raw != raw_prev) {
            raw_prev = raw;
            raw_changed = now;
        }
        if (raw != button_down && absolute_time_diff_us(raw_changed, now) >= DEBOUNCE_MS * 1000) {
            button_down = raw;
            if (button_down) {                         // just pressed: start timing it
                pressed_at = now;
                long_press_done = false;
            } else if (!long_press_done) {             // released before 2 s: short press
                if (state == STATE_ALERT || state == STATE_RECOVERING) {
                    mute_until = make_timeout_time_ms(MUTE_MS);
                    send("EVENT,mute");
                } else {
                    send("EVENT,button");
                }
                beep(BUTTON_BEEP_MS);
            }
        }
        if (button_down && !long_press_done &&
            absolute_time_diff_us(pressed_at, now) >= LONG_PRESS_MS * 1000) {
            long_press_done = true;                    // fires once, while still held
            calibrate();
            beep(400);
            send("EVENT,calibrated,thr=%u", dark_threshold);
        }

        // 2) Commands that core 1 has checked and passed on.
        command_t cmd;
        while (queue_try_remove(&cmd_queue, &cmd)) {
            apply_command(&cmd);
        }

        // 3) Sensors -> filter -> problems -> state machine, every SAMPLE_PERIOD_MS.
        if (time_reached(next_sample)) {
            next_sample = delayed_by_ms(next_sample, SAMPLE_PERIOD_MS);
            light_avg = avg_add(&light_filter, read_adc(LIGHT_PIN));
            temp_raw_avg = avg_add(&temp_filter, read_adc(TEMP_PIN));
            temp_c = ntc_celsius(temp_raw_avg);
            update_problems();
            update_state(now);
        }

        // 4) Outputs.
        if (auto_mode) {
            red_on = (state == STATE_ALERT || state == STATE_RECOVERING);
            // Green: steady when normal, blinking while a problem waits out the dwell time.
            green_on = (state == STATE_NORMAL) || (state == STATE_PENDING && ms % 500 < 250);
        }
        bool alarm_sound = (state == STATE_ALERT) && !is_muted() && ms % 1000 < 200;
        bool buzzing = alarm_sound || !time_reached(beep_until);
        gpio_put(RED_LED_PIN, red_on);
        gpio_put(GREEN_LED_PIN, green_on);
        gpio_put(BUZZER_PIN, buzzing);

        // 5) Report, every REPORT_PERIOD_MS (after the outputs, so DATA shows them as they are now).
        if (time_reached(next_report)) {
            next_report = delayed_by_ms(next_report, REPORT_PERIOD_MS);
            char temp_text[8];
            if (isnan(temp_c)) strcpy(temp_text, "NA");
            else snprintf(temp_text, sizeof temp_text, "%.1f", temp_c);
            send("DATA,%lu,%u,%u,%s,%d,%d,%d,%d,%s,%s", (unsigned long)ms, light_avg,
                 temp_raw_avg, temp_text, button_down, red_on, green_on, buzzing,
                 STATE_NAME[state], problem_text());
        }

        sleep_ms(1);
    }
}
