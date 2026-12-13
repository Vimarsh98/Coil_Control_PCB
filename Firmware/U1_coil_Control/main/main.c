#include <stdio.h>
#include <string.h>
#include <strings.h>   // strcasecmp
#include <stdlib.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "hw_config.h"
#include "i2c_bus.h"
#include "pca9685.h"
#include "coil.h"
#include "config_store.h"
#include "uart_console.h"
#include "status_led.h"
#include "temp_db.h"

static const char *TAG = "main";
static u1_config_t s_cfg;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static const char *mode_str(coil_mode_t m)
{
    switch (m) {
        case COIL_MODE_MANUAL:     return "MANUAL";
        case COIL_MODE_CLOSEDLOOP: return "CLOSEDLOOP";
        case COIL_MODE_WAVE_SINE:  return "WAVE_SINE";
        case COIL_MODE_WAVE_TRI:   return "WAVE_TRI";
        default:                   return "UNKNOWN";
    }
}

static coil_mode_t mode_from_str(const char *s)
{
    if (strcasecmp(s, "MANUAL") == 0)     return COIL_MODE_MANUAL;
    if (strcasecmp(s, "CLOSEDLOOP") == 0) return COIL_MODE_CLOSEDLOOP;
    if (strcasecmp(s, "WAVE_SINE") == 0)  return COIL_MODE_WAVE_SINE;
    if (strcasecmp(s, "WAVE_TRI") == 0)   return COIL_MODE_WAVE_TRI;
    return (coil_mode_t)0xFF;
}

static const char *dir_str(coil_dir_t d)
{
    switch (d) {
        case COIL_DIR_FORWARD: return "F";
        case COIL_DIR_REVERSE: return "R";
        default:                return "-";
    }
}

static const char *fault_str(coil_fault_t f)
{
    switch (f) {
        case COIL_FAULT_NONE:        return "OK";
        case COIL_FAULT_OVERCURRENT: return "OVERCURRENT";
        case COIL_FAULT_I2C_PWM:     return "I2C_PWM";
        case COIL_FAULT_I2C_SHUNT:   return "I2C_SHUNT";
        case COIL_FAULT_I2C_BTS:     return "I2C_BTS";
        default:                     return "UNKNOWN";
    }
}

static int group_from_str(const char *s, coil_group_t *out)
{
    if (strcasecmp(s, "A") == 0 || strcmp(s, "1") == 0) { *out = GROUP_A; return 0; }
    if (strcasecmp(s, "B") == 0 || strcmp(s, "2") == 0) { *out = GROUP_B; return 0; }
    if (strcasecmp(s, "C") == 0 || strcmp(s, "3") == 0) { *out = GROUP_C; return 0; }
    return -1;
}

static void save_coil_to_cfg(uint8_t id)
{
    const coil_state_t *c = coil_get_state(id);
    if (!c) return;
    coil_persist_t *p = &s_cfg.coils[id - 1];
    p->mode = (uint8_t)c->mode;
    p->i_limit_a = c->i_limit_a;
    p->pi_kp = c->pi_kp;
    p->pi_ki = c->pi_ki;
    p->wave_is_tri = c->wave_is_tri;
    p->wave_amp_a = c->wave_amp_a;
    p->wave_freq_hz = c->wave_freq_hz;
    p->wave_offset_a = c->wave_offset_a;
    p->bts_cal_scale = c->bts_cal_scale;
    p->bts_cal_offset = c->bts_cal_offset;
}

// ---------------------------------------------------------------------------
// Telemetry
// ---------------------------------------------------------------------------

static void emit_telemetry(void)
{
    uint64_t ts = (uint64_t)(esp_timer_get_time() / 1000);
    int fault_count = 0;
    char line[192];

    for (uint8_t id = 1; id <= COIL_COUNT; id++) {
        const coil_state_t *c = coil_get_state(id);
        snprintf(line, sizeof(line), "K,%" PRIu64 ",%u,%d,%s,%s,%.2f,%.4f,%.4f,%d,%s",
                 ts, id, c->enabled ? 1 : 0, mode_str(c->mode), dir_str(c->dir), c->duty_pct,
                 c->i_shunt_a, c->i_bts_a, c->fault != COIL_FAULT_NONE ? 1 : 0, fault_str(c->fault));
        uart_console_send_line(line);
        if (c->fault != COIL_FAULT_NONE) fault_count++;
    }

    snprintf(line, sizeof(line), "CK,%" PRIu64 ",%d,%d,%lu",
             ts, COIL_COUNT, fault_count, (unsigned long)coil_last_cycle_ms());
    uart_console_send_line(line);
}

// ---------------------------------------------------------------------------
// Command handling
// ---------------------------------------------------------------------------

static void print_help(void)
{
    static const char *lines[] = {
        "HELP,Commands:",
        "HELP,  PING                                        - liveness check",
        "HELP,  GET_STATUS                                  - overall status",
        "HELP,  SCAN                                         - probe every expected I2C device",
        "HELP,  GET_COIL,<id>                                - one-shot read for coil id (1-21)",
        "HELP,  GET_GROUP,<A|B|C>                            - PWM group status",
        "HELP,  COIL_EN,<id>,<0|1>                           - software enable/disable a coil",
        "HELP,  COIL_MODE,<id>,<MANUAL|CLOSEDLOOP|WAVE_SINE|WAVE_TRI>",
        "HELP,  COIL_SET_DUTY,<id>,<F|R|S>,<duty_pct 0.00-100.00> - manual drive (MANUAL mode only)",
        "HELP,  COIL_STOP,<id>",
        "HELP,  COIL_SET_SP,<id>,<amps>                      - CLOSEDLOOP current setpoint",
        "HELP,  COIL_SET_PI,<id>,<kp>,<ki>",
        "HELP,  COIL_GET_PI,<id>",
        "HELP,  COIL_SET_ILIMIT,<id>,<amps>",
        "HELP,  COIL_SET_WAVE,<id>,<SINE|TRI>,<amp_A>,<freq_hz 0.1-100>,<offset_A>",
        "HELP,  COIL_WAVE_START,<id> / COIL_WAVE_STOP,<id>",
        "HELP,  COIL_SET_BTS_CAL,<id>,<scale>,<offset>       - calibrate IS-pin current vs shunt reading",
        "HELP,  COIL_CLEAR_FAULT,<id>",
        "HELP,  GROUP_SET_FREQ,<A|B|C>,<hz 24-1526>          - shared PWM carrier freq for that PCA9685",
        "HELP,  GROUP_EN,<A|B|C>,<0|1>                       - hardware OE for that whole group",
        "HELP,  LED_EN,<0|1>                                 - turn U1's onboard heartbeat LED on/off",
        "HELP,  SAVE                                         - persist all coil/group/LED settings to flash",
        "HELP,  GET_TEMPS                                    - dump U1's latest copy of every U9 temperature:",
        "HELP,                                                 TEMP,<rom>,<temp_c>,<fault>,<fault_str>,<seg>,<age_ms> ...",
        "HELP,                                                 TEMPS_END,<n>,<u9_sensors>,<u9_faults>,<synced>,<cycle_age_ms>",
        "HELP,  TEMPS_CLEAR                                  - forget stored temperatures (e.g. after U9 SCAN)",
        "HELP,  U9,<command>                                 - relay <command> to U9 over UART2 (RXP/TXP);",
        "HELP,                                                 U9's reply lines come back as U9RX,<line>",
        "HELP,  HELP",
    };
    for (size_t i = 0; i < sizeof(lines) / sizeof(lines[0]); i++) {
        uart_console_send_line(lines[i]);
    }
}

static void do_scan(void)
{
    int present = 0, missing = 0;
    char line[96];

    i2c_bus_select_segment(I2C_SEG_RAIL);
    const struct { const char *name; uint8_t addr; } rail[] = {
        { "RAIL_3V3", RAIL_SENSE_3V3_ADDR }, { "RAIL_5V", RAIL_SENSE_5V_ADDR },
    };
    for (size_t i = 0; i < sizeof(rail) / sizeof(rail[0]); i++) {
        bool ok = i2c_bus_probe(rail[i].addr);
        snprintf(line, sizeof(line), "I2CDEV,%s,0x%02X,%d", rail[i].name, rail[i].addr, ok ? 1 : 0);
        uart_console_send_line(line);
        ok ? present++ : missing++;
    }

    for (coil_group_t g = 0; g < GROUP_COUNT; g++) {
        const group_config_t *gc = &GROUP_CONFIG[g];

        i2c_bus_select_segment(I2C_SEG_PWM);
        bool pwm_ok = i2c_bus_probe(gc->pca9685_addr);
        snprintf(line, sizeof(line), "I2CDEV,PCA9685_%s,0x%02X,%d", gc->name, gc->pca9685_addr, pwm_ok ? 1 : 0);
        uart_console_send_line(line);
        pwm_ok ? present++ : missing++;

        i2c_bus_select_segment(I2C_SEG_ADC);
        bool adc_ok = i2c_bus_probe(gc->ads7828_addr);
        snprintf(line, sizeof(line), "I2CDEV,ADS7828_%s,0x%02X,%d", gc->name, gc->ads7828_addr, adc_ok ? 1 : 0);
        uart_console_send_line(line);
        adc_ok ? present++ : missing++;

        i2c_bus_select_segment(g == GROUP_A ? I2C_SEG_COIL_A : (g == GROUP_B ? I2C_SEG_COIL_B : I2C_SEG_COIL_C));
        for (uint8_t id = gc->coil_start; id <= gc->coil_end; id++) {
            const coil_config_t *cc = hw_coil_config(id);
            uint8_t addr = hw_ina228_coil_addr(cc->local_index);
            bool ok = i2c_bus_probe(addr);
            snprintf(line, sizeof(line), "I2CDEV,INA228_COIL%u,0x%02X,%d", id, addr, ok ? 1 : 0);
            uart_console_send_line(line);
            ok ? present++ : missing++;
        }
    }

    char summary[64];
    snprintf(summary, sizeof(summary), "EVT,SCAN_COMPLETE,present=%d,missing=%d", present, missing);
    uart_console_send_line(summary);
}

static void handle_command(const char *line_in)
{
    // "U9,<raw command>" -- transparent relay to U9 over UART2 (RXP/TXP).
    // Checked BEFORE the generic comma-tokenizer below: U9's own command
    // syntax is space-delimited (e.g. "SET_ID 28FF641E0417036A LABEL"), so
    // splitting this line on every comma first would mangle it. See
    // uart_console.h for the full relay design.
    if (strncasecmp(line_in, "U9,", 3) == 0) {
        uart_console_send_to_u9(line_in + 3);
        return;
    }

    char line[UART_LINE_MAX_LEN];
    strncpy(line, line_in, sizeof(line) - 1);
    line[sizeof(line) - 1] = '\0';

    char *save = NULL;
    char *cmd = strtok_r(line, ",", &save);
    if (!cmd) return;

    char *args[6] = {0};
    int nargs = 0;
    char *tok;
    while (nargs < 6 && (tok = strtok_r(NULL, ",", &save)) != NULL) {
        args[nargs++] = tok;
    }

    char reply[128];

    if (strcasecmp(cmd, "PING") == 0) {
        uart_console_send_line("PONG");

    } else if (strcasecmp(cmd, "HELP") == 0) {
        print_help();

    } else if (strcasecmp(cmd, "GET_STATUS") == 0) {
        int faults = 0;
        for (uint8_t id = 1; id <= COIL_COUNT; id++) {
            if (coil_get_state(id)->fault != COIL_FAULT_NONE) faults++;
        }
        snprintf(reply, sizeof(reply), "STATUS,coils=%d,groups=%d,fault_count=%d,cycle_ms=%lu,led_en=%d",
                 COIL_COUNT, GROUP_COUNT, faults, (unsigned long)coil_last_cycle_ms(),
                 status_led_is_enabled() ? 1 : 0);
        uart_console_send_line(reply);

    } else if (strcasecmp(cmd, "SCAN") == 0) {
        do_scan();

    } else if (strcasecmp(cmd, "GET_COIL") == 0 && nargs >= 1) {
        uint8_t id = (uint8_t)atoi(args[0]);
        const coil_state_t *c = coil_get_state(id);
        if (!c) { uart_console_send_line("ERR,INVALID_COIL_ID"); return; }
        snprintf(reply, sizeof(reply), "K,%" PRIu64 ",%u,%d,%s,%s,%.2f,%.4f,%.4f,%d,%s",
                 (uint64_t)(esp_timer_get_time() / 1000), id, c->enabled ? 1 : 0, mode_str(c->mode),
                 dir_str(c->dir), c->duty_pct, c->i_shunt_a, c->i_bts_a,
                 c->fault != COIL_FAULT_NONE ? 1 : 0, fault_str(c->fault));
        uart_console_send_line(reply);

    } else if (strcasecmp(cmd, "GET_GROUP") == 0 && nargs >= 1) {
        coil_group_t g;
        if (group_from_str(args[0], &g) != 0) { uart_console_send_line("ERR,INVALID_GROUP"); return; }
        snprintf(reply, sizeof(reply), "GRP,%s,freq_hz=%.1f", GROUP_CONFIG[g].name, s_cfg.group_freq_hz[g]);
        uart_console_send_line(reply);

    } else if (strcasecmp(cmd, "COIL_EN") == 0 && nargs >= 2) {
        uint8_t id = (uint8_t)atoi(args[0]);
        bool en = atoi(args[1]) != 0;
        if (coil_set_enabled(id, en) == ESP_OK) {
            snprintf(reply, sizeof(reply), "OK,COIL_EN,%u,%d", id, en ? 1 : 0);
            uart_console_send_line(reply);
        } else {
            uart_console_send_line("ERR,INVALID_COIL_ID");
        }

    } else if (strcasecmp(cmd, "COIL_MODE") == 0 && nargs >= 2) {
        uint8_t id = (uint8_t)atoi(args[0]);
        coil_mode_t m = mode_from_str(args[1]);
        const coil_state_t *c = coil_get_state(id);
        if (!c) { uart_console_send_line("ERR,INVALID_COIL_ID"); return; }
        if (m == (coil_mode_t)0xFF) { uart_console_send_line("ERR,INVALID_MODE"); return; }
        if (!c->enabled) { snprintf(reply, sizeof(reply), "ERR,COIL_DISABLED,%u", id); uart_console_send_line(reply); return; }
        if (c->fault != COIL_FAULT_NONE) { snprintf(reply, sizeof(reply), "ERR,FAULT_ACTIVE,%u", id); uart_console_send_line(reply); return; }
        coil_set_mode(id, m);
        snprintf(reply, sizeof(reply), "OK,COIL_MODE,%u,%s", id, mode_str(m));
        uart_console_send_line(reply);

    } else if (strcasecmp(cmd, "COIL_SET_DUTY") == 0 && nargs >= 3) {
        uint8_t id = (uint8_t)atoi(args[0]);
        const coil_state_t *c = coil_get_state(id);
        if (!c) { uart_console_send_line("ERR,INVALID_COIL_ID"); return; }
        if (!c->enabled) { snprintf(reply, sizeof(reply), "ERR,COIL_DISABLED,%u", id); uart_console_send_line(reply); return; }
        if (c->fault != COIL_FAULT_NONE) { snprintf(reply, sizeof(reply), "ERR,FAULT_ACTIVE,%u", id); uart_console_send_line(reply); return; }
        if (c->mode != COIL_MODE_MANUAL) { snprintf(reply, sizeof(reply), "ERR,WRONG_MODE,%u", id); uart_console_send_line(reply); return; }
        coil_dir_t dir = COIL_DIR_STOP;
        if (strcasecmp(args[1], "F") == 0) dir = COIL_DIR_FORWARD;
        else if (strcasecmp(args[1], "R") == 0) dir = COIL_DIR_REVERSE;
        float duty = strtof(args[2], NULL);
        if (duty < 0.0f || duty > 100.0f) { uart_console_send_line("ERR,INVALID_DUTY"); return; }
        coil_set_manual(id, dir, duty);
        snprintf(reply, sizeof(reply), "OK,COIL_SET_DUTY,%u,%s,%.2f", id, args[1], duty);
        uart_console_send_line(reply);

    } else if (strcasecmp(cmd, "COIL_STOP") == 0 && nargs >= 1) {
        uint8_t id = (uint8_t)atoi(args[0]);
        if (coil_stop(id) == ESP_OK) { snprintf(reply, sizeof(reply), "OK,COIL_STOP,%u", id); uart_console_send_line(reply); }
        else uart_console_send_line("ERR,INVALID_COIL_ID");

    } else if (strcasecmp(cmd, "COIL_SET_SP") == 0 && nargs >= 2) {
        uint8_t id = (uint8_t)atoi(args[0]);
        float amps = strtof(args[1], NULL);
        esp_err_t e = coil_set_current_sp(id, amps);
        if (e == ESP_OK) { snprintf(reply, sizeof(reply), "OK,COIL_SET_SP,%u,%.4f", id, amps); uart_console_send_line(reply); }
        else if (e == ESP_ERR_INVALID_STATE) { snprintf(reply, sizeof(reply), "ERR,WRONG_MODE,%u", id); uart_console_send_line(reply); }
        else uart_console_send_line("ERR,INVALID_COIL_ID");

    } else if (strcasecmp(cmd, "COIL_SET_PI") == 0 && nargs >= 3) {
        uint8_t id = (uint8_t)atoi(args[0]);
        float kp = strtof(args[1], NULL), ki = strtof(args[2], NULL);
        if (coil_set_pi_gains(id, kp, ki) == ESP_OK) {
            snprintf(reply, sizeof(reply), "OK,COIL_SET_PI,%u,%.3f,%.3f", id, kp, ki);
            uart_console_send_line(reply);
        } else uart_console_send_line("ERR,INVALID_COIL_ID");

    } else if (strcasecmp(cmd, "COIL_GET_PI") == 0 && nargs >= 1) {
        uint8_t id = (uint8_t)atoi(args[0]);
        const coil_state_t *c = coil_get_state(id);
        if (!c) { uart_console_send_line("ERR,INVALID_COIL_ID"); return; }
        snprintf(reply, sizeof(reply), "PI,%u,kp=%.3f,ki=%.3f", id, c->pi_kp, c->pi_ki);
        uart_console_send_line(reply);

    } else if (strcasecmp(cmd, "COIL_SET_ILIMIT") == 0 && nargs >= 2) {
        uint8_t id = (uint8_t)atoi(args[0]);
        float amps = strtof(args[1], NULL);
        if (coil_set_ilimit(id, amps) == ESP_OK) {
            snprintf(reply, sizeof(reply), "OK,COIL_SET_ILIMIT,%u,%.3f", id, amps);
            uart_console_send_line(reply);
        } else uart_console_send_line("ERR,INVALID_ILIMIT");

    } else if (strcasecmp(cmd, "COIL_SET_WAVE") == 0 && nargs >= 5) {
        uint8_t id = (uint8_t)atoi(args[0]);
        bool is_tri;
        if (strcasecmp(args[1], "SINE") == 0) is_tri = false;
        else if (strcasecmp(args[1], "TRI") == 0) is_tri = true;
        else { uart_console_send_line("ERR,INVALID_SHAPE"); return; }
        float amp = strtof(args[2], NULL), freq = strtof(args[3], NULL), offset = strtof(args[4], NULL);
        esp_err_t e = coil_set_wave(id, is_tri, amp, freq, offset);
        if (e == ESP_OK) {
            snprintf(reply, sizeof(reply), "OK,COIL_SET_WAVE,%u,%s,%.3f,%.3f,%.3f", id, args[1], amp, freq, offset);
            uart_console_send_line(reply);
        } else if (e == ESP_ERR_INVALID_ARG) {
            uart_console_send_line("ERR,INVALID_FREQ - range 0.1-100 Hz");
        } else uart_console_send_line("ERR,INVALID_COIL_ID");

    } else if (strcasecmp(cmd, "COIL_WAVE_START") == 0 && nargs >= 1) {
        uint8_t id = (uint8_t)atoi(args[0]);
        const coil_state_t *c = coil_get_state(id);
        esp_err_t e = coil_wave_start(id);
        if (e == ESP_OK) { snprintf(reply, sizeof(reply), "OK,WAVE_RUNNING,%u", id); uart_console_send_line(reply); }
        else if (!c) uart_console_send_line("ERR,INVALID_COIL_ID");
        else if (!c->enabled) { snprintf(reply, sizeof(reply), "ERR,COIL_DISABLED,%u", id); uart_console_send_line(reply); }
        else { snprintf(reply, sizeof(reply), "ERR,CALL_SET_WAVE_FIRST,%u", id); uart_console_send_line(reply); }

    } else if (strcasecmp(cmd, "COIL_WAVE_STOP") == 0 && nargs >= 1) {
        uint8_t id = (uint8_t)atoi(args[0]);
        if (coil_wave_stop(id) == ESP_OK) { snprintf(reply, sizeof(reply), "OK,WAVE_STOPPED,%u", id); uart_console_send_line(reply); }
        else uart_console_send_line("ERR,INVALID_COIL_ID");

    } else if (strcasecmp(cmd, "COIL_SET_BTS_CAL") == 0 && nargs >= 3) {
        uint8_t id = (uint8_t)atoi(args[0]);
        float scale = strtof(args[1], NULL), offset = strtof(args[2], NULL);
        if (coil_set_bts_cal(id, scale, offset) == ESP_OK) {
            snprintf(reply, sizeof(reply), "OK,COIL_SET_BTS_CAL,%u,%.4f,%.4f", id, scale, offset);
            uart_console_send_line(reply);
        } else uart_console_send_line("ERR,INVALID_COIL_ID");

    } else if (strcasecmp(cmd, "COIL_CLEAR_FAULT") == 0 && nargs >= 1) {
        uint8_t id = (uint8_t)atoi(args[0]);
        if (coil_clear_fault(id) == ESP_OK) { snprintf(reply, sizeof(reply), "OK,FAULT_CLEARED,%u", id); uart_console_send_line(reply); }
        else uart_console_send_line("ERR,INVALID_COIL_ID");

    } else if (strcasecmp(cmd, "GROUP_SET_FREQ") == 0 && nargs >= 2) {
        coil_group_t g;
        if (group_from_str(args[0], &g) != 0) { uart_console_send_line("ERR,INVALID_GROUP"); return; }
        float hz = strtof(args[1], NULL);
        if (coil_group_set_freq(g, hz) == ESP_OK) {
            s_cfg.group_freq_hz[g] = hz;
            snprintf(reply, sizeof(reply), "OK,GROUP_SET_FREQ,%s,%.1f", GROUP_CONFIG[g].name, hz);
            uart_console_send_line(reply);
        } else uart_console_send_line("ERR,I2C_FAULT");

    } else if (strcasecmp(cmd, "GROUP_EN") == 0 && nargs >= 2) {
        coil_group_t g;
        if (group_from_str(args[0], &g) != 0) { uart_console_send_line("ERR,INVALID_GROUP"); return; }
        bool en = atoi(args[1]) != 0;
        coil_group_set_enabled(g, en);
        snprintf(reply, sizeof(reply), "OK,GROUP_EN,%s,%d", GROUP_CONFIG[g].name, en ? 1 : 0);
        uart_console_send_line(reply);

    } else if (strcasecmp(cmd, "LED_EN") == 0 && nargs >= 1) {
        bool en = atoi(args[0]) != 0;
        status_led_set_enabled(en);
        snprintf(reply, sizeof(reply), "OK,LED_EN,%d", en ? 1 : 0);
        uart_console_send_line(reply);

    } else if (strcasecmp(cmd, "GET_TEMPS") == 0) {
        // Snapshot of the temperature table filled by the UART2 reader task.
        // Runs in the console RX task -- the coil control task is untouched.
        static temp_db_entry_t snap[TEMP_DB_MAX_SENSORS];
        temp_db_cycle_t cyc;
        int n = temp_db_snapshot(snap, TEMP_DB_MAX_SENSORS, &cyc);
        int64_t now = esp_timer_get_time();
        for (int i = 0; i < n; i++) {
            snprintf(reply, sizeof(reply), "TEMP,%s,%.4f,%d,%s,%u,%lld",
                     snap[i].rom, snap[i].temp_c, snap[i].fault ? 1 : 0, snap[i].fault_str,
                     snap[i].bus_segment, (long long)((now - snap[i].rx_time_us) / 1000));
            uart_console_send_line(reply);
        }
        snprintf(reply, sizeof(reply), "TEMPS_END,%d,%d,%d,%d,%lld",
                 n, cyc.valid ? cyc.sensor_count : -1, cyc.valid ? cyc.fault_count : -1,
                 cyc.synced ? 1 : 0, cyc.valid ? (long long)((now - cyc.rx_time_us) / 1000) : -1LL);
        uart_console_send_line(reply);

    } else if (strcasecmp(cmd, "TEMPS_CLEAR") == 0) {
        temp_db_clear();
        uart_console_send_line("OK,TEMPS_CLEAR");

    } else if (strcasecmp(cmd, "SAVE") == 0) {
        for (uint8_t id = 1; id <= COIL_COUNT; id++) save_coil_to_cfg(id);
        s_cfg.led_enabled = status_led_is_enabled();
        if (config_store_save(&s_cfg) == ESP_OK) uart_console_send_line("OK,SAVE");
        else uart_console_send_line("ERR,SAVE failed");

    } else {
        snprintf(reply, sizeof(reply), "ERR,unknown command '%.30s' - try HELP", cmd);
        uart_console_send_line(reply);
    }
}

// ---------------------------------------------------------------------------
// Control task -- services all 21 coils, then emits telemetry for whatever
// it just read. coil_service_tick() measures its own real elapsed time for
// PI/waveform math; this outer delay just paces how often we ask it to run
// and yields to other tasks -- see coil.h / README for the honest achievable
// update-rate discussion (this is I2C-bus-bound across 21 coils, not a fixed
// hardware timer like a single-coil setup would give you).
// ---------------------------------------------------------------------------

static void control_task(void *arg)
{
    while (1) {
        coil_service_tick();
        emit_telemetry();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Coil_Control U1 (PWM/current) firmware starting...");

    ESP_ERROR_CHECK(config_store_init(&s_cfg));
    ESP_ERROR_CHECK(coil_subsystem_init());
    status_led_init(s_cfg.led_enabled);

    // Apply persisted settings on top of the safe power-on defaults
    // coil_subsystem_init() already set (every coil boots EN=off regardless
    // of what was saved -- see config_store.h).
    for (coil_group_t g = 0; g < GROUP_COUNT; g++) {
        coil_group_set_freq(g, s_cfg.group_freq_hz[g]);
    }
    for (uint8_t id = 1; id <= COIL_COUNT; id++) {
        const coil_persist_t *p = &s_cfg.coils[id - 1];
        coil_set_ilimit(id, p->i_limit_a);
        coil_set_pi_gains(id, p->pi_kp, p->pi_ki);
        coil_set_bts_cal(id, p->bts_cal_scale, p->bts_cal_offset);
        if (p->wave_freq_hz > 0.0f) {
            coil_set_wave(id, p->wave_is_tri, p->wave_amp_a, p->wave_freq_hz, p->wave_offset_a);
        }
    }

    uart_console_init();
    uart_console_set_command_handler(handle_command);

    uart_console_send_line("EVT,BOOT_COMPLETE,coils=21,groups=3");
    print_help();

    xTaskCreate(control_task, "coil_control_task", 8192, NULL, 5, NULL);

    // app_main can return on ESP-IDF; control_task keeps running.
}
