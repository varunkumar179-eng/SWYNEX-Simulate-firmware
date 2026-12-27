/**
 * @file firmware_simulator.c
 * @brief Simulated Sensor Monitor Firmware & Threshold State Machine
 * @project SWYNEX Embedded Systems Internship - Curriculum V2 / Task 02
 *
 * Builds directly on Task 01's virtual sensor contract (sensor_interface.h).
 * Implements:
 *   1. Simulated sensor read from practice-data.csv (preserving sample_id as text)
 *   2. Strict validation (rejects missing/empty/out-of-range inputs; no silent defaults)
 *   3. Per-channel threshold state machine: INIT -> NORMAL <-> ALERT, plus FAULT
 *   4. Self-test suite generating validation-results.csv, firmware_output.csv,
 *      and simulation_log.txt.
 *
 * Build & run:
 *   gcc -std=c11 -Wall -Wextra -Werror firmware_simulator.c -o firmware_simulator
 *   ./firmware_simulator
 */

#include "sensor_interface.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_LINE_LEN   256
#define MAX_CHANNELS   3

/**
 * @brief Per-channel firmware state machine states.
 */
typedef enum {
    FW_STATE_INIT = 0,
    FW_STATE_NORMAL,
    FW_STATE_ALERT,
    FW_STATE_FAULT
} fw_state_t;

/**
 * @brief Runtime state tracked independently for each sensor channel.
 */
typedef struct {
    sensor_type_t type;
    fw_state_t    state;
    uint32_t      sample_count;
    uint32_t      normal_count;
    uint32_t      alert_count;
    uint32_t      fault_count;
    uint32_t      transition_count;
    float         min_value;
    float         max_value;
    bool          has_extrema;
} fw_channel_ctx_t;

/**
 * @brief Result returned by one firmware simulation tick.
 */
typedef struct {
    sensor_error_t err;
    fw_state_t     prev_state;
    fw_state_t     curr_state;
    bool           transitioned;
    float          margin;
} fw_step_result_t;

static const char *sensor_type_to_str(sensor_type_t t) {
    switch (t) {
        case SENSOR_TYPE_VOLTAGE:     return "voltage";
        case SENSOR_TYPE_CURRENT:     return "current";
        case SENSOR_TYPE_TEMPERATURE: return "temperature";
        default:                      return "unknown";
    }
}

static const char *unit_to_str(sensor_unit_t u) {
    switch (u) {
        case SENSOR_UNIT_VOLT:    return "V";
        case SENSOR_UNIT_AMPERE:  return "A";
        case SENSOR_UNIT_CELSIUS: return "degC";
        default:                  return "invalid";
    }
}

static const char *fw_state_to_str(fw_state_t s) {
    switch (s) {
        case FW_STATE_INIT:   return "INIT";
        case FW_STATE_NORMAL: return "NORMAL";
        case FW_STATE_ALERT:  return "ALERT";
        case FW_STATE_FAULT:  return "FAULT";
        default:              return "UNKNOWN";
    }
}

static const char *error_to_str(sensor_error_t e) {
    switch (e) {
        case SENSOR_OK:                          return "SENSOR_OK";
        case SENSOR_ERR_NULL_POINTER:            return "SENSOR_ERR_NULL_POINTER";
        case SENSOR_ERR_MISSING_FIELD:           return "SENSOR_ERR_MISSING_FIELD";
        case SENSOR_ERR_INVALID_SAMPLE_ID:       return "SENSOR_ERR_INVALID_SAMPLE_ID";
        case SENSOR_ERR_INVALID_TIMESTAMP:       return "SENSOR_ERR_INVALID_TIMESTAMP";
        case SENSOR_ERR_UNKNOWN_SENSOR:          return "SENSOR_ERR_UNKNOWN_SENSOR";
        case SENSOR_ERR_NON_NUMERIC_VALUE:       return "SENSOR_ERR_NON_NUMERIC_VALUE";
        case SENSOR_ERR_VALUE_OUT_OF_RANGE:      return "SENSOR_ERR_VALUE_OUT_OF_RANGE";
        case SENSOR_ERR_THRESHOLD_OUT_OF_RANGE:  return "SENSOR_ERR_THRESHOLD_OUT_OF_RANGE";
        case SENSOR_ERR_INVALID_STATUS:          return "SENSOR_ERR_INVALID_STATUS";
        default:                                 return "SENSOR_ERR_UNKNOWN";
    }
}

static sensor_type_t parse_sensor_type(const char *s) {
    if (!s) return SENSOR_TYPE_UNKNOWN;
    if (strcmp(s, "voltage") == 0)     return SENSOR_TYPE_VOLTAGE;
    if (strcmp(s, "current") == 0)     return SENSOR_TYPE_CURRENT;
    if (strcmp(s, "temperature") == 0) return SENSOR_TYPE_TEMPERATURE;
    return SENSOR_TYPE_UNKNOWN;
}

static sample_status_t parse_status(const char *s) {
    if (!s) return SAMPLE_STATUS_UNKNOWN;
    if (strcmp(s, "open") == 0)    return SAMPLE_STATUS_OPEN;
    if (strcmp(s, "pending") == 0) return SAMPLE_STATUS_PENDING;
    if (strcmp(s, "closed") == 0)  return SAMPLE_STATUS_CLOSED;
    return SAMPLE_STATUS_UNKNOWN;
}

static bool is_valid_sample_id(const char *id) {
    if (!id || id[0] == '\0') return false;
    size_t i = 0;
    while (id[i] && isupper((unsigned char)id[i])) i++;
    if (i == 0 || id[i] != '-') return false;
    i++;
    size_t digits = 0;
    while (id[i] && isdigit((unsigned char)id[i])) {
        digits++;
        i++;
    }
    return digits == 4 && id[i] == '\0';
}

static bool is_valid_iso_utc(const char *ts) {
    /* Strict check for YYYY-MM-DDTHH:MM:SSZ */
    if (!ts || strlen(ts) != 20) return false;
    const int digit_pos[] = {0,1,2,3, 5,6, 8,9, 11,12, 14,15, 17,18};
    for (size_t i = 0; i < sizeof(digit_pos) / sizeof(digit_pos[0]); i++) {
        if (!isdigit((unsigned char)ts[digit_pos[i]])) return false;
    }
    return ts[4] == '-' && ts[7] == '-' && ts[10] == 'T' &&
           ts[13] == ':' && ts[16] == ':' && ts[19] == 'Z';
}

static bool get_sensor_bounds(sensor_type_t type, float *min_out, float *max_out) {
    switch (type) {
        case SENSOR_TYPE_VOLTAGE:
            *min_out = SENSOR_VOLTAGE_MIN_V;
            *max_out = SENSOR_VOLTAGE_MAX_V;
            return true;
        case SENSOR_TYPE_CURRENT:
            *min_out = SENSOR_CURRENT_MIN_A;
            *max_out = SENSOR_CURRENT_MAX_A;
            return true;
        case SENSOR_TYPE_TEMPERATURE:
            *min_out = SENSOR_TEMP_MIN_C;
            *max_out = SENSOR_TEMP_MAX_C;
            return true;
        default:
            return false;
    }
}

/* ==== Task 01 Interface Contract Implementations ==== */

sensor_unit_t sensor_get_unit(sensor_type_t type) {
    switch (type) {
        case SENSOR_TYPE_VOLTAGE:     return SENSOR_UNIT_VOLT;
        case SENSOR_TYPE_CURRENT:     return SENSOR_UNIT_AMPERE;
        case SENSOR_TYPE_TEMPERATURE: return SENSOR_UNIT_CELSIUS;
        default:                      return SENSOR_UNIT_INVALID;
    }
}

sensor_error_t sensor_validate_sample(const sensor_sample_t *sample) {
    if (!sample) return SENSOR_ERR_NULL_POINTER;

    if (sample->sample_id[0] == '\0' ||
        sample->timestamp[0] == '\0' ||
        !sample->has_value ||
        !sample->has_threshold) {
        return SENSOR_ERR_MISSING_FIELD;
    }

    if (!is_valid_sample_id(sample->sample_id)) {
        return SENSOR_ERR_INVALID_SAMPLE_ID;
    }

    if (!is_valid_iso_utc(sample->timestamp)) {
        return SENSOR_ERR_INVALID_TIMESTAMP;
    }

    float min_b = 0.0f, max_b = 0.0f;
    if (!get_sensor_bounds(sample->sensor, &min_b, &max_b)) {
        return SENSOR_ERR_UNKNOWN_SENSOR;
    }

    if (!isfinite(sample->value) || sample->value < min_b || sample->value > max_b) {
        return SENSOR_ERR_VALUE_OUT_OF_RANGE;
    }

    if (!isfinite(sample->threshold) || sample->threshold < min_b || sample->threshold > max_b) {
        return SENSOR_ERR_THRESHOLD_OUT_OF_RANGE;
    }

    if (sample->status == SAMPLE_STATUS_UNKNOWN) {
        return SENSOR_ERR_INVALID_STATUS;
    }

    return SENSOR_OK;
}

sensor_error_t sensor_evaluate_sample(const sensor_sample_t *sample,
                                      sensor_eval_result_t *out_result) {
    if (!sample || !out_result) return SENSOR_ERR_NULL_POINTER;

    sensor_error_t err = sensor_validate_sample(sample);
    out_result->validation_code = err;
    if (err != SENSOR_OK) {
        out_result->is_valid = false;
        out_result->alert_state = ALERT_STATE_NORMAL;
        out_result->margin = 0.0f;
        return err;
    }

    out_result->is_valid = true;
    out_result->margin = sample->value - sample->threshold;
    out_result->alert_state = (sample->value > sample->threshold)
                                  ? ALERT_STATE_BREACH
                                  : ALERT_STATE_NORMAL;
    return SENSOR_OK;
}

/* ==== Task 02 Firmware State Machine Logic ==== */

static void fw_channel_init(fw_channel_ctx_t *ctx, sensor_type_t type) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->type = type;
    ctx->state = FW_STATE_INIT;
}

static fw_channel_ctx_t *fw_find_channel(fw_channel_ctx_t channels[MAX_CHANNELS],
                                         sensor_type_t type) {
    for (int i = 0; i < MAX_CHANNELS; i++) {
        if (channels[i].type == type) return &channels[i];
    }
    return NULL;
}

static fw_step_result_t fw_process_sample(fw_channel_ctx_t *ctx,
                                          const sensor_sample_t *sample) {
    fw_step_result_t step;
    memset(&step, 0, sizeof(step));

    if (!ctx || !sample) {
        step.err = SENSOR_ERR_NULL_POINTER;
        step.curr_state = FW_STATE_FAULT;
        return step;
    }

    step.prev_state = ctx->state;
    ctx->sample_count++;

    sensor_eval_result_t eval;
    step.err = sensor_evaluate_sample(sample, &eval);
    if (step.err != SENSOR_OK) {
        ctx->state = FW_STATE_FAULT;
        ctx->fault_count++;
        step.curr_state = ctx->state;
        step.transitioned = (step.prev_state != step.curr_state);
        if (step.transitioned) ctx->transition_count++;
        return step;
    }

    step.margin = eval.margin;
    ctx->state = (eval.alert_state == ALERT_STATE_BREACH)
                     ? FW_STATE_ALERT
                     : FW_STATE_NORMAL;
    step.curr_state = ctx->state;
    step.transitioned = (step.prev_state != step.curr_state);
    if (step.transitioned) ctx->transition_count++;

    if (ctx->state == FW_STATE_ALERT) ctx->alert_count++;
    else ctx->normal_count++;

    if (!ctx->has_extrema) {
        ctx->min_value = sample->value;
        ctx->max_value = sample->value;
        ctx->has_extrema = true;
    } else {
        if (sample->value < ctx->min_value) ctx->min_value = sample->value;
        if (sample->value > ctx->max_value) ctx->max_value = sample->value;
    }

    return step;
}

/* ==== CSV Parsing Helpers ==== */

static void strip_newline(char *s) {
    size_t len = strlen(s);
    while (len > 0 && (s[len - 1] == '\n' || s[len - 1] == '\r')) {
        s[--len] = '\0';
    }
}

static bool parse_strict_float(const char *str, float *out_val) {
    if (!str || str[0] == '\0') return false;
    errno = 0;
    char *endptr = NULL;
    float v = strtof(str, &endptr);
    if (errno != 0 || endptr == str || *endptr != '\0') return false;
    *out_val = v;
    return true;
}

static bool parse_csv_line(char *line, sensor_sample_t *out, bool *numeric_err) {
    *numeric_err = false;
    memset(out, 0, sizeof(*out));

    char *fields[6] = {NULL};
    int idx = 0;
    char *p = line;
    fields[idx++] = p;
    while (*p && idx < 6) {
        if (*p == ',') {
            *p = '\0';
            fields[idx++] = p + 1;
        }
        p++;
    }
    if (idx < 6) return false;

    strncpy(out->sample_id, fields[0], SENSOR_SAMPLE_ID_MAX_LEN - 1);
    strncpy(out->timestamp, fields[1], SENSOR_TIMESTAMP_LEN - 1);
    out->sensor = parse_sensor_type(fields[2]);
    out->unit = sensor_get_unit(out->sensor);

    if (fields[3][0] != '\0') {
        if (parse_strict_float(fields[3], &out->value)) {
            out->has_value = true;
        } else {
            *numeric_err = true;
        }
    }
    if (fields[4][0] != '\0') {
        if (parse_strict_float(fields[4], &out->threshold)) {
            out->has_threshold = true;
        } else {
            *numeric_err = true;
        }
    }
    out->status = parse_status(fields[5]);
    return true;
}

int main(void) {
    FILE *csv_in = fopen("practice-data.csv", "r");
    if (!csv_in) {
        fprintf(stderr, "ERROR: Could not open practice-data.csv\n");
        return 1;
    }

    FILE *out_csv = fopen("firmware_output.csv", "w");
    FILE *log_fp  = fopen("simulation_log.txt", "w");
    FILE *val_csv = fopen("validation-results.csv", "w");
    if (!out_csv || !log_fp || !val_csv) {
        fprintf(stderr, "ERROR: Could not open output files for writing\n");
        fclose(csv_in);
        return 1;
    }

    fw_channel_ctx_t channels[MAX_CHANNELS];
    fw_channel_init(&channels[0], SENSOR_TYPE_VOLTAGE);
    fw_channel_init(&channels[1], SENSOR_TYPE_CURRENT);
    fw_channel_init(&channels[2], SENSOR_TYPE_TEMPERATURE);

    fprintf(out_csv, "sample_id,timestamp,sensor,value,unit,threshold,margin,prev_state,curr_state,transitioned,status,error_code\n");
    fprintf(val_csv, "test_id,test_case,expected,observed,pass_fail,evidence\n");

    const char *banner = "=== SWYNEX Sensor Monitor Firmware Simulation Log (Task 02) ===\n";
    fputs(banner, stdout);
    fputs(banner, log_fp);

    char line[MAX_LINE_LEN];
    if (!fgets(line, sizeof(line), csv_in)) {
        fprintf(stderr, "ERROR: practice-data.csv is empty\n");
        return 1;
    }

    uint32_t total = 0, valid = 0, normal = 0, alerts = 0, faults = 0;
    while (fgets(line, sizeof(line), csv_in)) {
        strip_newline(line);
        if (line[0] == '\0') continue;

        sensor_sample_t sample;
        bool num_err = false;
        parse_csv_line(line, &sample, &num_err);
        total++;

        fw_channel_ctx_t *ch = fw_find_channel(channels, sample.sensor);
        fw_step_result_t step;
        if (num_err || !ch) {
            memset(&step, 0, sizeof(step));
            step.err = num_err ? SENSOR_ERR_NON_NUMERIC_VALUE : SENSOR_ERR_UNKNOWN_SENSOR;
            step.prev_state = FW_STATE_INIT;
            step.curr_state = FW_STATE_FAULT;
            step.transitioned = true;
            faults++;
        } else {
            step = fw_process_sample(ch, &sample);
            if (step.err == SENSOR_OK) {
                valid++;
                if (step.curr_state == FW_STATE_ALERT) alerts++;
                else normal++;
            } else {
                faults++;
            }
        }

        fprintf(out_csv, "%s,%s,%s,%.1f,%s,%.1f,%.1f,%s,%s,%s,%s,%s\n",
                sample.sample_id,
                sample.timestamp,
                sensor_type_to_str(sample.sensor),
                sample.value,
                unit_to_str(sample.unit),
                sample.threshold,
                step.margin,
                fw_state_to_str(step.prev_state),
                fw_state_to_str(step.curr_state),
                step.transitioned ? "YES" : "NO",
                sample.status == SAMPLE_STATUS_OPEN ? "open" :
                sample.status == SAMPLE_STATUS_PENDING ? "pending" :
                sample.status == SAMPLE_STATUS_CLOSED ? "closed" : "unknown",
                error_to_str(step.err));

        char buf[256];
        snprintf(buf, sizeof(buf),
                 "%s | %-11s | %5.1f %4s (thr %5.1f) | %6s -> %-6s %s | margin=%+6.1f\n",
                 sample.sample_id,
                 sensor_type_to_str(sample.sensor),
                 sample.value,
                 unit_to_str(sample.unit),
                 sample.threshold,
                 fw_state_to_str(step.prev_state),
                 fw_state_to_str(step.curr_state),
                 step.transitioned ? "[CHG]" : "     ",
                 step.margin);
        fputs(buf, stdout);
        fputs(buf, log_fp);
    }
    fclose(csv_in);

    /* Per-channel summary */
    const char *sum_hdr = "\n--- Per-Channel Firmware State Summary ---\n";
    fputs(sum_hdr, stdout);
    fputs(sum_hdr, log_fp);

    for (int i = 0; i < MAX_CHANNELS; i++) {
        fw_channel_ctx_t *c = &channels[i];
        char sbuf[256];
        snprintf(sbuf, sizeof(sbuf),
                 "  %-11s (%-4s) | samples=%2u | normal=%2u | alert=%2u | transitions=%2u | range=[%.1f, %.1f] | final=%s\n",
                 sensor_type_to_str(c->type),
                 unit_to_str(sensor_get_unit(c->type)),
                 c->sample_count,
                 c->normal_count,
                 c->alert_count,
                 c->transition_count,
                 c->min_value,
                 c->max_value,
                 fw_state_to_str(c->state));
        fputs(sbuf, stdout);
        fputs(sbuf, log_fp);
    }

    /* ==== Validation Cases (matching validation-template.csv columns verbatim) ==== */
    const char *val_hdr = "\n--- Validation Suite (T01-T07) ---\n";
    fputs(val_hdr, stdout);
    fputs(val_hdr, log_fp);

    int passed = 0;
    const int total_tests = 7;

    /* T01: Normal input batch */
    bool t01 = (total == 24 && valid == 24 && normal == 11 && alerts == 13 && faults == 0);
    if (t01) passed++;
    char obs[256];
    snprintf(obs, sizeof(obs),
             "Processed %u/24 valid; normal=%u, alert=%u, fault=%u.",
             valid, normal, alerts, faults);
    fprintf(val_csv, "T01,Normal input,\"All 24 practice-data.csv records simulated cleanly with 0 faults (11 NORMAL, 13 ALERT).\",\"%s\",%s,firmware_output.csv & simulation_log.txt\n",
            obs, t01 ? "PASS" : "FAIL");
    fprintf(stdout, "[%s] T01 - Normal input: %s\n", t01 ? "PASS" : "FAIL", obs);
    fprintf(log_fp, "[%s] T01 - Normal input: %s\n", t01 ? "PASS" : "FAIL", obs);

    /* T02: Missing or empty input (SYNTH-0001: has_value = false) */
    fw_channel_ctx_t tmp_ch;
    fw_channel_init(&tmp_ch, SENSOR_TYPE_VOLTAGE);
    sensor_sample_t t02_s = {
        .sample_id = "SYNTH-0001", .timestamp = "2026-01-02T08:00:00Z",
        .sensor = SENSOR_TYPE_VOLTAGE, .unit = SENSOR_UNIT_VOLT,
        .value = 0.0f, .has_value = false, .threshold = 60.0f, .has_threshold = true,
        .status = SAMPLE_STATUS_OPEN
    };
    fw_step_result_t t02_r = fw_process_sample(&tmp_ch, &t02_s);
    bool t02 = (t02_r.err == SENSOR_ERR_MISSING_FIELD && t02_r.curr_state == FW_STATE_FAULT);
    if (t02) passed++;
    snprintf(obs, sizeof(obs), "err=%s, state=%s (not silently defaulted to 0).",
             error_to_str(t02_r.err), fw_state_to_str(t02_r.curr_state));
    fprintf(val_csv, "T02,Missing or empty input,\"Transition to FAULT with SENSOR_ERR_MISSING_FIELD when value is missing.\",\"%s\",%s,simulation_log.txt (SYNTH-0001)\n",
            obs, t02 ? "PASS" : "FAIL");
    fprintf(stdout, "[%s] T02 - Missing or empty input: %s\n", t02 ? "PASS" : "FAIL", obs);
    fprintf(log_fp, "[%s] T02 - Missing or empty input: %s\n", t02 ? "PASS" : "FAIL", obs);

    /* T03: Constraint violation (SYNTH-0002: current = -5 A) */
    fw_channel_init(&tmp_ch, SENSOR_TYPE_CURRENT);
    sensor_sample_t t03_s = {
        .sample_id = "SYNTH-0002", .timestamp = "2026-01-02T09:00:00Z",
        .sensor = SENSOR_TYPE_CURRENT, .unit = SENSOR_UNIT_AMPERE,
        .value = -5.0f, .has_value = true, .threshold = 50.0f, .has_threshold = true,
        .status = SAMPLE_STATUS_OPEN
    };
    fw_step_result_t t03_r = fw_process_sample(&tmp_ch, &t03_s);
    bool t03 = (t03_r.err == SENSOR_ERR_VALUE_OUT_OF_RANGE && t03_r.curr_state == FW_STATE_FAULT);
    if (t03) passed++;
    snprintf(obs, sizeof(obs), "err=%s, state=%s.",
             error_to_str(t03_r.err), fw_state_to_str(t03_r.curr_state));
    fprintf(val_csv, "T03,Constraint violation,\"Reject negative current (-5.0 A) into FAULT with SENSOR_ERR_VALUE_OUT_OF_RANGE.\",\"%s\",%s,simulation_log.txt (SYNTH-0002)\n",
            obs, t03 ? "PASS" : "FAIL");
    fprintf(stdout, "[%s] T03 - Constraint violation: %s\n", t03 ? "PASS" : "FAIL", obs);
    fprintf(log_fp, "[%s] T03 - Constraint violation: %s\n", t03 ? "PASS" : "FAIL", obs);

    /* T04: Boundary condition (value == threshold -> NORMAL, not ALERT) */
    fw_channel_init(&tmp_ch, SENSOR_TYPE_TEMPERATURE);
    sensor_sample_t t04_s = {
        .sample_id = "SYNTH-0003", .timestamp = "2026-01-02T10:00:00Z",
        .sensor = SENSOR_TYPE_TEMPERATURE, .unit = SENSOR_UNIT_CELSIUS,
        .value = 50.0f, .has_value = true, .threshold = 50.0f, .has_threshold = true,
        .status = SAMPLE_STATUS_PENDING
    };
    fw_step_result_t t04_r = fw_process_sample(&tmp_ch, &t04_s);
    bool t04 = (t04_r.err == SENSOR_OK && t04_r.curr_state == FW_STATE_NORMAL && t04_r.margin == 0.0f);
    if (t04) passed++;
    snprintf(obs, sizeof(obs), "err=%s, state=%s, margin=%.1f.",
             error_to_str(t04_r.err), fw_state_to_str(t04_r.curr_state), t04_r.margin);
    fprintf(val_csv, "T04,Boundary value == threshold (extra),\"Stay in NORMAL with margin=0.0 when value equals threshold.\",\"%s\",%s,simulation_log.txt (SYNTH-0003)\n",
            obs, t04 ? "PASS" : "FAIL");
    fprintf(stdout, "[%s] T04 - Boundary value==threshold: %s\n", t04 ? "PASS" : "FAIL", obs);
    fprintf(log_fp, "[%s] T04 - Boundary value==threshold: %s\n", t04 ? "PASS" : "FAIL", obs);

    /* T05: State transition NORMAL -> ALERT -> NORMAL */
    fw_channel_init(&tmp_ch, SENSOR_TYPE_VOLTAGE);
    sensor_sample_t s_norm1 = {
        .sample_id = "SYNTH-0004", .timestamp = "2026-01-02T11:00:00Z",
        .sensor = SENSOR_TYPE_VOLTAGE, .unit = SENSOR_UNIT_VOLT,
        .value = 40.0f, .has_value = true, .threshold = 50.0f, .has_threshold = true,
        .status = SAMPLE_STATUS_OPEN
    };
    sensor_sample_t s_alert = s_norm1;
    strncpy(s_alert.sample_id, "SYNTH-0005", SENSOR_SAMPLE_ID_MAX_LEN - 1);
    s_alert.value = 65.0f;
    sensor_sample_t s_norm2 = s_norm1;
    strncpy(s_norm2.sample_id, "SYNTH-0006", SENSOR_SAMPLE_ID_MAX_LEN - 1);
    s_norm2.value = 45.0f;
    fw_step_result_t r1 = fw_process_sample(&tmp_ch, &s_norm1);
    fw_step_result_t r2 = fw_process_sample(&tmp_ch, &s_alert);
    fw_step_result_t r3 = fw_process_sample(&tmp_ch, &s_norm2);
    bool t05 = (r1.curr_state == FW_STATE_NORMAL && r2.curr_state == FW_STATE_ALERT &&
                r3.curr_state == FW_STATE_NORMAL && tmp_ch.transition_count == 3);
    if (t05) passed++;
    snprintf(obs, sizeof(obs), "sequence=%s->%s->%s->%s, transitions=%u.",
             fw_state_to_str(r1.prev_state), fw_state_to_str(r1.curr_state),
             fw_state_to_str(r2.curr_state), fw_state_to_str(r3.curr_state),
             tmp_ch.transition_count);
    fprintf(val_csv, "T05,State recovery NORMAL->ALERT->NORMAL (extra),\"INIT->NORMAL->ALERT->NORMAL with transition_count=3.\",\"%s\",%s,simulation_log.txt (SYNTH-0004..0006)\n",
            obs, t05 ? "PASS" : "FAIL");
    fprintf(stdout, "[%s] T05 - State recovery: %s\n", t05 ? "PASS" : "FAIL", obs);
    fprintf(log_fp, "[%s] T05 - State recovery: %s\n", t05 ? "PASS" : "FAIL", obs);

    /* T06: Unknown sensor channel */
    fw_channel_init(&tmp_ch, SENSOR_TYPE_VOLTAGE);
    sensor_sample_t t06_s = {
        .sample_id = "SYNTH-0007", .timestamp = "2026-01-02T12:00:00Z",
        .sensor = SENSOR_TYPE_UNKNOWN, .unit = SENSOR_UNIT_INVALID,
        .value = 30.0f, .has_value = true, .threshold = 50.0f, .has_threshold = true,
        .status = SAMPLE_STATUS_OPEN
    };
    fw_step_result_t t06_r = fw_process_sample(&tmp_ch, &t06_s);
    bool t06 = (t06_r.err == SENSOR_ERR_UNKNOWN_SENSOR && t06_r.curr_state == FW_STATE_FAULT);
    if (t06) passed++;
    snprintf(obs, sizeof(obs), "err=%s, state=%s.",
             error_to_str(t06_r.err), fw_state_to_str(t06_r.curr_state));
    fprintf(val_csv, "T06,Unknown sensor channel (extra),\"Reject unsupported sensor into FAULT with SENSOR_ERR_UNKNOWN_SENSOR.\",\"%s\",%s,simulation_log.txt (SYNTH-0007)\n",
            obs, t06 ? "PASS" : "FAIL");
    fprintf(stdout, "[%s] T06 - Unknown sensor: %s\n", t06 ? "PASS" : "FAIL", obs);
    fprintf(log_fp, "[%s] T06 - Unknown sensor: %s\n", t06 ? "PASS" : "FAIL", obs);

    /* T07: Invalid timestamp format */
    fw_channel_init(&tmp_ch, SENSOR_TYPE_TEMPERATURE);
    sensor_sample_t t07_s = {
        .sample_id = "SYNTH-0008", .timestamp = "01-02-2026 13:00",
        .sensor = SENSOR_TYPE_TEMPERATURE, .unit = SENSOR_UNIT_CELSIUS,
        .value = 45.0f, .has_value = true, .threshold = 55.0f, .has_threshold = true,
        .status = SAMPLE_STATUS_PENDING
    };
    fw_step_result_t t07_r = fw_process_sample(&tmp_ch, &t07_s);
    bool t07 = (t07_r.err == SENSOR_ERR_INVALID_TIMESTAMP && t07_r.curr_state == FW_STATE_FAULT);
    if (t07) passed++;
    snprintf(obs, sizeof(obs), "err=%s, state=%s.",
             error_to_str(t07_r.err), fw_state_to_str(t07_r.curr_state));
    fprintf(val_csv, "T07,Invalid timestamp format (extra),\"Reject non-ISO-8601 UTC timestamp into FAULT with SENSOR_ERR_INVALID_TIMESTAMP.\",\"%s\",%s,simulation_log.txt (SYNTH-0008)\n",
            obs, t07 ? "PASS" : "FAIL");
    fprintf(stdout, "[%s] T07 - Invalid timestamp: %s\n", t07 ? "PASS" : "FAIL", obs);
    fprintf(log_fp, "[%s] T07 - Invalid timestamp: %s\n", t07 ? "PASS" : "FAIL", obs);

    char total_buf[128];
    snprintf(total_buf, sizeof(total_buf), "\nTOTAL CASES PASSED: %d/%d\n", passed, total_tests);
    fputs(total_buf, stdout);
    fputs(total_buf, log_fp);

    fclose(out_csv);
    fclose(log_fp);
    fclose(val_csv);

    return (passed == total_tests) ? 0 : 1;
}
