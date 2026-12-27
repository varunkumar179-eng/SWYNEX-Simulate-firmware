/**
 * @file sensor_interface.h
 * @brief Virtual Sensor Interface Specification (Simulated Sensor Monitor)
 * @project SWYNEX Embedded Systems Internship - Curriculum V2 / Task 01
 *
 * Defines canonical field types, engineering units, operating bounds,
 * validation error codes, and C API contracts for the simulated sensor monitor.
 *
 * NOTE: All sensor data is synthetic / simulated. Do not connect to real
 * production hardware without recalibrating ranges and hardware abstraction.
 */

#ifndef SENSOR_INTERFACE_H
#define SENSOR_INTERFACE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Schema & ID sizing constraints */
#define SENSOR_SAMPLE_ID_MAX_LEN   16u   /* e.g., "SAMPLE-0001\0" */
#define SENSOR_TIMESTAMP_LEN       21u   /* ISO-8601 UTC: "YYYY-MM-DDTHH:MM:SSZ\0" */

/* Documented engineering operating bounds (simulated defaults) */
#define SENSOR_VOLTAGE_MIN_V       0.0f
#define SENSOR_VOLTAGE_MAX_V       100.0f

#define SENSOR_CURRENT_MIN_A       0.0f
#define SENSOR_CURRENT_MAX_A       100.0f

#define SENSOR_TEMP_MIN_C          -40.0f
#define SENSOR_TEMP_MAX_C          125.0f

/**
 * @brief Supported virtual sensor channel identifiers.
 */
typedef enum {
    SENSOR_TYPE_UNKNOWN = 0,
    SENSOR_TYPE_VOLTAGE,       /**< Unit: Volts (V) */
    SENSOR_TYPE_CURRENT,       /**< Unit: Amperes (A) */
    SENSOR_TYPE_TEMPERATURE    /**< Unit: Degrees Celsius (degC) */
} sensor_type_t;

/**
 * @brief Engineering units mapped 1:1 with sensor_type_t.
 */
typedef enum {
    SENSOR_UNIT_INVALID = 0,
    SENSOR_UNIT_VOLT,          /**< "V" */
    SENSOR_UNIT_AMPERE,        /**< "A" */
    SENSOR_UNIT_CELSIUS        /**< "degC" */
} sensor_unit_t;

/**
 * @brief Sample workflow lifecycle status values.
 */
typedef enum {
    SAMPLE_STATUS_UNKNOWN = 0,
    SAMPLE_STATUS_OPEN,        /**< "open" */
    SAMPLE_STATUS_PENDING,     /**< "pending" */
    SAMPLE_STATUS_CLOSED       /**< "closed" */
} sample_status_t;

/**
 * @brief Validation status codes returned by the interface validator.
 */
typedef enum {
    SENSOR_OK = 0,
    SENSOR_ERR_NULL_POINTER,
    SENSOR_ERR_MISSING_FIELD,
    SENSOR_ERR_INVALID_SAMPLE_ID,
    SENSOR_ERR_INVALID_TIMESTAMP,
    SENSOR_ERR_UNKNOWN_SENSOR,
    SENSOR_ERR_NON_NUMERIC_VALUE,
    SENSOR_ERR_VALUE_OUT_OF_RANGE,
    SENSOR_ERR_THRESHOLD_OUT_OF_RANGE,
    SENSOR_ERR_INVALID_STATUS
} sensor_error_t;

/**
 * @brief Threshold evaluation state for a validated reading.
 */
typedef enum {
    ALERT_STATE_NORMAL = 0,    /**< value <= threshold */
    ALERT_STATE_BREACH         /**< value > threshold */
} alert_state_t;

/**
 * @brief Canonical virtual sensor sample record.
 * Mirrors supplied schema: sample_id, timestamp, sensor, value, threshold, status.
 */
typedef struct {
    char            sample_id[SENSOR_SAMPLE_ID_MAX_LEN];
    char            timestamp[SENSOR_TIMESTAMP_LEN];
    sensor_type_t   sensor;
    sensor_unit_t   unit;
    float           value;
    bool            has_value;      /**< Explicit presence flag; never default silently to 0 */
    float           threshold;
    bool            has_threshold;  /**< Explicit presence flag; never default silently to 0 */
    sample_status_t status;
} sensor_sample_t;

/**
 * @brief Output record produced after validating and evaluating a sample.
 */
typedef struct {
    sensor_error_t  validation_code;
    bool            is_valid;
    alert_state_t   alert_state;
    float           margin;         /**< value - threshold (> 0 indicates breach) */
} sensor_eval_result_t;

/**
 * @brief Look up the canonical engineering unit for a sensor channel.
 */
sensor_unit_t sensor_get_unit(sensor_type_t type);

/**
 * @brief Validate a single virtual sensor sample against schema, unit, and range rules.
 */
sensor_error_t sensor_validate_sample(const sensor_sample_t *sample);

/**
 * @brief Validate and evaluate threshold status for a single virtual sensor sample.
 */
sensor_error_t sensor_evaluate_sample(const sensor_sample_t *sample,
                                      sensor_eval_result_t *out_result);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_INTERFACE_H */
