# SWYNEX-Simulate-firmware

**Simulated Sensor Monitor — Embedded Firmware Simulator & Threshold State Machine**  
*SWYNEX Embedded Systems Internship · Curriculum V2 / Task 02*

Builds directly on **Task 01 (`SWYNEX-Define-interfaces`)** by implementing the `sensor_interface.h` contract in Embedded C (`firmware_simulator.c`), reading supplied sensor samples from `practice-data.csv`, and driving an independent per-channel threshold state machine (`INIT`, `NORMAL`, `ALERT`, `FAULT`).

> **Data Notice:** All inputs (`practice-data.csv`, `mock-input.json`, `data-dictionary.csv`) and synthetic test payloads (`T02`–`T07`) are fictional practice data. No real hardware, credentials, or personal records are used.

## Files Included (Flat Layout for Direct Upload)

| File | Role |
| :--- | :--- |
| `sensor_interface.h` | Task 01 baseline C interface contract (types, units, bounds, error codes) |
| `firmware_simulator.c` | **Task 02 core deliverable:** simulated read, validation, per-channel FSM, and self-test suite |
| `practice-data.csv` | Original supplied 24-record practice input (unmodified) |
| `data-dictionary.csv` | Original supplied field dictionary (unmodified) |
| `mock-input.json` | Original supplied 24-record JSON mirror (unmodified) |
| `validation-template.csv` | Original supplied blank validation template (unmodified) |
| `synthetic_test_cases.json` | Clearly labeled synthetic negative/edge cases mirrored in `firmware_simulator.c` |
| `firmware_output.csv` | Generated simulation trace for all 24 readings (`margin`, `prev_state`, `curr_state`, `transitioned`, `error_code`) |
| `validation-results.csv` | Completed validation table matching `validation-template.csv` columns verbatim (`T01`–`T07`) |
| `simulation_log.txt` | Full observed console log from running `./firmware_simulator` |
| `README.md` | This report (workflow, state machine, build steps, assumptions, limitations) |

## Original-to-Output Workflow

```mermaid
flowchart LR
    A["practice-data.csv<br/>(24 supplied records)"] --> C["firmware_simulator.c<br/>(+ sensor_interface.h)"]
    B["synthetic_test_cases.json<br/>(T02-T07 edge cases)"] -.mirrored in.-> C
    C --> D["firmware_output.csv"]
    C --> E["validation-results.csv"]
    C --> F["simulation_log.txt"]
```

## Firmware State Machine

Each sensor channel (`voltage`, `current`, `temperature`) runs its own `fw_channel_ctx_t` state machine:

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> NORMAL: valid & value <= threshold
    INIT --> ALERT: valid & value > threshold
    INIT --> FAULT: missing / invalid input
    NORMAL --> ALERT: value > threshold
    ALERT --> NORMAL: value <= threshold
    NORMAL --> FAULT: invalid sample
    ALERT --> FAULT: invalid sample
    FAULT --> NORMAL: valid & value <= threshold
    FAULT --> ALERT: valid & value > threshold
```

## Per-Channel Observed Summary (`practice-data.csv`)

| Sensor Channel | Unit | Samples | Normal | Alert | Transitions | Observed Range | Final State |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `voltage` | `V` | 8 | 4 | 4 | 5 | `[19.0, 87.0] V` | `NORMAL` |
| `current` | `A` | 7 | 4 | 3 | 6 | `[9.0, 72.0] A` | `ALERT` |
| `temperature` | `degC` | 9 | 3 | 6 | 5 | `[6.0, 92.0] degC` | `ALERT` |

Total across all 24 records: **24/24 valid**, **11 `NORMAL`**, **13 `ALERT`**, **0 `FAULT`**.

## Validation Summary (`validation-results.csv`)

| Test ID | Test Case | Expected | Pass / Fail |
| :--- | :--- | :--- | :---: |
| `T01` | Normal input | All 24 `practice-data.csv` records simulated cleanly (11 `NORMAL`, 13 `ALERT`, 0 `FAULT`) | PASS |
| `T02` | Missing or empty input | `SYNTH-0001` (`has_value=false`) transitions to `FAULT` with `SENSOR_ERR_MISSING_FIELD` | PASS |
| `T03` | Constraint violation | `SYNTH-0002` (`current=-5.0 A`) transitions to `FAULT` with `SENSOR_ERR_VALUE_OUT_OF_RANGE` | PASS |
| `T04` | Boundary `value == threshold` | `SYNTH-0003` (`50.0 == 50.0 degC`) stays `NORMAL` with `margin=0.0` | PASS |
| `T05` | State recovery | `SYNTH-0004..0006` executes `INIT->NORMAL->ALERT->NORMAL` (`transitions=3`) | PASS |
| `T06` | Unknown sensor | `SYNTH-0007` (`SENSOR_TYPE_UNKNOWN`) transitions to `FAULT` with `SENSOR_ERR_UNKNOWN_SENSOR` | PASS |
| `T07` | Invalid timestamp | `SYNTH-0008` (`01-02-2026 13:00`) transitions to `FAULT` with `SENSOR_ERR_INVALID_TIMESTAMP` | PASS |

## How to Reproduce

Requirements: GCC (C11) and standard C library (`libm`).

```bash
gcc -std=c11 -Wall -Wextra -Werror firmware_simulator.c -lm -o firmware_simulator
./firmware_simulator
```

Expected exit code: `0` with `TOTAL CASES PASSED: 7/7`.

## Assumptions, Decisions & Limitations

- **Task 01 continuity:** Reuses `sensor_interface.h` verbatim (units `V`, `A`, `degC`; bounds `[0, 100] V`, `[0, 100] A`, `[-40, 125] degC`; `sample_id` preserved as text; strict `has_value` / `has_threshold` presence flags).
- **No silent imputation:** Missing or non-numeric CSV cells transition the channel to `FW_STATE_FAULT` instead of substituting `0`.
- **Single-threshold comparison:** Alerts trigger strictly on `value > threshold` (`value == threshold` remains `NORMAL`, verified in `T04`). Hysteresis/debounce bands and timer-driven ADC interrupts are not yet modeled (planned for later testing/refinement).
- **Host-simulated I/O:** Reads CSV rows from disk rather than physical MCU registers (ADC/I2C/SPI/UART). All state transitions are deterministic and reproducible across runs.
