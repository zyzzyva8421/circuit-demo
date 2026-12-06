# Tiered Regression Report

- run_id: 20261206_192429
- timestamp: 2026-12-06T19:24:29+08:00
- mode: compare
- config: ./regression/regression_tiered.conf
- previous_run_id: 20261206_191913

## Current Run by Tier

| tier | total | ok | fail | timeout | skip | avg_duration_ms | regress_markers | hard_fail_markers |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| large | 2 | 0 | 2 | 0 | 0 | 22334.5 | 10 | 2 |

## Current Run Details

| tier | netlist | status | rc | duration_ms | threshold_pct | timeout_sec | regress | hard_fail |
|---|---|---|---:|---:|---:|---:|---:|---:|
| large | /home/aliu/Desktop/OpenROAD-flow-scripts/flow/results/nangate45/tinyRocket/base/1_2_yosys.v | FAIL | 1 | 26612 | 15 | 600 | 1 | 1 |
| large | /home/aliu/Desktop/OpenROAD-flow-scripts/flow/results/nangate45/bp_be/base/1_2_yosys.v | FAIL | 1 | 18057 | 15 | 600 | 9 | 1 |

## Tier Trend vs Previous Run

| tier | pass_rate_now | pass_rate_prev | delta_pp | avg_ms_now | avg_ms_prev | delta_ms |
|---|---:|---:|---:|---:|---:|---:|
| large | 0.0% | 0.0% | +0.0 | 22334.5 | 0.0 | +22334.5 |
| medium | 0.0% | 33.3% | -33.3 | 0.0 | 16219.3 | -16219.3 |
