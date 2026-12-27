# Chapter 18 - Advanced QGC Backend Validation

Date: 2026-12-27

## Scope

Standalone simulation-only backend for advanced energy-aware MPC
integration with QGroundControl.

The existing legacy MAVLink implementation remains unchanged.
Actual advanced MAVLink communication is not yet implemented.

## Validated functionality

- Mission configuration and geographic conversion.
- Initial energy-aware route preparation.
- Asynchronous preparation using Windows spawn processes.
- Mission replacement and generation protection.
- Asynchronous command dispatch and acknowledgements.
- START, PAUSE, RESUME and priority ABORT.
- Nonlinear vessel navigation and online MPC optimization.
- Geographic telemetry and optimized route translation.
- Command timeout and uncertain execution protection.
- Optimizer process recovery and resource ownership.
- Retryable shutdown and mission retirement.
- Preparation process and temporary directory cleanup.

## Validation evidence

Historical targeted assertions passed: 1798
Chapter 17 targeted assertions: 517
Chapter 18 initial integration assertions: 661
Chapter 18 shutdown-hardening assertions: 620

Latest repeated regression campaigns:

- Integrated smoke: 283/283
- Final navigation: 294/294
- Adapter compatibility: 27/27
- Final regression: 785/785

Total repeated assertions in these campaigns: 1389
Total combined successful assertion executions: 3187

Repeated assertions are not counted as unique test cases.

Final regression: 18/18 scripts, all exit codes zero.
Final regression runtime: 107.488 seconds.

Python version: 3.14.10.
Dependency verification: passed.

One historical assertion was intentionally skipped because
the original ABORT rejection policy was superseded.

## Numerical navigation reference

Mission duration: 69.5 seconds.
Mission deadline: 300 seconds.
Mandatory arrivals: 2/2 per completed mission.
Initial battery energy: 800 Wh.
Final battery energy: 801.3377676304814 Wh.
Battery gain: 1.3377676304814 Wh.
Energy balance residual: approximately 6.28e-13 Wh.
Unmet energy demand: zero.

## Known limitations

- Simulation only; physical vessel deployment is not validated.
- Actual QGroundControl communication is not yet validated.
- Windows/Python execution is not hard real-time.
- One computation overrun and navigation deadline miss occurred
  during the latest complete navigation campaign.
- Combined completed-mission deadline compliance was 1389/1390.
- Observed shutdown and command timeout durations can exceed
  their requested timeout budgets.
- Genuine adapter recovery and controlled coordinator failure
  handling were validated separately. Genuine recovery through
  the complete coordinator stack remains a coverage gap.
- The latest completed missions did not activate a replacement
  MPC route because the energy acceptance threshold was not met.
- Advanced mission preparation supports uniform manual wind.
  Live and spatially varying forecast integration remains pending.
- Fresh isolated-checkout reproducibility of this Chapter 18
  checkpoint has not yet been established.

## Local regression evidence

data/chapter18/F3_3E9_adapter_recovery_final_20261227_200604
data/chapter18/F3_3E10_compatibility_20261227_201852
data/chapter18/F3_3E10_final_regression_20261227_202048

Regression logs remain local and are not included in this commit.

## Next phase

F.3.4 - Advanced MAVLink mission upload integration.

Preserve CLASSIC and existing legacy MPC behavior.
Introduce the advanced backend through an explicit simulation mode.
