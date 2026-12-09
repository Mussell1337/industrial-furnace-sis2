# Project 8: Modeling, Simulation, and Temperature Control of an Industrial Heat-Treatment Furnace (SIS2)

## Authors
- Parassat Zhalgabayev, Zulkashev Gizat
- Meldeshuly Sagyngali, Kuspanov Dias

## About
- This project created to defend SIS 2 project
- 

## Requirements
- MATLAB R2024a (compatible with R2022b–R2026a)
- Simulink
- Simscape (Foundation Thermal Library)

## Files
- `init_furnace_params.m` — Physical constants, furnace parameters, 3-stage heat-treatment profile, and PID gains.
- `Furnace_Simulink.slx` (`ode15s`) — File with Simulink scheme
- `Furnace_Simscape.slx` (`daessc`) — File with Simscape scheme
- `run_sis2_experiments.m` — Runs all 4 SIS2 studies, prints performance metrics, and exports 300-DPI figures.

## Quick Start
Open this folder in MATLAB and run:
```matlab
run_sis2_experiments