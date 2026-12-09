# Project: Modeling, Simulation, and Temperature Control of an Industrial Heat-Treatment Furnace (SIS2)

## Authors
- Parassat Zhalgabayev, Zulkashev Gizat
- Meldeshuly Sagyngali, Kuspanov Dias

## About
This repository contains the MATLAB/Simulink and Simscape Thermal models, simulation scripts, and quantitative results prepared for the **SIS 2** defense of **Project 8: Modeling, Simulation, and Temperature Control of an Industrial Heat-Treatment Furnace**.

## Requirements
- MATLAB R2024a (compatible with R2022b–R2026a)
- Simulink
- Simscape (Foundation Thermal Library)

## Repository Structure
- `init_furnace_params.m` — Physical constants, furnace parameters, 3-stage heat-treatment profile (Heating → Soaking → Cooling), and PID controller gains.
- `Furnace_Simulink.slx` — Mathematical lumped-parameter Simulink model (`ode15s` stiff solver).
- `Furnace_Simscape.slx` — Physical thermal network Simscape model (`daessc` stiff DAE solver).
- `run_sis2_experiments.m` — Executes all 4 SIS2 studies, prints performance metrics, and exports 300-DPI figures.
- `builders/` — Programmatic model-generation scripts (`build_simulink_furnace.m` and `build_simscape_furnace.m`).

## Quick Start
Open this folder as the Current Folder in MATLAB and run:
```matlab
run_sis2_experiments
```

## Simulation Results

### 1. Model Validation (Simulink vs. Simscape)
Open-loop and closed-loop cross-verification confirming agreement between the mathematical ODE model (`Furnace_Simulink.slx`) and the physical thermal network (`Furnace_Simscape.slx`).

![Model Validation](SIS2_Fig1_Validation.png)

### 2. Control Strategy Comparison (Chamber vs. Workpiece Feedback)
Comparison of tracking accuracy and heater power demand between chamber temperature feedback (`e_f = T_ref − T_f`) and direct workpiece temperature feedback (`e_p = T_ref − T_p`).

![Control Comparison](SIS2_Fig2_Control_Comparison.png)

### 3. Workpiece Mass Sensitivity (50 kg, 100 kg, 200 kg)
Effect of load thermal capacitance (`C_p = m_p · c_p`) on heating response, thermal lag, and total electrical energy consumption.

![Mass Sensitivity](SIS2_Fig3_Mass_Sensitivity.png)

### 4. Impact of T⁴ Thermal Radiation at High Temperatures
Comparison of workpiece heating curves and heat-transfer rates with and without nonlinear radiative heat exchange (`Q_rad,p = ε_p · σ · A_p · (T_f⁴ − T_p⁴)`).

![Radiation Impact](SIS2_Fig4_Radiation_Impact.png)