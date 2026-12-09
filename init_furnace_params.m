%% init_furnace_params.m
% Initializes physical, thermal, control, and profile parameters for
% Project SIS 2: Industrial Heat-Treatment Furnace (Simulink & Simscape models).
% Target MATLAB Release: R2024a
% All internal temperatures are strictly in Kelvin (K).

% --- Physical Constants ---
sigma = 5.670374419e-8;     % Stefan-Boltzmann constant [W/(m^2*K^4)]

% --- Ambient & Initial Conditions [K] ---
T_amb = 298.15;             % Ambient temperature (25 degC) [K]
T_f0  = T_amb;              % Initial chamber temperature [K]
T_w0  = T_amb;              % Initial wall temperature [K]
T_p0  = T_amb;              % Initial workpiece temperature [K]
Q_h0  = 0;                  % Initial heater thermal output [W]

% --- Heater Dynamics ---
P_max = 50e3;               % Maximum electrical heater power [W] (50 kW)
tau_h = 15;                 % Heater first-order time constant [s]
eta_h = 0.95;               % Electrical-to-thermal conversion efficiency [-]

% --- Furnace Chamber (Lumped Air + Hearth/Fixtures Effective Mass) ---
m_f = 25;                   % Effective chamber thermal mass [kg]
c_f = 1000;                 % Effective chamber specific heat [J/(kg*K)]
C_f = m_f * c_f;            % Chamber thermal capacitance [J/K] (25,000 J/K)

% --- Workpiece (Baseline Carbon Steel Load) ---
m_p   = 100;                % Baseline workpiece mass [kg] (study: 50, 100, 200)
c_p   = 500;                % Steel specific heat capacity [J/(kg*K)]
C_p   = m_p * c_p;          % Workpiece thermal capacitance [J/K] (50,000 J/K)
A_p   = 1.2;                % Workpiece exposed surface area [m^2]
h_p   = 25;                 % Chamber-to-workpiece convection coeff [W/(m^2*K)]
eps_p = 0.75;               % Effective workpiece emissivity [-]

% Radiation toggle (1 = ON, 0 = OFF for Simulink; 1e-18 floor for Simscape)
rad_enable       = 1;
rad_coeff_simsc  = max(rad_enable * eps_p * sigma, 1e-18);

% --- Furnace Insulated Walls ---
m_w   = 180;                % Effective insulated wall mass [kg]
c_w   = 900;                % Refractory/insulation specific heat [J/(kg*K)]
C_w   = m_w * c_w;          % Wall thermal capacitance [J/K] (162,000 J/K)
UA_fw = 20;                 % Chamber-to-wall overall conductance [W/K]
UA_wa = 10;                 % Wall-to-ambient overall conductance [W/K]

% --- Heat-Treatment Reference Profile (Heating -> Soaking -> Cooling) ---
% Total cycle: 3 hours (10,800 s)
%   0    - 3600 s : Linear heating ramp 25 degC -> 700 degC
%   3600 - 7200 s : Constant soaking at 700 degC
%   7200 - 10800 s: Linear cooling ramp 700 degC -> 200 degC
t_sim       = 10800;                          % Total simulation time [s]
t_ref_vec   = [0,      3600,   7200,   10800];
T_ref_C_vec = [25,     700,    700,    200];
T_ref_K_vec = T_ref_C_vec + 273.15;           % Strictly in Kelvin [K]

% --- PID Controller Parameters (Saturation + Back-Calculation Anti-Windup) ---
Kp  = 600;                  % Proportional gain [W/K]
Ki  = 1.5;                  % Integral gain [W/(K*s)]
Kd  = 1200;                 % Derivative gain [W*s/K]
N_d = 0.05;                 % Derivative filter coefficient [1/s]
Kaw = 1 / Kp;               % Anti-windup back-calculation gain [K/W]

% --- Operating Mode Switches ---
% cl_enable = 0 -> Open-loop (uses constant power P_ol)
% cl_enable = 1 -> Closed-loop PID control
% fb_mode   = 0 -> Chamber temperature feedback (e_f = T_ref - T_f)
% fb_mode   = 1 -> Workpiece temperature feedback (e_p = T_ref - T_p)
cl_enable = 1;
fb_mode   = 0;
P_ol      = 25e3;           % Open-loop constant heater command [W] (25 kW)

fprintf('[init_furnace_params] Parameters loaded (m_p = %.1f kg, P_max = %.1f kW).\n', ...
    m_p, P_max/1e3);