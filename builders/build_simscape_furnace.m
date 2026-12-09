%% build_simscape_furnace.m
% Programmatically constructs Furnace_Simscape.slx using Simscape
% Foundation Thermal blocks, mathematically equivalent to Furnace_Simulink.slx.
% Uses variable-step stiff DAE solver 'daessc'.
% Target MATLAB Release: R2024a (compatible with R2022b-R2026a).

function build_simscape_furnace()
    modelName = 'Furnace_Simscape';
    load_system('simulink');
    load_system('fl_lib');
    load_system('nesl_utility');

    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end
    if exist([modelName '.slx'], 'file')
        delete([modelName '.slx']);
    end

    new_system(modelName);
    open_system(modelName);

    % --- Solver Configuration (Stiff DAE solver recommended for Simscape) ---
    set_param(modelName, ...
        'SolverType', 'Variable-step', ...
        'Solver',     'daessc', ...
        'StopTime',   't_sim', ...
        'RelTol',     '1e-6', ...
        'AbsTol',     '1e-8', ...
        'MaxStep',    '10');

    % =====================================================================
    % 1. SIMULINK CONTROL & HEATER FRONT-END (Identical to Simulink Model)
    % =====================================================================
    bClk = add_block('simulink/Sources/Clock', [modelName '/Clock']);
    bRef = add_block('simulink/Lookup Tables/1-D Lookup Table', [modelName '/T_ref_Profile'], ...
        'BreakpointsForDimension1', 't_ref_vec', ...
        'Table', 'T_ref_K_vec', ...
        'ExtrapMethod', 'Clip');

    bPol    = add_block('simulink/Sources/Constant', [modelName '/P_ol'],      'Value', 'P_ol');
    bClEn   = add_block('simulink/Sources/Constant', [modelName '/cl_enable'], 'Value', 'cl_enable');
    bFbMode = add_block('simulink/Sources/Constant', [modelName '/fb_mode'],   'Value', 'fb_mode');

    bFbSw = add_block('simulink/Signal Routing/Switch', [modelName '/Feedback_Switch'], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');
    bLoopSw = add_block('simulink/Signal Routing/Switch', [modelName '/Loop_Switch'], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');

    % --- PID_Controller Subsystem ---
    ssPID = [modelName '/PID_Controller'];
    add_block('simulink/Ports & Subsystems/Subsystem', ssPID);
    clearSubsystem(ssPID);

    pInRef  = add_block('simulink/Sources/In1',  [ssPID '/T_ref']);
    pInMeas = add_block('simulink/Sources/In1',  [ssPID '/T_meas']);
    pOutCmd = add_block('simulink/Sinks/Out1',   [ssPID '/P_cmd']);
    pErr    = add_block('simulink/Math Operations/Sum',  [ssPID '/Error'],    'Inputs', '+-');
    pKp     = add_block('simulink/Math Operations/Gain', [ssPID '/Kp'],       'Gain', 'Kp');
    pKi     = add_block('simulink/Math Operations/Gain', [ssPID '/Ki'],       'Gain', 'Ki');
    pKd     = add_block('simulink/Math Operations/Gain', [ssPID '/Kd'],       'Gain', 'Kd');
    pDflt   = add_block('simulink/Continuous/Transfer Fcn', [ssPID '/D_Filter'], ...
        'Numerator', '[N_d 0]', 'Denominator', '[1 N_d]');
    pSumI   = add_block('simulink/Math Operations/Sum',  [ssPID '/AW_Sum'],   'Inputs', '++');
    pInt    = add_block('simulink/Continuous/Integrator',[ssPID '/Integrator'],'InitialCondition', '0');
    pSumU   = add_block('simulink/Math Operations/Sum',  [ssPID '/PID_Sum'],  'Inputs', '+++');
    pSat    = add_block('simulink/Discontinuities/Saturation', [ssPID '/Heater_Sat'], ...
        'LowerLimit', '0', 'UpperLimit', 'P_max');
    pAwDif  = add_block('simulink/Math Operations/Sum',  [ssPID '/Sat_Diff'], 'Inputs', '+-');
    pKaw    = add_block('simulink/Math Operations/Gain', [ssPID '/Kaw'],      'Gain', 'Kaw');

    connectSL(ssPID, pInRef,  1, pErr,   1);
    connectSL(ssPID, pInMeas, 1, pErr,   2);
    connectSL(ssPID, pErr,    1, pKp,    1);
    connectSL(ssPID, pErr,    1, pSumI,  1);
    connectSL(ssPID, pErr,    1, pKd,    1);
    connectSL(ssPID, pKd,     1, pDflt,  1);
    connectSL(ssPID, pSumI,   1, pKi,    1);
    connectSL(ssPID, pKi,     1, pInt,   1);
    connectSL(ssPID, pKp,     1, pSumU,  1);
    connectSL(ssPID, pInt,    1, pSumU,  2);
    connectSL(ssPID, pDflt,   1, pSumU,  3);
    connectSL(ssPID, pSumU,   1, pSat,   1);
    connectSL(ssPID, pSat,    1, pOutCmd,1);
    connectSL(ssPID, pSat,    1, pAwDif, 1);
    connectSL(ssPID, pSumU,   1, pAwDif, 2);
    connectSL(ssPID, pAwDif,  1, pKaw,   1);
    connectSL(ssPID, pKaw,    1, pSumI,  2);
    Simulink.BlockDiagram.arrangeSystem(ssPID);

    % --- Heater First-Order Lag Subsystem ---
    ssHtr = [modelName '/Heater'];
    add_block('simulink/Ports & Subsystems/Subsystem', ssHtr);
    clearSubsystem(ssHtr);

    hIn  = add_block('simulink/Sources/In1',  [ssHtr '/P_cmd']);
    hOut = add_block('simulink/Sinks/Out1',   [ssHtr '/Q_h']);
    hSat = add_block('simulink/Discontinuities/Saturation', [ssHtr '/P_Limits'], ...
        'LowerLimit', '0', 'UpperLimit', 'P_max');
    hEta = add_block('simulink/Math Operations/Gain', [ssHtr '/eta_h'],     'Gain', 'eta_h');
    hSum = add_block('simulink/Math Operations/Sum',  [ssHtr '/Sum'],       'Inputs', '+-');
    hTau = add_block('simulink/Math Operations/Gain', [ssHtr '/inv_tau_h'], 'Gain', '1/tau_h');
    hInt = add_block('simulink/Continuous/Integrator',[ssHtr '/Q_h_Int'],   'InitialCondition', 'Q_h0');

    connectSL(ssHtr, hIn,  1, hSat, 1);
    connectSL(ssHtr, hSat, 1, hEta, 1);
    connectSL(ssHtr, hEta, 1, hSum, 1);
    connectSL(ssHtr, hSum, 1, hTau, 1);
    connectSL(ssHtr, hTau, 1, hInt, 1);
    connectSL(ssHtr, hInt, 1, hSum, 2);
    connectSL(ssHtr, hInt, 1, hOut, 1);
    Simulink.BlockDiagram.arrangeSystem(ssHtr);

    % =====================================================================
    % 2. SIMSCAPE FOUNDATION THERMAL NETWORK
    % =====================================================================
    % Interface & Solver blocks
    bS2PS = add_block('nesl_utility/Simulink-PS Converter', [modelName '/S2PS_Qh'], ...
        'Unit', 'W');
    bSolv = add_block('nesl_utility/Solver Configuration',  [modelName '/Solver_Config']);
    bTRef = add_block('fl_lib/Thermal/Thermal Elements/Thermal Reference', ...
        [modelName '/Thermal_Reference']);

    % Controlled Heat Flow Rate Source (Positive flow: Port A -> Port B)
    bQsrc = add_block('fl_lib/Thermal/Thermal Sources/Controlled Heat Flow Rate Source', ...
        [modelName '/Heater_Q_Source']);

    % Thermal Masses (Chamber, Workpiece, Wall) with High-Priority Kelvin IC
    bMassF = add_block('fl_lib/Thermal/Thermal Elements/Thermal Mass', ...
        [modelName '/Chamber_Mass'], ...
        'mass', 'm_f', 'mass_unit', 'kg', ...
        'sp_heat', 'c_f', 'sp_heat_unit', 'J/(kg*K)', ...
        'T_specify', 'on', 'T_priority', 'High', 'T', 'T_f0', 'T_unit', 'K');

    bMassP = add_block('fl_lib/Thermal/Thermal Elements/Thermal Mass', ...
        [modelName '/Workpiece_Mass'], ...
        'mass', 'm_p', 'mass_unit', 'kg', ...
        'sp_heat', 'c_p', 'sp_heat_unit', 'J/(kg*K)', ...
        'T_specify', 'on', 'T_priority', 'High', 'T', 'T_p0', 'T_unit', 'K');

    bMassW = add_block('fl_lib/Thermal/Thermal Elements/Thermal Mass', ...
        [modelName '/Wall_Mass'], ...
        'mass', 'm_w', 'mass_unit', 'kg', ...
        'sp_heat', 'c_w', 'sp_heat_unit', 'J/(kg*K)', ...
        'T_specify', 'on', 'T_priority', 'High', 'T', 'T_w0', 'T_unit', 'K');

    % Heat Transfer Elements: Chamber -> Workpiece (Convection + Radiation)
    bConvP = add_block('fl_lib/Thermal/Thermal Elements/Convective Heat Transfer', ...
        [modelName '/Workpiece_Convection'], ...
        'area', 'A_p', 'area_unit', 'm^2', ...
        'heat_tr_coeff', 'h_p', 'heat_tr_coeff_unit', 'W/(m^2*K)');

    bRadP = add_block('fl_lib/Thermal/Thermal Elements/Radiative Heat Transfer', ...
        [modelName '/Workpiece_Radiation'], ...
        'area', 'A_p', 'area_unit', 'm^2', ...
        'rad_tr_coeff', 'rad_coeff_simsc', 'rad_tr_coeff_unit', 'W/(m^2*K^4)');

    % Heat Transfer Elements: Chamber -> Wall -> Ambient (Conductive: k*A/D = UA)
    bCondFW = add_block('fl_lib/Thermal/Thermal Elements/Conductive Heat Transfer', ...
        [modelName '/Cond_Chamber_to_Wall'], ...
        'area', '1', 'area_unit', 'm^2', ...
        'thickness', '1', 'thickness_unit', 'm', ...
        'th_cond', 'UA_fw', 'th_cond_unit', 'W/(m*K)');

    bCondWA = add_block('fl_lib/Thermal/Thermal Elements/Conductive Heat Transfer', ...
        [modelName '/Cond_Wall_to_Ambient'], ...
        'area', '1', 'area_unit', 'm^2', ...
        'thickness', '1', 'thickness_unit', 'm', ...
        'th_cond', 'UA_wa', 'th_cond_unit', 'W/(m*K)');

    % Ambient Temperature Source [K]
    bTambSrc = add_block('fl_lib/Thermal/Thermal Sources/Temperature Source', ...
        [modelName '/Ambient_Temp_Source'], ...
        'temperature', 'T_amb', 'temperature_unit', 'K');

    % Ideal Temperature Sensors (Difference mode: A = node, B = Thermal Ref, T = output)
    bSensF = add_block('fl_lib/Thermal/Thermal Sensors/Temperature Sensor', [modelName '/Sensor_Tf']);
    bSensW = add_block('fl_lib/Thermal/Thermal Sensors/Temperature Sensor', [modelName '/Sensor_Tw']);
    bSensP = add_block('fl_lib/Thermal/Thermal Sensors/Temperature Sensor', [modelName '/Sensor_Tp']);

    % PS-Simulink Converters (Output in Kelvin)
    bPS2S_F = add_block('nesl_utility/PS-Simulink Converter', [modelName '/PS2S_Tf'], 'Unit', 'K');
    bPS2S_W = add_block('nesl_utility/PS-Simulink Converter', [modelName '/PS2S_Tw'], 'Unit', 'K');
    bPS2S_P = add_block('nesl_utility/PS-Simulink Converter', [modelName '/PS2S_Tp'], 'Unit', 'K');

    % =====================================================================
    % 3. LOGGING SINKS (Identical Names to Simulink Model)
    % =====================================================================
    bLogTf   = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Tf'],   'VariableName', 'log_Tf',   'SaveFormat', 'Timeseries');
    bLogTw   = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Tw'],   'VariableName', 'log_Tw',   'SaveFormat', 'Timeseries');
    bLogTp   = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Tp'],   'VariableName', 'log_Tp',   'SaveFormat', 'Timeseries');
    bLogQh   = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Qh'],   'VariableName', 'log_Qh',   'SaveFormat', 'Timeseries');
    bLogPcmd = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Pcmd'], 'VariableName', 'log_Pcmd', 'SaveFormat', 'Timeseries');
    bLogTref = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Tref'], 'VariableName', 'log_Tref', 'SaveFormat', 'Timeseries');

    % =====================================================================
    % 4. PHYSICAL NETWORK WIRING (Shared node always first, new port second)
    % =====================================================================
    pSolv    = getSingleConn(bSolv);
    pTRef    = getSingleConn(bTRef);
    pMassF   = getSingleConn(bMassF);
    pMassP   = getSingleConn(bMassP);
    pMassW   = getSingleConn(bMassW);
    pTamb    = getSingleConn(bTambSrc);

    phS2PS   = get_param(bS2PS,    'PortHandles');
    phQsrc   = get_param(bQsrc,    'PortHandles');
    phConvP  = get_param(bConvP,   'PortHandles');
    phRadP   = get_param(bRadP,    'PortHandles');
    phCondFW = get_param(bCondFW,  'PortHandles');
    phCondWA = get_param(bCondWA,  'PortHandles');
    phSensF  = get_param(bSensF,   'PortHandles');
    phSensW  = get_param(bSensW,   'PortHandles');
    phSensP  = get_param(bSensP,   'PortHandles');
    phPS2SF  = get_param(bPS2S_F,  'PortHandles');
    phPS2SW  = get_param(bPS2S_W,  'PortHandles');
    phPS2SP  = get_param(bPS2S_P,  'PortHandles');

    % 1. Thermal Reference Node (pTRef always first)
    %    Q_Source: LConn(1)=B (outlet), RConn(1)=S (signal), RConn(2)=A (inlet)
    %    Sensors:  LConn(1)=A (measured), RConn(1)=B (ref), RConn(2)=T (PS out)
    add_line(modelName, pTRef,            pSolv,            'autorouting', 'smart');
    add_line(modelName, pTRef,            phQsrc.RConn(2),  'autorouting', 'smart');
    add_line(modelName, pTRef,            phSensF.RConn(1), 'autorouting', 'smart');
    add_line(modelName, pTRef,            phSensW.RConn(1), 'autorouting', 'smart');
    add_line(modelName, pTRef,            phSensP.RConn(1), 'autorouting', 'smart');

    % 2. Heater Physical Signal Input
    add_line(modelName, phS2PS.RConn(1),  phQsrc.RConn(1),  'autorouting', 'smart');

    % 3. Chamber Thermal Node (Q_Source outlet B always first)
    add_line(modelName, phQsrc.LConn(1),  pMassF,           'autorouting', 'smart');
    add_line(modelName, phQsrc.LConn(1),  phConvP.LConn(1), 'autorouting', 'smart');
    add_line(modelName, phQsrc.LConn(1),  phRadP.LConn(1),  'autorouting', 'smart');
    add_line(modelName, phQsrc.LConn(1),  phCondFW.LConn(1),'autorouting', 'smart');
    add_line(modelName, phQsrc.LConn(1),  phSensF.LConn(1), 'autorouting', 'smart');

    % 4. Workpiece Thermal Node (pMassP always first)
    add_line(modelName, pMassP,           phConvP.RConn(1), 'autorouting', 'smart');
    add_line(modelName, pMassP,           phRadP.RConn(1),  'autorouting', 'smart');
    add_line(modelName, pMassP,           phSensP.LConn(1), 'autorouting', 'smart');

    % 5. Wall Thermal Node (pMassW always first)
    add_line(modelName, pMassW,           phCondFW.RConn(1),'autorouting', 'smart');
    add_line(modelName, pMassW,           phCondWA.LConn(1),'autorouting', 'smart');
    add_line(modelName, pMassW,           phSensW.LConn(1), 'autorouting', 'smart');

    % 6. Ambient Node
    add_line(modelName, phCondWA.RConn(1),pTamb,            'autorouting', 'smart');

    % 7. Sensor PS Outputs -> PS-Simulink Converters
    add_line(modelName, phSensF.RConn(2), phPS2SF.LConn(1), 'autorouting', 'smart');
    add_line(modelName, phSensW.RConn(2), phPS2SW.LConn(1), 'autorouting', 'smart');
    add_line(modelName, phSensP.RConn(2), phPS2SP.LConn(1), 'autorouting', 'smart');

    % =====================================================================
    % 5. SIMULINK CONTROL & LOGGING WIRING
    % =====================================================================
    connectSL(modelName, bClk,    1, bRef,     1);
    connectSL(modelName, bRef,    1, ssPID,    1);
    connectSL(modelName, bRef,    1, bLogTref, 1);

    % Feedback switch: fb_mode >= 0.5 -> T_p (port 1), else -> T_f (port 3)
    connectSL(modelName, bPS2S_P, 1, bFbSw,    1);
    connectSL(modelName, bFbMode, 1, bFbSw,    2);
    connectSL(modelName, bPS2S_F, 1, bFbSw,    3);
    connectSL(modelName, bFbSw,   1, ssPID,    2);

    % Loop switch: cl_enable >= 0.5 -> PID (port 1), else -> P_ol (port 3)
    connectSL(modelName, ssPID,   1, bLoopSw,  1);
    connectSL(modelName, bClEn,   1, bLoopSw,  2);
    connectSL(modelName, bPol,    1, bLoopSw,  3);

    % Heater -> Simulink-PS Converter
    connectSL(modelName, bLoopSw, 1, ssHtr,    1);
    connectSL(modelName, bLoopSw, 1, bLogPcmd, 1);
    connectSL(modelName, ssHtr,   1, bS2PS,    1);
    connectSL(modelName, ssHtr,   1, bLogQh,   1);

    % Temperature logs
    connectSL(modelName, bPS2S_F, 1, bLogTf,   1);
    connectSL(modelName, bPS2S_W, 1, bLogTw,   1);
    connectSL(modelName, bPS2S_P, 1, bLogTp,   1);

    % Auto-arrange diagram and save
    Simulink.BlockDiagram.arrangeSystem(modelName);
    save_system(modelName);
    fprintf('[build_simscape_furnace] Built and saved %s.slx successfully.\n', modelName);
end

% --- Local Helpers ---
function clearSubsystem(ssPath)
    blks = find_system(ssPath, 'SearchDepth', 1);
    blks = blks(2:end);
    for k = 1:numel(blks)
        delete_block(blks{k});
    end
end

function connectSL(sys, srcBlk, srcIdx, dstBlk, dstIdx)
    phSrc = get_param(srcBlk, 'PortHandles');
    phDst = get_param(dstBlk, 'PortHandles');
    add_line(sys, phSrc.Outport(srcIdx), phDst.Inport(dstIdx), 'autorouting', 'smart');
end
function p = getSingleConn(blk)
    ph = get_param(blk, 'PortHandles');
    if ~isempty(ph.LConn)
        p = ph.LConn(1);
    else
        p = ph.RConn(1);
    end
end