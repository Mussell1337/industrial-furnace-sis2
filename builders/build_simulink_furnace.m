%% build_simulink_furnace.m
% Programmatically constructs Furnace_Simulink.slx using standard Simulink
% blocks organized into clean subsystems:
%   PID_Controller, Heater, Chamber, Workpiece, Walls.
% Uses variable-step stiff solver 'ode15s' for nonlinear T^4 radiation.

function build_simulink_furnace()
    modelName = 'Furnace_Simulink';
    load_system('simulink');

    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end
    if exist([modelName '.slx'], 'file')
        delete([modelName '.slx']);
    end

    new_system(modelName);
    open_system(modelName);

    % --- Solver Configuration ---
    set_param(modelName, ...
        'SolverType', 'Variable-step', ...
        'Solver',     'ode15s', ...
        'StopTime',   't_sim', ...
        'RelTol',     '1e-6', ...
        'AbsTol',     '1e-8', ...
        'MaxStep',    '10');

    % =====================================================================
    % 1. TOP-LEVEL SOURCES & MODE SWITCHES
    % =====================================================================
    bRef = add_block('simulink/Sources/Repeating Sequence Interpolated', ...
        [modelName '/T_ref_Profile'], 'OutValues', 'T_ref_K_vec', ...
        'TimeValues', 't_ref_vec', 'Tsamp', '0');
    % Replace with 1-D Lookup + Clock for exact continuous evaluation
    delete_block(bRef);
    bClk = add_block('simulink/Sources/Clock', [modelName '/Clock']);
    bRef = add_block('simulink/Lookup Tables/1-D Lookup Table', [modelName '/T_ref_Profile'], ...
        'BreakpointsForDimension1', 't_ref_vec', ...
        'Table', 'T_ref_K_vec', ...
        'ExtrapMethod', 'Clip');

    bTamb   = add_block('simulink/Sources/Constant', [modelName '/T_amb'],     'Value', 'T_amb');
    bPol    = add_block('simulink/Sources/Constant', [modelName '/P_ol'],      'Value', 'P_ol');
    bClEn   = add_block('simulink/Sources/Constant', [modelName '/cl_enable'], 'Value', 'cl_enable');
    bFbMode = add_block('simulink/Sources/Constant', [modelName '/fb_mode'],   'Value', 'fb_mode');

    bFbSw = add_block('simulink/Signal Routing/Switch', [modelName '/Feedback_Switch'], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');
    bLoopSw = add_block('simulink/Signal Routing/Switch', [modelName '/Loop_Switch'], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');

    % =====================================================================
    % 2. SUBSYSTEM: PID_Controller (Saturation + Back-Calculation Anti-Windup)
    % =====================================================================
    ssPID = [modelName '/PID_Controller'];
    add_block('simulink/Ports & Subsystems/Subsystem', ssPID);
    clearSubsystem(ssPID);

    pInRef  = add_block('simulink/Sources/In1',  [ssPID '/T_ref']);
    pInMeas = add_block('simulink/Sources/In1',  [ssPID '/T_meas']);
    pOutCmd = add_block('simulink/Sinks/Out1',   [ssPID '/P_cmd']);

    pErr  = add_block('simulink/Math Operations/Sum',  [ssPID '/Error'], 'Inputs', '+-');
    pKp   = add_block('simulink/Math Operations/Gain', [ssPID '/Kp'],    'Gain', 'Kp');
    pKi   = add_block('simulink/Math Operations/Gain', [ssPID '/Ki'],    'Gain', 'Ki');
    pKd   = add_block('simulink/Math Operations/Gain', [ssPID '/Kd'],    'Gain', 'Kd');
    pDflt = add_block('simulink/Continuous/Transfer Fcn', [ssPID '/D_Filter'], ...
        'Numerator', '[N_d 0]', 'Denominator', '[1 N_d]');
    pSumI = add_block('simulink/Math Operations/Sum',  [ssPID '/AW_Sum'], 'Inputs', '++');
    pInt  = add_block('simulink/Continuous/Integrator',[ssPID '/Integrator'], 'InitialCondition', '0');
    pSumU = add_block('simulink/Math Operations/Sum',  [ssPID '/PID_Sum'], 'Inputs', '+++');
    pSat  = add_block('simulink/Discontinuities/Saturation', [ssPID '/Heater_Sat'], ...
        'LowerLimit', '0', 'UpperLimit', 'P_max');
    pAwDif = add_block('simulink/Math Operations/Sum',  [ssPID '/Sat_Diff'], 'Inputs', '+-');
    pKaw   = add_block('simulink/Math Operations/Gain', [ssPID '/Kaw'],      'Gain', 'Kaw');

    connectPorts(ssPID, pInRef,  1, pErr,   1);
    connectPorts(ssPID, pInMeas, 1, pErr,   2);
    connectPorts(ssPID, pErr,    1, pKp,    1);
    connectPorts(ssPID, pErr,    1, pSumI,  1);
    connectPorts(ssPID, pErr,    1, pKd,    1);
    connectPorts(ssPID, pKd,     1, pDflt,  1);
    connectPorts(ssPID, pSumI,   1, pKi,    1);
    connectPorts(ssPID, pKi,     1, pInt,   1);
    connectPorts(ssPID, pKp,     1, pSumU,  1);
    connectPorts(ssPID, pInt,    1, pSumU,  2);
    connectPorts(ssPID, pDflt,   1, pSumU,  3);
    connectPorts(ssPID, pSumU,   1, pSat,   1);
    connectPorts(ssPID, pSat,    1, pOutCmd,1);
    connectPorts(ssPID, pSat,    1, pAwDif, 1);
    connectPorts(ssPID, pSumU,   1, pAwDif, 2);
    connectPorts(ssPID, pAwDif,  1, pKaw,   1);
    connectPorts(ssPID, pKaw,    1, pSumI,  2);
    Simulink.BlockDiagram.arrangeSystem(ssPID);

    % =====================================================================
    % 3. SUBSYSTEM: Heater  (tau_h * dQ_h/dt + Q_h = eta_h * P_cmd)
    % =====================================================================
    ssHtr = [modelName '/Heater'];
    add_block('simulink/Ports & Subsystems/Subsystem', ssHtr);
    clearSubsystem(ssHtr);

    hIn  = add_block('simulink/Sources/In1',  [ssHtr '/P_cmd']);
    hOut = add_block('simulink/Sinks/Out1',   [ssHtr '/Q_h']);
    hSat = add_block('simulink/Discontinuities/Saturation', [ssHtr '/P_Limits'], ...
        'LowerLimit', '0', 'UpperLimit', 'P_max');
    hEta = add_block('simulink/Math Operations/Gain', [ssHtr '/eta_h'], 'Gain', 'eta_h');
    hSum = add_block('simulink/Math Operations/Sum',  [ssHtr '/Sum'],   'Inputs', '+-');
    hTau = add_block('simulink/Math Operations/Gain', [ssHtr '/inv_tau_h'], 'Gain', '1/tau_h');
    hInt = add_block('simulink/Continuous/Integrator',[ssHtr '/Q_h_Int'], 'InitialCondition', 'Q_h0');

    connectPorts(ssHtr, hIn,  1, hSat, 1);
    connectPorts(ssHtr, hSat, 1, hEta, 1);
    connectPorts(ssHtr, hEta, 1, hSum, 1);
    connectPorts(ssHtr, hSum, 1, hTau, 1);
    connectPorts(ssHtr, hTau, 1, hInt, 1);
    connectPorts(ssHtr, hInt, 1, hSum, 2);
    connectPorts(ssHtr, hInt, 1, hOut, 1);
    Simulink.BlockDiagram.arrangeSystem(ssHtr);

    % =====================================================================
    % 4. SUBSYSTEM: Chamber  (C_f * dT_f/dt = Q_h - Q_fp - Q_fw)
    % =====================================================================
    ssCh = [modelName '/Chamber'];
    add_block('simulink/Ports & Subsystems/Subsystem', ssCh);
    clearSubsystem(ssCh);

    cInQh  = add_block('simulink/Sources/In1', [ssCh '/Q_h']);
    cInQfp = add_block('simulink/Sources/In1', [ssCh '/Q_fp']);
    cInQfw = add_block('simulink/Sources/In1', [ssCh '/Q_fw']);
    cOutTf = add_block('simulink/Sinks/Out1',  [ssCh '/T_f']);

    cSum = add_block('simulink/Math Operations/Sum',  [ssCh '/Energy_Balance'], 'Inputs', '+--');
    cInv = add_block('simulink/Math Operations/Gain', [ssCh '/inv_Cf'], 'Gain', '1/(m_f*c_f)');
    cInt = add_block('simulink/Continuous/Integrator',[ssCh '/T_f_Int'], 'InitialCondition', 'T_f0');

    connectPorts(ssCh, cInQh,  1, cSum, 1);
    connectPorts(ssCh, cInQfp, 1, cSum, 2);
    connectPorts(ssCh, cInQfw, 1, cSum, 3);
    connectPorts(ssCh, cSum,   1, cInv, 1);
    connectPorts(ssCh, cInv,   1, cInt, 1);
    connectPorts(ssCh, cInt,   1, cOutTf, 1);
    Simulink.BlockDiagram.arrangeSystem(ssCh);

    % =====================================================================
    % 5. SUBSYSTEM: Workpiece
    %    C_p * dT_p/dt = Q_conv,p + Q_rad,p
    %    Q_conv,p = h_p*A_p*(T_f - T_p)
    %    Q_rad,p  = rad_enable * eps_p * sigma * A_p * (T_f^4 - T_p^4)
    % =====================================================================
    ssWp = [modelName '/Workpiece'];
    add_block('simulink/Ports & Subsystems/Subsystem', ssWp);
    clearSubsystem(ssWp);

    wInTf   = add_block('simulink/Sources/In1', [ssWp '/T_f']);
    wOutTp  = add_block('simulink/Sinks/Out1',  [ssWp '/T_p']);
    wOutQfp = add_block('simulink/Sinks/Out1',  [ssWp '/Q_fp']);

    % Convection branch
    wDT    = add_block('simulink/Math Operations/Sum',  [ssWp '/DeltaT'], 'Inputs', '+-');
    wConv  = add_block('simulink/Math Operations/Gain', [ssWp '/h_p_A_p'], 'Gain', 'h_p*A_p');

    % Radiation branch (using pure square -> square blocks for T^4 in Kelvin)
    wTf2   = add_block('simulink/Math Operations/Math Function', [ssWp '/Tf_sq'], 'Operator', 'square');
    wTf4   = add_block('simulink/Math Operations/Math Function', [ssWp '/Tf_4'],  'Operator', 'square');
    wTp2   = add_block('simulink/Math Operations/Math Function', [ssWp '/Tp_sq'], 'Operator', 'square');
    wTp4   = add_block('simulink/Math Operations/Math Function', [ssWp '/Tp_4'],  'Operator', 'square');
    wDT4   = add_block('simulink/Math Operations/Sum',  [ssWp '/DeltaT4'], 'Inputs', '+-');
    wRad   = add_block('simulink/Math Operations/Gain', [ssWp '/Rad_Coeff'], ...
        'Gain', 'rad_enable*eps_p*sigma*A_p');

    % Total heat flow & thermal capacitance
    wQsum  = add_block('simulink/Math Operations/Sum',  [ssWp '/Q_fp_Sum'], 'Inputs', '++');
    wInvCp = add_block('simulink/Math Operations/Gain', [ssWp '/inv_Cp'],   'Gain', '1/(m_p*c_p)');
    wIntTp = add_block('simulink/Continuous/Integrator',[ssWp '/T_p_Int'],  'InitialCondition', 'T_p0');

    connectPorts(ssWp, wInTf,  1, wDT,    1);
    connectPorts(ssWp, wIntTp, 1, wDT,    2);
    connectPorts(ssWp, wDT,    1, wConv,  1);

    connectPorts(ssWp, wInTf,  1, wTf2,   1);
    connectPorts(ssWp, wTf2,   1, wTf4,   1);
    connectPorts(ssWp, wIntTp, 1, wTp2,   1);
    connectPorts(ssWp, wTp2,   1, wTp4,   1);
    connectPorts(ssWp, wTf4,   1, wDT4,   1);
    connectPorts(ssWp, wTp4,   1, wDT4,   2);
    connectPorts(ssWp, wDT4,   1, wRad,   1);

    connectPorts(ssWp, wConv,  1, wQsum,  1);
    connectPorts(ssWp, wRad,   1, wQsum,  2);
    connectPorts(ssWp, wQsum,  1, wInvCp, 1);
    connectPorts(ssWp, wInvCp, 1, wIntTp, 1);
    connectPorts(ssWp, wIntTp, 1, wOutTp, 1);
    connectPorts(ssWp, wQsum,  1, wOutQfp,1);
    Simulink.BlockDiagram.arrangeSystem(ssWp);

    % =====================================================================
    % 6. SUBSYSTEM: Walls
    %    C_w * dT_w/dt = Q_fw - Q_wa
    %    Q_fw = UA_fw*(T_f - T_w),  Q_wa = UA_wa*(T_w - T_amb)
    % =====================================================================
    ssWl = [modelName '/Walls'];
    add_block('simulink/Ports & Subsystems/Subsystem', ssWl);
    clearSubsystem(ssWl);

    lInTf   = add_block('simulink/Sources/In1', [ssWl '/T_f']);
    lInTamb = add_block('simulink/Sources/In1', [ssWl '/T_amb']);
    lOutTw  = add_block('simulink/Sinks/Out1',  [ssWl '/T_w']);
    lOutQfw = add_block('simulink/Sinks/Out1',  [ssWl '/Q_fw']);

    lDTfw  = add_block('simulink/Math Operations/Sum',  [ssWl '/Tf_minus_Tw'],   'Inputs', '+-');
    lUAfw  = add_block('simulink/Math Operations/Gain', [ssWl '/UA_fw'],         'Gain', 'UA_fw');
    lDTwa  = add_block('simulink/Math Operations/Sum',  [ssWl '/Tw_minus_Tamb'], 'Inputs', '+-');
    lUAwa  = add_block('simulink/Math Operations/Gain', [ssWl '/UA_wa'],         'Gain', 'UA_wa');
    lBal   = add_block('simulink/Math Operations/Sum',  [ssWl '/Wall_Balance'],  'Inputs', '+-');
    lInvCw = add_block('simulink/Math Operations/Gain', [ssWl '/inv_Cw'],        'Gain', '1/(m_w*c_w)');
    lIntTw = add_block('simulink/Continuous/Integrator',[ssWl '/T_w_Int'],       'InitialCondition', 'T_w0');

    connectPorts(ssWl, lInTf,   1, lDTfw,  1);
    connectPorts(ssWl, lIntTw,  1, lDTfw,  2);
    connectPorts(ssWl, lDTfw,   1, lUAfw,  1);

    connectPorts(ssWl, lIntTw,  1, lDTwa,  1);
    connectPorts(ssWl, lInTamb, 1, lDTwa,  2);
    connectPorts(ssWl, lDTwa,   1, lUAwa,  1);

    connectPorts(ssWl, lUAfw,   1, lBal,   1);
    connectPorts(ssWl, lUAwa,   1, lBal,   2);
    connectPorts(ssWl, lBal,    1, lInvCw, 1);
    connectPorts(ssWl, lInvCw,  1, lIntTw, 1);
    connectPorts(ssWl, lIntTw,  1, lOutTw, 1);
    connectPorts(ssWl, lUAfw,   1, lOutQfw,1);
    Simulink.BlockDiagram.arrangeSystem(ssWl);

    % =====================================================================
    % 7. LOGGING SINKS (Timeseries To Workspace)
    % =====================================================================
    bLogTf   = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Tf'],   'VariableName', 'log_Tf',   'SaveFormat', 'Timeseries');
    bLogTw   = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Tw'],   'VariableName', 'log_Tw',   'SaveFormat', 'Timeseries');
    bLogTp   = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Tp'],   'VariableName', 'log_Tp',   'SaveFormat', 'Timeseries');
    bLogQh   = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Qh'],   'VariableName', 'log_Qh',   'SaveFormat', 'Timeseries');
    bLogPcmd = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Pcmd'], 'VariableName', 'log_Pcmd', 'SaveFormat', 'Timeseries');
    bLogTref = add_block('simulink/Sinks/To Workspace', [modelName '/Log_Tref'], 'VariableName', 'log_Tref', 'SaveFormat', 'Timeseries');

    % =====================================================================
    % 8. TOP-LEVEL WIRING (Using Exact Port Handles)
    % =====================================================================
    % Reference profile
    connectPorts(modelName, bClk, 1, bRef, 1);
    connectPorts(modelName, bRef, 1, ssPID, 1);
    connectPorts(modelName, bRef, 1, bLogTref, 1);

    % Feedback switch: fb_mode >= 0.5 -> T_p (port 1), else -> T_f (port 3)
    connectPorts(modelName, ssWp,    1, bFbSw, 1);
    connectPorts(modelName, bFbMode, 1, bFbSw, 2);
    connectPorts(modelName, ssCh,    1, bFbSw, 3);
    connectPorts(modelName, bFbSw,   1, ssPID, 2);

    % Loop switch: cl_enable >= 0.5 -> PID (port 1), else -> P_ol (port 3)
    connectPorts(modelName, ssPID,  1, bLoopSw, 1);
    connectPorts(modelName, bClEn,  1, bLoopSw, 2);
    connectPorts(modelName, bPol,   1, bLoopSw, 3);

    % Heater -> Chamber
    connectPorts(modelName, bLoopSw, 1, ssHtr, 1);
    connectPorts(modelName, bLoopSw, 1, bLogPcmd, 1);
    connectPorts(modelName, ssHtr,   1, ssCh,  1);
    connectPorts(modelName, ssHtr,   1, bLogQh, 1);

    % Chamber <-> Workpiece
    connectPorts(modelName, ssCh, 1, ssWp, 1);
    connectPorts(modelName, ssWp, 2, ssCh, 2);

    % Chamber <-> Walls
    connectPorts(modelName, ssCh,  1, ssWl, 1);
    connectPorts(modelName, bTamb, 1, ssWl, 2);
    connectPorts(modelName, ssWl,  2, ssCh, 3);

    % Temperature logs
    connectPorts(modelName, ssCh, 1, bLogTf, 1);
    connectPorts(modelName, ssWl, 1, bLogTw, 1);
    connectPorts(modelName, ssWp, 1, bLogTp, 1);

    % Auto-arrange top-level layout and save
    Simulink.BlockDiagram.arrangeSystem(modelName);
    save_system(modelName);
    fprintf('[build_simulink_furnace] Built and saved %s.slx successfully.\n', modelName);
end

% --- Local Helpers ---
function clearSubsystem(ssPath)
    blks = find_system(ssPath, 'SearchDepth', 1);
    blks = blks(2:end); % Exclude subsystem itself
    for k = 1:numel(blks)
        delete_block(blks{k});
    end
end

function connectPorts(sys, srcBlk, srcIdx, dstBlk, dstIdx)
    phSrc = get_param(srcBlk, 'PortHandles');
    phDst = get_param(dstBlk, 'PortHandles');
    add_line(sys, phSrc.Outport(srcIdx), phDst.Inport(dstIdx), 'autorouting', 'smart');
end