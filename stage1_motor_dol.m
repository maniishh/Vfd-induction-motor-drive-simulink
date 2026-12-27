%% Stage 1: 4 kW, 400 V, 50 Hz Induction Motor on 3-Phase Supply (Step Load)
clear; clc;
mdl = 'vfd_4kw';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);
set_param(mdl, 'StopTime', '2.0', 'Solver', 'FixedStepDiscrete', 'FixedStep', '50e-6');

load_system('powerlib');
add_block('powerlib/powergui', [mdl '/powergui'], 'Position', [40 20 120 60], ...
    'SimulationMode', 'Discrete', 'SampleTime', '50e-6');

add_block('powerlib/Electrical Sources/Three-Phase Source', [mdl '/Source'], ...
    'Position', [80 150 150 230], 'Voltage', '400', 'Frequency', '50', ...
    'InternalConnection', 'Yg', 'NonIdealSource', 'off');

add_block('powerlib/Machines/Asynchronous Machine SI Units', [mdl '/Motor'], ...
    'Position', [280 140 370 240], 'MechanicalLoad', 'Torque Tm', ...
    'RotorType', 'Squirrel-cage');
opts = Simulink.Mask.get([mdl '/Motor']).getParameter('PresetModel').TypeOptions;
idxP = find(contains(opts, '15:'), 1);
if isempty(idxP), disp(opts); error('Preset 15 not found'); end
set_param([mdl '/Motor'], 'PresetModel', opts{idxP});
disp(['Motor preset: ' opts{idxP}]);

add_block('simulink/Sources/Step', [mdl '/LoadStep'], 'Position', [180 265 215 295], ...
    'Time', '1.0', 'Before', '0', 'After', '26.7'); % Rated torque ~26.7 N.m at 1430 rpm

add_block('simulink/Signal Routing/Bus Selector', [mdl '/BusSel'], ...
    'Position', [440 155 445 235], 'OutputSignals', ...
    'Mechanical.Rotor speed (wm),Mechanical.Electromagnetic torque Te (N*m),Stator measurements.Stator current is_a (A)');

add_block('simulink/Math Operations/Gain', [mdl '/RadToRpm'], ...
    'Position', [490 152 530 182], 'Gain', '30/pi');

add_block('simulink/Sinks/Scope', [mdl '/Scope'], 'Position', [610 150 650 235], ...
    'NumInputPorts', '3', 'OpenAtSimulationStart', 'on');
add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], 'Position', [565 260 570 315], 'Inputs', '3');
add_block('simulink/Sinks/To Workspace', [mdl '/Log'], 'Position', [605 275 655 300], ...
    'VariableName', 's1', 'SaveFormat', 'StructureWithTime');

% Electrical & signal wiring
for k = 1:3
    add_line(mdl, sprintf('Source/RConn%d', k), sprintf('Motor/LConn%d', k));
end
add_line(mdl, 'LoadStep/1', 'Motor/1');
add_line(mdl, 'Motor/1', 'BusSel/1');
add_line(mdl, 'BusSel/1', 'RadToRpm/1');
add_line(mdl, 'RadToRpm/1', 'Scope/1');
add_line(mdl, 'BusSel/2', 'Scope/2');
add_line(mdl, 'BusSel/3', 'Scope/3');
add_line(mdl, 'RadToRpm/1', 'Mux/1');
add_line(mdl, 'BusSel/2', 'Mux/2');
add_line(mdl, 'BusSel/3', 'Mux/3');
add_line(mdl, 'Mux/1', 'Log/1');

save_system(mdl);
out = sim(mdl);
t = out.s1.time; y = out.s1.signals.values;
i_pk = max(abs(y(:,3)));
idx = t >= 1.7 & t <= 1.9;
fprintf('No-load speed: %.1f rpm | Loaded speed: %.1f rpm | Te: %.2f N.m\n', ...
    y(find(t>=0.95,1),1), y(find(t>=1.95,1),1), y(find(t>=1.95,1),2));
fprintf('Peak start current: %.1f A | Steady-state loaded Ia RMS: %.2f A\n', ...
    i_pk, rms(y(idx,3)));
