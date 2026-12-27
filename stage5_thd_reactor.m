%% Stage 5: Input Current THD Before and After 5 mH (~5%) AC Line Reactor
mdl = 'vfd_4kw';
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(mdl); open_system(mdl);
Ts = str2double(get_param([mdl '/powergui'], 'SampleTime'));

% Insert phase-A input current sensor between Source and LineZ (if not already added)
if isempty(find_system(mdl, 'SearchDepth', 1, 'Name', 'I_in_a'))
    lh = get_param([mdl '/LineZ'], 'LineHandles');
    delete_line(lh.LConn(1));
    add_block('powerlib/Measurements/Current Measurement', [mdl '/I_in_a'], ...
        'Position', [118 148 142 172]);
    add_block('simulink/Sinks/To Workspace', [mdl '/IinLog'], ...
        'Position', [110 100 155 125], 'VariableName', 'iin', 'SaveFormat', 'StructureWithTime');
    add_line(mdl, 'Source/RConn1', 'I_in_a/LConn1');
    add_line(mdl, 'I_in_a/RConn1', 'LineZ/LConn1');
    add_line(mdl, 'I_in_a/1', 'IinLog/1');
end

% Run 1: Before line reactor (baseline 0.05 ohm, 0.1 mH)
set_param([mdl '/LineZ'], 'Resistance', '0.05', 'Inductance', '1e-4');
out0 = sim(mdl);
[thd0, r0] = calc_thd(out0.iin.time, out0.iin.signals.values, Ts);
vdc0 = mean(out0.s1.signals.values(out0.s1.time >= 1.75 & out0.s1.time < 1.95, 4));

% Run 2: After 5% AC line reactor (0.2 ohm, 5 mH)
set_param([mdl '/LineZ'], 'Resistance', '0.2', 'Inductance', '5e-3');
save_system(mdl);
out1 = sim(mdl);
[thd1, r1] = calc_thd(out1.iin.time, out1.iin.signals.values, Ts);
vdc1 = mean(out1.s1.signals.values(out1.s1.time >= 1.75 & out1.s1.time < 1.95, 4));
spd1 = out1.s1.signals.values(find(out1.s1.time >= 1.95, 1), 1);

fprintf('Before (0.1 mH): THD = %.1f%% | Ia RMS = %.2f A | Peak = %.1f A | H5 = %.1f%% | H7 = %.1f%% | Vdc = %.1f V\n', ...
    thd0, r0.rms, r0.pk, r0.h(5), r0.h(7), vdc0);
fprintf('After  (5.0 mH): THD = %.1f%% | Ia RMS = %.2f A | Peak = %.1f A | H5 = %.1f%% | H7 = %.1f%% | Vdc = %.1f V | Speed = %.1f rpm\n', ...
    thd1, r1.rms, r1.pk, r1.h(5), r1.h(7), vdc1, spd1);

% Comparison plots (2 cycles + harmonics 1..25)
t2 = out0.iin.time; w = t2 >= 1.85 & t2 <= 1.89;
figure('Name', 'Stage 5: Input Current THD');
subplot(2,2,1); plot(t2(w), out0.iin.signals.values(w)); grid on;
title(sprintf('Before (0.1 mH): THD = %.1f%%', thd0)); ylabel('i_{in,a} (A)');
subplot(2,2,2); plot(out1.iin.time(w), out1.iin.signals.values(w)); grid on;
title(sprintf('After (5.0 mH): THD = %.1f%%', thd1)); ylabel('i_{in,a} (A)');
subplot(2,2,3); bar(1:25, r0.h(1:25)); grid on; ylim([0 105]);
xlabel('Harmonic Order'); ylabel('% of I_1'); title('Spectrum Before');
subplot(2,2,4); bar(1:25, r1.h(1:25)); grid on; ylim([0 105]);
xlabel('Harmonic Order'); ylabel('% of I_1'); title('Spectrum After');

function [thd, r] = calc_thd(t, x, Ts)
    nCyc = 10; N = round(nCyc / 50 / Ts);
    iStart = find(t >= 1.75, 1);
    ia = x(iStart : iStart + N - 1);
    mag = abs(fft(ia)) * 2 / N;
    h = 1:50;
    r.h = 100 * mag(h * nCyc + 1) / mag(nCyc + 1);
    thd = sqrt(sum(r.h(2:end).^2));
    r.rms = rms(ia);
    r.pk = max(abs(ia));
end
