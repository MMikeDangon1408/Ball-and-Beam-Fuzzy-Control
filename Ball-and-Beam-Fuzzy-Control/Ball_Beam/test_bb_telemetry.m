function test_bb_telemetry()
%TEST_BB_TELEMETRY Exercise sample timing and the exported files offline.
state = bb_telemetry();
[state, first] = bb_telemetry(state, ['t_ms=4294967276 mode=F r_mm=125 x_mm=110 ' ...
    'v_mm_s=-6 ok=1 pwm_us=1470 echo_us=870 sonar=OK seq=4294967294'], 0.6);
assert(strcmp(first.kind, 'sample') && first.sample.time_s == 0);
assert(first.sample.x_mm == 110 && strcmp(first.sample.time_source, 'stm32'));
[state, detail] = bb_telemetry(state, ['F t_ms=4294967276 E_milli=187 DE_milli=60 ' ...
    'u_milli=124 theta_req_mdeg=2480 theta_cmd_mdeg=1280 stc=N try=1'], 0.7);
assert(strcmp(detail.kind, 'detail') && state.samples(1).theta_req_mdeg == 2480);

[state, second] = bb_telemetry(state, ['t_ms=50 mode=G r_mm=125 x_mm=127 ' ...
    'v_mm_s=17 ok=0 pwm_us=1467 echo_us=331 sonar=SPIKE seq=0'], 1.5);
assert(abs(second.sample.time_s - 0.070) < 1e-12 && second.sample.seq_gap == 1);
assert(isnan(second.sample.x_mm) && second.sample.x_reported_mm == 127);
[state, duplicate] = bb_telemetry(state, 't_ms=50 mode=G echo_us=0 raw_mm=-1 LOST pwm_us=0 seq=0', 2);
assert(strcmp(duplicate.kind, 'duplicate') && numel(state.samples) == 2);
[state, stale] = bb_telemetry(state, 't_ms=49 mode=G echo_us=0 raw_mm=-1 LOST pwm_us=0 seq=0', 2.5);
assert(strcmp(stale.kind, 'invalid') && numel(state.samples) == 2);
[state, third] = bb_telemetry(state, ...
    't_ms=120 mode=G echo_us=0 raw_mm=-1 NO_VALID_ECHO pwm_us=0 r_mm=125 ok=0 seq=1', 3);
assert(third.sample.ok == 0 && strcmp(third.sample.sonar, 'NO_VALID_ECHO'));
[state, orphan] = bb_telemetry(state, 'G t_ms=50 stl=H reason=N pulses=1 spot=2', 3.1);
assert(isempty(orphan.sample));
[state, current] = bb_telemetry(state, ['t_ms=190 mode=G r_mm=125 x_mm=116 ' ...
    'v_mm_s=10 ok=1 pwm_us=1470 echo_us=880 sonar=OK seq=2'], 3.2);
assert(current.sample.segment == 1);
[state, detail] = bb_telemetry(state, 'G stl=H reason=N pulses=1 spot=2', 3.3);
assert(strcmp(detail.sample.stl, 'H') && detail.sample.pulses == 1);

[state, boot] = bb_telemetry(state, 'Ball and Beam. I=PWM off. Send ? for commands.', 3.4);
assert(strcmp(boot.mode, 'I'));
[state, afterBoot] = bb_telemetry(state, 't_ms=70 mode=I echo_us=0 raw_mm=-1 NO_ECHO pwm_us=0 seq=1', 3.5);
assert(afterBoot.sample.segment == 2 && afterBoot.sample.time_s >= current.sample.time_s);
[state, host] = bb_telemetry(state, 'mode=P r_mm=125 x_mm=112 ok=1', 4);
assert(strcmp(host.sample.time_source, 'host') && host.sample.segment == 3);
[state, status] = bb_telemetry(state, 'GUI v=1 mode=P span_mm=250 ping_ms=70 log=1 fis=1', 4.1);
assert(strcmp(status.kind, 'status') && strcmp(status.mode, 'P'));
[state, response] = bb_telemetry(state, 'GUI LOG 1', 4.2);
assert(strcmp(response.kind, 'ack') && numel(state.samples) == 6);

folder = tempname;
mkdir(folder);
cleanupFolder = onCleanup(@() rmdir(folder, 's')); %#ok<NASGU>
csvPath = fullfile(folder, 'telemetry.csv');
figPath = fullfile(folder, 'telemetry.fig');
bb_export_log(csvPath, state.samples);
data = readtable(csvPath, 'TextType', 'string', 'VariableNamingRule', 'preserve');
assert(height(data) == 6 && isnan(data.x_mm(2)) && data.x_reported_mm(2) == 127);
assert(data.t_ms(2) == 50 && strcmp(data.time_source(end), 'host'));
bb_export_log(figPath, state.samples);
fig = openfig(figPath);
cleanupFig = onCleanup(@() close(fig)); %#ok<NASGU>
assert(strcmp(fig.Visible, 'on') && numel(fig.UserData.samples) == 6);
assert(numel(findobj(fig, 'Type', 'axes')) == 4);
measured = findobj(fig, 'Type', 'line', 'DisplayName', 'Vị trí đo');
assert(~isempty(measured) && nnz(isfinite(measured.YData)) == 3);
disp('Telemetry, clock, CSV and MATLAB FIG tests passed.');
end
