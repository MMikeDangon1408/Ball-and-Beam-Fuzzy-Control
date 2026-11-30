function [state, event] = bb_telemetry(state, line, hostSeconds)
%BB_TELEMETRY Decode one complete UART line and update the sample record.
% Call with no arguments to initialize, or use [] as the initial state.
% hostSeconds is elapsed time from one monotonic PC clock per connection.

if nargin == 0 || isempty(state)
    state = struct('samples', repmat(empty_sample(), 0, 1), ...
        'restart', false, 'canAttach', false);
end
event = struct('kind', 'text', 'sample', [], 'values', struct(), ...
    'mode', '', 'reason', '');
if nargin == 0
    return
end

line = strtrim(char(line));
values = read_fields(line);
event.values = values;
if startsWith(line, 'Ball and Beam.')
    state.restart = true;
    event.kind = 'status';
    event.mode = 'I';
end

if ~isempty(regexp(line, '^[FG]\s+[A-Za-z][A-Za-z_0-9]*=', 'once'))
    [state, event] = attach_detail(state, event, line(1));
    return
end
state.canAttach = false;

if startsWith(line, 'GUI v=') || startsWith(line, 'TUNE ')
    event.kind = 'status';
    event.mode = field_text(values, 'mode');
    return
end
if startsWith(line, {'GUI LOG ', 'GUI ERR ', 'SET '})
    event.kind = 'ack';
    return
end

switch line
    case {'STOP PWM OFF', 'AUTO OFF'}
        event.mode = 'I';
    case {'STOP LEVEL', 'MANUAL LEVEL'}
        event.mode = 'M';
    case 'RUN PD'
        event.mode = 'P';
    case 'RUN FUZZY'
        event.mode = 'F';
    case 'RUN G STALL RECOVERY'
        event.mode = 'G';
end
if ~isempty(event.mode)
    event.kind = 'status';
    return
end

isPrimary = (isfield(values, 'mode') || isfield(values, 't_ms')) && ...
    any(isfield(values, {'x_mm', 'raw_mm', 'echo_us'}));
if ~isPrimary
    return
end

sample = empty_sample();
sample.mode = field_text(values, 'mode');
if ~any(strcmp(sample.mode, {'I', 'M', 'P', 'F', 'G'}))
    event.kind = 'invalid';
    event.reason = 'mode';
    return
end
sample.host_time_s = hostSeconds;
sample.t_ms = field_number(values, 't_ms');
sample.seq = field_number(values, 'seq');
if isfield(values, 't_ms') && ~valid_uint32(sample.t_ms)
    event.kind = 'invalid';
    event.reason = 't_ms';
    return
end
if isfield(values, 'seq') && ~valid_uint32(sample.seq)
    event.kind = 'invalid';
    event.reason = 'seq';
    return
end
sample.time_source = 'stm32';
if ~isfield(values, 't_ms')
    sample.time_source = 'host';
end
sample.r_mm = field_number(values, 'r_mm');
sample.x_reported_mm = field_number(values, 'x_mm');
sample.v_reported_mm_s = field_number(values, 'v_mm_s');
sample.pwm_us = field_number(values, 'pwm_us');
sample.echo_us = field_number(values, 'echo_us');
sample.raw_mm = field_number(values, 'raw_mm');
sample.sonar = field_text(values, 'sonar');
if isempty(sample.sonar) && isfinite(sample.raw_mm)
    legacy = regexp(line, 'raw_mm=\S+\s+([A-Z][A-Z0-9_]*)\s+pwm_us=', ...
        'tokens', 'once');
    if ~isempty(legacy)
        sample.sonar = legacy{1};
    end
end
sample.ok = field_number(values, 'ok');
if ~isfinite(sample.x_reported_mm)
    % The raw echo branch omits position and ok when no position is available.
    sample.ok = 0;
elseif ~isfield(values, 'ok')
    % Earlier formats may only emit a position and mode.
    sample.ok = 1;
end
if sample.ok == 1
    sample.x_mm = sample.x_reported_mm;
    sample.v_mm_s = sample.v_reported_mm_s;
end
sample = read_detail(sample, values);

if isempty(state.samples)
    sample.time_s = 0;
    sample.segment = 1;
else
    previous = state.samples(end);
    [sample, issue] = sample_time(sample, previous, state.restart);
    if ~isempty(issue)
        event.kind = issue;
        event.reason = 'sample_clock';
        return
    end
end
state.samples(end+1, 1) = sample;
state.restart = false;
state.canAttach = true;
event.kind = 'sample';
event.mode = sample.mode;
event.sample = sample;
end

function [sample, issue] = sample_time(sample, previous, restart)
issue = '';
wrap = 2^32;
hostGap = sample.host_time_s - previous.host_time_s;
sample.segment = previous.segment;
if restart || ~strcmp(sample.time_source, previous.time_source)
    % The firmware epochs have no common zero. Preserve their separation on
    % the session plot with PC time across this gap, and mark a new segment.
    sample.time_s = previous.time_s + max(0, hostGap);
    sample.segment = previous.segment + 1;
    return
end
if strcmp(sample.time_source, 'host')
    sample.time_s = previous.time_s + max(0, hostGap);
    return
end

msGap = mod(sample.t_ms - previous.t_ms, wrap);
if msGap == 0
    issue = 'duplicate';
    return
elseif msGap >= wrap/2
    issue = 'invalid';
    return
end
if isfinite(sample.seq) && isfinite(previous.seq)
    pingGap = mod(sample.seq - previous.seq, wrap);
    if pingGap == 0
        issue = 'duplicate';
        return
    elseif pingGap >= wrap/2
        issue = 'invalid';
        return
    end
    sample.seq_gap = pingGap - 1;
end
sample.time_s = previous.time_s + msGap/1000;
end

function [state, event] = attach_detail(state, event, mode)
event.kind = 'detail';
if isempty(state.samples) || state.restart
    return
end
sample = state.samples(end);
if mode ~= sample.mode
    return
end
values = event.values;
if isfield(values, 't_ms')
    if field_number(values, 't_ms') ~= sample.t_ms
        return
    end
elseif ~state.canAttach
    % Untimestamped legacy G rows only belong to the immediately preceding frame.
    return
end
event.sample = read_detail(sample, values);
state.samples(end) = event.sample;
state.canAttach = false;
end

function sample = read_detail(sample, values)
numbers = {'E_milli', 'DE_milli', 'u_milli', 'theta_req_mdeg', ...
    'theta_cmd_mdeg', 'try', 'pulses', 'spot'};
for index = 1:numel(numbers)
    key = numbers{index};
    if isfield(values, key)
        sample.(key) = field_number(values, key);
    end
end
strings = {'stc', 'stl', 'reason'};
for index = 1:numel(strings)
    key = strings{index};
    if isfield(values, key)
        sample.(key) = field_text(values, key);
    end
end
end

function values = read_fields(line)
values = struct();
tokens = regexp(line, '(?:^|\s)([A-Za-z][A-Za-z_0-9]*)=(\S+)', 'tokens');
for index = 1:numel(tokens)
    key = tokens{index}{1};
    if strlength(key) <= namelengthmax
        values.(key) = tokens{index}{2};
    end
end
end

function out = field_number(values, key)
out = str2double(field_text(values, key));
if ~isreal(out) || ~isfinite(out)
    out = NaN;
end
end

function out = field_text(values, key)
out = '';
if isfield(values, key)
    out = values.(key);
end
end

function out = valid_uint32(value)
out = isfinite(value) && value >= 0 && value < 2^32 && value == floor(value);
end

function sample = empty_sample()
sample = struct('time_s', NaN, 'time_source', '', 'segment', NaN, ...
    'host_time_s', NaN, 't_ms', NaN, 'seq', NaN, 'seq_gap', NaN, ...
    'mode', '', 'r_mm', NaN, 'x_mm', NaN, 'x_reported_mm', NaN, ...
    'v_mm_s', NaN, 'v_reported_mm_s', NaN, 'ok', NaN, 'pwm_us', NaN, ...
    'echo_us', NaN, 'raw_mm', NaN, 'sonar', '', ...
    'E_milli', NaN, 'DE_milli', NaN, 'u_milli', NaN, ...
    'theta_req_mdeg', NaN, 'theta_cmd_mdeg', NaN, 'stc', '', 'try', NaN, ...
    'stl', '', 'reason', '', 'pulses', NaN, 'spot', NaN);
end
