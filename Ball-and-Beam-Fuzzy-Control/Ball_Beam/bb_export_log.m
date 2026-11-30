function bb_export_log(path, samples, captureSource)
%BB_EXPORT_LOG Save the full decoded session as a CSV or an editable MATLAB FIG.
if nargin < 3, captureSource = 'serial'; end
if isempty(samples)
    error('BallBeam:EmptyLog', 'Chưa có mẫu để xuất.');
end
path = char(path);
[folder, ~, extension] = fileparts(path);
if isempty(folder)
    folder = pwd;
end
extension = lower(extension);
if ~ismember(extension, {'.csv', '.fig'})
    error('BallBeam:ExportFormat', 'Chọn đuôi .csv hoặc .fig.');
end

temporary = [tempname(folder) extension];
cleanupFile = onCleanup(@() remove_temporary(temporary)); %#ok<NASGU>
switch extension
    case '.csv'
        data = struct2table(samples, 'AsArray', true);
        data.capture_source = repmat(string(captureSource),height(data),1);
        for field = {'time_source', 'mode', 'sonar', 'stc', 'stl', 'reason'}
            key = field{1};
            data.(key) = string({samples.(key)}).';
        end
        writetable(data, temporary, 'Encoding', 'UTF-8');
    case '.fig'
        export_figure(temporary, samples, captureSource);
end
[saved, message] = movefile(temporary, path, 'f');
if ~saved
    error('BallBeam:ExportWrite', 'Không lưu được tệp. %s', message);
end
end

function export_figure(path, samples, captureSource)
teal = [0.00, 0.45, 0.42];
blue = [0.25, 0.37, 0.67];
orange = [0.77, 0.38, 0.10];

fig = figure('Visible', 'off', 'Color', 'white', 'Name', 'Car & Beam | Log', ...
    'NumberTitle', 'off', 'Position', [100 100 940 720]);
closeFigure = onCleanup(@() close(fig)); %#ok<NASGU>
fig.UserData = struct('samples', samples, 'capture_source', captureSource);
hasAngles = any(isfinite([samples.theta_req_mdeg])) || ...
    any(isfinite([samples.theta_cmd_mdeg]));
plots = tiledlayout(fig, 3 + hasAngles, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
if strcmp(captureSource,'demo')
    title(plots, 'Car & Beam — Dữ liệu mô phỏng');
else
    title(plots, 'Car & Beam — Dữ liệu đo');
end

segment = [samples.segment].';
breakBefore = [false; diff(segment) ~= 0];
pathIndex = (1:numel(samples)).' + cumsum(breakBefore);
times = insert_breaks([samples.time_s], pathIndex);

position = nexttile(plots);
draw_line(position, times, [samples.x_mm], pathIndex, teal, 'Vị trí đo');
hold(position, 'on');
draw_line(position, times, [samples.r_mm], pathIndex, orange, 'Điểm đặt', '--');
hold(position, 'off');
legend(position, 'show', 'Location', 'best');
ylabel(position, 'Vị trí (mm)');

velocity = nexttile(plots);
draw_line(velocity, times, [samples.v_mm_s], pathIndex, blue, 'Vận tốc');
ylabel(velocity, 'Vận tốc (mm/s)');

pwm = nexttile(plots);
draw_line(pwm, times, [samples.pwm_us], pathIndex, teal, 'Xung PWM');
ylabel(pwm, 'PWM (µs)');
axesList = [position, velocity, pwm];

if hasAngles
    angles = nexttile(plots);
    draw_line(angles, times, [samples.theta_req_mdeg]/1000, pathIndex, blue, 'Góc yêu cầu', '--');
    hold(angles, 'on');
    draw_line(angles, times, [samples.theta_cmd_mdeg]/1000, pathIndex, teal, 'Góc lệnh');
    hold(angles, 'off');
    ylabel(angles, 'Góc (°)');
    legend(angles, 'show', 'Location', 'best');
    axesList(end+1) = angles;
end

linkaxes(axesList, 'x');
sources = unique(string({samples.time_source}));
if strcmp(captureSource,'demo')
    clockCaption = 'đồng hồ mô phỏng';
elseif isequal(sources, "stm32") && numel(unique(segment)) == 1
    clockCaption = 'mốc mẫu STM32';
elseif isequal(sources, "host")
    clockCaption = 'thời điểm nhận trên máy tính';
else
    clockCaption = 'theo từng đoạn đồng hồ trong log';
end
xlabel(axesList(end), ['Thời gian (s) · ' clockCaption]);
% openfig respects the stored Visible property when the file is opened.
fig.Visible = 'on';
savefig(fig, path);
end

function draw_line(ax, times, values, pathIndex, color, name, style)
if nargin < 7
    style = '-';
end
plot(ax, times, insert_breaks(values, pathIndex), 'LineStyle', style, 'Marker', '.', ...
    'MarkerSize', 8, 'LineWidth', 1.45, 'Color', color, 'DisplayName', name);
grid(ax, 'on');
ax.Box = 'off';
end

function values = insert_breaks(input, pathIndex)
values = NaN(1, pathIndex(end));
values(pathIndex) = input;
end

function remove_temporary(path)
if isfile(path)
    delete(path);
end
end
