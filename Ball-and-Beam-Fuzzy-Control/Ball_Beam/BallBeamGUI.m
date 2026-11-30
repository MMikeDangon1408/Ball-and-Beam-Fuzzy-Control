function fig = BallBeamGUI(keilRoot)
%BALLBEAMGUI Serial console, live acquisition and FIS editor for Ball & Beam.
%   BallBeamGUI() opens the app. BallBeamGUI(keilRoot) starts the FIS editor
%   at an existing Keil source root containing Core/Inc/beam_fis_table.h.

appDir = fileparts(mfilename('fullpath'));
if nargin == 0
    keilRoot = fullfile(appDir, 'firmware');
end

c.bg = [242 246 249]/255;
c.paper = [1 1 1];
c.ink = [24 42 61]/255;
c.muted = [83 104 123]/255;
c.navy = [17 34 51]/255;
c.soft = [232 241 246]/255;
c.teal = [0 112 106]/255;
c.tealLight = [222 244 237]/255;
c.orange = [165 76 21]/255;
c.red = [166 50 59]/255;

link = [];
isDemo = false;
demo = struct();
clock = tic;
rxTail = uint8([]);
session = bb_telemetry();
history = struct('stamp', {}, 'direction', {}, 'bytes', {});
mode = '';
span = Inf;
capable = false;
haveTuning = false;
irqEnabled = false;
allSamples = false;
captureSource = 'serial';
pending = '';
sentAt = 0;
plotDirty = true;
logDirty = true;
logPaused = false;
lastPaint = -Inf;
deviceActions = gobjects(0);
gainFields = gobjects(7,1);
setFirmwareFisId = [];

screen = get(groot, 'ScreenSize');
w = min(1330, screen(3)-60);
h = min(840, screen(4)-115);
fig = uifigure('Name', 'Ball & Beam | Bàn điều khiển', 'Color', c.bg, ...
    'Position', [max(20,(screen(3)-w)/2) max(45,(screen(4)-h)/2) w h], ...
    'Visible', 'off', 'CloseRequestFcn', @closeApp);
root = layout(fig, {64,52,'1x',24}, {'1x'}, c.bg, [14 12 14 8], 8);

header = uipanel(root, 'BorderType', 'none', 'BackgroundColor', c.navy);
head = layout(header, {'1x'}, {'1x',280}, c.navy, [18 0 16 0], 10);
txt(head, 'Ball & Beam', 1, 1, 'FontSize', 25, 'FontWeight', 'bold', 'FontColor', c.paper);
badge = txt(head, 'CHẾ ĐỘ  ·  CHƯA XÁC ĐỊNH', 1, 2, 'Tag', 'Mode', ...
    'FontSize', 14, 'FontWeight', 'bold', 'FontColor', c.paper, ...
    'HorizontalAlignment', 'center', 'BackgroundColor', [30 55 73]/255);

bar = layout(root, {'1x'}, {40,102,84,40,96,100,106,'1x'}, c.paper, [12 8 12 8], 8);
txt(bar, 'Cổng', 1, 1, 'FontWeight', 'bold');
portList = place(uidropdown(bar, 'Items', {'Chọn COM'}, 'Editable', 'on', 'Tag', 'Port'),1,2);
button(bar, 'Quét cổng', @refreshPorts, 1, 3);
txt(bar, 'Baud', 1, 4, 'FontWeight', 'bold');
baud = place(uieditfield(bar, 'numeric', 'Limits', [1 4000000], 'RoundFractionalValues', 'on', ...
    'Value', 115200, 'ValueDisplayFormat', '%.0f', 'Tag', 'Baud', ...
    'Tooltip', 'Kết nối 8N1, không điều khiển luồng.'),1,5);
connectButton = button(bar, 'Kết nối', @toggleLink, 1, 6, c.teal, 'Connect');
demoButton = button(bar, 'Chạy thử', @toggleDemo, 1, 7, c.soft, 'Demo');
linkLabel = txt(bar, '●  Chưa kết nối', 1, 8, 'FontColor', c.muted, ...
    'FontWeight', 'bold', 'HorizontalAlignment', 'right', 'Tag', 'LinkState');

tabs = uitabgroup(root);
controlTab = uitab(tabs, 'Title', 'Control');
fisTab = uitab(tabs, 'Title', 'FIS');
footer = txt(root, 'Chọn cổng COM của STM32 hoặc bấm Chạy thử.', 4, 1, ...
    'FontColor', c.muted, 'Tag', 'Notice');

control = layout(controlTab, {'1x'}, {342,'1x'}, c.bg, [8 8 8 8], 10);
sidebar = uipanel(control, 'BorderType', 'none', 'BackgroundColor', c.paper);
left = layout(sidebar, {23,34,32,28,30,26,32,24,108,95,33,34}, {'1x'}, c.paper, [12 9 12 10], 5);
left.Scrollable = 'on';
txt(left, 'Điều khiển', 1, 1, 'FontSize', 16, 'FontWeight', 'bold');
startGrid = layout(left, {'1x'}, {'1x','1x','1x'}, c.paper, [0 0 0 0], 5);
deviceActions(end+1) = button(startGrid, 'Chạy PD', @(~,~)sendCommand('P'), 1, 1, c.teal, 'RunPD');
deviceActions(end+1) = button(startGrid, 'Fuzzy', @(~,~)sendCommand('F'), 1, 2, c.teal, 'RunF');
runG = button(startGrid, 'Fuzzy G', @(~,~)sendCommand('G'), 1, 3, c.teal, 'RunG');
runG.Tooltip = 'Fuzzy có phát hiện kẹt, nếu firmware hỗ trợ.';
deviceActions(end+1) = runG;
stopGrid = layout(left, {'1x'}, {'1x','1x'}, c.paper, [0 0 0 0], 5);
deviceActions(end+1) = button(stopGrid, 'Về ngang · S', @(~,~)sendCommand('S'), 1, 1, c.soft, 'Level');
deviceActions(end+1) = button(stopGrid, 'Tắt PWM · X', @(~,~)sendCommand('X'), 1, 2, c.red, 'PwmOff');
refGrid = layout(left, {'1x'}, {116,'1x',59}, c.paper, [0 0 0 0], 5);
txt(refGrid, 'Điểm đặt (mm)', 1, 1);
reference = place(uieditfield(refGrid,'numeric','Limits',[0 99999], ...
    'Value',125,'RoundFractionalValues','on','Tag','Reference'),1,2);
deviceActions(end+1) = button(refGrid, 'Gửi', @sendReference, 1, 3, c.soft, 'SendReference');
quickGrid = layout(left, {'1x'}, {97,'1x',51}, c.paper, [0 0 0 0], 5);
txt(quickGrid, 'Lệnh nhanh', 1, 1);
quick = place(uidropdown(quickGrid, 'Items', {'2 · Mốc số 2','1 · Mốc số 1', ...
    '3 · Mốc số 3','N · Chỉnh tay','+ · Tăng PWM','- · Giảm PWM', ...
    'A · Đo mốc gần','B · Đo mốc xa','V · Đo kiểm tra','? · Trợ giúp'}, ...
    'ItemsData', {'2','1','3','N','+','-','A','B','V','?'}, 'Value', '2'),1,2);
deviceActions(end+1) = button(quickGrid, 'Gửi', @(~,~)sendCommand(quick.Value), 1, 3);

txt(left, 'Thông số đang chạy', 6, 1, 'FontSize', 16, 'FontWeight', 'bold');
tuneBar = layout(left, {'1x'}, {'1x','1x'}, c.paper, [0 0 0 0], 5);
queryButton = button(tuneBar, 'Đọc STM32', @readDevice, 1, 1, c.soft, 'ReadDevice');
tuneButton = button(tuneBar, 'Gửi thông số', @sendTune, 1, 2, c.teal, 'SendTune');
tuneText = txt(left, 'Đọc STM32 để tải các hệ số hiện tại.', 8, 1, ...
    'FontColor', c.muted, 'FontSize', 11, 'Tag', 'TuneState');
pd = layout(left, {24,24,24,20}, {194,'1x'}, c.soft, [8 4 8 4], 2);
place(txt(pd,'PD  ·  PID với Ki = 0',1,1,'FontWeight','bold'),1,[1 2]);
txt(pd, 'Kp  ·  rad/m', 2, 1);
txt(pd, 'Kd  ·  rad/(m/s)', 3, 1);
txt(pd, 'τ lọc vận tốc  ·  s', 4, 1);
gainFields(1) = gain(pd,2,'kp');
gainFields(2) = gain(pd,3,'kd');
gainFields(7) = gain(pd,4,'tau');
fuzzyGrid = layout(left, {19,17,17,17,17}, {194,'1x'}, c.soft, [8 0 8 0], 2);
place(txt(fuzzyGrid,'Fuzzy  ·  F và G',1,1,'FontWeight','bold'),1,[1 2]);
txt(fuzzyGrid, 'KE  ·  chuẩn hóa e (1/m)', 2, 1, 'FontSize', 11);
txt(fuzzyGrid, 'KDE  ·  chuẩn hóa de (s/m)', 3, 1, 'FontSize', 11);
txt(fuzzyGrid, 'Kθ  ·  rad / đơn vị u', 4, 1, 'FontSize', 11);
txt(fuzzyGrid, 'Slew  ·  rad/s', 5, 1, 'FontSize', 11);
for k = 3:6
    names = {'ke','kde','ku','slew'};
    gainFields(k) = gain(fuzzyGrid,k-1,names{k-2});
end
stream = place(uicheckbox(left, 'Text', 'Log mỗi lần đọc cảm biến', 'Enable', 'off', ...
    'Tag', 'EverySample', 'ValueChangedFcn', @setStreaming),11,1);
txt(left, 'Chỉnh gain khi đang dừng. Board khôi phục mặc định khi reset.', 12, 1, ...
    'WordWrap', 'on', 'FontSize', 11, 'FontColor', c.muted);

right = layout(control, {'1x',225}, {'1x'}, c.bg, [0 0 0 0], 10);
chart = layout(right, {50,28,'1x'}, {'1x'}, c.paper, [10 8 10 5], 6);
metricRow = place(layout(chart, {'1x'}, {'1x','1x','1x'}, c.paper, [0 0 0 0], 7),1,1);
positionValue = metric(metricRow, 1, 'VỊ TRÍ ĐO', '— mm', 'Position');
referenceValue = metric(metricRow, 2, 'ĐIỂM ĐẶT', '— mm', 'Setpoint');
sensorValue = metric(metricRow, 3, 'CẢM BIẾN', 'Chưa có mẫu', 'Sensor');
plotBar = place(layout(chart, {'1x'}, {'1x',110,72}, c.paper, [4 0 0 0], 6),2,1);
clockLabel = txt(plotBar, 'Thời gian mẫu  ·  Chờ dữ liệu', 1, 1, ...
    'FontColor', c.muted, 'FontSize', 11, 'Tag', 'ClockSource');
plotWindow = place(uidropdown(plotBar, 'Items', {'15 s','30 s','60 s','Toàn bộ'}, ...
    'ItemsData', [15 30 60 Inf], 'Value', 30, 'ValueChangedFcn', @redraw, ...
    'Tag', 'PlotWindow'),1,2);
holdPlot = button(plotBar, 'Giữ đồ thị', @togglePlot, 1, 3, c.soft, 'HoldPlot');
plotPaused = false;
% Keep the axes and the legend in the plot row when the window is resized.
plotPanel = place(uipanel(chart, 'BorderType', 'none', 'BackgroundColor', c.paper),3,1);
plotLayout = tiledlayout(plotPanel, 1, 1, 'Padding', 'compact', 'TileSpacing', 'compact');
ax = nexttile(plotLayout);
set(ax, 'FontName', 'Segoe UI', 'FontSize', 11, 'Box', 'on', ...
    'Tag', 'PositionAxes', 'Color', c.paper, 'XColor', c.muted, 'YColor', c.muted);
grid(ax, 'on');
xlabel(ax,'Thời gian từ mẫu đầu (s)');
ylabel(ax,'Vị trí (mm)');
xlim(ax,[0 30]);
hold(ax,'on');
xLine = plot(ax,NaN,NaN,'Color',c.teal,'LineWidth',1.8,'Marker','.', ...
    'MarkerSize',8,'DisplayName','Vị trí đo');
rLine = plot(ax,NaN,NaN,'--','Color',c.orange,'LineWidth',1.4,'DisplayName','Điểm đặt');
plotLegend = legend(ax,[xLine rLine],'Box','off','AutoUpdate','off');
plotLegend.Layout.Tile = 'east';

terminal = layout(right, {29,'1x',32}, {'1x'}, c.paper, [10 7 10 8], 5);
logBar = layout(terminal, {'1x'}, {'1x',74,70,49,49,49,48}, c.paper, [0 0 0 0], 5);
txt(logBar, 'Nhật ký UART', 1, 1, 'FontWeight', 'bold', 'FontSize', 15);
rxFormat = place(uidropdown(logBar, 'Items', {'Text','Hex'}, 'ValueChangedFcn', @showNewLogMode, ...
    'Tag', 'RxFormat'),1,2);
holdLog = button(logBar, 'Giữ log', @toggleLog, 1, 3, c.soft, 'HoldLog');
exportTxt = button(logBar, 'TXT', @(~,~)saveLog('txt'), 1, 4, c.soft, 'ExportTXT');
exportTxt.Tooltip = 'Lưu toàn bộ RX/TX theo chế độ Text hoặc Hex đang chọn.';
button(logBar, 'CSV', @(~,~)saveLog('csv'), 1, 5, c.soft, 'ExportCSV');
button(logBar, 'FIG', @(~,~)saveLog('fig'), 1, 6, c.soft, 'ExportFIG');
button(logBar, 'Xóa', @clearLog, 1, 7, c.soft, 'Clear');
console = place(uilistbox(terminal, 'Items', {}, 'Multiselect', 'on', ...
    'FontName', 'Consolas', 'FontSize', 12, 'BackgroundColor', c.soft, ...
    'FontColor', c.ink, 'Tag', 'Console', ...
    'Tooltip', 'Bấm đúp để sao chép dòng. Bấm Giữ log để xem các dòng trước.'),2,1);
console.DoubleClickedFcn = @copyLogSelection;
logMenu = uicontextmenu(fig);
uimenu(logMenu,'Text','Sao chép các dòng đã chọn','MenuSelectedFcn',@copyLogSelection);
console.ContextMenu = logMenu;
txBar = layout(terminal, {'1x'}, {'1x',78,106,61}, c.paper, [0 0 0 0], 5);
tx = place(uieditfield(txBar, 'text', 'Placeholder', 'Ví dụ R125; hoặc 52 31 32 35 3B', ...
    'Tag', 'TxData'),1,1);
txFormat = place(uidropdown(txBar, 'Items', {'ASCII','Hex'}, 'Tag', 'TxFormat'),1,2);
txEnd = place(uidropdown(txBar, 'Items', {'Không đuôi','CR','LF','CR+LF'}, ...
    'Tooltip', 'Byte kết thúc thêm sau dữ liệu.'),1,3);
deviceActions(end+1) = button(txBar, 'Gửi TX', @sendRaw, 1, 4, c.teal, 'SendRaw');

setFirmwareFisId = bb_fis_editor(fisTab, keilRoot);
poller = timer('Name','BallBeamUART','ExecutionMode','fixedSpacing', 'Period',0.05, ...
    'TimerFcn',@poll);
refreshPorts();
syncControls();
fig.Visible = 'on';

    function g = layout(parent, rows, cols, bg, pad, gap)
        g = uigridlayout(parent, [numel(rows) numel(cols)]);
        g.RowHeight = rows;
        g.ColumnWidth = cols;
        g.BackgroundColor = bg;
        g.Padding = pad;
        g.RowSpacing = gap;
        g.ColumnSpacing = gap;
    end

    function item = place(item, row, col)
        item.Layout.Row = row;
        item.Layout.Column = col;
    end

    function item = txt(parent, value, row, col, varargin)
        item = place(uilabel(parent, 'Text', value, 'FontName', 'Segoe UI', ...
            'FontSize', 12, 'FontColor', c.ink), row, col);
        if ~isempty(varargin), set(item, varargin{:}); end
    end

    function item = button(parent, value, callback, row, col, bg, tag)
        if nargin < 6, bg = c.soft; end
        if nargin < 7, tag = ''; end
        fg = c.ink;
        if isequal(bg,c.teal) || isequal(bg,c.red), fg = c.paper; end
        item = place(uibutton(parent, 'Text', value, 'ButtonPushedFcn', callback, ...
            'BackgroundColor', bg, 'FontColor', fg, 'FontName', 'Segoe UI', ...
            'FontWeight', 'bold', 'Tag', tag), row, col);
    end

    function item = gain(parent,row,tag)
        item = place(uieditfield(parent,'text','Value','', 'HorizontalAlignment','right', ...
            'Placeholder','—','Tag',tag,'ValueChangedFcn',@gainEdited),row,2);
    end

    function gainEdited(varargin)
        if haveTuning, tuneText.Text = 'Có thay đổi đang chờ gửi.'; end
    end

    function item = metric(parent,col,title,value,tag)
        card = place(layout(parent, {15,24}, {'1x'}, c.soft, [10 4 10 4], 0),1,col);
        txt(card,title,1,1,'FontSize',10,'FontWeight','bold','FontColor',c.muted);
        item = txt(card,value,2,1,'FontSize',17,'FontWeight','bold','Tag',tag);
    end

    function notice(message, isError)
        footer.Text = message;
        footer.FontColor = c.muted;
        if nargin > 1 && isError, footer.FontColor = c.red; end
    end

    function refreshPorts(varargin)
        current = portList.Value;
        try
            items = [{'Chọn COM'}; cellstr(reshape(serialportlist('all'),[],1))];
            portList.Items = items;
            if any(strcmp(current, items)) || startsWith(upper(current),'COM')
                portList.Value = current;
            end
        catch ex
            notice(['Quét COM: ' ex.message], true);
        end
    end

    function toggleLink(varargin)
        if ~isempty(link)
            disconnect();
            notice('Đã ngắt cổng COM. Có thể xuất phiên log hiện tại.');
            return
        end
        port = strtrim(portList.Value);
        if isempty(regexp(port,'^COM[1-9]\d*$','once','ignorecase'))
            notice('Chọn cổng COM của USB–UART.',true);
            return
        end
        if ~confirmNewSession(), return; end
        try
            link = serialport(port,baud.Value,'DataBits',8,'Parity','none', ...
                'StopBits',1,'FlowControl','none','Timeout',0.35);
        catch ex
            notice(['Kết nối COM: ' ex.message], true);
            return
        end
        resetCapture();
        captureSource = 'serial';
        resetDevice();
        start(poller);
        notice('Đã mở cổng. Bấm Đọc STM32 để tải thông số.');
    end

    function toggleDemo(varargin)
        if isDemo
            disconnect();
            notice('Đã dừng mô phỏng. Có thể xuất phiên log hiện tại.');
            return
        end
        if ~confirmNewSession(), return; end
        resetCapture();
        captureSource = 'demo';
        resetDevice();
        isDemo = true;
        demo = bb_demo();
        syncControls();
        txBytes(uint8('@Q;'));
        start(poller);
        notice('Mô phỏng đang chạy. Lệnh và dữ liệu trong phiên này dùng bộ giả lập.');
    end

    function yes = confirmNewSession()
        yes = isempty(history) && isempty(rxTail);
        if yes, return; end
        answer = uiconfirm(fig, 'Phiên mới sẽ xóa log đang mở. Bạn có thể xuất log trước.', ...
            'Bắt đầu phiên mới', 'Options',{'Bắt đầu','Quay lại'}, ...
            'DefaultOption',2,'CancelOption',2);
        yes = strcmp(answer,'Bắt đầu');
    end

    function resetDevice()
        mode = '';
        span = Inf;
        capable = false;
        haveTuning = false;
        irqEnabled = false;
        pending = '';
        allSamples = false;
        for j = 1:numel(gainFields), gainFields(j).Value = ''; end
        tuneText.Text = 'Đọc STM32 để tải các hệ số hiện tại.';
        setFirmwareFisId('');
        syncControls();
    end

    function disconnect()
        stop(poller);
        if ~isempty(rxTail)
            addHistory('RX',rxTail);
            rxTail = uint8([]);
        end
        link = [];
        isDemo = false;
        resetDevice();
        paintConsole();
    end

    function syncControls()
        live = ~isempty(link) || isDemo;
        enable = matlab.lang.OnOffSwitchState(live);
        set(deviceActions,'Enable',enable);
        connectButton.Enable = matlab.lang.OnOffSwitchState(~isDemo);
        demoButton.Enable = matlab.lang.OnOffSwitchState(isempty(link));
        portList.Enable = matlab.lang.OnOffSwitchState(~live);
        baud.Enable = portList.Enable;
        connectButton.Text = 'Kết nối';
        demoButton.Text = 'Chạy thử';
        linkLabel.Text = '●  Chưa kết nối';
        linkLabel.FontColor = c.muted;
        if isDemo
            demoButton.Text = 'Dừng thử';
            linkLabel.Text = '●  Mô phỏng';
            linkLabel.FontColor = c.orange;
        elseif live
            connectButton.Text = 'Ngắt COM';
            linkLabel.Text = sprintf('●  %s · %d baud',link.Port,link.BaudRate);
            linkLabel.FontColor = c.teal;
        end
        queryButton.Enable = matlab.lang.OnOffSwitchState(live && isempty(pending));
        stream.Enable = matlab.lang.OnOffSwitchState(live && capable && irqEnabled && isempty(pending));
        stream.Value = allSamples;
        gainsReady = capable && haveTuning && irqEnabled;
        set(gainFields,'Editable',matlab.lang.OnOffSwitchState(gainsReady));
        stopped = any(strcmp(mode,{'I','M'}));
        tuneButton.Enable = matlab.lang.OnOffSwitchState(live && gainsReady && stopped && isempty(pending));
        switch mode
            case 'I', label = 'DỪNG · PWM TẮT';
            case 'M', label = 'CHỈNH TAY / VỀ NGANG';
            case 'P', label = 'PD · PID VỚI Ki = 0';
            case 'F', label = 'FUZZY';
            case 'G', label = 'FUZZY G · CHỐNG KẸT';
            otherwise, label = 'CHẾ ĐỘ  ·  CHƯA XÁC ĐỊNH';
        end
        badge.Text = label;
        badge.BackgroundColor = [30 55 73]/255;
        if any(strcmp(mode,{'P','F','G'})), badge.BackgroundColor = c.teal; end
    end

    function updateMode(next)
        if ischar(next) && isscalar(next) && contains('IMPFG',next) && ~strcmp(mode,next)
            mode = next;
            syncControls();
        end
    end

    function readDevice(varargin)
        beginRequest('read','@Q;','Đang đọc phiên bản, chế độ và hệ số từ STM32…');
    end

    function setStreaming(varargin)
        request = stream.Value;
        beginRequest('log',sprintf('@L,%d;',request),'Đang đổi nhịp log…');
    end

    function sendTune(varargin)
        vals = arrayfun(@(item)str2double(strrep(strtrim(item.Value),',','.')),gainFields);
        if any(~isfinite(vals))
            notice('Nhập số hữu hạn cho cả bảy hệ số.',true);
            return
        end
        if any(vals([1 2 6 7]) < 0)
            notice('Kp, Kd, slew và τ lọc vận tốc phải không âm.',true);
            return
        end
        if any(abs(vals) > 10000)
            notice('Độ lớn mỗi hệ số phải nằm trong 0…10000.',true);
            return
        end
        msg = sprintf('@T,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g;',vals);
        beginRequest('tune',msg,'Đang ghi hệ số vào RAM của STM32…');
    end

    function beginRequest(kind,msg,label)
        if ~isempty(pending), return; end
        pending = kind;
        sentAt = toc(clock);
        syncControls();
        notice(label);
        txBytes(uint8(msg));
    end

    function sendReference(varargin)
        if reference.Value > span || reference.Value < 0 || ~isfinite(reference.Value)
            notice(sprintf('Điểm đặt phải nằm trong 0…%g mm.',span),true);
            return
        end
        sendCommand(sprintf('R%d;',reference.Value));
    end

    function sendCommand(command)
        notice(['Đã yêu cầu ' command '. Xem phản hồi UART và ô chế độ.']);
        txBytes(uint8(command));
    end

    function sendRaw(varargin)
        input = char(tx.Value);
        if strcmp(txFormat.Value,'Hex')
            input = regexprep(input,'[\s,]','');
            if isempty(input) || isempty(regexp(input,'^(?:[0-9A-Fa-f]{2})+$','once'))
                notice('Nhập từng cặp hex, ví dụ 52 31 32 35 3B.',true);
                return
            end
            bytes = uint8(sscanf(input,'%2x').');
        else
            if any(input > 127)
                notice('ASCII dùng ký tự 7 bit. Chọn Hex để gửi byte tùy ý.',true);
                return
            end
            bytes = uint8(input);
        end
        endings = {uint8([]),uint8(13),uint8(10),uint8([13 10])};
        opts = txEnd.Items;
        payload = [bytes endings{strcmp(opts,txEnd.Value)}];
        if isempty(payload), return; end
        notice(sprintf('Gửi %d byte. Xem phản hồi trong nhật ký.',numel(payload)));
        txBytes(payload);
    end

    function txBytes(bytes)
        if ~isDemo && isempty(link), return; end
        try
            if isDemo
                addHistory('TX',bytes);
                [demo, reply] = bb_demo(demo,bytes);
                receiveBytes(reply);
            else
                write(link,bytes,'uint8');
                addHistory('TX',bytes);
            end
            paintConsole();
        catch ex
            pending = '';
            syncControls();
            notice(['Gửi UART: ' ex.message],true);
        end
    end

    function poll(varargin)
        try
            if isDemo
                [demo, reply] = bb_demo(demo,toc(clock));
                receiveBytes(reply);
            elseif ~isempty(link) && link.NumBytesAvailable > 0
                n = min(link.NumBytesAvailable,16384);
                receiveBytes(uint8(read(link,n,'uint8')));
            end
        catch ex
            disconnect();
            notice(['Đọc UART: ' ex.message],true);
            return
        end
        if ~isempty(pending) && toc(clock)-sentAt > 3
            expired = pending;
            pending = '';
            syncControls();
            if strcmp(expired,'read') && ~capable
                notice('Chưa nhận giao thức GUI. Các lệnh Hercules vẫn dùng được.',true);
            else
                notice('Hết thời gian chờ phản hồi. Đọc STM32 để kiểm tra giá trị.',true);
            end
        end
        now = toc(clock);
        if now-lastPaint >= 0.20
            paintConsole();
            if plotDirty && ~plotPaused, paintPlot(); end
            lastPaint = now;
        end
    end

    function receiveBytes(bytes)
        if isempty(bytes), return; end
        data = [rxTail reshape(bytes,1,[])];
        startAt = 1;
        ends = find(data == 10 | data == 13);
        for last = ends
            if last < startAt, continue; end
            if data(last) == 13
                if last == numel(data), break; end
                eol = 1 + double(data(last+1) == 10);
            else
                eol = 1;
            end
            addHistory('RX',data(startAt:last+eol-1));
            rawLine = data(startAt:last-1);
            if ~isempty(rawLine) && all(rawLine >= 32 & rawLine <= 126 | rawLine == 9)
                consumeLine(char(rawLine));
            end
            startAt = last+eol;
        end
        rxTail = data(startAt:end);
        if numel(rxTail) >= 2048
            addHistory('RX',rxTail);
            rxTail = uint8([]);
        end
        logDirty = true;
    end

    function consumeLine(line)
        [session,event] = bb_telemetry(session,line,toc(clock));
        if strcmp(event.kind,'sample')
            sample = event.sample;
            updateMode(sample.mode);
            plotDirty = true;
            showMetrics(sample);
        end
        if startsWith(line,'Ball and Beam.')
            resetDevice();
        elseif startsWith(line,'GUI v=1 ')
            capable = true;
            values = event.values;
            if isfield(values,'span_mm')
                n = str2double(values.span_mm);
                if isfinite(n) && n > 0, span = n; end
            end
            if isfield(values,'mode'), updateMode(values.mode); end
            if isfield(values,'log'), allSamples = strcmp(values.log,'1'); end
            irqEnabled = ~isfield(values,'irq') || strcmp(values.irq,'1');
            if isfield(values,'fis_id'), setFirmwareFisId(values.fis_id); end
            syncControls();
        elseif startsWith(line,'TUNE ') && capable
            values = event.values;
            keys = {'kp','kd','ke','kde','ku','slew','tau'};
            if ~all(isfield(values,keys)), return; end
            for j = 1:numel(keys), gainFields(j).Value = values.(keys{j}); end
            haveTuning = true;
            tuneText.Text = 'Giá trị đã được STM32 xác nhận.';
            if strcmp(pending,'tune')
                notice('STM32 đã cập nhật hệ số trong RAM.');
            elseif strcmp(pending,'read')
                if irqEnabled
                    notice(sprintf('Đã đọc STM32. Hành trình cấu hình %.0f mm.',span));
                else
                    notice('Bật ngắt USART2 trong CubeMX để dùng gửi thông số và log từng mẫu.',true);
                end
            end
            pending = '';
            syncControls();
        elseif startsWith(line,'GUI LOG ')
            allSamples = strcmp(strtrim(line(9:end)),'1');
            pending = '';
            syncControls();
            if allSamples
                notice('STM32 đang gửi log mỗi lần đọc cảm biến.');
            else
                notice('STM32 đã về nhịp log mặc định.');
            end
        elseif startsWith(line,'GUI ERR ')
            pending = '';
            syncControls();
            switch strtrim(line(9:end))
                case 'STOP_FIRST', message = 'Dừng điều khiển và chờ đo A/B/V xong trước khi gửi gain.';
                case 'TUNE_RANGE', message = 'STM32 từ chối hệ số ngoài miền cho phép.';
                case 'UART_LOST', message = 'STM32 báo mất byte. Bấm Đọc STM32 để kiểm tra lại.';
                otherwise, message = ['STM32: ' strtrim(line(9:end))];
            end
            notice(message,true);
        elseif startsWith(line,'RUN PD')
            updateMode('P');
        elseif startsWith(line,'RUN G STALL')
            updateMode('G');
        elseif strcmp(line,'STOP PWM OFF')
            updateMode('I');
        elseif any(strcmp(line,{'STOP LEVEL','MANUAL LEVEL'}))
            updateMode('M');
        elseif strcmp(line,'AUTO OFF')
            updateMode('I');
        elseif startsWith(line,'Need ') || startsWith(line,'Check ') || startsWith(line,'Enter ')
            notice(['STM32: ' line], true);
        end
    end

    function showMetrics(sample)
        positionValue.Text = displayNumber(sample.x_mm,' mm');
        if isfinite(sample.r_mm), referenceValue.Text = displayNumber(sample.r_mm,' mm'); end
        if sample.ok == 1
            sensorValue.Text = 'Hợp lệ';
            sensorValue.FontColor = c.teal;
        else
            sensorValue.Text = 'Mẫu lỗi / thiếu';
            sensorValue.FontColor = c.orange;
        end
        if strcmp(captureSource,'demo')
            source = 'Đồng hồ mô phỏng';
        elseif strcmp(sample.time_source,'stm32')
            source = 'STM32 · lúc kích đo';
        else
            source = 'PC · lúc nhận UART';
        end
        clockLabel.Text = sprintf('%s  |  %.3f s  |  %d mẫu',source,sample.time_s,numel(session.samples));
    end

    function str = displayNumber(value,suffix)
        str = ['—' suffix];
        if isfinite(value), str = [sprintf('%.4g',value) suffix]; end
    end

    function redraw(varargin)
        plotDirty = true;
        if ~plotPaused, paintPlot(); end
    end

    function togglePlot(varargin)
        plotPaused = ~plotPaused;
        holdPlot.Text = 'Giữ đồ thị';
        if plotPaused
            holdPlot.Text = 'Tiếp tục';
        else
            redraw();
        end
    end

    function paintPlot()
        rows = session.samples;
        window = plotWindow.Value;
        if isempty(rows)
            xLine.XData = NaN; xLine.YData = NaN;
            rLine.XData = NaN; rLine.YData = NaN;
            if ~isfinite(window), window = 30; end
            xlim(ax,[0 window]);
            ylim(ax,'auto');
        else
            t = [rows.time_s];
            duration = t(end);
            first = 0;
            last = max(1,duration);
            if isfinite(window)
                first = max(0,duration-window);
                last = max(window,duration);
            end
            idx = find(t >= first);
            if ~isempty(idx)
                idx = max(1,idx(1)-1):numel(t);
            end
            % Insert gaps at source changes and board resets.
            t = t(idx);
            x = [rows(idx).x_mm];
            r = [rows(idx).r_mm];
            breaks = find(diff([rows(idx).segment]) ~= 0);
            for b = fliplr(breaks)
                t = [t(1:b) NaN t(b+1:end)];
                x = [x(1:b) NaN x(b+1:end)];
                r = [r(1:b) NaN r(b+1:end)];
            end
            xLine.XData = t; xLine.YData = x;
            rLine.XData = t; rLine.YData = r;
            xlim(ax,[first last]);
            y = [x(isfinite(x)) r(isfinite(r))];
            if ~isempty(y)
                bounds = [min(y) max(y)];
                padding = max(3,0.10*diff(bounds));
                ylim(ax,bounds+[-padding padding]);
            end
        end
        plotDirty = false;
    end

    function addHistory(direction, bytes)
        history(end+1) = struct('stamp',datetime('now','Format','HH:mm:ss.SSS'), ...
            'direction',direction,'bytes',bytes);
        logDirty = true;
    end

    function showNewLogMode(varargin)
        logPaused = false;
        holdLog.Text = 'Giữ log';
        logDirty = true;
        paintConsole();
    end

    function toggleLog(varargin)
        logPaused = ~logPaused;
        if logPaused
            holdLog.Text = 'Tiếp tục';
        else
            holdLog.Text = 'Giữ log';
            paintConsole();
        end
    end

    function copyLogSelection(varargin)
        selected = string(console.Value);
        if isempty(selected), return; end
        clipboard('copy',char(strjoin(selected,newline)));
        notice('Đã sao chép các dòng đã chọn.');
    end

    function lines = formattedLog(entries, useHex)
        lines = strings(numel(entries),1);
        for j = 1:numel(entries)
            bytes = entries(j).bytes;
            if useHex
                data = strtrim(sprintf('%02X ',bytes));
            else
                if strcmp(entries(j).direction,'RX')
                    if ~isempty(bytes) && bytes(end) == 10, bytes(end) = []; end
                    if ~isempty(bytes) && bytes(end) == 13, bytes(end) = []; end
                end
                data = rawText(bytes);
            end
            lines(j) = sprintf('%s  %s  %s',char(entries(j).stamp),entries(j).direction,data);
        end
    end

    function data = rawText(bytes)
        if all(bytes >= 32 & bytes <= 126)
            data = char(bytes);
            return
        end
        parts = cell(1,numel(bytes));
        for ii = 1:numel(bytes)
            if bytes(ii) >= 32 && bytes(ii) <= 126
                parts{ii} = char(bytes(ii));
            else
                parts{ii} = sprintf('\\x%02X',bytes(ii));
            end
        end
        data = [parts{:}];
    end

    function paintConsole()
        if ~logDirty || logPaused, return; end
        useHex = strcmp(rxFormat.Value,'Hex');
        content = formattedLog(history(max(1,end-159):end),useHex);
        if ~isempty(rxTail)
            if useHex, data = strtrim(sprintf('%02X ',rxTail));
            else, data = rawText(rxTail);
            end
            content(end+1,1) = "RX  " + string(data);
        end
        console.Items = cellstr(content);
        if ~isempty(content), scroll(console,'bottom'); end
        logDirty = false;
    end

    function resetCapture()
        history = struct('stamp', {}, 'direction', {}, 'bytes', {});
        rxTail = uint8([]);
        session = bb_telemetry();
        clock = tic;
        sentAt = 0;
        lastPaint = -Inf;
        plotPaused = false;
        logPaused = false;
        holdPlot.Text = 'Giữ đồ thị';
        holdLog.Text = 'Giữ log';
        positionValue.Text = '— mm';
        referenceValue.Text = '— mm';
        sensorValue.Text = 'Chưa có mẫu';
        sensorValue.FontColor = c.ink;
        clockLabel.Text = 'Thời gian mẫu  ·  Chờ dữ liệu';
        paintPlot();
        logDirty = true;
        paintConsole();
    end

    function clearLog(varargin)
        if isempty(history) && isempty(rxTail), return; end
        answer = uiconfirm(fig,'Xóa nhật ký và dữ liệu đồ thị của phiên này?', ...
            'Xóa log','Options',{'Xóa','Giữ log'},'DefaultOption',2,'CancelOption',2);
        if ~strcmp(answer,'Xóa'), return; end
        % Keep the link clock and unfinished frame so incoming messages stay framed.
        previousClock = clock;
        previousSent = sentAt;
        previousTail = rxTail;
        resetCapture();
        clock = previousClock;
        sentAt = previousSent;
        rxTail = previousTail;
        notice('Đã xóa log. Các mẫu mới vẫn được thu.');
    end

    function saveLog(extension)
        if ~strcmp(extension,'txt') && isempty(session.samples)
            notice('Chưa có mẫu cảm biến để xuất.',true);
            return
        end
        if strcmp(extension,'txt') && isempty(history) && isempty(rxTail)
            notice('Nhật ký UART đang trống.',true);
            return
        end
        date = char(datetime('now','Format','yyyyMMdd_HHmmss'));
        [name,folder] = uiputfile(['*.' extension], 'Xuất nhật ký', ...
            ['BallBeam_' captureSource '_' date '.' extension]);
        if isequal(name,0), return; end
        filename = fullfile(folder,name);
        try
            if strcmp(extension,'txt')
                lines = formattedLog(history,strcmp(rxFormat.Value,'Hex'));
                if ~isempty(rxTail)
                    entry = struct('stamp',datetime('now','Format','HH:mm:ss.SSS'), ...
                        'direction','RX','bytes',rxTail);
                    lines(end+1,1) = formattedLog(entry,strcmp(rxFormat.Value,'Hex'));
                end
                writelines(["Phiên " + string(captureSource);lines],filename,'Encoding','UTF-8');
            else
                bb_export_log(filename,session.samples,captureSource);
            end
            notice(['Đã xuất ' filename]);
        catch ex
            notice(['Xuất log: ' ex.message],true);
        end
    end

    function closeApp(varargin)
        stop(poller);
        delete(poller);
        link = [];
        delete(fig);
    end
end
