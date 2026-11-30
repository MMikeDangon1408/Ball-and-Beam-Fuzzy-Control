function setFirmwareFisId = bb_fis_editor(tab,projectRoot)
% Edit the source FIS and build its lookup table for an existing Keil project.
fig = ancestor(tab,'figure');
projectRoot = char(projectRoot);
colors = struct('page',[0.94 0.96 0.97],'white',[1 1 1], ...
    'ink',[0.08 0.14 0.19],'muted',[0.29 0.37 0.43], ...
    'teal',[0.02 0.44 0.41],'warning',[0.66 0.34 0.04], ...
    'danger',[0.65 0.14 0.12]);
sourceFis = [];
memberships = {};
rules = {};
fileIds = {};
headerMarker = '';
deviceMarker = '';
sourceMatches = false;
dirty = false;
variableIndex = 1;

outer = uigridlayout(tab,[5 1],'RowHeight',{36,54,'1x',30,30}, ...
    'RowSpacing',8,'Padding',[14 14 14 12],'BackgroundColor',colors.page);
toolbar = uigridlayout(outer,[1 4],'ColumnWidth',{152,114,106,'1x'}, ...
    'Padding',[0 0 0 0],'ColumnSpacing',8,'BackgroundColor',colors.page);
uibutton(toolbar,'Text','Chọn dự án Keil','ButtonPushedFcn',@chooseProject);
importButton = uibutton(toolbar,'Text','Mở tệp .fis…','ButtonPushedFcn',@chooseFis);
reloadButton = uibutton(toolbar,'Text','Tải lại FIS','ButtonPushedFcn',@reload);
updateButton = uibutton(toolbar,'Text','Cập nhật nguồn Keil','FontWeight','bold', ...
    'BackgroundColor',colors.teal,'FontColor',colors.white,'ButtonPushedFcn',@writeKeil);

paths = uigridlayout(outer,[2 1],'RowHeight',{26,26},'Padding',[0 0 0 0], ...
    'RowSpacing',2,'BackgroundColor',colors.page);
projectField = uieditfield(paths,'text','Editable','off','FontColor',colors.ink);
sourceField = uieditfield(paths,'text','Editable','off','FontColor',colors.muted);

panels = uigridlayout(outer,[1 2],'ColumnWidth',{'1.25x','1x'},'Padding',[0 0 0 0], ...
    'ColumnSpacing',10,'BackgroundColor',colors.page);
mfPanel = uipanel(panels,'Title','Hàm liên thuộc','FontWeight','bold', ...
    'ForegroundColor',colors.ink,'BackgroundColor',colors.white);
mfPane = uigridlayout(mfPanel,[3 2],'RowHeight',{30,'1x',31}, ...
    'ColumnWidth',{'1x','1.1x'},'Padding',[10 8 10 8],'ColumnSpacing',10, ...
    'RowSpacing',7,'BackgroundColor',colors.white);
variable = uidropdown(mfPane,'Items',{'e · sai số','de · tốc độ đổi sai số','u · ngõ ra Sugeno'}, ...
    'ItemsData',1:3,'Value',1,'ValueChangedFcn',@changeVariable);
variable.Layout.Column = [1 2];
mfTable = uitable(mfPane,'ColumnName',{'Tên','Loại','Thông số'},'RowName',{}, ...
    'ColumnWidth',{51,69,'1x'},'FontSize',12,'ForegroundColor',colors.ink, ...
    'ColumnEditable',[false true true],'CellEditCallback',@editMembership);
mfTable.Layout.Row = 2;
mfTable.Layout.Column = 1;
preview = uiaxes(mfPane,'Box','on','FontSize',11,'Color',colors.white);
preview.Layout.Row = 2;
preview.Layout.Column = 2;
preview.Toolbar.Visible = 'off';
hint = uilabel(mfPane,'Text','Dùng dấu chấm thập phân. Cách các mốc bằng khoảng trắng.', ...
    'FontSize',11,'FontColor',colors.muted,'WordWrap','on');
hint.Layout.Row = 3;
hint.Layout.Column = [1 2];

rulePanel = uipanel(panels,'Title','Bảng luật Sugeno','FontWeight','bold', ...
    'ForegroundColor',colors.ink,'BackgroundColor',colors.white);
rulePane = uigridlayout(rulePanel,[3 1],'RowHeight',{36,'1x',46}, ...
    'Padding',[10 8 10 8],'RowSpacing',7,'BackgroundColor',colors.white);
uilabel(rulePane,'Text','Hàng là e, cột là de. Bấm đúp một ô để chọn ngõ ra.', ...
    'FontColor',colors.muted,'WordWrap','on');
ruleTable = uitable(rulePane,'FontSize',12,'ForegroundColor',colors.ink, ...
    'ColumnWidth','1x','ColumnEditable',true,'CellEditCallback',@editRule);
uilabel(rulePane,'Text',['Kiểm tra bảng tra trước khi ghi. Sau khi lưu, Build trong Keil ' ...
    'rồi nạp lại STM32 để áp dụng.'],'FontColor',colors.muted,'WordWrap','on');

status = uilabel(outer,'Text','','WordWrap','on','FontColor',colors.muted,'Tag','FisStatus');
firmwareStatus = uilabel(outer,'Text','','WordWrap','on','FontColor',colors.muted);
setFirmwareFisId = @setDeviceMarker;

hasToolbox = ~isempty(which('readfis')) && license('test','Fuzzy_Toolbox');
readProject();

    function chooseProject(~,~)
        folder = uigetdir(projectRoot,'Chọn thư mục Keil có Core/Inc/beam_fis_table.h');
        if isequal(folder,0), return; end
        [~,ids] = bb_fis_tools.keil_files(folder);
        if isempty(ids{2})
            uialert(fig,'Chọn thư mục có Core/Inc/beam_fis_table.h.','Thiếu bảng tra FIS');
            return;
        end
        if ~discardEdits(), return; end
        projectRoot = folder;
        readProject();
    end

    function reload(~,~)
        if discardEdits(), readProject(); end
    end

    function chooseFis(~,~)
        [name,folder] = uigetfile({'*.fis','FIS Sugeno (*.fis)'},'Chọn tệp FIS', ...
            fullfile(projectRoot,'Fuzzy.fis'));
        if isequal(name,0) || ~discardEdits(), return; end
        readSource(fullfile(folder,name),true);
    end

    function yes = discardEdits()
        yes = ~dirty || strcmp(uiconfirm(fig,'Bỏ các thay đổi chưa lưu?', ...
            'FIS có thay đổi','Options',{'Bỏ thay đổi','Quay lại'}, ...
            'DefaultOption',2,'CancelOption',2),'Bỏ thay đổi');
    end

    function readProject()
        [files,fileIds] = bb_fis_tools.keil_files(projectRoot);
        projectField.Value = ['Keil  ·  ' projectRoot];
        projectField.Tooltip = projectRoot;
        importButton.Enable = onOff(hasToolbox && ~isempty(fileIds{2}));
        reloadButton.Enable = onOff(hasToolbox);
        updateButton.Enable = 'off';
        sourceFis = [];
        sourceField.Value = ['FIS  ·  ' files{1}];
        sourceField.Tooltip = files{1};
        mfTable.Data = cell(0,3);
        ruleTable.Data = cell(0,0);
        ruleTable.RowName = {};
        ruleTable.ColumnName = {};
        cla(preview);
        variable.Enable = 'off';
        headerMarker = readHeaderMarker(files{2});
        dirty = false;
        sourceMatches = false;
        showDeviceMarker();
        if ~hasToolbox
            showStatus('Cần MATLAB Fuzzy Logic Toolbox để mở và chỉnh tệp FIS.',colors.warning);
        elseif isempty(fileIds{2})
            showStatus('Chọn thư mục Keil có Core/Inc/beam_fis_table.h.',colors.warning);
        elseif isempty(fileIds{1})
            showStatus('Chưa có Fuzzy.fis trong dự án. Chọn Mở tệp .fis để tiếp tục.',colors.warning);
        else
            readSource(files{1},false);
        end
    end

    function ok = readSource(path,imported)
        ok = false;
        try
            loaded = readfis(path);
            [loadedMemberships,loadedRules] = bb_fis_tools.editor_data(loaded);
        catch exception
            showStatus(exception.message,colors.danger);
            return;
        end
        [files,~] = bb_fis_tools.keil_files(projectRoot);
        try
            report = [];
            evalc('report = bb_fis_tools.verify_beam_fis(path,files{2});');
            sourceMatches = true;
            if report.direct
                showStatus('FIS khớp 10 hàm thuộc và 25 luật trong header. STM32 suy luận trực tiếp.',colors.teal);
            else
                showStatus(sprintf('FIS khớp bảng tra của Keil. Sai số nội suy kiểm tra %.3g.', ...
                    report.maxAbsInterpolated),colors.teal);
            end
        catch exception
            sourceMatches = false;
            showStatus(['Cần tạo lại bảng tra cho FIS này. ' exception.message],colors.warning);
        end
        sourceFis = loaded;
        memberships = loadedMemberships;
        rules = loadedRules;
        dirty = imported;
        sourceField.Value = ['FIS  ·  ' path];
        sourceField.Tooltip = path;
        variable.Enable = 'on';
        ruleTable.ColumnName = memberships{2}(:,1);
        ruleTable.RowName = memberships{1}(:,1);
        ruleTable.ColumnFormat = repmat({memberships{3}(:,1).'},1,size(rules,2));
        ruleTable.Data = rules;
        updateButton.Enable = onOff(imported || ~sourceMatches ...
            || ~strcmp(headerMarker,bb_fis_id(path)));
        showMembership();
        showDeviceMarker();
        ok = true;
    end

    function changeVariable(~,~)
        variableIndex = variable.Value;
        showMembership();
    end

    function showMembership()
        if variableIndex <= 2
            mfTable.ColumnFormat = {'char',{'trimf','trapmf'},'char'};
            mfTable.ColumnEditable = [false true true];
        else
            mfTable.ColumnFormat = {'char','char','char'};
            mfTable.ColumnEditable = [false false true];
        end
        mfTable.Data = memberships{variableIndex};
        drawMembership();
    end

    function editMembership(~,event)
        if ~isempty(event.Error)
            showStatus(event.Error,colors.danger);
            return;
        end
        memberships{variableIndex} = mfTable.Data;
        markDirty();
        drawMembership();
    end

    function editRule(~,event)
        if ~isempty(event.Error)
            showStatus(event.Error,colors.danger);
            return;
        end
        rules = ruleTable.Data;
        markDirty();
    end

    function markDirty()
        dirty = true;
        updateButton.Enable = 'on';
        showStatus('Đã chỉnh bản nháp. Nhấn Cập nhật nguồn Keil để kiểm tra và lưu.',colors.warning);
        showDeviceMarker();
    end

    function drawMembership()
        cla(preview);
        hold(preview,'on');
        xlim(preview,[-1 1]);
        grid(preview,'on');
        labels = {'e chuẩn hóa','de chuẩn hóa','u chuẩn hóa'};
        xlabel(preview,labels{variableIndex});
        rows = memberships{variableIndex};
        sample = linspace(-1,1,601);
        if variableIndex<=2
            ylim(preview,[0 1.08]);
            ylabel(preview,'Mức thuộc');
        else
            ylim(preview,[0 1.22]);
            ylabel(preview,'');
            preview.YTick = [];
        end
        if variableIndex<=2, preview.YTickMode = 'auto'; end
        for k = 1:size(rows,1)
            try
                p = bb_fis_tools.mf_parameters(rows{k,1},rows{k,2},rows{k,3});
            catch exception
                showStatus(exception.message,colors.danger);
                continue;
            end
            if variableIndex<=2
                visibleKnots = p(p>=-1 & p<=1);
                knots = unique([sample visibleKnots]);
                plot(preview,knots,feval(rows{k,2},knots,p),'LineWidth',1.6, ...
                    'DisplayName',rows{k,1});
            else
                stem(preview,p,1,'filled','LineWidth',1.5,'DisplayName',rows{k,1});
            end
        end
        if ~isempty(preview.Children)
            legend(preview,'show','Location','southoutside','Orientation','horizontal', ...
                'NumColumns',ceil(size(rows,1)/2),'FontSize',9);
        else
            legend(preview,'off');
        end
        hold(preview,'off');
    end

    function writeKeil(~,~)
        work = uiprogressdlg(fig,'Title','Cập nhật FIS','Indeterminate','on', ...
            'Message','Đang kiểm tra hàm liên thuộc, luật và sai số bảng tra…');
        cleanup = onCleanup(@() delete(work)); %#ok<NASGU>
        try
            candidate = bb_fis_tools.apply_editor_data(sourceFis,memberships,rules);
            [report,~,backup] = bb_fis_tools.sync_to_keil(candidate,projectRoot,fileIds);
        catch exception
            showStatus(exception.message,colors.danger);
            return;
        end
        readProject();
        status.Tooltip = ['Bản sao trước khi ghi  ·  ' backup];
        if report.direct
            showStatus('Đã lưu Fuzzy.fis và header suy luận trực tiếp. Build và nạp STM32 để áp dụng.',colors.teal);
        else
            showStatus(sprintf('Đã lưu Fuzzy.fis và header. Sai số %.3g. Build và nạp STM32 để áp dụng.', ...
                report.maxAbsInterpolated),colors.teal);
        end
    end

    function setDeviceMarker(id)
        deviceMarker = lower(char(id));
        showDeviceMarker();
    end

    function showDeviceMarker()
        if ~isvalid(firmwareStatus), return; end
        firmwareStatus.Tooltip = '';
        firmwareStatus.FontColor = colors.muted;
        hasMarker = ~isempty(regexp(deviceMarker,'^[0-9a-f]{64}$','once'));
        if ~hasMarker
            firmwareStatus.Text = 'STM32 chưa báo mã FIS. Kết nối và đọc trạng thái firmware để đối chiếu.';
        elseif strcmp(deviceMarker,headerMarker) && ~isempty(fileIds) ...
                && strcmp(headerMarker,fileIds{1})
            if dirty
                firmwareStatus.Text = 'STM32 báo mã FIS đã lưu. Bản nháp đang chỉnh chưa được áp dụng.';
            elseif sourceMatches
                firmwareStatus.Text = ['STM32 báo mã FIS khớp nguồn Keil  ·  ' deviceMarker(1:12)];
                firmwareStatus.FontColor = colors.teal;
            else
                firmwareStatus.Text = 'Kiểm tra lại Fuzzy.fis và bảng tra trước khi dùng cấu hình này.';
                firmwareStatus.FontColor = colors.warning;
            end
        else
            firmwareStatus.Text = ['Mã FIS STM32  ·  ' deviceMarker(1:12) ...
                '  |  Chưa khớp cấu hình nguồn Keil đang mở.'];
            firmwareStatus.FontColor = colors.warning;
        end
        if hasMarker
            firmwareStatus.Tooltip = sprintf('STM32 %s\nHeader %s',deviceMarker,headerMarker);
        end
    end

    function showStatus(message,color)
        status.Text = message;
        status.FontColor = color;
    end
end

function mode = onOff(enabled)
mode = 'off';
if enabled, mode = 'on'; end
end

function id = readHeaderMarker(headerFile)
id = '';
if ~isfile(headerFile), return; end
match = regexp(fileread(headerFile),'(?m)^#define\s+BB_FIS_ID\s+"([a-fA-F0-9]{64})"', ...
    'tokens','once');
if ~isempty(match), id = lower(match{1}); end
end
