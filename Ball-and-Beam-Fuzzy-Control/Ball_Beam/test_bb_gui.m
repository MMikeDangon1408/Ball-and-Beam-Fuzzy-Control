function test_bb_gui(previewDir)
%TEST_BB_GUI Exercise normal GUI callbacks without a serial connection.
timersBefore = timerfindall('Name','BallBeamUART');
fig = BallBeamGUI();
cleanup = onCleanup(@() close(fig)); %#ok<NASGU>
timers = timerfindall('Name','BallBeamUART');
timerHandle = timers(arrayfun(@(t) ~any(arrayfun(@(old)isequal(t,old),timersBefore)),timers));
assert(contains(widget('FisStatus').Text,'FIS khớp bảng tra'),widget('FisStatus').Text);
push('Demo');
assert(contains(widget('Mode').Text,'PWM'));
assert(strcmp(widget('kp').Value,'8'));
assert(widget('SendTune').Enable == 'on');
assert(any(contains(widget('Console').Items,'TUNE kp=8')));

kp = widget('kp');
kp.Value = '10.25';
push('SendTune');
assert(strcmp(widget('kp').Value,'10.25'));
assert(any(contains(widget('Console').Items,'TUNE kp=10.25')));

txFormat = widget('TxFormat');
txData = widget('TxData');
txFormat.Value = 'Hex';
txData.Value = '52 31 33 30 3B';
push('SendRaw');
assert(any(contains(widget('Console').Items,'SET r_mm=130')));
rxFormat = widget('RxFormat');
rxFormat.Value = 'Hex';
feval(rxFormat.ValueChangedFcn,rxFormat,[]);
assert(any(contains(widget('Console').Items,'52 31 33 30 3B')));
rxFormat.Value = 'Text';
feval(rxFormat.ValueChangedFcn,rxFormat,[]);

stream = widget('EverySample');
stream.Value = true;
feval(stream.ValueChangedFcn,stream,[]);
assert(any(contains(widget('Console').Items,'GUI LOG 1')));
push('RunPD');
assert(contains(widget('Mode').Text,'Ki = 0'));
assert(widget('SendTune').Enable == 'off');

push('Level');
assert(widget('SendTune').Enable == 'on');
push('RunG');
assert(contains(widget('Mode').Text,'FUZZY G'));
push('Level');
push('RunF');
reference = widget('Reference');
reference.Value = 158;
push('SendReference');

axesHandle = widget('PositionAxes');
x = findobj(axesHandle,'DisplayName','Vị trí đo');
t0 = tic;
while ~fuzzySampleArrived() && toc(t0) < 12
    pause(0.12);
end
assert(strcmp(widget('LinkState').Text,'●  Mô phỏng'));
assert(contains(widget('ClockSource').Text,'Đồng hồ mô phỏng'));
assert(contains(widget('Mode').Text,'FUZZY'));
assert(fuzzySampleArrived(), 'Expected F telemetry at 70 ms intervals for the 158 mm setpoint.');

if nargin > 0
    pause(1.3);
    stop(timerHandle);
    drawnow;
    exportapp(fig,fullfile(previewDir,'bb_control_preview.png'));
    tabs = findobj(fig,'Type','uitabgroup');
    tabs.SelectedTab = findobj(tabs,'Type','uitab','Title','FIS');
    drawnow;
    pause(0.25);
    exportapp(fig,fullfile(previewDir,'bb_fis_preview.png'));
end

push('PwmOff');
assert(contains(widget('Mode').Text,'PWM'));
push('Demo');
assert(widget('RunPD').Enable == 'off');
disp('Ball & Beam GUI smoke test passed.');

    function out = widget(tag)
        out = findobj(fig,'Tag',tag);
        assert(isscalar(out), 'Expected one GUI component with tag %s.',tag);
    end

    function push(tag)
        b = widget(tag);
        feval(b.ButtonPushedFcn,b,[]);
    end

    function yes = fuzzySampleArrived()
        yes = any(contains(widget('Console').Items,'DE_milli=')) && ...
            strcmp(widget('Setpoint').Text,'158 mm') && hasEverySample(x.XData);
    end
end

function yes = hasEverySample(x)
yes = numel(x) >= 4 && all(abs(diff(x(end-3:end)) - 0.07) < 1e-9);
end
