function [d, response] = bb_demo(d, input)
%BB_DEMO Generate synthetic UART responses for offline GUI practice.
response = uint8([]);
if nargin == 0
    d = struct('mode','I','reference',125,'x',106,'v',0,'seq',0, ...
        'nextPing',0.07,'lastLog',0,'stream',false,'pwm',0, ...
        'params',[8 2 12.5 10 -0.35 1.2 0.1]);
    return
end

if ~isa(input,'uint8')
    text = '';
    while d.nextPing <= input
        stamp = round(1000*d.nextPing);
        d.nextPing = d.nextPing+0.07;
        d.seq = d.seq+1;
        if any(d.mode == 'PFG')
            a = 6*(d.reference-d.x) - 4*d.v;
            d.v = d.v + 0.07*a;
            d.x = d.x + 0.07*d.v;
            d.pwm = 1470 + round(max(-400,min(400,5*(d.reference-d.x))));
        else
            d.v = 0;
        end
        if ~d.stream && stamp-d.lastLog < 210, continue; end
        d.lastLog = stamp;
        x = round(d.x+0.65*sin(d.seq*1.53));
        text = [text sprintf(['t_ms=%u mode=%s r_mm=%d x_mm=%d v_mm_s=%d ok=1 ' ...
            'pwm_us=%d echo_us=%d sonar=OK seq=%u\r\n'],stamp,d.mode,d.reference,x, ...
            round(d.v),d.pwm,round((x+25)*5.8),d.seq)]; %#ok<AGROW>
        if any(d.mode == 'FG')
            theta = round((d.pwm-1470)*85);
            e = max(-1000,min(1000,round(d.params(3)*(d.reference-x))));
            de = max(-1000,min(1000,round(-d.params(4)*d.v)));
            text = [text sprintf(['%s t_ms=%u E_milli=%d DE_milli=%d u_milli=%d ' ...
                'theta_req_mdeg=%d theta_cmd_mdeg=%d\r\n'], ...
                d.mode,stamp,e,de,round(e/2),theta,theta)]; %#ok<AGROW>
        end
    end
    response = uint8(text);
    return
end

msg = strip(char(input));
text = '';
if strcmp(msg,'@Q;')
    text = [sprintf('GUI v=1 mode=%s span_mm=250 ping_ms=70 log=%d fis=1 fis_id=unknown irq=1\r\n', ...
        d.mode,d.stream) paramsLine(d.params)];
elseif any(strcmp(msg,{'@L,0;','@L,1;'}))
    d.stream = msg(4) == '1';
    text = sprintf('GUI LOG %d\r\n',d.stream);
elseif startsWith(msg,'@T,') && endsWith(msg,';')
    p = str2double(split(string(msg(4:end-1)),','));
    if any(d.mode == 'PFG')
        text = sprintf('GUI ERR STOP_FIRST\r\n');
    elseif numel(p) ~= 7 || any(~isfinite(p)) || any(abs(p) > 10000) || any(p([1 2 6 7]) < 0)
        text = sprintf('GUI ERR TUNE_RANGE\r\n');
    else
        d.params = p;
        text = paramsLine(p);
    end
elseif ~isempty(regexp(msg,'^R\d+[;]?$', 'once','ignorecase'))
    n = sscanf(upper(msg),'R%d',1);
    if n <= 250
        d.reference = n;
        text = sprintf('SET r_mm=%d\r\n',n);
    else
        text = sprintf('Use R<mm>; with an integer from 0 to 250.\r\n');
    end
else
    switch upper(msg)
        case 'P'
            d.mode = 'P';
            text = sprintf('RUN PD\r\n');
        case 'F'
            d.mode = 'F';
            text = sprintf('RUN FUZZY\r\nFIS FUzzy_Controller / Controller2 / Fuzzy.fis\r\n');
        case 'G'
            d.mode = 'G';
            text = sprintf('RUN FUZZY\r\nRUN G STALL RECOVERY\r\n');
        case 'X'
            d.mode = 'I'; d.pwm = 0;
            text = sprintf('STOP PWM OFF\r\n');
        case {'S','N'}
            d.mode = 'M'; d.pwm = 1470;
            if strcmpi(msg,'S'), text = sprintf('STOP LEVEL\r\n');
            else, text = sprintf('MANUAL LEVEL\r\n');
            end
        case {'1','2','3'}
            refs = [83 125 167];
            d.reference = refs(str2double(msg));
        case {'+','-'}
            if d.mode == 'M'
                d.pwm = max(1060,min(1920,d.pwm+10*(2*(msg == '+')-1)));
            else
                text = sprintf('Use N for manual.\r\n');
            end
        case {'A','B','V'}
            text = sprintf('DEMO capture %s\r\n',upper(msg));
        case '?'
            text = sprintf('A/B/V capture; N level, +/- jog, P/F/G run, S level, X off, 1/2/3 ref, R<mm>; custom ref\r\n');
    end
end
response = uint8(text);
end

function line = paramsLine(p)
line = sprintf('TUNE kp=%.9g kd=%.9g ke=%.9g kde=%.9g ku=%.9g slew=%.9g tau=%.9g\r\n',p);
end
