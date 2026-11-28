%% ===================================================================
%  PID MO DUNG QUI TAC SUGENO - DANG GIONG SLIDE tr.66-67
%  Signal Builder (setpoint) --> Fuzzy Supervisor --> K=[Kp Ki Kd] --> PID --> Ball & Beam
%  Dau vao bo mo: SETPOINT r_dat (vi tri dat cua bong, tinh tu truc quay)
%  Yeu cau: MATLAB R2019b tro len + Fuzzy Logic Toolbox
%  Chay file nay TRUOC khi Run mo hinh Simulink.
%% ===================================================================
clc; clear;

%% 0. Thong so mo phong + doi tuong (giu nguyen)
Tsim = 30;  Ts = 0.01;
m = 0.0027;  R = 0.04;  g = -9.8;  L = 0.3;  d = 0.04;
J = (2/5)*m*R^2;

%% 1. Gioi han servo MG995
theta_max  = pi/2;                 % [rad] (+-90 do) - dung RADIAN
servo_rate = deg2rad(60)/0.2;      % [rad/s] ~5.24 -> khoi Rate Limiter
Tf = 0.03;  a_f = Ts/(Tf+Ts);      % loc dao ham trong PID3 (Discrete Transfer Fcn)
numD = [a_f/Ts  -a_f/Ts];
denD = [1  -(1-a_f)];

%% 2. Bang thong so PID theo "diem lam viec" (giong bang tr.67)
%  Diem lam viec = vi tri dat cua bong tren thanh
%                 Kp   Ki   Kd
K_GAN  = [12    0    7];    % setpoint gan truc quay (~5 cm)
K_GIUA = [12    0    6];    % setpoint giua thanh    (~15 cm)
K_XA   = [10    0    6];    % setpoint gan servo     (~25 cm)
KT = [K_GAN; K_GIUA; K_XA];
ten_tt = {'GAN','GIUA','XA'};

%% 3. Tao he mo Sugeno bac 0
fis = sugfis('Name','FuzzySupervisor_Setpoint', ...
             'AndMethod','prod','DefuzzificationMethod','wtaver');

% Dau vao: setpoint r_dat [m], 3 tap mo
fis = addInput(fis,[0 L],'Name','r_dat');
fis = addMF(fis,'r_dat','trapmf',[-1 -1 0.05 0.15],'Name','GAN');
fis = addMF(fis,'r_dat','trimf', [0.05 0.15 0.25],'Name','GIUA');
fis = addMF(fis,'r_dat','trapmf',[0.15 0.25 1 1], 'Name','XA');

% Dau ra: Kp, Ki, Kd - moi dau ra 3 hang so
ten_ra = {'Kp','Ki','Kd'};
mien   = {[8 14],[0 1],[4 9]};
for k = 1:3
    fis = addOutput(fis,mien{k},'Name',ten_ra{k});
    for t = 1:3
        fis = addMF(fis,ten_ra{k},'constant',KT(t,k),'Name',ten_tt{t});
    end
end

%% 4. He qui tac (3 luat)
%  IF r_dat la GAN  THEN Kp=K_GAN(1),  Ki=K_GAN(2),  Kd=K_GAN(3)
%  IF r_dat la GIUA THEN ... K_GIUA
%  IF r_dat la XA   THEN ... K_XA
rules = [1  1 1 1  1 1;
         2  2 2 2  1 1;
         3  3 3 3  1 1];     % [r_dat  Kp Ki Kd  weight AND]
fis = addRule(fis,rules);

%% 5. Luu, ve, kiem tra
writeFIS(fis,'FuzzySupervisor_Setpoint');

figure('Name','Tap mo setpoint'); plotmf(fis,'input',1); title('r_{dat} [m]');
figure('Name','K theo setpoint');
rr = linspace(0,L,61);  KK = zeros(numel(rr),3);
for i = 1:numel(rr), KK(i,:) = evalfis(fis,rr(i)); end
plot(rr*100,KK,'LineWidth',1.5); grid on;
xlabel('Setpoint r_{dat} (cm)'); ylabel('He so'); legend('Kp','Ki','Kd');

disp(evalfis(fis,0.05)); disp(evalfis(fis,0.15)); disp(evalfis(fis,0.25));
