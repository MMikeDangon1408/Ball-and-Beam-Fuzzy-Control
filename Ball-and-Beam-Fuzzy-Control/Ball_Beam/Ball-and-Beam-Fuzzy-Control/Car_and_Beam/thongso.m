% clc;
% clear;
% % Thoi gian mo phong
% Tsim = 15;
% Ts=0.01;
% % Ball & Beam 
% m = 0.0027;  % [kg] mass of the ball 2.7g
% R = 0.02;  % [m] radius of the ball 4cm
% g = -9.8;  % [m/s^2]acceleration due to gravity
% L = 0.35;   % [m] Length of the Beam 35cm
% d = 0.081;   % [m] the lever offset, or the length of the lever 10cm
% J = (2/5)*m*R^2;  %Polar Moment of inertia of the ball [m^4]  /// I = 2/5 mr^2
% s = tf('s');  %  creates special variable s can be used to create a continuous-time transfer function model.
% Pos_ball = -m*g*d/L/(J/R^2+m)/s^2 %transfer function
% r_dat=0.15;
% r0=0.08;
%  Ball & Car
clc;
clear;
% Thoi gian mo phong
Tsim = 30;       % [s]
Ts   = 0.01;     % [s] chu ky lay mau
% Xe lan tu do tren thanh nghieng
g = -9.8;        % [m/s^2] giu quy uoc dau cua mo hinh cu
L = 0.25;        % [m] khoang cach tu truc quay thanh den diem noi
d = 0.081;       % [m] chieu dai tay don servo (8.1 cm)
% Vi tri xe
r_dat = 0.15;    % [m] vi tri dat
r0    = 0.10;    % [m] vi tri ban dau