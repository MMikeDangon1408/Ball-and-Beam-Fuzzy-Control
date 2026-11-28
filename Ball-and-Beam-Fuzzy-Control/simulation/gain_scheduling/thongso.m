clc;
clear;
% Thoi gian mo phong
Tsim = 15;
Ts=0.01;

% Ball & Beam 
m = 0.0027;  % [kg] mass of the ball 142g
R = 0.02;  % [m] radius of the ball 2.62cm
g = 9.8;  % [m/s^2]acceleration due to gravity
L = 0.3;   % [m] Length of the Beam 1 m
d = 0.04;   % [m] the lever offset, or the length of the lever 10cm
J = (2/5)*m*R^2;  %Polar Moment of inertia of the ball [m^4]  /// I = 2/5 mr^2
s = tf('s');  %  creates special variable s can be used to create a continuous-time transfer function model.
Pos_ball = -m*g*d/L/(J/R^2+m)/s^2 %transfer function
