clc, clear, close all;
%% Quadcopter model - Linear model
%

% Linear coordinates
syms a [3, 1] matrix % Accel variables
syms G [3, 1] matrix
syms To [3, 1] matrix
syms R [3, 1]
syms Euler [3, 1] matrix
syms T m g

To = [0; 0; T];
G = [0;0;-g];
R = [cos(Euler(3))*cos(Euler(2)),  cos(Euler(3))*sin(Euler(2))*sin(Euler(1))-sin(Euler(3))*cos(Euler(1)),  cos(Euler(3))*sin(Euler(2))*cos(Euler(1))+sin(Euler(3))*sin(Euler(1));
    sin(Euler(3))*cos(Euler(2)),  sin(Euler(3))*sin(Euler(2))*sin(Euler(1))+cos(Euler(3))*cos(Euler(1)),  sin(Euler(3))*sin(Euler(2))*cos(Euler(1))-cos(Euler(3))*sin(Euler(1));
    -sin(Euler(2)),                cos(Euler(2))*sin(Euler(1)),                                            cos(Euler(2))*cos(Euler(1))];
