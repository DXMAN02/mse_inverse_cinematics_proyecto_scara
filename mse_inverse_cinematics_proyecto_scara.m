% Cinemática Directa e Inversa Manipulador PRR
% UNIVERSIDAD EIA
% Ing. Mecatrónica - Robótica Industrial
% Adaptado desde manipulador 3R
clear all
clc
close all

%% Parameters
b2 = 100; % long. barra 2 [mm]
b3 = 100; % long. barra 3 [mm]

%% Initial Conditions (Desired Pose)
Rx = 200; % x position [mm]
Ry = 0;  % y position [mm]
Rz = 200; % z position [mm]

% scalar form (MISMA ESTRUCTURA)
rx = Rx;
ry = Ry;
rz = Rz;

%% Inverse Kinematics

% -------------------------------
% PRISMATIC JOINT (Joint 1)
% -------------------------------
d1 = rz;   % articulación prismática (desacoplada)

% -------------------------------
% th3 calculation (MISMO ESQUEMA)
% -------------------------------
k1 = rx;
k2 = ry;

num = k1^2 + k2^2 - b2^2 - b3^2;
dem = 2*b2*b3;

th3 = acos(num/dem);

% 2nd solution (MISMO ESTILO)
% th3 = 2*pi - th3;

% -------------------------------
% th2 calculation (MISMO FORMATO)
% -------------------------------
A = [b2 + b3*cos(th3), -b3*sin(th3);
     b3*sin(th3),      b2 + b3*cos(th3)];

B = [k1; k2];

X = A\B;

th2 = atan2(X(2,1), X(1,1));

%% Joint Vector
Q = [d1, th2, th3];

%% ===============================
%% Direct Geometry Verification
%% (misma lógica del código guía)
%% ===============================

% Base
p0x = 0.0;
p0y = 0.0;

% Joint 2 (RR planar)
p1x = p0x;
p1y = p0y;

p2x = p1x + b2*cos(th2);
p2y = p1y + b2*sin(th2);

p3x = p2x + b3*cos(th2 + th3);
p3y = p2y + b3*sin(th2 + th3);

%% Plot
fig1 = figure(1);

hb1 = plot(0,0,'linewidth',2); hold on
hb2 = plot(0,0,'linewidth',2); hold on

axis equal
axis([-1.25*(b2+b3) 1.25*(b2+b3) -1.25*(b2+b3) 1.25*(b2+b3)])
grid on
xlabel('X [mm]')
ylabel('Y [mm]')

set(hb1,'xdata',[p1x,p2x],'ydata',[p1y,p2y]);
set(hb2,'xdata',[p2x,p3x],'ydata',[p2y,p3y]);

plot(rx, ry,'rx','linewidth',2)
title('Cinemática Inversa Robot PRR (estructura 3R conservada)')

%% ===============================
%% 3D Visualization - Robot PRR
%% ===============================

% Puntos en 3D
P0 = [0; 0; 0];
P1 = [0; 0; d1];

P2 = [b2*cos(th2);
      b2*sin(th2);
      d1];

P3 = [b2*cos(th2) + b3*cos(th2 + th3);
      b2*sin(th2) + b3*sin(th2 + th3);
      d1];

%% Figura 3D
figure(2)
plot3([P0(1) P1(1)], [P0(2) P1(2)], [P0(3) P1(3)],'LineWidth',3)
hold on
plot3([P1(1) P2(1)], [P1(2) P2(2)], [P1(3) P2(3)],'LineWidth',3)
plot3([P2(1) P3(1)], [P2(2) P3(2)], [P2(3) P3(3)],'LineWidth',3)

% Joints
plot3(P0(1),P0(2),P0(3),'ko','MarkerFaceColor','k')
plot3(P1(1),P1(2),P1(3),'ko','MarkerFaceColor','k')
plot3(P2(1),P2(2),P2(3),'ko','MarkerFaceColor','k')
plot3(P3(1),P3(2),P3(3),'ro','MarkerFaceColor','r')

%% Configuración gráfica
grid on
axis equal
xlabel('X [mm]')
ylabel('Y [mm]')
zlabel('Z [mm]')

axis([-1.25*(b2+b3) 1.25*(b2+b3) ...
      -1.25*(b2+b3) 1.25*(b2+b3) ...
       0 1.2*d1])

view(45,30)
title('Visualización 3D del Robot PRR')