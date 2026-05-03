clc;
clear all;
close all;

ro = 1.21; % kg/m^3
R = 0.06477; % m


%Mechanical Properties

mass= 0.8185; %kg
inersiaTensor = [0.003 -2.247e-6 0;
                 -2.247e-6 0.003 -2.601e-6;
                 0 -2.601e-6 0.005]; %kg m^2


%X menuju hidung drone, Y sayap kanan kiri drone, Z keatas
%+X menuju hidung drone, +Y Ke kanan drone, +Z keatas
%Motor 1 dikiri drone, motor 2 dikanan drone, motor 3 dibelakang
%Motor 1 CW, Motor 2 CCW, Motor 3 CW

CM_to_M1 = [8.694;
            -12.826;
            2.104];

CM_to_M2 = [8.693;
            12.786;
            2.174];

CM_to_M3 = [-13.427;
            0;
            4.394];

l0= 0.15;
l1= l0*0.866;
l2= l0*0.5;

%Motor parameter

kt = 1.591e-6; %Thrust Coef
ct = 0.0206;
cq =0.0045;
kd = 2.354e-8; %Drag coef 2.354e-8
omega1 = 1500; %Hover 1433.65 
omega2 = 1500;
omega3 = 1500;
alph = deg2rad(0); %servo tilt, +alph = -y

Fx = 0;

Fy = -kt*omega3^2*sin(alph);

Fz = kt*(omega1^2 + omega2^2 + omega3^2*cos(alph));


Tx = l1*kt*(omega2^2 - omega1^2);

Ty = l2*kt*(omega1^2 + omega2^2) ...
     - l0*kt*omega3^2*cos(alph) ...
     - kd*omega3^2*sin(alph);

Tz = -l0*kt*omega3^2*sin(alph) ...
     + kd*(-omega2^2 + omega1^2+ omega3^2*cos(alph));


% Linear Translation Motion Matrix

F_sigma = [
0  Fx Fy Fz;
10 Fx Fy Fz
]

T_sigma = [
0 Tx Ty Tz;
10 Tx Ty Tz
]


%simOut = sim('drone_sim');

% figure
% 
% subplot(3,1,1)
% plot(simOut.tout, simOut.angle.Data)
% title('Euler Angles')
% legend('\phi','\theta','\psi')
% grid on
% 
% subplot(3,1,2)
% plot(simOut.tout, simOut.velocity.Data)
% title('Linear Velocity')
% legend('Vx','Vy','Vz')
% grid on
% 
% subplot(3,1,3)
% plot(simOut.tout, simOut.position.Data)
% title('Position')
% legend('x','y','z')
% grid on





