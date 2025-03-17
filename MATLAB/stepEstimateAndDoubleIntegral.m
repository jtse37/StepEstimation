close all
clear all
clc

dT = (1/100);

% data = csvread("still.csv");
% data = csvread("orientation_check.csv");
data = csvread("all.csv");
% data = csvread("step2pos4.csv");

A = [data(:,4) data(:,5) data(:,6)];%Linear acceleration data
Arot = A;
% for i = 1:100
%     Abias = Abias + A(i,:);
% end
% Abias/100

E = [data(:,7) data(:,8) data(:,9)];%euler angle data

P = [data(:,10) data(:,11) data(:,12)];%stm32 position estimate data

for i = 1:length(A(:,1))
    %convert angles to radians
    phi = 0; %deg2rad(E(i,1));
    theta = 0;%deg2rad(E(i,2));
    psi = deg2rad(E(i,3));

    %create rotation matrix
    R = [cos(theta) * cos(psi), cos(theta) * sin(psi), -sin(theta),
    sin(phi) * sin(theta) * cos(psi) - cos(phi) * sin(psi), sin(phi) * sin(theta) * sin(psi) + cos(phi) * cos(psi), sin(phi) * cos(theta),
    cos(phi) * sin(theta) * cos(psi) + sin(phi) * sin(psi), cos(phi) * sin(theta) * sin(psi) - sin(phi) * cos(psi), cos(phi) * cos(theta)];

    %apply rotation matrix
    Arot(i,:) = (R * A(i, :)')';
end
%create timestep array
t = 0:dT:(length(data(:,4))-1)*dT;

%raw x/y acceleration data
figure(1)
plot(A(:,1), A(:,2), ".");
xlabel("X [m/s^2]");
ylabel("Y [m/s^2]");

%rotated x/y acceleration data
figure(2)
plot(Arot(:,1), Arot(:,2), ".");
xlabel("X [m/s^2]");
ylabel("Y [m/s^2]");

%stm32 Position data & matlab double integral
figure(3), hold on
% plot3(P(:,1), P(:,2), P(:,3), ".");
% plot3(data(:,1), data(:,2), data(:,3), "-");
plot(P(:,1), P(:,2), ".");
plot(data(:,1), data(:,2), ".");
axis equal;
xlabel("X [m]");
ylabel("Y [m]");
legend("Integral Estimate", "Step Estimate", "location", "best");

%integrate acceleration to get velocity
V = cumtrapz(dT, Arot, 1);

%velocity estimates
figure(4)
plot(t, V(:,1));
hold on;
plot(t, V(:,2));
plot(t, V(:,3));
xlabel("Time [s]");
ylabel("Velocity [m/s]");
legend("x", "y", "z");

%integral velocity to get position
Pos = cumtrapz(dT, V, 1);

% matlab x/y position estimates
figure(5)
plot(Pos(:,1), Pos(:,2), ".");
xlabel("X [m]");
ylabel("Y [m]");
% plot(t, Pos(:,1))
% hold on
% plot(t, Pos(:,2))
% plot(t, Pos(:,3))
