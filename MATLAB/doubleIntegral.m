close all
clear all
clc

dT = (1/100); %100hz timestep

%load and process bias data
biasData = csvread("still.csv");
AbiasData = [biasData(:,1) biasData(:,2) biasData(:,3)];
Abias = mean(AbiasData)

% data = csvread("still.csv");
% data = csvread("orientation_check.csv");
data = csvread("rect_norotate_3.csv");

A = [data(:,1) data(:,2) data(:,3)];%Linear acceleration data
Arot = A;

A = A - Abias; %comment out to use raw data (no bias removal)

E = [data(:,4) data(:,5) data(:,6)];%euler angle data

P = [data(:,7) data(:,8) data(:,9)]; %stm32 position estimate data

for i = 1:length(A(:,1))
    %convert angles to radians
    phi = deg2rad(E(i,1));
    theta = deg2rad(E(i,2));
    psi = deg2rad(E(i,3));

    %create rotation matrix
    R = [cos(theta) * cos(psi), cos(theta) * sin(psi), -sin(theta),
    sin(phi) * sin(theta) * cos(psi) - cos(phi) * sin(psi), sin(phi) * sin(theta) * sin(psi) + cos(phi) * cos(psi), sin(phi) * cos(theta),
    cos(phi) * sin(theta) * cos(psi) + sin(phi) * sin(psi), cos(phi) * sin(theta) * sin(psi) - sin(phi) * cos(psi), cos(phi) * cos(theta)];

    %apply rotation matrix
    Arot(i,:) = (R * A(i, :)')';
end

%create timestep array
t = 0:dT:(length(data(:,1))-1)*dT;

%raw acceleration data
figure(1)
plot3(A(:,1), A(:,2), A(:,3), ".");
xlabel("X [m/s^2]");
ylabel("Y [m/s^2]");
zlabel("Z [m/s^2]");

%z acceleration data
% figure(1)
% plot(t, A(:,3), ".")
% legend("z")

%rotated acceleration data
figure(2)
plot3(Arot(:,1), Arot(:,2), Arot(:,3), ".");
xlabel("X [m/s^2]");
ylabel("Y [m/s^2]");
zlabel("Z [m/s^2]");

%stm32 position estimates
figure(3)
plot3(P(:,1), P(:,2), P(:,3), ".");
xlabel("X [m]");
ylabel("Y [m]");
zlabel("Z [m]");

%integrate acceleration to get velocity
V = cumtrapz(dT, Arot, 1);

%velocity estimates
figure(4)
plot(t, V(:,1));
hold on
plot(t, V(:,2));
plot(t, V(:,3));
xlabel("Time [s]");
ylabel("Velocity [m/s]");
legend("x", "y", "z");

%integral velocity to get position
Pos = cumtrapz(dT, V, 1);

% matlab position estimates
figure(5)
plot3(Pos(:,1), Pos(:,2), Pos(:,3), ".");
xlabel("X [m]");
ylabel("Y [m]");
zlabel("Z [m]");

%euler angles
figure(6)
plot(t, E(:,1));
hold on;
plot(t, E(:,2));
plot(t, E(:,3));
xlabel("Time [s]");
ylabel("Angle [deg]");
legend("roll", "pitch", "yaw")