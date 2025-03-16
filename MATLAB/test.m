close all
clear all
clc

dT = (1/100); 


biasData = csvread("still.csv");

AbiasData = [biasData(:,1) biasData(:,2) biasData(:,3)];

Abias = mean(AbiasData)

% data = csvread("still.csv");
% data = csvread("orientation_check.csv");
data = csvread("rect_norotate_3.csv");

A = [data(:,1) data(:,2) data(:,3)];
Arot = A;
% for i = 1:100
%     Abias = Abias + A(i,:);
% end
% Abias/100

A = A - Abias;

E = [data(:,4) data(:,5) data(:,6)];
E = E  * pi / 180.0;

P = [data(:,7) data(:,8) data(:,9)];

for i = 1:length(A(:,1))
    phi = deg2rad(E(i,1));
    theta = deg2rad(E(i,2));
    psi = deg2rad(E(i,3));

    R = [cos(theta) * cos(psi), cos(theta) * sin(psi), -sin(theta),
    sin(phi) * sin(theta) * cos(psi) - cos(phi) * sin(psi), sin(phi) * sin(theta) * sin(psi) + cos(phi) * cos(psi), sin(phi) * cos(theta),
    cos(phi) * sin(theta) * cos(psi) + sin(phi) * sin(psi), cos(phi) * sin(theta) * sin(psi) - sin(phi) * cos(psi), cos(phi) * cos(theta)];

    

    Arot(i,:) = (R * A(i, :)')';
end

t = 0:dT:(length(data(:,1))-1)*dT;
% figure(1)
% plot3(A(:,1), A(:,2), A(:,3), ".");
figure(1)
plot(t, A(:,3), ".")

legend("z")

figure(2)
plot3(Arot(:,1), Arot(:,2), Arot(:,3), ".");

figure(3)
plot3(P(:,1), P(:,2), P(:,3), ".");

V = cumtrapz(dT, Arot, 1);

figure(4)
plot(t, V(:,1))
hold on
plot(t, V(:,2))
plot(t, V(:,3))
legend("x", "y", "z")

Pos = cumtrapz(dT, V, 1);

figure(5)
plot3(Pos(:,1), Pos(:,2), Pos(:,3), ".");
% plot(t, Pos(:,1))
% hold on
% plot(t, Pos(:,2))
% plot(t, Pos(:,3))


figure(6)
plot(t, E(:,1)*180/pi)
hold on
plot(t, E(:,2)*180/pi)
plot(t, E(:,3)*180/pi)
legend("roll", "pitch", "yaw")