close all
clear all
clc

ang = deg2rad(6-12.7);

room = [0, 0; 0, 26; 28, 26; 28, 0; 0, 0] * 0.3048

R = [cos(ang), -sin(ang); sin(ang), cos(ang)]

room = R*room'

room = room'

% data = csvread("still.csv");
% data = csvread("orientation_check.csv");
% data = csvread("rect1.csv");
data = csvread("rect2.csv");

figure(1)
plot(data(:,1), data(:,2), ".");
hold on;
plot(room(:,1), room(:,2))
axis equal;