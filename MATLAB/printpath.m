close all
clear all
clc

% data = csvread("still.csv");
% data = csvread("orientation_check.csv");
% data = csvread("pls.csv");
data = csvread("rect2.csv");

figure(1)
plot(data(:,1), data(:,2), ".");
%axis equal;