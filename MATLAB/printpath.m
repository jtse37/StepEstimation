close all
clear all
clc

ang = deg2rad(6-12.7); %rotation of room from magnetic north

room = [0, 0; 0, 26; 28, 26; 28, 0; 0, 0] * 0.3048; %room coordinates in feet and then converted to meters

R = [cos(ang), -sin(ang); sin(ang), cos(ang)]; %rotation matrix

room = (R*room')'; %rotate room coordinates

%create lines with many points between coordinates. Using complex numbers to represent 2d space
a = linspace(room(1,1)+room(1,2)*1i, room(2,1)+room(2,2)*1i, 100);
b = linspace(room(2,1)+room(2,2)*1i, room(3,1)+room(3,2)*1i, 100);
c = linspace(room(3,1)+room(3,2)*1i, room(4,1)+room(4,2)*1i, 100);
d = linspace(room(4,1)+room(4,2)*1i, room(5,1)+room(5,2)*1i, 100);

rect = [a b c d]; %combine lines into rectangle

rect = [real(rect); imag(rect)]; %split lines back into real coordinates 
rect = rect';


% data = csvread("still.csv");
% data = csvread("orientation_check.csv");
% data = csvread("rect1.csv");
data = csvread("rect2.csv");

data = unique(data, 'rows', 'stable'); %remove duplicated data points. Speeds up search

%plot estimation and true path
figure(1)
plot(data(:,1), data(:,2), ".");
hold on;
plot(rect(:,1), rect(:,2), "-");
axis equal;
xlim([-1 12]);
ylim([-2 10]);
legend("Estimated Path", "True Path", 'location', "best");
xlabel('X Position (North) [m]');
ylabel('Y Position (West) [m]');

%calculate deviation from true path
for i=1:length(data(:,1))
    dist(i) = 100000;
    for j=1:length(rect(:,1))
        temp = sqrt((data(i,1) - rect(j,1))^2 + (data(i,2) - rect(j,2))^2);
        if(temp<=dist(i))
            dist(i) = temp;
        end
    end
end

%plot deviation for each step. 
figure(2)
stem(dist);
legend("Error");
xlabel("Step Number");
ylabel("Position Error [m]");