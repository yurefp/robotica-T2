clear; clc; close all;

%========================================================================
% Tragetória
%========================================================================
tf = 50;
pps = 200;
t = linspace(0, tf, tf*pps);

wn = 0.5;

xcd = [360 - 30*cos(wn*t) - 30*cos(1.5*wn*t) - 10*cos(2*wn*t);
       150 - 20*cos(wn*t + 1.6) - 20*cos(1.5*wn*t + 1.6) - 10*cos(2*wn*t + 1.6)];

dxcd = [30*wn*sin(wn*t) + 45*wn*sin(1.5*wn*t) + 20*wn*sin(2*wn*t);
        20*wn*sin(wn*t + 1.6) + 30*wn*sin(1.5*wn*t + 1.6) + 20*wn*sin(2*wn*t + 1.6)];

figure('Position', [100, 100, 800, 400]);
%figure;
%subplot(2,1,1);
plot(t, dxcd, 'LineWidth', 1.5');
legend('x', 'y');
xlabel('Tempo (s)');
ylabel('Velocidade (pixels/s)');
grid on;

%subplot(2,1,2);
%plot(t, dxcd, 'LineWidth', 1.5');
%legend('x', 'y');
%grid on;

