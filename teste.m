clear; clc; close all;

%========================================================================
% Manipulador
%========================================================================

% Definição dos elos (DH clássico)
L(1) = Link('d', -0.2848, 'a', 0, 'alpha', pi/2, 'offset', 0);
L(2) = Link('d', -0.0118, 'a', 0, 'alpha', pi/2, 'offset', pi);
L(3) = Link('d', -0.4208, 'a', 0, 'alpha', pi/2, 'offset', pi);
L(4) = Link('d', -0.0128, 'a', 0, 'alpha', pi/2, 'offset', pi);
L(5) = Link('d', -0.3143, 'a', 0, 'alpha', pi/2, 'offset', pi);
L(6) = Link('d', 0, 'a', 0, 'alpha', pi/2, 'offset', pi);
L(7) = Link('d', -0.3574, 'a', 0, 'alpha', pi, 'offset', pi);

% Criação do robô
KG3UL = SerialLink(L, 'name', 'KG3UL');

KG3UL_ctrl = KG3UL; % Manipulador usado no controlador 
KG3UL_cam = KG3UL; % Manipulador usado na camera

% Transformação Base -> Câmera
Tb_pc = transl(0, -0.603, 0);

% Transformação Posição da Câmera -> Base
Rb_pc = SE3(Tb_pc).R;
pb_pc = SE3(Tb_pc).t;

Tb_pc_inv = [Rb_pc.'  -Rb_pc.'*pb_pc;
              0 0 0  1];

% Transformação Posição da Câmera -> Frame 0
KG3UL_ctrl.base = Tb_pc_inv;
KG3UL_cam.base = Tb_pc_inv * troty(pi/3);

% Transformação Elo 7 -> Câmera
KG3UL_ctrl.tool = transl(0, 0, 0);
KG3UL_cam.tool = transl(0, 0, 0);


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

%======================================================================
% Controle Cinemático
%======================================================================
% Parâmetros
theta0 = [deg2rad(90) deg2rad(15) deg2rad(180) deg2rad(-130) 0 deg2rad(55) 0];
theta = zeros(length(t), length(theta0));
dtheta = zeros(length(t), length(theta0));
p_ctrl = zeros(length(t), 3); 
p_cam = zeros(length(t), 3);
dt = t(2) - t(1);
jf = [1 0 0 0 0 0 0;
      0 1 0 0 0 0 0;
      0 0 0 0 0 0 0;
      0 0 0 1 0 0 0;
      0 0 0 0 0 0 0;
      0 0 0 0 0 1 0;
      0 0 0 0 0 0 0]; % Para desconciderar as velocidasdes das juntas 3, 5 e 7

df = 0.004; % distancia focal em metros
fe = 200000; % fator de escala em pixels/metro

fp = df * fe; % distancia focal em pixels

Oc = [320 240]; % origem do plano da imagem na tela

z0 = 0.4338;

s_ctrl = zeros(2, length(t));
s_cam = zeros(2, length(t));

sd = xcd;
dsd = dxcd;

K = 30;
e = zeros(2, length(t));

for i = 1:length(t)
    if i == 1
        theta(i,:) = theta0;
    end

    % Para o controle
    % Coletanto os valores de x(t)
    T_ctrl = KG3UL_ctrl.fkine(theta(i,:));
    p_ctrl(i,:) = T_ctrl.t';
    
    % Transformando de metros para pixels
    x_n_ctrl = p_ctrl(i,1) / z0;
    y_n_ctrl = p_ctrl(i,2) / z0;

    s_ctrl(:,i) = [fp * x_n_ctrl + Oc(1);
              fp * y_n_ctrl + Oc(2)];

    Ls = [-fp/z0  0  x_n_ctrl   x_n_ctrl*y_n_ctrl  -(1+x_n_ctrl^2)  y_n_ctrl;
           0  -fp/z0  y_n_ctrl  1+y_n_ctrl^2  -x_n_ctrl*y_n_ctrl  -x_n_ctrl];

    J = KG3UL_ctrl.jacob0(theta(i,:));

    % Controle
    e(:,i) = sd(:,i) - s_ctrl(:,i);
    
    u =  pinv(Ls * J) * (-dsd(:,i) - K*e(:,i));

    if i < length(t)
        dtheta(i,:) = jf * u;
        theta(i+1,:) = theta(i,:) + dtheta(i,:) * dt;
    end

    % Para a camera
    % Coletanto os valores de x(t)
    T_cam = KG3UL_cam.fkine(theta(i,:));
    p_cam(i,:) = T_cam.t';
    
    % Transformando de metros para pixels
    x_n_cam = p_cam(i,1) / z0;
    y_n_cam = p_cam(i,2) / z0;

    s_cam(:,i) = [fp * x_n_cam + Oc(1);
              fp * y_n_cam + Oc(2)];
end

%subplot(3,2,1);
%plot(t, theta, 'LineWidth', 1.5);
%grid on;
%ylabel('Ângulo (rad)');
%num_juntas = size(theta, 2);
%legend(arrayfun(@(x) sprintf('Junta %d', x), 1:num_juntas, 'UniformOutput', false));

%subplot(3,2,2);
%plot(t, dtheta, 'LineWidth', 1.5);
%grid on;
%ylabel('Valocidade Ângular (rad/s)');
%num_juntas = size(dtheta, 2);
%legend(arrayfun(@(x) sprintf('Junta %d', x), 1:num_juntas, 'UniformOutput', false));

%subplot(3,2,3);
figure('Position', [100, 100, 800, 400]);
plot(t, s_cam, 'LineWidth', 1.5);
grid on;
ylabel('Erro de Posição (pixels)');
xlabel('Tempo (s)');
legend('x', 'y');

%subplot(3,2,4);
%plot(sd(1,:), sd(2,:), 'LineWidth', 1.5);
%grid on;
%ylabel('Posição Desejada (pixels)');
%legend('x', 'y');

%subplot(3,2,5);
%plot(t, e, 'LineWidth', 1.5);
%grid on;
%ylabel('Erro de Posição (pixels)');
%legend('x', 'y');
%xlabel('Tempo (s)');

%subplot(3,2,6);
%plot(t, dsd, 'LineWidth', 1.5);
%grid on;
%ylabel('Velocidade (pixels/s)');
%legend('x', 'y');
%xlabel('Tempo (s)');
