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

% Transformação Base -> Posição da Câmera
Tb_pc = transl(0, -0.603, 0);

% Transformação Posição da Câmera -> Base
Rb_pc = SE3(Tb_pc).R;
pb_pc = SE3(Tb_pc).t;

Tb_pc_inv = [Rb_pc.'  -Rb_pc.'*pb_pc;
              0 0 0  1];

% Transformação Posição da Câmera -> Frame 0
KG3UL.base = Tb_pc_inv * trotx(pi);

% Transformação Elo 7 -> Efetuador
KG3UL.tool = transl(0, 0, 0);

theta = [deg2rad(90) deg2rad(15) deg2rad(180) deg2rad(-130) 0 deg2rad(55) 0];

T = KG3UL.fkine(theta);

% Plot
KG3UL.plot(theta);
KG3UL.teach(theta);

