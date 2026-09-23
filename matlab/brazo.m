% Limpieza del entorno
clear; clc; close all;

% Longitudes de los eslabones
l1 = 0.135;  % metros
l2 = 0.11;
l3 = 0.11;

% ---- Configuración de las articulaciones ----
% ---- CINEMATICA DIRECTA ---- 
dhparams = [0        -pi/2    l1        0;
    l2       0        0         0;
    l3       0        0         0];

% Crear el modelo del robot
robot = rigidBodyTree('DataFormat','column','MaxNumBodies',3);


% ---- Articulación 1 ----
body1 = rigidBody('body1');
jnt1 = rigidBodyJoint('jnt1','revolute');
setFixedTransform(jnt1, dhparams(1,:), 'dh');
body1.Joint = jnt1;
addBody(robot, body1, 'base');

% ---- Articulación 2 ----
body2 = rigidBody('body2');
jnt2 = rigidBodyJoint('jnt2','revolute');
setFixedTransform(jnt2, dhparams(2,:), 'dh');  % θ=q2 - π/2, d=0, a=l2, α=0
body2.Joint = jnt2;
addBody(robot, body2, 'body1');

% ---- Articulación 3 ----
body3 = rigidBody('body3');
jnt3 = rigidBodyJoint('jnt3','revolute');
setFixedTransform(jnt3, dhparams(3,:), 'dh');
body3.Joint = jnt3;
addBody(robot, body3, 'body2');

% ---- Mostrar robot ----
showdetails(robot)

figure('Name', 'Configuración del Robot');
view(3);  % Establece la vista en 3D
lim = l1 + l2 + l3 + 0.05;
axis([-lim lim -lim lim 0 lim]);  % Ajusta los límites de los ejes según las dimensiones de tu robot
% axis auto;
hold on;
grid on;
xlabel('X');
ylabel('Y');
zlabel('Z');
title('Brazo Robotico');
%lim = l1 + l2 + l3 + 0.05;
%xlim(ax, [-lim lim]); ylim(ax, [-lim lim]); zlim(ax, [0 lim]);


% Dibujar estado inicial
% ---- Configuración de las articulaciones ----
% Cambiar estos valores libremente
q = [0; 0; 0]; % -90, 45, 90
q_inicial = [deg2rad(q(1)); -1*deg2rad(q(2)) - pi/2; deg2rad(q(3))];

show(robot, q_inicial, 'Frames', 'on', 'PreservePlot', false);

% Postura de Transporte (-90°, 45°, 90°)
q_transporte = [-90; 45; 90]; % -90, 45, 90
q_inicial = [deg2rad(q_transporte(1)); -1*deg2rad(q_transporte(2)) - pi/2; deg2rad(q_transporte(3))];

% Posicion Objetivo (x, y, z)
p_obj = [0; 10; 0]; % x=0, y=10, z=0
