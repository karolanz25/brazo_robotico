% Limpieza del entorno
clear; clc; close all;

% Longitudes de los eslabones (en metros)
l1 = 0.135;  
l2 = 0.11;
l3 = 0.11;

% ---- CONFIGURACIÓN DE LAS ARTICULACIONES (DH) ---- 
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
setFixedTransform(jnt2, dhparams(2,:), 'dh');
body2.Joint = jnt2;
addBody(robot, body2, 'body1');

% ---- Articulación 3 ----
body3 = rigidBody('body3');
jnt3 = rigidBodyJoint('jnt3','revolute');
setFixedTransform(jnt3, dhparams(3,:), 'dh');
body3.Joint = jnt3;
addBody(robot, body3, 'body2');

% ---- Mostrar detalles en consola ----
showdetails(robot)

% ---- CONFIGURACIÓN DE LA FIGURA 3D ----
fig = figure('Name', 'Simulación 3D y Traza de Trayectoria', 'Color', [0.15 0.15 0.15]);
ax = axes('Parent', fig);
hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
view(ax, 135, 25);
xlabel(ax, 'X (m)', 'Color', 'w'); 
ylabel(ax, 'Y (m)', 'Color', 'w'); 
zlabel(ax, 'Z (m)', 'Color', 'w');
title(ax, 'Simulación de Trayectoria en Efector Final', 'Color', 'w');
set(ax, 'Color', [0.2 0.2 0.2], 'XColor', 'w', 'YColor', 'w', 'ZColor', 'w');

lim = l1 + l2 + l3 + 0.05;
xlim(ax, [-lim lim]); ylim(ax, [-lim lim]); zlim(ax, [0 lim]);

% Marcador para el objetivo y los puntos de trayectoria del efector final
h_objetivo = plot3(ax, NaN, NaN, NaN, 'g*', 'MarkerSize', 12, 'LineWidth', 2);
h_puntos = plot3(ax, NaN, NaN, NaN, 'b.', 'MarkerSize', 8);

%% 1. DEFINICIÓN DE CONFIGURACIONES ARTICULARES

% A. Posición Inicial (q1=0, q2=0, q3=0) [Grados]
q_deg_in = [0; 0; 0];
q_inicial = [deg2rad(q_deg_in(1)); -1*deg2rad(q_deg_in(2)) - pi/2; deg2rad(q_deg_in(3))];

% B. Posición de Transporte (q1=-90, q2=45, q3=90) [Grados]
q_deg_tr = [-90; 45; 90];
q_transporte = [deg2rad(q_deg_tr(1)); -1*deg2rad(q_deg_tr(2)) - pi/2; deg2rad(q_deg_tr(3))];

% C. Posición Objetivo Cartesiana [m] (x=0, y=10cm=0.10m, z=0)
p_obj = [0; 0.15; 0]; 
set(h_objetivo, 'XData', p_obj(1), 'YData', p_obj(2), 'ZData', p_obj(3));

%% 2. CÁLCULO DE LA CINEMÁTICA INVERSA (IK)
ik = inverseKinematics('RigidBodyTree', robot);
weights = [0 0 0 1 1 1]; % Ponderación para priorizar posición cartesiana XYZ
tform_target = trvec2tform(p_obj'); 

% Resolver IK tomando la postura de transporte como aproximación inicial
[q_objetivo, info] = ik('body3', tform_target, weights, q_transporte);

if strcmp(info.Status, 'success') || info.PoseErrorNorm < 1e-2
    fprintf('¡Cinemática Inversa resuelta con éxito!\n');
else
    warning('Atención: La solución de IK no alcanzó convergencia exacta.');
end

%% 3. SIMULACIÓN Y TRAZADO DE TRAYECTORIA

pasos = 50;
pos_puntos = []; % Matriz para almacenar los puntos (X, Y, Z) del efector final
q_actual = q_inicial;

% --- TRAMO 1: Posición Inicial -> Posición de Transporte ---
fprintf('Moviendo de Posición Inicial a Transporte...\n');
[q_actual, pos_puntos] = animar_trayectoria(robot, q_actual, q_transporte, pasos, ax, h_puntos, pos_puntos);
pause(1);

% --- TRAMO 2: Posición de Transporte -> Posición Objetivo (IK) ---
fprintf('Moviendo de Transporte a Objetivo (x=0, y=0.1, z=0)...\n');
texto = sprintf('Theta1: %.2f \tTheta2: %.2f \tTheta3: %.2f \n', num2str(rad2deg(q_objetivo(1))), num2str(rad2deg(q_objetivo(2))), num2str(rad2deg(q_objetivo(3))));
fprintf(texto);
[q_actual, pos_puntos] = animar_trayectoria(robot, q_actual, q_objetivo, pasos, ax, h_puntos, pos_puntos);
pause(2);

% --- TRAMO 3: Retorno a Posición Inicial ---
fprintf('Regresando a Posición Inicial...\n');
[q_actual, pos_puntos] = animar_trayectoria(robot, q_actual, q_inicial, pasos, ax, h_puntos, pos_puntos);

%% ==========================================================
%% FUNCIÓN DE ANIMACIÓN E INTERPOLACIÓN CON DIBUJO DE TRAZA
%% ==========================================================
function [q_actual, pos_puntos] = animar_trayectoria(robot, q_inicio, q_destino, pasos, ax, h_puntos, pos_puntos)
    for step = 1:pasos
        t = step / pasos;
        factor_suave = (1.0 - cos(t * pi)) * 0.5; % Interpolación cosenoidal (anti-oscilación)
        
        q_interp = q_inicio + (q_destino - q_inicio) * factor_suave;
        
        % Dibujar el robot en el estado actual
        show(robot, q_interp, 'Parent', ax, 'PreservePlot', false, 'Frames', 'on');
        
        % Obtener la posición (X, Y, Z) del efector final ('body3')
        tform_efector = getTransform(robot, q_interp, 'body3');
        pos_efector = tform2trvec(tform_efector);
        
        % Guardar y actualizar los puntos rojos en pantalla
        pos_puntos = [pos_puntos; pos_efector];
        set(h_puntos, 'XData', pos_puntos(:,1), 'YData', pos_puntos(:,2), 'ZData', pos_puntos(:,3));
        
        drawnow;
        pause(0.02);
    end
    q_actual = q_destino;
end