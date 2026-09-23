clc; clear all; close all;
%% CINEMÁTICA DIRECTA E INVERSA PARA BRAZO ROBÓTICO
% Compatible con Servomotores de 0° a 180° (Escala física con neutro en 90°)
clear; clc; close all;

%% 1. PARÁMETROS DENAVIT-HARTENBERG (D-H) Y CONFIGURACIÓN

Lb = 0.12;
L1 = 0.075;
L2 = 0.11;
L3 = 0.03;
Lg = 0.095;

% Entrada: Ángulos reales deseados en los servos (0° a 180°)
q_servos_entrada = [90; 45; 120; 90; 90]; % [grados]

% Entrada: Coordenadas objetivo (X, Y, Z) a alcanzar
pos_objetivo = [0.18, 0.1, 0.01]; % [X, Y, Z] en metros


% -------------------------------------------------------------------
% CINEMATICA DIRECTA
% -------------------------------------------------------------------
% Tabla DH Estándar: [a (m), alpha (rad), d (m), theta_offset (rad)]
%           a        alpha    d         theta
%           Tx       Rx       Tz        Rz
dh_params = [
    0      pi/2      Lb       0;   % Base
    L1      0        0.00     0;   % Hombro
    L2      0        0.00     0;   % Codo
    L3      pi/2     0.00     0;   % Muñeca
    Lg      pi       0.00     0    % Pinza
    ];

numGDL = size(dh_params, 1);

%% 2. CONSTRUCCIÓN DEL ARBOL DE CUERPOS RÍGIDOS (RigidBodyTree)
robot = rigidBodyTree('DataFormat', 'column', 'MaxNumBodies', numGDL);

% Límites articulares D-H: Mapean el rango del servo [0°, 180°] a [-90°, +90°]
min_dh_rad = deg2rad(0); 
max_dh_rad = deg2rad(180);

parentName = 'base';
for i = 1:numGDL
    bodyName = sprintf('link%d', i);
    jointName = sprintf('joint%d', i);
    
    body = rigidBody(bodyName);
    joint = rigidBodyJoint(jointName, 'revolute');
    
    % Asignar transformación D-H
    setFixedTransform(joint, dh_params(i, :), 'dh');
    
    % Restringir límites en el modelo matemático
    joint.PositionLimits = [min_dh_rad, max_dh_rad];
    
    body.Joint = joint;
    addBody(robot, body, parentName);
    parentName = bodyName;
end

endEffector = sprintf('link%d', numGDL);

%% 3. CINEMÁTICA DIRECTA (FK)

% Conversión: Servo (0°..180°) -> D-H (-90°..+90°) -> Radianes
q_dh_rad_fk = deg2rad(q_servos_entrada );

% Obtener Matriz de Transformación Homogénea del Efector Final
T_efector = getTransform(robot, q_dh_rad_fk, endEffector);
pos_calculada = T_efector(1:3, 4)'; % Extraer [X, Y, Z] en metros

fprintf('================ CINEMÁTICA DIRECTA ================\n');
fprintf('Ángulos de entrada en servos (°): [%s]\n', num2str(q_servos_entrada'));
fprintf('Posición resultante [X, Y, Z] (m): [%.4f, %.4f, %.4f]\n\n', pos_calculada);

% 6. Graficar
figure('Name', sprintf('Simulación de Brazo Robótico (%d GDL)', numGDL));
show(robot, q_dh_rad_fk, 'Visuals', 'on', 'Collisions', 'off');
title(sprintf('Brazo Robótico de %d Grados de Libertad', numGDL));
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
grid on;
axis auto; % Ajusta los ejes automáticamente según el tamaño del robot
view(100, 30);


%% 4. CINEMÁTICA INVERSA (IK)

% Configurar el solucionador GIK (Generalized Inverse Kinematics)
gik = generalizedInverseKinematics('RigidBodyTree', robot, ...
    'ConstraintInputs', {'position', 'jointbound'});

% Definir restricción de posición
posConstraint = constraintPositionTarget(endEffector);
posConstraint.TargetPosition = pos_objetivo;
posConstraint.Weights = 1;

% Definir restricción de límites articulares
jointConstraint = constraintJointBounds(robot);

% Estimación inicial centrada a 90° (deg2rad(90) = pi/2 rad)
initialGuess = deg2rad(ones(numGDL, 1) * 90);

% Resolver IK
[q_sol_dh_rad, solutionInfo] = gik(initialGuess, posConstraint, jointConstraint);

% Conversión: Solución D-H (Radianes) -> Servo (0° a 180°)
q_servos_solucion = rad2deg(q_sol_dh_rad);

% Asegurar que la solución esté estrictamente en el rango positivo [0°, 180°]
q_servos_solucion = max(0, min(180, q_servos_solucion));

fprintf('================ CINEMÁTICA INVERSA ================\n');
fprintf('Posición Objetivo [X, Y, Z] (m): [%.4f, %.4f, %.4f]\n', pos_objetivo);
fprintf('Estado de la solución: %s\n', solutionInfo.Status);
fprintf('Ángulos resultantes para enviar a los Servos (0° a 180°):\n');
for i = 1:numGDL
    fprintf('  Servo %d: %6.2f°\n', i, q_servos_solucion(i));
end

% 6. Graficar
figure('Name', sprintf('Simulación de Brazo Robótico (%d GDL)', numGDL));
show(robot, q_sol_dh_rad, 'Visuals', 'on', 'Collisions', 'off');
hold on;
plot3(pos_objetivo(1), pos_objetivo(2), pos_objetivo(3), ...
    'r*', 'MarkerSize', 12, 'LineWidth', 2);
title(sprintf('Brazo Robótico de %d Grados de Libertad', numGDL));
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
grid on;
axis auto; % Ajusta los ejes automáticamente según el tamaño del robot
%legend('Estructura Brazo', 'Objetivo (X,Y,Z)');
view(100, 30);