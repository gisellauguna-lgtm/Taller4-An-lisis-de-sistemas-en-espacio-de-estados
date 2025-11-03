clc; clear; close all;

%**************************** Universidad de Cuenca ***********************
% *************************** Facultad de Ingeniería **********************
% Carrera: Telecomunicaciones
% Nombre: Gisella Uguña
% Teoría de Control 
%*************************************************************************

%% Parámetros del circuito
R = 100;       % Resistencia (ohmios)
L = 0.1;       % Inductancia (henrios)
Cap = 1e-6;    % Capacitancia (faradios)

%% Matrices de estado
A = [0 1;
    -1/(L*Cap) -R/L];   % Matriz A
B = [0;
     1/L];              % Matriz B
C = [1 0];              % Medimos el voltaje en el capacitor (x1)
D = 0;                  % No hay transferencia directa

%% Simulación
ts = 0.015;             % Tiempo de simulación
tspan = [0 ts];
u = 1;                  % Voltaje de entrada (escalón)
x0 = [0; 0];            % Condiciones iniciales (corriente y voltaje iniciales)

% Resolver ecuaciones diferenciales de estado
[t, X] = ode45(@(t,x) modelRLC(t, x, A, B, u), tspan, x0);

% Salida (voltaje en el capacitor)
y = C * X.' + D * u;


%% Gráfica
figure;
plot(t, y, 'LineWidth', 2);
grid on;
xlabel('Tiempo (s)');
ylabel('Voltaje en el capacitor (V)');
title('Respuesta del circuito RLC a una entrada de 1 V');

%% Función de estado
function dx = modelRLC(t, x, A, B, u)
    dx = A * x + B * u; % Ecuación de estado
end
