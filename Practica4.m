clc; clear; close all;

%**************************** Universidad de Cuenca ***********************
% *************************** Facultad de Ingeniería **********************
% Carrera: Telecomunicaciones
% Nombre: Gisella Uguña
% Teoría de Control 
%*************************************************************************
% -********************
R = 100;       % Resistencia (ohmios)
L = 0.1;       % Inductancia (henrios)
Cap = 1e-6;    % Capacitancia (faradios)
A = [-R/L -1/L; 1/Cap 0];
B = [1/L; 0];
C = [0 1];
 
D = 0;

%**************Parámetros*********
ts = 0.05;     
dt = 1e-5;         %div. tiempo 
tspan = 0:dt:ts;   % vector tiempo va de 0 a ts con incre de dt (evaluación de la entrada)
N = length(tspan);


% ******escalón************************
u = zeros(1, N);
u(tspan >= 0.018) = 5;      % de 0.018 s a 0.032 s vale 5 V
u(tspan >= 0.032) = 10;     % de 0.032 s a 0.045 s vale 10 V
 


% --- Inicialización ---
X = zeros(N, 2);         %vector estado (F/N estado del sistema en un instante de tiempo)
x0 = [0 0];


for k = 2:N
    [tk, Xk] = ode45(@(t,x) modelRLC(t, x, A, B, u(k-1)), ...  %tk vector tiempo interno, xk matriz, puntosintxVE
                     [tspan(k-1), tspan(k)], X(k-1,:));   %integra desde tspan(k-1), tspan(k)
    t(k) = tk(end);         %tiempo final de ode
    X(k,:) = Xk(end,:);        % Toma ultimo estado calculado de ode y guarda en fila K de X (N Condición inicial)
end

% ********Salida*******
y = (C * X.' + D * u).';

figure;
plot(tspan, y, 'LineWidth', 2);
hold on;  
plot(tspan, u, 'k--', 'LineWidth', 1.5);
grid on;
xlabel('Tiempo (s)');
ylabel('Voltaje en el capacitor (V)');
title('Respuesta del sistema a una señal arbitraria');

% --- Función del modelo ---
function dx = modelRLC(~, x, A, B, u)
    dx = A * x + B * u;
end

