%% ========================================================================
%  CÁLCULO DO CONTROLADOR LQI DISCRETO - TWIP (5 Estados + 2 Integradores)
% =========================================================================
clear; clc;

% 1. Matrizes Contínuas (A Planta Física que o Simulink vai ler)
% Vetor de estados: x = [theta_b, dot_theta_b, alpha, dot_alpha, dot_x]'
A = [0,       1,      0,      0,       0;
     198.03, -28.77,  0,      0,       898.93;
     0,       0,      0,      1,       0;
     0,       0,      0,     -53.08,   0;
    -9.22,    2.18,   0,      0,      -68.19];

B = [0,       0;
    -70.50,  -70.50;
     0,       0;
     50.46,  -50.46;
     5.35,    5.35];

% Matrizes C e D (Extraindo as saídas: arfagem e guinada)
C = [1, 0, 0, 0, 0;   
     0, 0, 1, 0, 0];  

D = [0, 0; 
     0, 0];

% Sistema contínuo
sys_c = ss(A, B, C, D);

%% 2. Discretização pelo método de Tustin (Para o Arduino a 100 Hz)
Ts = 0.01; 
sys_d = c2d(sys_c, Ts, 'tustin'); 

% Salvando as matrizes discretas caso queiram inspecionar
Ad = sys_d.A;
Bd = sys_d.B;

%% 3. Matrizes de Ponderação LQR (Regra de Bryson Normalizada)
% Ordem da diagonal: [theta_b, dot_theta_b, alpha, dot_alpha, dot_x, zeta_theta, zeta_alpha]
Q = diag([1000, 10, 100, 10, 20, 50, 50]);

% Esforço de controle (Estratégia de Controle Barato para atuadores +-6V)
R = diag([1, 1]); 
%% 4. Cálculo dos Ganhos Ótimos Discretos usando a função LQI
% A função "lqi" do MATLAB agrupa o modelo discreto e soluciona a DARE automaticamente.
[K_a, P, E] = lqi(sys_d, Q, R);

% A matriz K_a retorna como [K, K_i_matlab]. 
% Como na nossa equação (Eq. da Lei de Controle) usamos a notação u = -K*X + Ki*zeta, 
% nós invertemos o sinal da parte integral separada pelo MATLAB:
K  = K_a(:, 1:5);   % Ganhos de realimentação dos 5 estados dinâmicos
Ki = -K_a(:, 6:7);  % Ganhos da ação integral sobre os 2 erros

%% 5. Exibição dos resultados no Console
disp('== MATRIZES DE GANHOS PARA EMBARCAR NO ARDUINO ==');
disp('Matriz de Ganho Proporcional K (2x5):');
disp(K);

disp('Matriz de Ganho Integral Ki (2x2):');
disp(Ki);