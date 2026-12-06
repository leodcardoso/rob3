%% Trabalho 3 - Robótica
% Item (c): Trajetória frontal das pernas com polinômio de 5º grau
%
% Convenção do referencial (definida no item a):
%   X: lateral (esquerda/direita)
%   Y: longitudinal, positivo para frente
%   Z: vertical, positivo para cima
%
% A trajetória é definida para a extremidade de cada perna (ponto final
% da cadeia cinemática). No item (e), esses pontos serão utilizados como
% entrada da cinemática inversa numérica.
%
% Observação: o enunciado não fornece comprimento do passo, altura de
% elevação nem período. Os valores abaixo são parâmetros iniciais de
% projeto e podem ser ajustados.

clear;
clc;
close all;

%% 1. Parâmetros geométricos do robô
L1 = 0.5;                 % Comprimento da coxa (m)
L2 = 0.5;                 % Comprimento da canela (m)
distancia_quadris = 0.3;  % Distância entre os quadris (m)

x_quadril_E = -distancia_quadris/2;
x_quadril_D =  distancia_quadris/2;

%% 2. Parâmetros da caminhada frontal
comprimento_passo = 0.20; % Deslocamento longitudinal de uma passada (m)
altura_elevacao = 0.08;   % Altura máxima de elevação da extremidade (m)
periodo = 2.0;            % Período completo de um ciclo (s)

% Para simplificar, balanço e apoio ocupam metade do ciclo cada.
tempo_balanco = periodo/2;
tempo_apoio = periodo - tempo_balanco;

% O ponto terminal fica a 0,95 m abaixo do referencial do quadril durante
% o apoio. Isso deixa margem para o deslocamento longitudinal sem exigir
% que a perna ultrapasse seu alcance máximo de L1 + L2.
z_referencia = -(L1 + L2) + 0.05;  % -0,95 m

%% 3. Vetor de tempo
passo_tempo = 0.01;                % Resolução temporal (s)
tempo_total = 2 * periodo;         % Simula dois ciclos completos
t = 0:passo_tempo:tempo_total;
N = numel(t);

%% 4. Alocação das matrizes de posição
% Cada coluna contém [X; Y; Z] da extremidade em um instante.
P_E = zeros(3, N);
P_D = zeros(3, N);

%% 5. Cálculo das trajetórias das duas pernas
for k = 1:N
    % Perna esquerda inicia na fase de balanço.
    P_E(:, k) = trajetoria_perna_frontal( ...
        t(k), 0, periodo, tempo_balanco, tempo_apoio, ...
        comprimento_passo, altura_elevacao, z_referencia, x_quadril_E);

    % Perna direita possui defasagem de meio período em relação à esquerda.
    P_D(:, k) = trajetoria_perna_frontal( ...
        t(k), periodo/2, periodo, tempo_balanco, tempo_apoio, ...
        comprimento_passo, altura_elevacao, z_referencia, x_quadril_D);
end

%% 6. Verificação do alcance geométrico
% Como X da extremidade coincide com X do respectivo quadril, a distância
% entre quadril e extremidade é calculada pelos componentes Y e Z.
raio_E = sqrt(P_E(2,:).^2 + P_E(3,:).^2);
raio_D = sqrt(P_D(2,:).^2 + P_D(3,:).^2);
alcance_maximo = L1 + L2;

fprintf('Alcance máximo de cada perna: %.3f m\n', alcance_maximo);
fprintf('Maior distância solicitada - perna esquerda: %.4f m\n', max(raio_E));
fprintf('Maior distância solicitada - perna direita:   %.4f m\n', max(raio_D));

if max([raio_E, raio_D]) > alcance_maximo + 1e-9
    warning(['Há pontos da trajetória fora do alcance máximo. ', ...
             'Reduza o passo ou ajuste a altura de referência.']);
else
    fprintf('Verificação de alcance: todos os pontos estão dentro do alcance.\n');
end

%% 7. Gráfico tridimensional das trajetórias
figure('Name', 'Trajetória frontal - 3D', 'Color', 'w');
plot3(P_E(1,:), P_E(2,:), P_E(3,:), 'b', 'LineWidth', 1.8);
hold on;
plot3(P_D(1,:), P_D(2,:), P_D(3,:), 'r', 'LineWidth', 1.8);
plot3(x_quadril_E, 0, 0, 'bo', 'MarkerFaceColor', 'b');
plot3(x_quadril_D, 0, 0, 'ro', 'MarkerFaceColor', 'r');
grid on;
axis equal;
xlabel('X - lateral (m)');
ylabel('Y - frente (m)');
zlabel('Z - vertical (m)');
title('Trajetórias frontais das extremidades das pernas');
legend('Perna esquerda', 'Perna direita', ...
       'Quadril esquerdo', 'Quadril direito', 'Location', 'best');
view(35, 25);

%% 8. Gráficos das coordenadas em função do tempo
figure('Name', 'Trajetórias frontais - coordenadas', 'Color', 'w');

subplot(2,1,1);
plot(t, P_E(2,:), 'b', 'LineWidth', 1.5);
hold on;
plot(t, P_D(2,:), 'r--', 'LineWidth', 1.5);
grid on;
xlabel('Tempo (s)');
ylabel('Y (m)');
title('Movimento longitudinal das extremidades');
legend('Perna esquerda', 'Perna direita', 'Location', 'best');

subplot(2,1,2);
plot(t, P_E(3,:), 'b', 'LineWidth', 1.5);
hold on;
plot(t, P_D(3,:), 'r--', 'LineWidth', 1.5);
grid on;
xlabel('Tempo (s)');
ylabel('Z (m)');
title('Elevação das extremidades durante o balanço');
legend('Perna esquerda', 'Perna direita', 'Location', 'best');

%% 9. Gráfico do caminho de uma passada no plano Y-Z
% Mostra uma passada da perna esquerda, desde a posição recuada,
% passando pela elevação, até a posição avançada.
figure('Name', 'Passada frontal no plano Y-Z', 'Color', 'w');
plot(P_E(2,1:round(tempo_balanco/passo_tempo)+1), ...
     P_E(3,1:round(tempo_balanco/passo_tempo)+1), ...
     'b', 'LineWidth', 2);
grid on;
axis equal;
xlabel('Y - frente (m)');
ylabel('Z - vertical (m)');
title('Trajetória de balanço da perna esquerda');

%% Funções locais
function p = trajetoria_perna_frontal(t, defasagem, T, Ts, Ta, S, H, z0, x)
% TRAJETORIA_PERNA_FRONTAL Calcula a posição [X;Y;Z] da extremidade.
%
% Entradas:
%   t          - instante de tempo (s)
%   defasagem  - atraso de fase da perna (s)
%   T          - período total do ciclo (s)
%   Ts         - duração da fase de balanço (s)
%   Ta         - duração da fase de apoio (s)
%   S          - comprimento do passo (m)
%   H          - altura de elevação (m)
%   z0         - coordenada vertical durante o apoio (m)
%   x          - coordenada lateral do quadril (m)
%
% Saída:
%   p          - posição cartesiana [X;Y;Z] (m)

    % Fase local no intervalo [0,T).
    tau = mod(t + defasagem, T);

    if tau < Ts
        %% Fase de balanço: mover a extremidade para frente e elevá-la.
        u = tau / Ts;

        % Movimento longitudinal: -S/2 até +S/2.
        y = -S/2 + S * polinomio_quintico(u);

        % Movimento vertical em duas partes:
        % primeira metade: subir de z0 até z0+H;
        % segunda metade: descer de z0+H até z0.
        if u <= 0.5
            elevacao = polinomio_quintico(2*u);
        else
            elevacao = 1 - polinomio_quintico(2*u - 1);
        end

        z = z0 + H * elevacao;

    else
        %% Fase de apoio: retorno relativo para trás, sem elevação.
        u = (tau - Ts) / Ta;

        % Movimento longitudinal: +S/2 até -S/2.
        y = S/2 - S * polinomio_quintico(u);
        z = z0;
    end

    % A coordenada lateral permanece alinhada ao quadril nesta etapa.
    p = [x; y; z];
end

function s = polinomio_quintico(u)
% POLINOMIO_QUINTICO Lei de movimento de quinto grau normalizada.
% Garante s(0)=0, s(1)=1 e velocidade/aceleração nulas nos extremos.
    u = min(max(u, 0), 1);
    s = 10*u.^3 - 15*u.^4 + 6*u.^5;
end
