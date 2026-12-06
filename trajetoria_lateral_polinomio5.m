%% Trabalho 3 - Robotica
% Item (d): Trajetoria lateral das pernas com polinomio de 5o grau
%
% Convencao do referencial (definida no item a):
%   X: lateral (positivo para a direita)
%   Y: longitudinal (positivo para frente)
%   Z: vertical (positivo para cima)
%
% A trajetoria e definida para a extremidade de cada perna, em relacao
% ao referencial central do quadril. No item (e), esses pontos poderao
% ser utilizados como entrada da cinemática inversa numerica.
%
% Nesta proposta, cada extremidade realiza um deslocamento lateral
% relativo ao seu quadril durante o balanco e retorna durante o apoio.
% As pernas ficam defasadas em meio periodo.
%
% Observacao: o enunciado nao especifica comprimento do passo lateral,
% altura de elevacao ou periodo. Os valores abaixo sao parametros
% iniciais de projeto e podem ser ajustados.

clear;
clc;
close all;

%% 1. Parametros geometricos do robo
L1 = 0.5;                 % Comprimento da coxa (m)
L2 = 0.5;                 % Comprimento da canela (m)
distancia_quadris = 0.3;  % Distancia entre os quadris (m)

x_quadril_E = -distancia_quadris/2;
x_quadril_D =  distancia_quadris/2;

%% 2. Parametros da caminhada lateral
comprimento_passo_lateral = 0.20; % Deslocamento lateral total (m)
altura_elevacao = 0.08;           % Altura maxima de elevacao (m)
periodo = 2.0;                    % Periodo completo de um ciclo (s)

% Para simplificar, balanco e apoio ocupam metade do ciclo.
tempo_balanco = periodo/2;
tempo_apoio = periodo - tempo_balanco;

% A extremidade fica 0.95 m abaixo do referencial do quadril durante
% o apoio, deixando margem para o deslocamento lateral.
z_referencia = -(L1 + L2) + 0.05;  % -0.95 m

%% 3. Vetor de tempo
passo_tempo = 0.01;       % Resolucao temporal (s)
tempo_total = 2 * periodo; % Simula dois ciclos completos
t = 0:passo_tempo:tempo_total;
N = numel(t);

%% 4. Alocacao das matrizes de posicao
% Cada coluna contem [X; Y; Z] da extremidade em um instante.
P_E = zeros(3, N);
P_D = zeros(3, N);

%% 5. Calculo das trajetorias das duas pernas
for k = 1:N
    % Perna esquerda inicia na fase de balanco.
    P_E(:, k) = trajetoria_perna_lateral( ...
        t(k), 0, periodo, tempo_balanco, tempo_apoio, ...
        comprimento_passo_lateral, altura_elevacao, ...
        z_referencia, x_quadril_E);

    % Perna direita possui defasagem de meio periodo.
    P_D(:, k) = trajetoria_perna_lateral( ...
        t(k), periodo/2, periodo, tempo_balanco, tempo_apoio, ...
        comprimento_passo_lateral, altura_elevacao, ...
        z_referencia, x_quadril_D);
end

%% 6. Verificacao do alcance geometrico
% Como Y permanece igual a zero, a distancia entre o quadril e a
% extremidade depende do deslocamento relativo em X e da coordenada Z.
dx_E = P_E(1,:) - x_quadril_E;
dx_D = P_D(1,:) - x_quadril_D;

raio_E = sqrt(dx_E.^2 + P_E(3,:).^2);
raio_D = sqrt(dx_D.^2 + P_D(3,:).^2);
alcance_maximo = L1 + L2;

fprintf('Alcance maximo de cada perna: %.3f m\n', alcance_maximo);
fprintf('Maior distancia solicitada - perna esquerda: %.4f m\n', max(raio_E));
fprintf('Maior distancia solicitada - perna direita:   %.4f m\n', max(raio_D));

if max([raio_E, raio_D]) > alcance_maximo + 1e-9
    warning(['Ha pontos da trajetoria fora do alcance maximo. ', ...
             'Reduza o passo lateral ou ajuste a altura de referencia.']);
else
    fprintf('Verificacao de alcance: todos os pontos estao dentro do alcance.\n');
end

% Verifica se as extremidades permanecem em lados opostos e nao se cruzam.
separacao_lateral = P_D(1,:) - P_E(1,:);
fprintf('Menor separacao lateral entre as extremidades: %.4f m\n', ...
        min(separacao_lateral));

if min(separacao_lateral) <= 0
    warning('As trajetorias podem provocar cruzamento das extremidades.');
else
    fprintf('Verificacao de separacao: as extremidades nao se cruzam.\n');
end

%% 7. Grafico tridimensional das trajetorias
figure('Name', 'Trajetoria lateral - 3D', 'Color', 'w');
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
title('Trajetorias laterais das extremidades das pernas');
legend('Perna esquerda', 'Perna direita', ...
       'Quadril esquerdo', 'Quadril direito', 'Location', 'best');
view(35, 25);

%% 8. Graficos das coordenadas em funcao do tempo
figure('Name', 'Trajetorias laterais - coordenadas', 'Color', 'w');

subplot(2,1,1);
plot(t, P_E(1,:), 'b', 'LineWidth', 1.5);
hold on;
plot(t, P_D(1,:), 'r--', 'LineWidth', 1.5);
grid on;
xlabel('Tempo (s)');
ylabel('X (m)');
title('Movimento lateral das extremidades');
legend('Perna esquerda', 'Perna direita', 'Location', 'best');

subplot(2,1,2);
plot(t, P_E(3,:), 'b', 'LineWidth', 1.5);
hold on;
plot(t, P_D(3,:), 'r--', 'LineWidth', 1.5);
grid on;
xlabel('Tempo (s)');
ylabel('Z (m)');
title('Elevacao das extremidades durante o balanco');
legend('Perna esquerda', 'Perna direita', 'Location', 'best');

%% 9. Grafico do caminho de uma passada no plano X-Z
% Mostra uma fase de balanco da perna esquerda, com deslocamento lateral
% e elevacao da extremidade.
figure('Name', 'Passada lateral no plano X-Z', 'Color', 'w');
indice_balanco = round(tempo_balanco/passo_tempo) + 1;
plot(P_E(1,1:indice_balanco), P_E(3,1:indice_balanco), ...
     'b', 'LineWidth', 2);
grid on;
axis equal;
xlabel('X - lateral (m)');
ylabel('Z - vertical (m)');
title('Trajetoria de balanco da perna esquerda no plano X-Z');

%% Funcoes locais
function p = trajetoria_perna_lateral(t, defasagem, T, Ts, Ta, S, H, z0, x_quadril)
% TRAJETORIA_PERNA_LATERAL Calcula a posicao [X;Y;Z] da extremidade.
%
% Entradas:
%   t           - instante de tempo (s)
%   defasagem   - atraso de fase da perna (s)
%   T           - periodo total do ciclo (s)
%   Ts          - duracao da fase de balanco (s)
%   Ta          - duracao da fase de apoio (s)
%   S           - comprimento do passo lateral (m)
%   H           - altura de elevacao (m)
%   z0          - coordenada vertical durante o apoio (m)
%   x_quadril   - coordenada lateral do quadril (m)
%
% Saida:
%   p           - posicao cartesiana [X;Y;Z] (m)

    % Fase local no intervalo [0,T).
    tau = mod(t + defasagem, T);

    if tau < Ts
        %% Fase de balanco: deslocar a extremidade lateralmente e eleva-la.
        u = tau / Ts;

        % Movimento lateral relativo ao quadril: -S/2 ate +S/2.
        x_relativo = -S/2 + S * polinomio_quintico(u);

        % Movimento vertical em duas partes:
        % primeira metade: subir de z0 ate z0+H;
        % segunda metade: descer de z0+H ate z0.
        if u <= 0.5
            elevacao = polinomio_quintico(2*u);
        else
            elevacao = 1 - polinomio_quintico(2*u - 1);
        end

        z = z0 + H * elevacao;

    else
        %% Fase de apoio: retorno relativo para o lado oposto, sem elevacao.
        u = (tau - Ts) / Ta;

        % Movimento lateral relativo ao quadril: +S/2 ate -S/2.
        x_relativo = S/2 - S * polinomio_quintico(u);
        z = z0;
    end

    % Durante o movimento lateral, Y permanece constante.
    x = x_quadril + x_relativo;
    y = 0;
    p = [x; y; z];
end

function s = polinomio_quintico(u)
% POLINOMIO_QUINTICO Lei de movimento de quinto grau normalizada.
% Garante s(0)=0, s(1)=1 e velocidade/aceleracao nulas nos extremos.
    u = min(max(u, 0), 1);
    s = 10*u.^3 - 15*u.^4 + 6*u.^5;
end
