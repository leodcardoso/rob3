%% Trabalho 3 - Robótica
% Item (e): animação do bípede usando os métodos apresentados em aula.
% Métodos principais: ETS3, ets2rbt, quinticpolytraj, ikineTrajNum,
% rbtTform, gait, show e rateControl.
%
% O modelo possui duas pernas. Cada perna tem três juntas:
% q1: rotação frontal do quadril (X)
% q2: rotação lateral do quadril (Y local)
% q3: rotação do joelho (X local)

clear; clc; close all;

%% 1. Modelo de uma perna (mesma cadeia do item a)
L1 = 0.5;
L2 = 0.5;
W  = 0.3;                 % distância entre os quadris

e = ETS3.Rx("q1") * ETS3.Ry("q2") * ETS3.Tz(-L1) * ...
     ETS3.Rx("q3") * ETS3.Tz(-L2);

leg = ets2rbt(e);

% Confere a posição da extremidade quando q1=q2=q3=0.
T0 = leg.getTransform([0 0 0], "link5");
disp('Posição da extremidade na configuração zero:');
disp(se3(T0).trvec);

%% 2. Parâmetros das trajetórias (mesmos itens c e d)
S = 0.20;                % comprimento total do passo (m)
H = 0.08;                % altura de elevação (m)
z0 = -0.95;              % altura da extremidade durante o apoio (m)
T = 2.0;                 % período completo (s)
dt = 0.02;               % intervalo de amostragem (s)

%% 3. Movimento frontal: trajetória no plano Y-Z
trajFrontal = gerarTrajetoria('frontal', S, H, z0, T, dt);

% Calcula os ângulos articulares numericamente, considerando apenas posição.
qFrontal = ikineTrajNum(leg, se3(eye(3), trajFrontal), "link5", ...
    weights=[0 0 0 1 1 1]);
qFrontal = qFrontal(1:end-1,:); % remove o ponto final repetido do ciclo

%% 4. Movimento lateral: trajetória no plano X-Z
trajLateral = gerarTrajetoria('lateral', S, H, z0, T, dt);

qLateral = ikineTrajNum(leg, se3(eye(3), trajLateral), "link5", ...
    weights=[0 0 0 1 1 1]);
qLateral = qLateral(1:end-1,:); % remove o ponto final repetido do ciclo

%% 5. Posiciona duas cópias da perna nos quadris
% As bases ficam em X=-0,15 m e X=+0,15 m.
legs = [ ...
    rbtTform(leg, se3(eye(3), [-W/2 0 0])), ...
    rbtTform(leg, se3(eye(3), [ W/2 0 0])) ...
];

%% 6. Animação do movimento frontal
fprintf('\nAnimando movimento frontal...\n');
animarBipede(legs, qFrontal, W);

%% 7. Animação do movimento lateral
fprintf('\nAnimando movimento lateral...\n');
animarBipede(legs, qLateral, W);

fprintf('\nAnimações finalizadas.\n');

%% Funções locais
function traj = gerarTrajetoria(tipo, S, H, z0, T, dt)
% Gera um ciclo cartesiano usando quinticpolytraj, como na Aula 10.
% A estrutura do ciclo é a mesma dos itens (c) e (d):
% balanço (avanço + elevação) e apoio (retorno com altura constante).

    Ts = T/2;             % duração do balanço
    Ta = T - Ts;          % duração do apoio

    nS = round(Ts/dt) + 1;
    tS = linspace(0, Ts, nS);
    nA = round(Ta/dt) + 1;
    tA = linspace(0, Ta, nA);

    % Coordenadas do movimento, relativas ao quadril.
    if strcmpi(tipo, 'frontal')
        eixo = 'Y';
        inicial = -S/2;
        final = S/2;
    elseif strcmpi(tipo, 'lateral')
        eixo = 'X';
        inicial = -S/2;
        final = S/2;
    else
        error('Tipo de trajetória deve ser frontal ou lateral.');
    end

    % Deslocamento principal durante o balanço: quinticpolytraj.
    [movSwing, ~, ~] = quinticpolytraj([inicial final], [0 Ts], tS);

    % Elevação em duas metades: subida e descida.
    nH = round((Ts/2)/dt) + 1;
    tH = linspace(0, Ts/2, nH);
    [subida, ~, ~] = quinticpolytraj([z0 z0+H], [0 Ts/2], tH);
    [descida, ~, ~] = quinticpolytraj([z0+H z0], [0 Ts/2], tH);
    zSwing = [subida, descida(2:end)];

    % Durante o apoio, a extremidade retorna à posição inicial no eixo
    % escolhido e permanece na altura z0.
    [movApoio, ~, ~] = quinticpolytraj([final inicial], [0 Ta], tA);
    zApoio = z0 * ones(1, nA);

    % Junta as fases sem repetir o ponto de transição.
    mov = [movSwing, movApoio(2:end)];
    z = [zSwing, zApoio(2:end)];

    if eixo == 'Y'
        x = zeros(size(mov));
        y = mov;
    else
        x = mov;
        y = zeros(size(mov));
    end

    % Cada linha é [X Y Z], relativo ao referencial do quadril.
    traj = [x(:), y(:), z(:)];
end

function animarBipede(legs, qcycle, W)
% Anima as duas pernas com defasagem de meio ciclo.

    defasagem = round(size(qcycle,1)/2);

    for i = 1:2*size(qcycle,1)

        legs(1).show(gait(qcycle, i, 0));
        hold on;

        legs(2).show(gait(qcycle, i, defasagem));

        % Barra rígida entre os quadris.
        plot3([-W/2 W/2], [0 0], [0 0], ...
              'k-', 'LineWidth', 5);

        hold off;
        drawnow limitrate;
    end
end

function q = gait(cycle, k, phi)
% Seleciona uma amostra do ciclo com defasagem temporal.
    k = mod(k + phi - 1, size(cycle,1)) + 1;
    q = cycle(k,:);
end
