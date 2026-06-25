%% ============================================================
%  CONTROLE DE POSIÇÃO DE BRAÇO ROBÓTICO COM 2 ARTICULAÇÕES
%  PID vs SMC — Script Principal
%  Grupo G3 — UTFPR Apucarana — Engenharia de Computação
% ============================================================
%  Executa toda a simulação e gera as 3 figuras do artigo:
%   Figura 1 – Lugar das Raízes + Diagrama de Bode
%   Figura 2 – Respostas Temporais PID e SMC
%   Figura 3 – Espectrogramas das Ações de Controle
% ============================================================

clear; clc; close all;

%% ── 1. PARÂMETROS DO ROBÔ ────────────────────────────────────
m1 = 1.5;   % massa do elo 1 (kg)
m2 = 1.0;   % massa do elo 2 (kg)
l1 = 0.5;   % comprimento do elo 1 (m)
l2 = 0.4;   % comprimento do elo 2 (m)
g  = 9.81;  % gravidade (m/s²)

% Centro de massa (simplificação: c.m. no meio de cada elo)
lc1 = l1/2;
lc2 = l2/2;

% Momentos de inércia (barra uniforme: I = m*l^2/3)
I1 = (1/3)*m1*l1^2;
I2 = (1/3)*m2*l2^2;

params = struct('m1',m1,'m2',m2,'l1',l1,'l2',l2, ...
                'lc1',lc1,'lc2',lc2,'I1',I1,'I2',I2,'g',g);

%% ── 2. PARÂMETROS DOS CONTROLADORES ─────────────────────────

% --- PID (Ziegler-Nichols modificado) ---
% Articulação 1
Kp1 = 45.0;  Ki1 = 12.0;  Kd1 = 8.5;
% Articulação 2
Kp2 = 38.0;  Ki2 = 9.5;   Kd2 = 6.2;

pid_params = struct('Kp1',Kp1,'Ki1',Ki1,'Kd1',Kd1, ...
                    'Kp2',Kp2,'Ki2',Ki2,'Kd2',Kd2);

% --- SMC ---
lambda = 10.0;   % velocidade de convergência da superfície
K_smc  = 25.0;   % ganho de chaveamento
phi    = 0.05;   % largura da camada limite (anti-chattering)

smc_params = struct('lambda',lambda,'K',K_smc,'phi',phi);

%% ── 3. TRAJETÓRIA DE REFERÊNCIA ──────────────────────────────
T_sim = 5;              % tempo de simulação (s)  — exibição em 5 s
dt    = 0.001;          % passo de integração (s)
t     = 0:dt:T_sim;
N     = length(t);

% qd = [pi/4*(1-e^-t) ; pi/6*(1-e^-t)]  (rad)
qd    = [pi/4 * (1 - exp(-t));
         pi/6 * (1 - exp(-t))];
qd_dot = [pi/4 * exp(-t);
           pi/6 * exp(-t)];
qd_ddot = [-pi/4 * exp(-t);
            -pi/6 * exp(-t)];

%% ── 4. SIMULAÇÃO ─────────────────────────────────────────────
% Condições iniciais
q0    = [0; 0];
qdot0 = [0; 0];

fprintf('Simulando PID Nominal...\n');
[q_pid, u_pid] = simular_robo(t, qd, qd_dot, qd_ddot, q0, qdot0, ...
                               params, pid_params, smc_params, 'PID', 1.0);

fprintf('Simulando PID com +20%% de Inércia...\n');
[q_pid20, u_pid20] = simular_robo(t, qd, qd_dot, qd_ddot, q0, qdot0, ...
                                   params, pid_params, smc_params, 'PID', 1.2);

fprintf('Simulando SMC Nominal...\n');
[q_smc, u_smc] = simular_robo(t, qd, qd_dot, qd_ddot, q0, qdot0, ...
                               params, pid_params, smc_params, 'SMC', 1.0);

fprintf('Simulando SMC com +20%% de Inércia...\n');
[q_smc20, u_smc20] = simular_robo(t, qd, qd_dot, qd_ddot, q0, qdot0, ...
                                   params, pid_params, smc_params, 'SMC', 1.2);

fprintf('Simulações concluídas.\n\n');

%% ── 5. MÉTRICAS DE DESEMPENHO ────────────────────────────────
fprintf('============ MÉTRICAS DE DESEMPENHO (Articulação 1) ============\n');
calcular_metricas(t, qd(1,:), q_pid(1,:),   'PID Nominal      ');
calcular_metricas(t, qd(1,:), q_pid20(1,:), 'PID +20%% Inércia');
calcular_metricas(t, qd(1,:), q_smc(1,:),   'SMC Nominal      ');
calcular_metricas(t, qd(1,:), q_smc20(1,:), 'SMC +20%% Inércia');

%% ── 6. FIGURA 1 — LUGAR DAS RAÍZES + BODE ───────────────────
gerar_figura1(params, pid_params);

%% ── 7. FIGURA 2 — RESPOSTAS TEMPORAIS ───────────────────────
gerar_figura2(t, qd, q_pid, q_pid20, q_smc, q_smc20);

%% ── 8. FIGURA 3 — ESPECTROGRAMAS ────────────────────────────
gerar_figura3(t, u_pid, u_smc, dt);

fprintf('\nTodas as figuras foram geradas com sucesso!\n');


%% =============================================================
%%  FUNÇÕES AUXILIARES
%% =============================================================

% ------------------------------------------------------------------
function [q_out, u_out] = simular_robo(t, qd, qd_dot, qd_ddot, ...
                                        q0, qdot0, params, pid_params, ...
                                        smc_params, tipo, fator_inercia)
% Integrador RK4 para o sistema robótico com controle PID ou SMC.
% fator_inercia: 1.0 = nominal, 1.2 = +20%

    N = length(t);
    dt = t(2) - t(1);

    % Estado: [q1; q2; qdot1; qdot2]
    x = [q0; qdot0];
    q_out = zeros(2, N);
    u_out = zeros(2, N);

    % Integrador de erro para PID
    eI = [0; 0];
    e_prev = [0; 0];

    p = params;
    % Aplicar perturbação de inércia (aumenta massas)
    p.m1 = params.m1 * fator_inercia;
    p.m2 = params.m2 * fator_inercia;

    for k = 1:N
        q    = x(1:2);
        qdot = x(3:4);
        e    = qd(:,k) - q;

        if strcmp(tipo, 'PID')
            % --- Lei PID ---
            eI = eI + e * dt;
            edot = (e - e_prev) / dt;
            e_prev = e;
            u = [pid_params.Kp1 * e(1) + pid_params.Ki1 * eI(1) + pid_params.Kd1 * edot(1);
                 pid_params.Kp2 * e(2) + pid_params.Ki2 * eI(2) + pid_params.Kd2 * edot(2)];
        else
            % --- Lei SMC ---
            s = qdot - qd_dot(:,k) + smc_params.lambda * e;  % superficie deslizante
            % Torque equivalente (linearização por dinâmica inversa simplificada)
            [M, C, G] = dinamica_robo(q, qdot, p);
            u_eq = M * (qd_ddot(:,k) + smc_params.lambda * (qd_dot(:,k) - qdot)) + C * qdot + G;
            % Torque de chaveamento com saturação
            u_sw = -smc_params.K * sat_func(s, smc_params.phi);
            u = u_eq + u_sw;
        end

        u_out(:, k) = u;
        q_out(:, k) = q;

        % Integração RK4
        xdot1 = dinamica_completa(x,          u, p);
        xdot2 = dinamica_completa(x+dt/2*xdot1, u, p);
        xdot3 = dinamica_completa(x+dt/2*xdot2, u, p);
        xdot4 = dinamica_completa(x+dt*xdot3,   u, p);
        x = x + (dt/6) * (xdot1 + 2*xdot2 + 2*xdot3 + xdot4);
    end
end

% ------------------------------------------------------------------
function xdot = dinamica_completa(x, tau, p)
% Equações de estado: dx/dt = f(x, u)
    q    = x(1:2);
    qdot = x(3:4);
    [M, C, G] = dinamica_robo(q, qdot, p);
    qddot = M \ (tau - C*qdot - G);
    xdot = [qdot; qddot];
end

% ------------------------------------------------------------------
function [M, C, G] = dinamica_robo(q, qdot, p)
% Matrizes de inércia (M), Coriolis/centrífuga (C) e gravidade (G)
% Modelo de 2 elos no plano vertical
    m1=p.m1; m2=p.m2; l1=p.l1; l2=p.l2;
    lc1=p.lc1; lc2=p.lc2; I1=p.I1; I2=p.I2; g=p.g;

    q2 = q(2);
    s2 = sin(q2); c2 = cos(q2);

    % Elementos da matriz de inércia
    d11 = m1*lc1^2 + I1 + m2*(l1^2 + lc2^2 + 2*l1*lc2*c2) + I2;
    d12 = m2*(lc2^2 + l1*lc2*c2) + I2;
    d22 = m2*lc2^2 + I2;
    M = [d11, d12; d12, d22];

    % Coriolis e centrífuga
    h = -m2*l1*lc2*s2;
    C = [h*qdot(2),  h*(qdot(1)+qdot(2));
        -h*qdot(1),  0                  ];

    % Gravidade
    G = [(m1*lc1 + m2*l1)*g*cos(q(1)) + m2*lc2*g*cos(q(1)+q(2));
          m2*lc2*g*cos(q(1)+q(2))];
end

% ------------------------------------------------------------------
function v = sat_func(s, phi)
% Função de saturação para amaciar o chattering do SMC
    v = zeros(size(s));
    for i = 1:length(s)
        if abs(s(i)) <= phi
            v(i) = s(i) / phi;
        else
            v(i) = sign(s(i));
        end
    end
end

% ------------------------------------------------------------------
function calcular_metricas(t, qd_ref, q_sim, nome)
    e   = qd_ref - q_sim;
    dt  = t(2) - t(1);
    T   = t(end);
    RMSE = sqrt((1/T) * trapz(t, e.^2));
    ISE  = trapz(t, e.^2);
    IAE  = trapz(t, abs(e));
    ITAE = trapz(t, t .* abs(e));
    fprintf('%s | RMSE=%.4f  ISE=%.4f  IAE=%.4f  ITAE=%.4f\n', ...
            nome, RMSE, ISE, IAE, ITAE);
end

% ------------------------------------------------------------------
function gerar_figura1(params, pid_params)
% Figura 1: Lugar das Raízes (PID+Planta) e Diagrama de Bode

    p = params;
    % Linearização da planta em q=[0,0], qdot=[0,0]
    q0 = [0;0]; qdot0 = [0;0];
    [M0, C0, G0] = dinamica_robo(q0, qdot0, p);

    % Planta linearizada (articulação 1): G(s) = 1/(M0(1,1)*s^2)
    % com amortecimento viscoso fictício b=0.5 para fins de análise
    b = 0.5;
    J = M0(1,1);
    % G(s) = 1 / (J*s^2 + b*s)
    planta = tf(1, [J, b, 0]);

    % Controlador PID
    Kp = pid_params.Kp1; Ki = pid_params.Ki1; Kd = pid_params.Kd1;
    % C(s) = Kd*s^2 + Kp*s + Ki  /  s
    controlador = tf([Kd, Kp, Ki], [1, 0]);

    % Malha aberta e fechada
    LA = controlador * planta;
    MF = feedback(LA, 1);

    figure('Color','k','Position',[100 100 1200 500]);

    % Subplot 1: Lugar das Raízes
    ax1 = subplot(1,2,1);
    set(ax1,'Color','k','XColor','w','YColor','w','GridColor','w');
    rlocus(MF);
    title('Lugar das Raízes (PID + Planta)','Color','w','FontSize',13,'FontWeight','bold');
    xlabel('Eixo Real (seconds^{-1})','Color','w');
    ylabel('Eixo Imaginário (seconds^{-1})','Color','w');
    set(findall(gca,'Type','line'),'Color','b');
    grid on; box on;

    % Subplot 2: Diagrama de Bode
    ax2 = subplot(1,2,2);
    set(ax2,'Color','k','XColor','w','YColor','w','GridColor','w');
    [Gm, Pm, Wcg, Wcp] = margin(LA);
    margin(LA);
    title(sprintf('Diagrama de Bode e Margens de Estabilidade\nGm = %.1f dB (at %.3f rad/s),  Pm = %.1f deg (at %.2f rad/s)', ...
          20*log10(Gm), Wcg, Pm, Wcp), 'Color','w','FontSize',11,'FontWeight','bold');
    set(findall(gcf,'Type','line'),'Color','b');
    set(findall(gcf,'Type','axes'),'Color','k','XColor','w','YColor','w');

    set(gcf,'Color','k');
    sgtitle('','Color','w');

    fprintf('[Figura 1] Gm = %.1f dB @ %.3f rad/s | Pm = %.1f deg @ %.2f rad/s\n', ...
            20*log10(Gm), Wcg, Pm, Wcp);

    saveas(gcf, 'Figura1_Lugar_Raizes_Bode.png');
end

% ------------------------------------------------------------------
function gerar_figura2(t, qd, q_pid, q_pid20, q_smc, q_smc20)
% Figura 2: Respostas temporais — Articulação 1

    figure('Color','k','Position',[100 100 1000 700]);

    % PID
    ax1 = subplot(2,1,1);
    set(ax1,'Color','k','XColor','w','YColor','w','GridColor',[0.3 0.3 0.3]);
    hold on;
    plot(t, qd(1,:),    'k--', 'LineWidth', 1.5, 'DisplayName','Referência (qd)');
    plot(t, q_pid(1,:), 'b',   'LineWidth', 1.8, 'DisplayName','PID Nominal');
    plot(t, q_pid20(1,:),'r',  'LineWidth', 1.8, 'DisplayName','PID com +20% Inércia');
    hold off;
    legend('show','TextColor','w','Color','none','EdgeColor','w','Location','southeast');
    title('Desempenho do Controlador PID (Articulação 1)','Color','w','FontSize',13,'FontWeight','bold');
    xlabel('Tempo (s)','Color','w'); ylabel('Posição Angular (rad)','Color','w');
    ylim([0 0.85]); grid on; box on;

    % SMC
    ax2 = subplot(2,1,2);
    set(ax2,'Color','k','XColor','w','YColor','w','GridColor',[0.3 0.3 0.3]);
    hold on;
    plot(t, qd(1,:),     'k--','LineWidth', 1.5, 'DisplayName','Referência (qd)');
    plot(t, q_smc(1,:),  'b',  'LineWidth', 1.8, 'DisplayName','SMC Nominal');
    plot(t, q_smc20(1,:),'r',  'LineWidth', 1.8, 'DisplayName','SMC com +20% Inércia');
    hold off;
    legend('show','TextColor','w','Color','none','EdgeColor','w','Location','southeast');
    title('Desempenho do Controlador SMC (Articulação 1)','Color','w','FontSize',13,'FontWeight','bold');
    xlabel('Tempo (s)','Color','w'); ylabel('Posição Angular (rad)','Color','w');
    ylim([0 0.85]); grid on; box on;

    set(gcf,'Color','k');
    saveas(gcf, 'Figura2_Respostas_Temporais.png');
end

% ------------------------------------------------------------------
function gerar_figura3(t, u_pid, u_smc, dt)
% Figura 3: Espectrogramas das ações de controle

    fs  = 1/dt;       % frequência de amostragem
    win = round(fs/2);% janela (~0.5 s)
    ov  = round(win*0.75);

    figure('Color','k','Position',[100 100 1200 450]);

    % Espectrograma PID
    ax1 = subplot(1,2,1);
    spectrogram(u_pid(1,:), win, ov, [], fs, 'yaxis');
    title('Espectrograma - Ação de Controle PID','Color','w','FontSize',12,'FontWeight','bold');
    xlabel('Time (s)','Color','w');
    ylabel('Frequency (Hz)','Color','w');
    set(ax1,'Color','k','XColor','w','YColor','w');
    ylim([0 20]);
    colormap(ax1, jet);
    c1 = colorbar; c1.Color = 'w';
    clim([-150 0]);

    % Espectrograma SMC
    ax2 = subplot(1,2,2);
    spectrogram(u_smc(1,:), win, ov, [], fs, 'yaxis');
    title('Espectrograma - Ação de Controle SMC','Color','w','FontSize',12,'FontWeight','bold');
    xlabel('Time (s)','Color','w');
    ylabel('Frequency (Hz)','Color','w');
    set(ax2,'Color','k','XColor','w','YColor','w');
    ylim([0 20]);
    colormap(ax2, jet);
    c2 = colorbar; c2.Color = 'w';
    clim([-150 0]);

    set(gcf,'Color','k');
    saveas(gcf, 'Figura3_Espectrogramas.png');
end
