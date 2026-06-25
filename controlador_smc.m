function u = controlador_smc(q, qdot, qd, qd_dot, qd_ddot, params, smc_params)
%CONTROLADOR_SMC  Lei de controle por Modos Deslizantes (SMC) com camada limite.
%
%   u = controlador_smc(q, qdot, qd, qd_dot, qd_ddot, params, smc_params)
%
%   Entradas:
%     q          – posição angular atual [q1; q2] (rad)
%     qdot       – velocidade angular atual [dq1; dq2] (rad/s)
%     qd         – posição angular desejada [qd1; qd2] (rad)
%     qd_dot     – velocidade angular desejada (rad/s)
%     qd_ddot    – aceleração angular desejada (rad/s²)
%     params     – struct com parâmetros do robô (m1,m2,l1,l2,...)
%     smc_params – struct com campos:
%                    lambda – coef. de convergência da superfície
%                    K      – ganho de chaveamento
%                    phi    – largura da camada limite (anti-chattering)
%
%   Saídas:
%     u – torque de controle [tau1; tau2] (N.m)
%
%   Superfície deslizante:
%     s(t) = ė(t) + λ·e(t)    onde  e = qd - q
%
%   Lei de controle:
%     u = M·(q̈d + λ·ė) + C·q̇ + G  −  K·sat(s/φ)
%         └─────── u_eq ───────────┘   └── u_sw ──┘
%
%   Referências:
%     Slotine & Li (1991)

    lambda = smc_params.lambda;
    K      = smc_params.K;
    phi    = smc_params.phi;

    % Erro de posição e de velocidade
    e     = qd     - q;
    edot  = qd_dot - qdot;

    % Superfície deslizante: s = edot + lambda*e
    s = edot + lambda * e;

    % Matrizes dinâmicas do robô (modelo nominal)
    [M, C, G] = dinamica_robo(q, qdot, params);

    % Torque equivalente (cancelamento de dinâmica)
    v   = qd_ddot + lambda * edot;   % aceleração de referência modificada
    u_eq = M * v + C * qdot + G;

    % Torque de chaveamento com saturação (evita chattering)
    u_sw = -K * sat_smc(s, phi);

    % Torque total
    u = u_eq + u_sw;
end

% ── Sub-função: saturação ─────────────────────────────────────────────────────
function v = sat_smc(s, phi)
%SAT_SMC  Função de saturação para suavizar a ação de chaveamento do SMC.
    v = zeros(size(s));
    for i = 1:numel(s)
        if abs(s(i)) <= phi
            v(i) = s(i) / phi;          % zona linear
        else
            v(i) = sign(s(i));           % saturação
        end
    end
end
