function [M, C, G] = dinamica_robo(q, qdot, p)
%DINAMICA_ROBO  Matrizes dinâmicas do braço robótico de 2 elos (plano vertical).
%
%   [M, C, G] = dinamica_robo(q, qdot, p)
%
%   Entradas:
%     q     – vetor 2x1 com posições angulares [theta1; theta2] (rad)
%     qdot  – vetor 2x1 com velocidades angulares [w1; w2] (rad/s)
%     p     – struct com os campos:
%               m1, m2   – massas dos elos (kg)
%               l1, l2   – comprimentos dos elos (m)
%               lc1, lc2 – distâncias ao centro de massa (m)
%               I1, I2   – momentos de inércia (kg.m²)
%               g        – aceleração gravitacional (m/s²)
%
%   Saídas:
%     M  – matriz de inércia 2x2
%     C  – matriz de Coriolis/centrífuga 2x2
%     G  – vetor de forças gravitacionais 2x1
%
%   Equação do movimento:  M(q)*qddot + C(q,qdot)*qdot + G(q) = tau
%
%   Referências:
%     Craig (2006), Spong et al. (2006)

    m1 = p.m1; m2 = p.m2;
    l1 = p.l1; l2 = p.l2;
    lc1 = p.lc1; lc2 = p.lc2;
    I1  = p.I1;  I2  = p.I2;
    g   = p.g;

    q2 = q(2);
    s2 = sin(q2);
    c2 = cos(q2);

    % ── Matriz de Inércia M(q) ──────────────────────────────────────────────
    d11 = m1*lc1^2 + I1 + m2*(l1^2 + lc2^2 + 2*l1*lc2*c2) + I2;
    d12 = m2*(lc2^2 + l1*lc2*c2) + I2;
    d22 = m2*lc2^2 + I2;
    M = [d11, d12;
         d12, d22];

    % ── Matriz de Coriolis / Centrífuga C(q, qdot) ─────────────────────────
    h = -m2 * l1 * lc2 * s2;
    C = [ h*qdot(2),   h*(qdot(1)+qdot(2));
         -h*qdot(1),   0                  ];

    % ── Vetor Gravitacional G(q) ────────────────────────────────────────────
    G = [ (m1*lc1 + m2*l1)*g*cos(q(1)) + m2*lc2*g*cos(q(1)+q(2));
           m2*lc2*g*cos(q(1)+q(2))                                ];
end
