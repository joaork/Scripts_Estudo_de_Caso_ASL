function [u, eI_out, e_out] = controlador_pid(e, eI, e_prev, dt, pid_params)
%CONTROLADOR_PID  Lei de controle PID discreta para 2 articulações.
%
%   [u, eI_out, e_out] = controlador_pid(e, eI, e_prev, dt, pid_params)
%
%   Entradas:
%     e          – erro de posição atual [e1; e2] (rad)
%     eI         – integral acumulada do erro [eI1; eI2] (rad.s)
%     e_prev     – erro no passo anterior [ep1; ep2] (rad)
%     dt         – passo de tempo (s)
%     pid_params – struct com Kp1, Ki1, Kd1, Kp2, Ki2, Kd2
%
%   Saídas:
%     u      – torque de controle [tau1; tau2] (N.m)
%     eI_out – integral atualizada
%     e_out  – erro atual (passa-through para próxima iteração)
%
%   Lei:  u(t) = Kp*e(t) + Ki*∫e dt + Kd*(de/dt)
%
%   Referências:
%     Ogata (2010), Nise (2017)

    % Derivada numérica do erro (diferença finita backward)
    edot = (e - e_prev) / dt;

    % Integral acumulada (método de Euler)
    eI_out = eI + e * dt;

    % Torques de controle (independentes por articulação)
    tau1 = pid_params.Kp1 * e(1) + pid_params.Ki1 * eI_out(1) + pid_params.Kd1 * edot(1);
    tau2 = pid_params.Kp2 * e(2) + pid_params.Ki2 * eI_out(2) + pid_params.Kd2 * edot(2);

    u     = [tau1; tau2];
    e_out = e;
end
