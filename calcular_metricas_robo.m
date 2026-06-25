function metricas = calcular_metricas_robo(t, qd, q_sim)
%CALCULAR_METRICAS_ROBO  Calcula RMSE, ISE, IAE e ITAE para as 2 articulações.
%
%   metricas = calcular_metricas_robo(t, qd, q_sim)
%
%   Entradas:
%     t     – vetor de tempo 1xN (s)
%     qd    – trajetória de referência 2xN (rad)
%     q_sim – trajetória simulada     2xN (rad)
%
%   Saída:
%     metricas – struct com campos por articulação:
%                 RMSE, ISE, IAE, ITAE
%                 (campos com sufixo _1 e _2)
%
%   Definições (Ogata, 2010):
%     RMSE = sqrt(1/T ∫₀ᵀ e²(t) dt)
%     ISE  = ∫₀ᵀ e²(t) dt
%     IAE  = ∫₀ᵀ |e(t)| dt
%     ITAE = ∫₀ᵀ t·|e(t)| dt

    T  = t(end);

    for i = 1:2
        e = qd(i,:) - q_sim(i,:);

        RMSE = sqrt((1/T) * trapz(t, e.^2));
        ISE  = trapz(t, e.^2);
        IAE  = trapz(t, abs(e));
        ITAE = trapz(t, t .* abs(e));

        metricas.(sprintf('RMSE_%d', i)) = RMSE;
        metricas.(sprintf('ISE_%d',  i)) = ISE;
        metricas.(sprintf('IAE_%d',  i)) = IAE;
        metricas.(sprintf('ITAE_%d', i)) = ITAE;
    end

    % Exibição formatada no Command Window
    fprintf('\n%-8s | %-10s %-10s %-10s %-10s\n', 'Artić.','RMSE','ISE','IAE','ITAE');
    fprintf('%s\n', repmat('-', 1, 52));
    for i = 1:2
        fprintf('  q%d     | %-10.4f %-10.4f %-10.4f %-10.4f\n', i, ...
            metricas.(sprintf('RMSE_%d',i)), ...
            metricas.(sprintf('ISE_%d', i)), ...
            metricas.(sprintf('IAE_%d', i)), ...
            metricas.(sprintf('ITAE_%d',i)));
    end
end
