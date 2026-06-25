% ================================================================
%  README — Scripts MATLAB | Grupo G3 | UTFPR Apucarana
%  Controle de Posição de Braço Robótico com 2 Articulações
%  PID vs SMC
% ================================================================
%
%  COMO USAR
%  ---------
%  1. Copie todos os arquivos .m para a MESMA PASTA no MATLAB.
%  2. Abra o MATLAB e defina essa pasta como diretório de trabalho
%     (botão "Set Path" ou cd('caminho/da/pasta') no Command Window).
%  3. Execute o script principal:
%
%       >> main_simulacao
%
%  Isso rodará toda a simulação, imprimirá as métricas no Command
%  Window e salvará as 3 figuras em PNG na mesma pasta.
%
% ================================================================
%
%  ARQUIVOS INCLUÍDOS
%  ------------------
%
%  main_simulacao.m          ← SCRIPT PRINCIPAL (execute este)
%    • Define parâmetros do robô, controladores e trajetória
%    • Chama o integrador RK4 para PID e SMC (nominal e +20%)
%    • Gera e salva as 3 figuras do artigo
%    • Imprime as métricas RMSE / ISE / IAE / ITAE
%
%  dinamica_robo.m           ← Função de dinâmica (M, C, G)
%    • Calcula as matrizes de inércia, Coriolis e gravidade
%    • Baseada na formulação de Lagrange (Craig 2006, Spong 2006)
%
%  controlador_pid.m         ← Lei de controle PID discreta
%    • Proporcional + Integral + Derivativo por articulação
%    • Parâmetros: Kp1=45, Ki1=12, Kd1=8.5 | Kp2=38, Ki2=9.5, Kd2=6.2
%
%  controlador_smc.m         ← Lei de controle SMC com camada limite
%    • Superfície deslizante + torque equivalente + chaveamento sat()
%    • Parâmetros: lambda=10, K=25, phi=0.05
%
%  calcular_metricas_robo.m  ← Métricas de desempenho
%    • RMSE, ISE, IAE, ITAE para as 2 articulações
%
% ================================================================
%
%  PARÂMETROS DO ROBÔ (conforme artigo)
%  -------------------------------------
%    m1 = 1.5 kg   (massa do elo 1)
%    m2 = 1.0 kg   (massa do elo 2)
%    l1 = 0.5 m    (comprimento do elo 1)
%    l2 = 0.4 m    (comprimento do elo 2)
%    g  = 9.81 m/s²
%
%  TRAJETÓRIA DE REFERÊNCIA
%  --------------------------
%    qd = [pi/4*(1-e^-t) ; pi/6*(1-e^-t)]  rad
%    Duração: 5 s | Passo: 0.001 s | Integrador: RK4
%
%  TESTE DE ROBUSTEZ
%  -----------------
%    Perturbação de +20% nas massas m1 e m2 durante toda a simulação.
%
% ================================================================
%
%  FIGURAS GERADAS
%  ---------------
%    Figura1_Lugar_Raizes_Bode.png   – Lugar das Raízes + Bode (PID + Planta)
%    Figura2_Respostas_Temporais.png – Resposta angular PID vs SMC (Articulação 1)
%    Figura3_Espectrogramas.png      – Espectrogramas das ações de controle
%
% ================================================================
%
%  REQUISITOS
%  ----------
%    MATLAB R2019b ou superior
%    Control System Toolbox  (para rlocus, margin, tf, feedback)
%    Signal Processing Toolbox (para spectrogram)
%
% ================================================================
