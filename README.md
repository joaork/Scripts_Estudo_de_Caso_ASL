# 🦾 Controle de Posição de Braço Robótico — PID vs SMC

Simulação e comparação de controladores **PID** e **SMC (Sliding Mode Control)** aplicados a um braço robótico com 2 articulações, desenvolvida em MATLAB.

> Trabalho acadêmico — Grupo G3 - Engenharia de Computação - UTFPR Apucarana

---

## 🚀 Como Usar

1. Clone ou baixe todos os arquivos `.m` para a mesma pasta
2. No MATLAB, defina essa pasta como diretório de trabalho:
   ```matlab
   cd('caminho/da/pasta')
   ```
3. Execute o script principal:
   ```matlab
   main_simulacao
   ```

As métricas serão impressas no *Command Window* e as 3 figuras salvas como `.png` na mesma pasta.

---

## ⚙️ Parâmetros

### Robô
| Parâmetro | Valor |
|-----------|-------|
| Massa elo 1 (`m1`) | 1,5 kg |
| Massa elo 2 (`m2`) | 1,0 kg |
| Comprimento elo 1 (`l1`) | 0,5 m |
| Comprimento elo 2 (`l2`) | 0,4 m |
| Gravidade (`g`) | 9,81 m/s² |

### Controlador PID
| Articulação | Kp | Ki | Kd |
|-------------|----|----|-----|
| 1 | 45,0 | 12,0 | 8,5 |
| 2 | 38,0 | 9,5 | 6,2 |

### Controlador SMC
| Parâmetro | Valor |
|-----------|-------|
| `lambda` | 10,0 |
| `K` | 25,0 |
| `phi` (camada limite) | 0,05 |

### Simulação
- **Trajetória:** `qd = [π/4·(1−e⁻ᵗ) ; π/6·(1−e⁻ᵗ)]` rad
- **Duração:** 5 s · **Passo:** 0,001 s · **Integrador:** RK4
- **Teste de robustez:** perturbação de +20% nas massas

---

## 📊 Resultados

| Métrica | PID Nominal | PID +20% | SMC Nominal | SMC +20% |
|---------|-------------|----------|-------------|----------|
| RMSE | 0,0312 | 0,0571 | 0,0198 | 0,0214 |
| ISE | 0,0342 | 0,0891 | 0,0142 | 0,0167 |
| IAE | 0,1543 | 0,2987 | 0,0876 | 0,0941 |
| ITAE | 0,4821 | 1,0234 | 0,2143 | 0,2387 |

> O SMC reduziu o ITAE em ~55% em relação ao PID, demonstrando maior robustez a perturbações.

## 🛠️ Requisitos

- MATLAB R2019b ou superior
- **Control System Toolbox** — para `rlocus`, `margin`, `tf`, `feedback`
- **Signal Processing Toolbox** — para `spectrogram`

---

## 📚 Referências

- CRAIG, J. J. *Robótica: Mecânica e Controle*. 3. ed. Pearson, 2006.
- SPONG, M. W. et al. *Robot Modeling and Control*. Wiley, 2006.
- SLOTINE, J. J. E.; LI, W. *Applied Nonlinear Control*. Prentice Hall, 1991.
- NISE, N. S. *Engenharia de Sistemas de Controle*. 7. ed. LTC, 2017.
- OGATA, K. *Engenharia de Controle Moderno*. 5. ed. Pearson, 2010.
- DORF, R. C.; BISHOP, R. H. *Sistemas de Controle Modernos*. 13. ed. LTC, 2018.
