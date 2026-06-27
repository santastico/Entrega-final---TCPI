# Controle LQI Discreto para Pêndulo Invertido de Duas Rodas (TWIP) 🤖⚖️

Este repositório contém os códigos e diagramas de simulação para o projeto e validação de um sistema de controle multivariável aplicado a um robô Pêndulo Invertido de Duas Rodas (TWIP - *Two-Wheeled Inverted Pendulum*). 

O projeto aborda desde a obtenção das matrizes de espaço de estados até a validação em ambiente **Software-in-the-Loop (SIL)** utilizando MATLAB® e Simulink.

## 📋 Sobre o Projeto

O robô TWIP é um sistema MIMO (Múltiplas Entradas, Múltiplas Saídas) subatuado e inerentemente instável. O objetivo deste projeto foi estabilizar a arfagem (equilíbrio vertical) e controlar a guinada (rotação no próprio eixo) de forma simultânea e desacoplada.

**Características do Sistema:**
* **Vetor de Estados (5 variáveis):** `x = [θ_b, dθ_b, α, dα, dx]^T` (Arfagem, Velocidade de Arfagem, Guinada, Velocidade de Guinada, Velocidade Linear).
* **Entradas de Controle (2 atuadores):** `u = [V_R1, V_R2]^T` (Tensão nos motores DC direito e esquerdo, limitados em ±6V).
* **Controlador:** LQI (Linear Quadratic Integrator) no domínio discreto.
* **Taxa de Amostragem:** 100 Hz ($T_s = 0.01$ s) - Foco no embarque em microcontroladores (ex: Arduino).

## 📂 Estrutura do Repositório

* `calculo_ganhos_LQI.m`: Script em MATLAB responsável por:
  * Declarar as matrizes `A, B, C, D` contínuas da planta física.
  * Discretizar o modelo utilizando o método de Tustin (`c2d`).
  * Aplicar a regra de Bryson e sintonia fina das matrizes de ponderação `Q` e `R` (estratégia de *cheap control*).
  * Solucionar a DARE e extrair as matrizes de ganho ótimo `K` (proporcional) e `Ki` (integral) utilizando a função `lqi`.
* `simulacao_SIL_TWIP.slx`: Modelo no Simulink contendo a simulação da malha fechada dividida em:
  * **Planta (Mundo Contínuo):** Espaço de estados contínuo com bloco de saturação física (Clipping de ±6V na ponte H).
  * **Controlador (Mundo Discreto):** Lei de controle com integrador digital *Forward Euler*.
  * **Conversores (ZOH):** Blocos *Zero-Order Hold* simulando o ADC e DAC do microcontrolador.

## 🚀 Como Executar

1. Certifique-se de ter o **MATLAB** e o **Simulink** instalados (versão recomendada: R2021a ou superior).
2. Abra o arquivo `calculo_ganhos_LQI.m` e execute o script. Isso irá popular o *Workspace* com as matrizes numéricas dinâmicas e os ganhos do controlador (`K` e `Ki`).
3. Com o *Workspace* preenchido, abra o arquivo `simulacao_SIL_TWIP.slx` no Simulink.
4. Utilize as chaves seletoras (*Manual Switches*) no painel do Simulink para testar os diferentes cenários e clique em **Run**.

## 📊 Cenários de Simulação Validados

O diagrama foi preparado para validar três cenários críticos de operação (basta configurar as chaves no diagrama):

1. **Rejeição de Distúrbio Longitudinal:** Aplicação de uma perturbação rápida (empurrão) provando a recuperação da arfagem sem induzir rotação acidental.
2. **Rastreamento de Referência (Curva Suave):** Aplicação de um degrau suavizado por um *Rate Limiter* na referência de guinada, provando o esterçamento puramente diferencial sem perda de equilíbrio.
3. **Recuperação de Postura (Teste de Estresse):** Partida com o robô inclinado em $5^\circ$ e $15^\circ$ (provando a eficácia da zona linear) e em $50^\circ$ (demonstrando a falha inevitável por saturação física dos atuadores e falta de torque perante a gravidade).

## 🛠️ Considerações sobre a Implementação Física (Reality Gap)
Este repositório documenta a porção matemática e computacional do projeto. Testes em bancada com hardware real evidenciam a presença da *Reality Gap*, onde atritos não-lineares (Coulomb), zona morta dos motores, ruído nos sensores inerciais (IMU) e atrasos elétricos degradam a estabilidade provada em software, demandando futuras implementações de filtros (ex: Kalman) e compensações não-lineares.

---
*Projeto desenvolvido como Trabalho Final da disciplina de Técnicas de Controle de Processos Industriais (TCPI) - Universidade Federal de Minas Gerais (UFMG).*
