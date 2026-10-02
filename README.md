# iMech Gyro

![C++](https://img.shields.io/badge/Language-C++-blue)
![PlatformIO](https://img.shields.io/badge/PlatformIO-Ready-orange)

Plataforma robótica bípede com rodas e autoequilíbrio, de baixo custo e arquitetura aberta, desenvolvida para criar e experimentar uma plataforma robótica de serviço com potencial de aplicação em tarefas da construção civil, nas quais mobilidade, operação remota e redução da exposição humana a ambientes de risco sejam relevantes
 
<p align="center">
  <img src="Docs/Image/DSC_3893.JPG" alt="Vista frontal do iMech Gyro" width="350"/>
</p>

 
## Sobre o projeto
 
O iMech Gyro nasceu da fusão de dois projetos *open-source* de referência: a estrutura mecânica do **Navbot ES02** e a arquitetura eletrônica/software do **Navbot EN01**. Ambos exigem servomotores inteligentes seriais de alto custo e importação complexa.
 
O iMech Gyro resolve esse problema substituindo esses atuadores por **servos analógicos comuns (MG90)**, acionados por um módulo PCA9685, e aplica modificações profundas de hardware e software para viabilizar essa troca.
 
Este repositório é parte do subprojeto de Iniciação Científica *"Desenvolvimento de Robô de Serviço com Comando Remoto para Aplicações na Construção Civil"*, conduzido no laboratório **inovaMech** (UNEB).
 
## Principais diferenciais
 
- **Driver de atuadores customizado** — substituição de servos inteligentes seriais por servos analógicos (MG90) via PCA9685.
- **Lógica cinemática espelhada** — compensação de inclinação lateral (*roll*) com mapeamento simétrico entre as pernas.
- **Migração para PlatformIO** — firmware C/C++ modularizado, substituindo o fluxo original em Arduino IDE.

## Hardware
 
| Componente | Especificação |
|---|---|
| Controlador | PCB baseada em ESP32 (herdada do Navbot EN01) |
| Locomoção | 2× motores BLDC *gimbal* 2208, controle FOC |
| Encoders | 2× AS5600 (magnéticos absolutos, I2C, 12 bits) |
| IMU | MPU9250 (acelerômetro + giroscópio) |
| Postura | 4× servos analógicos MG90 (pernas) + 1× servo (cabeça) |
| Driver de servos | PCA9685 (PWM, I2C) |
| Alimentação | 2× baterias Li-Ion 18650 + regulador DC-DC XL4015 |
| Estrutura | Impressão 3D, baseada no Navbot ES02 |
| Sensores adicionais | Sensor ultrassônico de distância, display OLED de status |
 
## Software e arquitetura de controle
 
- **Ambiente:** C/C++ sob [PlatformIO](https://platformio.org/), com [SimpleFOC](https://simplefoc.com/) para o controle orientado a campo (FOC) dos motores.
- **Equilíbrio:** realimentação de estados no formato de um regulador LQR (ângulo, giroscópio, deslocamento e velocidade das rodas), implementada como quatro controladores proporcionais somados, com ganhos ajustados empiricamente via comandos seriais.
- **Estimação de atitude:** filtro complementar sobre as leituras da IMU, com filtragem passa-baixa para atenuar a vibração dos motores.
- **Postura:** cinemática espelhada das pernas, com compensação PID de inclinação lateral e saturação por software nos limites de curso.
- **Interface remota:** página Web embarcada, com telemetria, controle direcional e ajuste de altura/postura via WebSocket sobre Wi-Fi.
 
## Uso
 
1. Ligue o robô e aguarde a conexão Wi-Fi (modo definido no firmware).
2. Acesse a interface Web embarcada pelo IP do ESP32.
3. Use o joystick virtual para locomoção e giro, e os controles de altura/postura das pernas.
4. Acompanhe o status (calibração, nível de bateria) pelo display OLED do robô.

## Estado atual e limitações conhecidas
 
- Autoequilíbrio estático robusto sob perturbações leves, com resposta adequada a comandos de locomoção, rotação e altura.
- Folga mecânica (*backlash*) nos servos MG90 ainda restringe manobras de impacto (ex.: saltos); mitigada parcialmente por revisões nas peças impressas em 3D das pernas.
- Calibração dos ganhos LQR/PID é manual e empírica.

## Baseado em
 
Este projeto não seria possível sem os seguintes trabalhos *open-source*:
 
- [Navbot EN01](https://github.com/fuwei007/Navbot-EN01) — Frank Fu — arquitetura eletrônica e de software.
- [Navbot ES02](https://github.com/fuwei007/Navbot-ES02) — Frank Fu — estrutura mecânica.

## Autoria
 
| Papel | Nome |
|---|---|
| Estudante | Guilherme Souza Lopes |
| Orientação | Robson Marinho da Silva |
| Laboratório | inovaMech — Universidade do Estado da Bahia (UNEB) |
| Financiamento | Agência UNEB de Inovação (AUI) |
 
Projeto desenvolvido no âmbito do Programa Institucional de Iniciação Científica da UNEB (PICIN/UNEB), no subprojeto *"Desenvolvimento de Robô de Serviço com Comando Remoto para Aplicações na Construção Civil"*.
