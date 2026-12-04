# 🛰️ TimbuSAT: firmware do CanSat

![Status](https://img.shields.io/badge/status-conclu%C3%ADdo-brightgreen) ![ESP32-C3](https://img.shields.io/badge/ESP32--C3-E7352C?logo=espressif&logoColor=white) ![PlatformIO](https://img.shields.io/badge/PlatformIO-F5822A?logo=platformio&logoColor=white) ![FreeRTOS](https://img.shields.io/badge/FreeRTOS-tasks-blue)

Firmware do **TimbuSAT**, satélite educacional do tipo CanSat desenvolvido pela Diretoria de Ensino da **[Potiguar Rocket Design](https://github.com/Potiguar-Rocket-Design)** (UFRN). O sistema lê quatro barômetros, detecta automaticamente as fases do voo e grava os dados em memória flash para depois baixá-los via Wi-Fi.

## Funcionalidades

- **4 sensores BMP280** ligados por um multiplexador I²C **TCA9548A** (redundância de pressão)
- **Máquina de estados de voo** baseada na variação de pressão: `AWAIT → ASCENT → FALLING → LANDED`
- Armazenamento em **flash SPI** (SPIMemory) em formato CSV
- **Tarefas FreeRTOS** separadas para coleta, detecção de pouso, LED de status e servidor HTTP, com mutexes protegendo sensores e flash
- **Servidor HTTP** (modo Access Point ou estação) para baixar os dados pelo app

## Endpoints HTTP

| Rota | Função |
| --- | --- |
| `/status` | Estado atual do voo |
| `/coleta` | Inicia a coleta |
| `/dados` | Download do CSV |
| `/reset` | Apaga os dados gravados |

## Hardware

| Componente | Uso |
| --- | --- |
| ESP32-C3 DevKitM-1 | Microcontrolador |
| 4× BMP280 + TCA9548A | Pressão/temperatura |
| Flash SPI (CS no pino 7) | Armazenamento dos dados |

## Como compilar

```bash
pio run -t upload
pio device monitor
```

O modo Wi-Fi é escolhido pela macro `MODO_WIFI_AP` no início do `src/main.cpp`. O arquivo `dadosTest1.csv` traz um exemplo de dados coletados (timestamp e pressão dos 4 sensores).

## Autores

| [<img src="https://github.com/NeptUser.png" width=100><br><sub>Pedro Albuquerque</sub>](https://github.com/NeptUser) | [<img src="https://github.com/jetskill.png" width=100><br><sub>Jessica</sub>](https://github.com/jetskill) |
| :---: | :---: |

Potiguar Rocket Design, Diretoria de Ensino
