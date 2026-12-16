# Controlador en Tiempo Real para Bomba Peristáltica (STM32 + FreeRTOS)

Trabajo Final Integrador para **Técnicas Digitales II** y **Máquinas e Instalaciones Eléctricas** — Ingeniería Electrónica, UTN FRC (Curso 4R1, 2026).

**Integrantes:**
- Badano, Valentín (96804)
- Villalón Buffa, Benjamín (89563)

## Características principales
- **Microcontrolador:** STM32F103C8T6 (Blue Pill, 72 MHz) programado en C sobre CMSIS sin HAL.
- **RTOS:** FreeRTOS con 3 tareas (`vTaskMotorControl`, `vTaskUART`, `vTaskHMI`) y 2 ISRs (`TIM2`, `USART1`) comunicadas por cola FIFO, *mailbox* y semáforo binario.
- **Control y potencia:** PFM por hardware (`TIM2_CH2` en PWM Modo 2), rampa lineal de 160 Hz cada 20 ms y driver A4988 en *microstepping* 1/16 sobre motor NEMA 17 (`17HS4401-22B`).
- **Calibración operativa:** `FREQ_MAX_HZ = 5600` (105 RPM) | `CAUDAL_MAX_ML_MIN = 185 mL/min`.

## Comandos UART (`USART1`, 115200 bps, 8N1)
| Comando | Acción |
| :--- | :--- |
| `RUN` | Inicia marcha continua a la consigna activa |
| `STOP` | Detiene marcha continua o cancela lote en curso |
| `SET <0-100>` | Fija velocidad objetivo y sincroniza el LCD local |
| `PASOS <N>` / `P <N>` | Ejecuta `N` micropasos exactos (3200 = 1 vuelta) |
| `EST` | Muestra estado actual, velocidad real, consigna y pasos restantes |
| `HELP` | Lista los comandos disponibles |

