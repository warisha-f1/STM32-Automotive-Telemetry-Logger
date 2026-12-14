\# Automotive Telemetry \& Sensor Logger



A real-time automotive telemetry prototype developed on the STM32F446RE using register-level Embedded C and FreeRTOS, without relying on HAL peripheral drivers.



\## Features



\- DMA-based ADC acquisition at 100 Hz.

\- Simulated accelerator pedal monitoring.

\- Ultrasonic parking distance measurement.

\- Real-time OLED dashboard.

\- Interrupt-driven UART communication with circular buffering.

\- SPI loopback communication with CRC16 verification.

\- FreeRTOS multitasking with five application tasks.

\- Inter-task communication using queues, semaphores and mutexes.

\- Sensor fault detection and recovery mechanisms.

\- CPU utilization, heap and stack monitoring.

\- Software-based fault injection.



\## Hardware



\- STM32 NUCLEO-F446RE

\- HC-SR04 ultrasonic sensor

\- 10kΩ potentiometer

\- SSD1306 128×64 OLED

\- Onboard USER push button

\- Resistors and jumper wires



\## Peripheral Configuration



| Peripheral | Application |

|---|---|

| ADC1 | Accelerator pedal acquisition |

| DMA2 Stream 0 | Circular ADC data transfer |

| TIM2 | 100 Hz ADC triggering |

| TIM5 | Ultrasonic input capture |

| USART2 | PC telemetry logging |

| I2C1 | OLED communication |

| SPI1 | Telemetry loopback verification |

| EXTI | Button interrupt |

| DWT | Processing-time measurement |



\## FreeRTOS Task Architecture



| Task | Priority | Period |

|---|---:|---|

| Sensor | 3 | 100 ms |

| Display | 1 | 500 ms |

| Telemetry | 2 | 1000 ms |

| Button | 3 | Event-driven |

| Alarm | 3 | 20 ms |



\## Parking Warning System



| Distance | Status |

|---|---|

| Above 50 cm | SAFE |

| 30–50 cm | CAUTION |

| 15–29 cm | WARNING |

| Below 15 cm | DANGER |

| Invalid measurement | SENSOR FAULT |



\## Initial Hardware Benchmark



| Metric | Observed result |

|---|---:|

| CPU clock | 16 MHz |

| CPU utilization | 21% |

| Estimated idle time | 79% |

| Configured FreeRTOS heap | 24 KB |

| Verified SPI packets | 119 |

| System errors | 0 |

| Observed uptime | 118 seconds |



\## Development Tools



\- STM32CubeIDE

\- CMSIS

\- FreeRTOS Kernel

\- Embedded C

\- ST-LINK Debugger



\## Validation Status



Normal hardware operation and initial runtime diagnostics have been verified. Extended stability and final fault recovery testing remain pending.



\## Project Scope



This project demonstrates embedded firmware development, automotive sensor simulation, real-time scheduling, peripheral communication and system diagnostics. It is an educational prototype rather than a production automotive ECU.



SPI communication is verified through hardware loopback, while telemetry is transmitted to a PC over UART.

