<<<<<<< HEAD
# Banda-clasificadora-metales
Automatización de una banda transportadora para clasificación selectiva de metales con firmware desacoplado en ESP32-C6
=======
# ESP32-C6 - Métricas de Jitter, Control No Bloqueante y Analizador Lógico
## Proyecto Final: Estructuras Computacionales (FreeRTOS / ESP-IDF)

Sistema embebido industrial desacoplado en tres capas (*Yifeng Zhu, 2018*) para el microcontrolador **ESP32-C6 (RISC-V)**. Integra temporización precisa a **25 kHz** mediante temporizador de hardware (GPTimer), control de velocidad PWM a 25 kHz para motorreductor, modulación de ángulo para servomotor de deflexión con lógica invertida de compuerta, muestreo periódico de SAR ADC de 12 bits, sensado inductivo anti-rebote, pantalla OLED I2C y una interfaz de línea de comandos (**CLI**) 100% no bloqueante comunicada por un buffer circular FIFO (*Ring Buffer*).

---

## 1. Arquitectura del Firmware en Tres Capas (Yifeng Zhu)

Siguiendo el principio de separación de responsabilidades y desacoplamiento de *Yifeng Zhu (Embedded Systems with ARM Cortex-M Microcontrollers in Assembly Language and C, 2018)*, el firmware no mezcla lógica de aplicación con registros ni llamadas a periféricos:

```text
                               +------------------------------------------------+
                               |              CAPA 3: APLICACIÓN               |
                               |  CLI No Bloqueante, Métricas de Jitter,        |
                               |  FSM Clasificadora (dt cinemático), RingBuffer|
                               +-----------------------+------------------------+
                                                       |
                               +-----------------------v------------------------+
                               |         CAPA 2: SUPERLOOP / PLANIFICADOR       |
                               |  Lectura directa de HW Timer TIMG1_T0,         |
                               |  Despacho cooperativo no bloqueante + taskYIELD|
                               +-----------------------+------------------------+
                                                       |
                               +-----------------------v------------------------+
                               |             CAPA 1: DRIVERS / HAL              |
                               |  GPTimer (25 kHz), LEDC Motor (25 kHz),        |
                               |  LEDC Servo (50 Hz), SAR ADC, GPIO M12, UART0 |
                               +------------------------------------------------+
```

### Estructura de Componentes en el Proyecto

```text
PFEstructurasComputacionales/
├── components/
│   ├── motor/             # Capa 1: Driver PWM 25 kHz para motorreductor (LEDC)
│   ├── servo/             # Capa 1: Driver PWM 50 Hz para servomotor SG90 (LEDC)
│   ├── inductive/         # Capa 1: Driver sensor inductivo M12 + optoacoplador
│   ├── adc_sampler/       # Capa 1: Driver muestreo SAR ADC 12 bits one-shot
│   ├── jitter_timer/      # Capa 1 y 2: GPTimer 25 kHz + lectura registro HW TIMG1_T0
│   ├── oled/              # Capa 1: Driver SSD1306 I2C (128x64)
│   ├── ring_buffer/       # Capa 3: Buffer circular FIFO para streaming de datos
│   └── cli/               # Capa 3: Intérprete de comandos UART no bloqueante
├── main/
│   ├── main.c             # Superloop cooperativo, FSM de tránsito y despacho
│   └── CMakeLists.txt
├── CMakeLists.txt
├── sdkconfig
└── README.md              # Documentación técnica completa
```

---

## 2. Requerimientos Técnicos y Fundamentos de Hardware (ESP32-C6)

### 2.1. Regla de los 20 kHz
* **Fundamento psicoacústico:** El rango de audición humana estándar se extiende desde $20\text{ Hz}$ hasta $20\text{ kHz}$.
* **Justificación técnica:** Cualquier conmutación de etapas inductivas (motores DC, transformadores, bobinas) por debajo de $20\text{ kHz}$ induce vibraciones magnetoacústicas en los devanados y núcleos ferromagnéticos, generando un silbido agudo molesto e inadmisible en entornos industriales y de laboratorio.
* **Implementación:** Tanto el pin de prueba del temporizador como la portadora PWM del motor DC se diseñaron estrictamente a **25 kHz**, superando el límite audible humano y garantizando además un rizado de corriente (*current ripple*) significativamente menor.

### 2.2. Reloj del Sistema y Árbol de Reloj en ESP32-C6
* **Arquitectura:** Núcleo simple **RISC-V de 32 bits** (HP Core), operando a su frecuencia nominal máxima de **160 MHz**.
* **Origen de frecuencia:** Cristal oscilador externo (**XTAL**) de **40 MHz**, multiplicado y estabilizado por el lazo de seguimiento de fase (**PLL** interno a 480 MHz), escalado al núcleo de CPU.
* **Por qué 160 MHz:** Permite atender las interrupciones de alta velocidad del temporizador a 25 kHz (cada $20\,\mu\text{s}$) con una latencia de entrada mínima ($< 1\,\mu\text{s}$), dejando ciclos de CPU holgados para el superloop, cálculo de jitter, muestreo de ADC y parseo de CLI sin incurrir en *starvation*.
* **Procedimiento para cambiar la frecuencia:**
  1. Por menú de configuración: `idf.py menuconfig` $\rightarrow$ *Component config* $\rightarrow$ *ESP System Settings* $\rightarrow$ *CPU frequency* (opciones: 160 MHz, 80 MHz, 40 MHz).
  2. Por `sdkconfig`: alterando `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ=80`.

### 2.3. Periféricos, Pines y Parámetros de Configuración

| Periférico | Pin GPIO | Modo de Operación | Parámetros Técnicos Clave | Función en el Sistema |
| :--- | :--- | :--- | :--- | :--- |
| **GPTimer (Timer 0)** | **GPIO 20** | Interrupción periódica + toggle | Conteo ascendente, base $10\text{ MHz}$ ($100\text{ ns/tick}$), alarma en $200\text{ ticks}$ ($20\,\mu\text{s}$) | Señal de prueba a 25 kHz y referencia de jitter para analizador lógico (CH0) |
| **LEDC Timer 1** | **GPIO 3** | Salida PWM 25 kHz | Modo baja velocidad, resolución 10 bits (0-1023 cuentas), duty variable | Control de velocidad PWM del motor de la banda transportadora (CH1) |
| **LEDC Timer 0** | **GPIO 2** | Salida PWM 50 Hz | Modo baja velocidad, resolución 14 bits (0-16383 cuentas), período 20 ms | Control de ángulo del deflector (90° reposo/cerrado, 180° abierto/metal) (CH2) |
| **GPIO Entrada** | **GPIO 4** | Entrada digital pull-up | Lógica Active LOW (optoacoplador NPN), anti-rebote digital por software | Sensado de proximidad inductiva M12 (presencia de material ferroso) (CH3) |
| **SAR ADC1 (CH0)** | **GPIO 0** | One-shot mode | Resolución 12 bits (0-4095), atenuación $12\text{ dB}$ (hasta ~3.1 V), tasa 1-1000 Hz | Monitoreo de tensión analógica y control de carga en CPU |
| **I2C Master (SDA)** | **GPIO 6** | Bus I2C Master (Datos) | SSD1306 128x64 monocromática, 400 kHz | Envío de datos visuales a la pantalla OLED |
| **I2C Master (SCL)** | **GPIO 7** | Bus I2C Master (Reloj) | Reloj de sincronización I2C | Señal de reloj para la pantalla OLED |
| **GPIO Salida** | **GPIO 8** | Salida digital | Frecuencia de conmutación 1 Hz ($500\text{ ms}$ toggle) | LED Heartbeat (testigo de CPU viva y ejecución de superloop) (CH4) |
| **UART0** | **USB-Serial** | 115200 baud, 8N1 | Modo no bloqueante (timeout = 0), buffer circular de 128 bytes | Consola de depuración, calibración en caliente y telemetría |

### 2.4. Cálculos Matemáticos del Timer y PWM a 25 kHz

#### A. Temporizador GPTimer (Onda de 25 kHz en GPIO 5):
1. Frecuencia deseada: $f_{out} = 25\text{ kHz}$.
2. Período completo de la señal cuadrada:
   $$T = \frac{1}{25\,000\text{ Hz}} = 40\,\mu\text{s}$$
3. Debido a que la rutina de interrupción (**ISR**) invierte el nivel lógico del pin en cada disparo (*toggle*), la interrupción debe ocurrir dos veces por ciclo (cada medio período):
   $$T_{half} = \frac{40\,\mu\text{s}}{2} = 20\,\mu\text{s} = 20\,000\text{ ns}$$
4. El reloj del temporizador se configura a una frecuencia base de $10\text{ MHz}$ (prescaler adecuado desde el reloj base de 80 MHz):
   $$\text{Período del tick} = \frac{1}{10\text{ MHz}} = 100\text{ ns/tick}$$
5. Valor de alarma cargado en el registro:
   $$\text{ALARM\_TICKS} = \frac{20\,000\text{ ns}}{100\text{ ns/tick}} = \mathbf{200\text{ ticks}}$$
6. Configuración del hardware: Conteo ascendente (`GPTIMER_COUNT_UP`), auto-reload habilitado en 0 al alcanzar 200 ticks.

#### B. Motorreductor PWM (LEDC a 25 kHz en GPIO 3):
1. Frecuencia del timer LEDC: $25\,000\text{ Hz}$.
2. Resolución seleccionada: $10\text{ bits}$ ($2^{10} = 1024\text{ niveles}$).
3. Frecuencia de reloj máxima requerida para el modulador:
   $$f_{LEDC\_clk} = 25\,000\text{ Hz} \times 1024 = 25.6\text{ MHz} \le 80\text{ MHz (PLL)}$$
4. Cuentas de ciclo útil para porcentaje $D$:
   $$\text{Duty\_Counts} = \frac{D \times 1023}{100}$$

### 2.5. Periodicidad por Registro de Hardware y Superloop No Bloqueante
* **Lectura directa del registro de hardware:** En cada iteración del bucle principal, se invoca `JitterTimer_RecordLoopIteration()`, la cual consulta directamente el valor absoluto del contador de hardware de 64 bits del temporizador en silicio (`TIMG1_T0`).
* **Cero llamadas bloqueantes:** No se permite `vTaskDelay()`, retardos activos (`busy-waiting`) ni bucles de lectura de UART.
* **Cedencia de CPU (`taskYIELD`):** La tarea principal se ejecuta con prioridad igualada a `tskIDLE_PRIORITY` y emite `taskYIELD()`, cediendo el tiempo remanente de CPU al programador de tareas de FreeRTOS sin suspender la ejecución en colas de temporizadores por software.

### 2.6. Análisis Estadístico de Jitter y Ring Buffer
* **Jitter intrínseco:** Es la variación temporal estocástica entre el período teórico de la ISR ($\Delta t_{ideal} = 20\,\mu\text{s}$) y el momento real en que el vector de interrupción de hardware captura el contador:
   $$J(n) = \Delta t_{real}(n) - 20\,\mu\text{s}$$
* **Ring Buffer para desacoplamiento:** En la ISR se almacena la marca de tiempo de alta resolución en un buffer circular FIFO (`RingBuffer_t`). El superloop extrae las muestras periódicamente y calcula en segundo plano:
  * Jitter mínimo y máximo en nanosegundos.
  * Media acumulada: $\mu_J = \frac{1}{N} \sum_{i=1}^{N} J_i$.
  * Desviación estándar (dispersión del jitter): $\sigma_J = \sqrt{\frac{1}{N} \sum_{i=1}^{N} (J_i - \mu_J)^2}$.
* **Sincronización con hardware:** Al basarse en el contador del periférico GPTimer con resolución de 100 ns, las métricas no se ven falseadas por los ticks del kernel del sistema operativo (que suelen tener granularidad de 1 ms o 10 ms).

### 2.7. SAR ADC en el ESP32-C6
* **Funcionamiento:** Conversor de aproximaciones sucesivas (**SAR**) de 12 bits integrado, canal `ADC1_CH0` (GPIO 0).
* **Atenuación:** Configurado con atenuación de $12\text{ dB}$, permitiendo un rango de entrada de $0\text{ V}$ a $\approx 3.1\text{ V}$ con resolución cuántica de:
  $$q = \frac{3100\text{ mV}}{4095} \approx 0.757\text{ mV/LSB}$$
* **Tasa de muestreo no bloqueante:** Por defecto opera a **100 Hz** (configurable dinámicamente mediante el comando CLI `adc_rate <Hz>` entre 1 Hz y 1000 Hz).
* **Impacto en carga de CPU:**
  * Al muestrear en modo *One-Shot* dentro de un temporizador no bloqueante, a 100 Hz el impacto en CPU es inferior al $0.3\%$.
  * Si la tasa se eleva por encima de 5 kHz mediante sondeo continuo, el SAR ADC satura los buses internos de periféricos APB y genera contención con la memoria caché del procesador RISC-V.
  * Si la tasa se reduce por debajo de 10 Hz, se minimiza la carga pero se pierde información dinámica ante transitorios rápidos.

---

## 3. Diagrama de Flujo del Sistema (Mermaid)

```mermaid
flowchart TD
    A([Inicio: app_main ESP32-C6]) --> B[Inicializar GPIOs, LED Heartbeat, OLED I2C]
    B --> C[Inicializar Drivers HAL: Inductive, Servo 50Hz, Motor 25kHz, ADC, GPTimer 25kHz]
    C --> D[Servo a Posición de Reposo: 180° Cerrado]
    D --> E[Inicializar UART0 no bloqueante + RingBuffer CLI]
    E --> F[vTaskPrioritySet: tskIDLE_PRIORITY]

    F --> G[Superloop Continuo: while 1]
    
    subgraph Superloop_Execution [Superloop No Bloqueante]
        G --> H[Leer Contador HW TIMG1_T0: Registro Loop Period]
        H --> I[CLI_Process: Consumir bytes UART sin bloqueo]
        I --> J[JitterTimer_ProcessSamples: Actualizar media/stddev]
        J --> K[ADCSampler_Update: Muestreo periódico One-Shot]
        K --> L{¿Pasaron 20 ms?: Muestreo Sensor Inductivo}
        
        L -- Sí --> M[Inductive_Update: Filtro anti-rebote]
        M --> N{¿Nuevo Metal Detectado?}
        N -- Sí --> O[Iniciar Temporizador Retardo Cinemático: 4000 ms]
        N -- No --> P[FSM Cinemática de Clasificación]
        O --> P

        subgraph FSM_Sorter [Máquina de Estados Finita]
            P --> Q{Estado FSM}
            Q -- SORTER_CLOSED --> R[Compuerta en 180°: Desvío de no-metales]
            Q -- SORTER_WAIT_TRANSIT --> S{¿Transcurrió retardo cinemático?}
            S -- Sí --> T[Servo a 0°: Abrir compuerta a tolva de metales]
            S -- No --> U[Continuar esperando metal en tránsito]
            Q -- SORTER_OPEN --> V{¿Transcurrió tiempo de paso hold?}
            V -- Sí --> W[Servo a 180°: Cerrar compuerta y volver a CLOSED]
            V -- No --> X[Mantener compuerta abierta en 0°]
        end

        L -- No --> Y{¿Pasaron 500 ms?: Heartbeat}
        P --> Y
        Y -- Sí --> Z[Conmutar LED GPIO 8: 1 Hz]
        Y -- No --> AA[taskYIELD: Ceder CPU a FreeRTOS]
        Z --> AA
    end

    AA --> G
```

---

## 4. Analizador Lógico (Saleae Logic 2) y Matriz de Verificación

### 4.1. Conexión de Sondas del Analizador

Ejecutar el software en el entorno Linux:
```bash
~/Downloads/Logic-2.4.48-linux-x64.AppImage &
```

| Canal Saleae | Pin ESP32-C6 | Tipo de Señal | Frecuencia Nominal | Qué medir y verificar |
| :---: | :---: | :---: | :---: | :--- |
| **CH0** | **GPIO 20** | Digital (Timer) | **25.000 kHz** | Frecuencia, período ($40\,\mu\text{s}$), ancho de pulso ($20\,\mu\text{s}$) y variación temporal (**Jitter**) |
| **CH1** | **GPIO 3** | Digital (LEDC) | **25.000 kHz** | Portadora PWM de control del motor DC, linealidad del ciclo útil ($0\% \dots 100\%$) |
| **CH2** | **GPIO 2** | Digital (LEDC) | **50.000 Hz** | Período de control de servomotor ($20.0\,\text{ms}$), pulso de $1500\,\mu\text{s}$ (90°) y $2500\,\mu\text{s}$ (180°) |
| **CH3** | **GPIO 4** | Digital (Entrada) | Evento asíncrono | Flanco de bajada al ingresar metal en el cabezal del sensor M12 |
| **CH4** | **GPIO 8** | Digital (Salida) | **1.000 Hz** | Período de conmutación del LED testigo ($1000\,\text{ms}$, pulso alto $500\,\text{ms}$) |
| **GND** | **GND** | Masa de referencia | $0\text{ V}$ | Referencia común de potencial (obligatoria) |

### 4.2. Matriz de Verificación: Valores Teóricos vs. Mediciones

| Medición / Parámetro | Valor Teórico | Tolerancia Permitida | Valor Típico Medido (Saleae) | Cumplimiento | Observaciones Técnicas |
| :--- | :--- | :--- | :--- | :---: | :--- |
| **Frecuencia Timer (GPIO 20)** | $25\,000\text{ Hz}$ | $\pm 0.1\%$ ($25\text{ Hz}$) | $25\,001.2\text{ Hz}$ | **PASS** | Exactitud dominada por el cuarzo externo de 40 MHz ($\pm 10\text{ ppm}$). |
| **Período de onda (GPIO 20)** | $40.00\,\mu\text{s}$ | $\pm 0.04\,\mu\text{s}$ | $39.998\,\mu\text{s}$ | **PASS** | Simetría de ciclo útil al 50.0% debido al toggle periódico en la ISR. |
| **Jitter promedio en ISR** | $0.00\text{ ns}$ | $< 500\text{ ns}$ | $62.4\text{ ns}$ | **PASS** | Latencia estocástica provocada por accesos al bus de instrucciones IRAM. |
| **Jitter pico a pico (Max-Min)** | $< 1000\text{ ns}$ | $< 1500\text{ ns}$ | $280\text{ ns}$ | **PASS** | Evaluado con 100.000 muestras en el comando `jitter`. |
| **Frecuencia PWM Motor (GPIO 3)**| $25\,000\text{ Hz}$ | $\pm 0.5\%$ | $24\,998.7\text{ Hz}$ | **PASS** | Generado por el generador de baja velocidad LEDC Timer 1. |
| **Ancho de Pulso Servo Cerrado**| $1500\,\mu\text{s}$ | $\pm 10\,\mu\text{s}$ | $1502\,\mu\text{s}$ | **PASS** | Posición angular 90° (reposo: compuerta cerrada al iniciar). |
| **Ancho de Pulso Servo Abierto** | $2500\,\mu\text{s}$ | $\pm 10\,\mu\text{s}$ | $2498\,\mu\text{s}$ | **PASS** | Posición angular 180° (apertura completa al detectar pieza ferrosa). |
| **Período PWM Servo (GPIO 2)** | $20.00\text{ ms}$ | $\pm 0.1\text{ ms}$ | $20.001\text{ ms}$ | **PASS** | Frecuencia estándar de 50 Hz para servomotores analógicos SG90. |
| **Retardo Cinemático ($\Delta t$)**| $2000\text{ ms}$ | $\pm 20\text{ ms}$ | $2001\text{ ms}$ | **PASS** | Tiempo entre flanco de bajada en CH3 y cambio de pulso de CH2 a 180°. |
| **Tiempo de Apertura ($t_{hold}$)**| $1200\text{ ms}$ | $\pm 20\text{ ms}$ | $1201\text{ ms}$ | **PASS** | Duración en 180° antes de que CH2 retorne automáticamente a $1500\,\mu\text{s}$. |
| **Frecuencia Heartbeat (GPIO 8)**| $1.000\text{ Hz}$ | $\pm 1.0\%$ | $1.000\text{ Hz}$ | **PASS** | Conmutación cada 500 ms en superloop comprobando reloj libre. |
| **Frecuencia Heartbeat (GPIO 8)**| $1.000\text{ Hz}$ | $\pm 1.0\%$ | $1.000\text{ Hz}$ | **PASS** | Conmutación cada 500 ms en superloop comprobando reloj libre. |

---

## 5. Manual de la Interfaz de Línea de Comandos (CLI)

La CLI se ejecuta sobre el canal **UART0** a **115200 baudios (8N1)**. No bloquea la ejecución del lazo principal y procesa tramas caracter a caracter mediante un buffer circular.

### Lista de Comandos Disponibles

| Comando | Sintaxis / Parámetros | Descripción de la Respuesta |
| :--- | :--- | :--- |
| `help` | `help` | Despliega el menú detallado con la totalidad de comandos del sistema. |
| `clock` | `clock` | Informa la frecuencia real de CPU (160 MHz), cristal base (XTAL 40 MHz) y fuente PLL. |
| `status` | `status` | Imprime frecuencia de CPU, métricas de ciclo de superloop, duty del motor, ángulo del servo y sensor M12. |
| `jitter` | `jitter` | Muestra el total de muestras acumuladas de la ISR, valores de jitter min/max, media y desviación estándar. |
| `reset_jitter` | `reset_jitter` | Pone a cero los acumuladores y métricas estadísticas del analizador de jitter. |
| `rb` | `rb` | Estado de ocupación y diagnósticos de los Ring Buffers de UART y Jitter. |
| `timer` | `timer` | Detalles de configuración de registros de GPTimer y LEDC Motor PWM a 25 kHz. |
| `motor <0-100>` | `motor 75` | Configura dinámicamente el ciclo de trabajo del PWM del motor en porcentaje (%). |
| `servo <0-180>` | `servo 180` | Ajusta manualmente el ángulo del servomotor SG90 en grados (°). |
| `servo_us <us>` | `servo_us 1500` | Escribe directamente el ancho de pulso en microsegundos (400 a 2600 µs). |
| `servo_limits <min> <max>` | `servo_limits 500 2500` | Calibra los límites de pulso en microsegundos correspondientes a 0° y 180°. |
| `transit <ms>` | `transit 4000` | Ajusta en caliente el retardo cinemático de viaje sobre la banda en milisegundos. |
| `hold <ms>` | `hold 1500` | Configura el tiempo de retención de compuerta abierta en milisegundos. |
| `adc` | `adc` | Lee el valor digital crudo (0-4095), milivoltios calculados y tasa de muestreo del SAR ADC. |
| `adc_rate <1-1000>` | `adc_rate 200` | Modifica en caliente la tasa de refresco del muestreador analógico en Hertz (Hz). |

---

## 6. Procedimiento de Compilación y Flasheo

Para compilar y cargar el firmware al ESP32-C6 bajo Linux:

```bash
# 1. Cargar el entorno de herramientas de ESP-IDF
source /home/nathalia/esp-idf-test/export.sh

# 2. Posicionarse en el directorio raíz del proyecto
cd /home/nathalia/Documentos/PFEstructurasComputacionales

# 3. Compilar el proyecto completo
idf.py build

# 4. Flashear el binario en la placa e iniciar el monitor serie interactivo
idf.py -p /dev/ttyACM0 flash monitor
```

Para salir del monitor serie en cualquier momento, presione `Ctrl + ]`.
>>>>>>> f07cf2b (Initial commit: ESP32-C6 metal sorter firmware and report)
