# Guía de Conexión al Dashboard Web y Resumen del Proyecto

## 1. Cómo conectarse para ver el Dashboard (Celular y Computador)

El **ESP32-C6** crea su propia red Wi-Fi en modo **SoftAP** (no requiere router ni conexión a internet). Para abrir el panel en tiempo real sigue estos pasos:

1. Enciende o alimenta el sistema con el **ESP32-C6**.
2. En tu **celular** o **computador**, abre la configuración de **Wi-Fi** y conéctate a la red:
   * **Nombre de red (SSID):** `Banda-Clasificadora-C6`
   * **Contraseña:** `12345678`
   * **Banda:** `2.4 GHz` (seguridad WPA2-PSK)
3. Abre cualquier navegador web (Chrome, Safari, Firefox, Edge) e ingresa la siguiente dirección IP:
   * **URL del Dashboard:** **`http://192.168.4.1`**

> **Nota:** Si tu celular muestra un aviso de *"Sin conexión a internet"* al conectarse a `Banda-Clasificadora-C6`, selecciona **"Mantener conexión"** para que el navegador pueda abrir `http://192.168.4.1`.

### Qué puedes hacer desde el Dashboard
* **Simulación y explicación física del sensor:** diagrama animado del sensor inductivo (`GPIO 4`), campo magnético, corrientes de Foucault, selector de material ($K_m$) y apertura de la compuerta.
* **Telemetría en vivo:** conteo de piezas metálicas, velocidad del motor (`%`), ángulo del servo (`°`), retardo cinemático (`dt`), tiempo promedio del superloop (`µs`), estado de la máquina de estados (`CLOSED` / `WAIT_TRANSIT` / `OPEN`) y barra de progreso cinemático.
* **Control en vivo:** ajustar la velocidad PWM del motor (`0–100%`), detener o arrancar la banda (`Parar banda (0%)` / `Arrancar (15%)`), calibrar el retardo `transit_ms` y `open_ms`, y probar manualmente el servomotor (`Abrir 180°` / `Cerrar 90°`).
* **Consola CLI Web:** ejecutar comandos remotos directamente desde la página (`help`, `status`, `jitter`, `motor <0-100>`, `servo <0-180>`, `transit <ms>`, `hold <ms>`).

---

## 2. Resumen General del Proyecto

### Objetivo
Automatizar la **separación selectiva de metales en flujo continuo (*on-the-fly*)** sobre una banda transportadora, utilizando un microcontrolador **ESP32-C6** (RISC-V de 32 bits a `160 MHz`) con firmware modular en **ESP-IDF / FreeRTOS**.

### Principio de funcionamiento
1. **Reposo:** La compuerta mecánica permanece cerrada a `90°`, desviando material no metálico hacia el depósito ordinario sin detener la banda.
2. **Detección inductiva:** Al pasar una pieza metálica frente al sensor inductivo M12 (`12 V`), las corrientes de Foucault reducen la oscilación del sensor; un optoacoplador **PC817** aísla la señal y la entrega en lógica activa en bajo (`Active-LOW`) al `GPIO 4` con antirrebote no bloqueante de `40 ms`.
3. **Retardo cinemático y clasificación:** El firmware calcula el tiempo de viaje $\Delta t = d / v_b$ (`1500 ms` por defecto, calibrable en vivo). Al cumplirse el retardo, el servomotor **SG90** (`GPIO 2`, PWM `50 Hz`) abre la compuerta a `180°` durante `1200 ms` para desviar el metal hacia reciclaje y regresa a `90°`.

### Arquitectura del Firmware
* **Capa 1 (Drivers / HAL):** Módulos independientes para `motor` (PWM ultrasónico a `25 kHz` sobre driver **TB6612FNG**, evitando ruido audible), `servo`, `inductive`, `jitter_timer`, `adc_sampler`, `oled` (`I2C` `400 kHz`) y `web_ui` (`esp_wifi` + `esp_http_server`).
* **Capa 2 (Superloop no bloqueante):** Ejecución cooperativa en `tskIDLE_PRIORITY` con `taskYIELD()` sin `vTaskDelay`, cronometrada por hardware mediante el registro `TIMG1_T0`.
* **Capa 3 (Aplicación y Diagnóstico):** Máquina de estados finita (FSM), cálculo de *jitter* a `25 kHz` en *Ring Buffer* con algoritmo de Welford, CLI no bloqueante por UART (`115200 baud`) y sincronización hacia la interfaz web cada `100 ms` protegida por sección crítica (`portMUX_TYPE`).
