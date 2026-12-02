# Componentes del Balancín Mendelevich

Robot péndulo invertido de dos ruedas: se mantiene en equilibrio, sigue una línea negra,
esquiva obstáculos rodeándolos y se controla de forma remota por WiFi o USB.

Todo se conecta a una placa **Black Pill (STM32F411)**, que no se detalla en esta lista.

---

## Resumen

| # | Componente | Modelo | Cant. | Función en el robot | Conexión |
|---|---|---|:---:|---|---|
| 1 | Motorreductor con encoder | **N20, 1000 RPM** | 2 | Mueven las ruedas y miden cuánto giran | PWM + 2 señales de encoder |
| 2 | Driver de motores | ⚠️ *a completar* | 1 | Da potencia a los motores en ambos sentidos | 4 señales PWM |
| 3 | IMU (acelerómetro + giroscopio) | **MPU-6050** | 1 | Mide la inclinación para el equilibrio | I2C + interrupción |
| 4 | Display OLED | **SSD1306, 128×64** | 1 | Muestra estado, sensores y parámetros | I2C |
| 5 | Módulo WiFi | **ESP-01 (ESP8266)** | 1 | Comunicación inalámbrica con la app Qt | UART |
| 6 | Sensor de línea infrarrojo | ⚠️ *a completar* | 4 | Detectan la línea negra del piso | Analógico (ADC) |
| 7 | Sensor de obstáculos infrarrojo | ⚠️ *a completar* | 4 | Detectan objetos al frente y a los costados | Analógico (ADC) |
| 8 | Rueda | Ø 56,5 mm | 2 | Tracción | — |
| 9 | LED indicador | — | 1 | Señal de funcionamiento | GPIO |
| 10 | Alimentación | ⚠️ *a completar* | — | Energía para todo el robot | — |

---

## Detalle por componente

### 1. Motorreductores N20 con encoder (×2)

Motores de corriente continua con caja reductora y encoder incorporado, uno por rueda.

| Dato | Valor |
|---|---|
| Velocidad | 1000 RPM en el eje de salida |
| Encoder | Cuadratura, 2 canales (A y B) |
| Resolución usada | 28 cuentas por vuelta de rueda (cuadratura 4×) |
| Velocidad máxima del robot | ~2,96 m/s (1000 RPM × 17,75 cm de perímetro de rueda) |
| Lectura del encoder | Por muestreo a 4 kHz |

**Para qué se usan los encoders:** medir la velocidad real del robot (control de
velocidad en el seguidor de línea), calcular la posición recorrida (odometría) y frenar
o corregir el rumbo según cuánto giró cada rueda.

| Señal | Pin |
|---|---|
| Encoder derecho A / B | PA8 / PB13 |
| Encoder izquierdo A / B | PB14 / PB15 |

### 2. Driver de motores (×1)

Puente H doble: controla la velocidad y el sentido de giro de los dos motores.

| Dato | Valor |
|---|---|
| Modelo | ⚠️ *a completar* |
| Esquema de control | Dos entradas por motor: una recibe PWM y la otra queda en 0, según el sentido |
| Frecuencia de PWM | ~100 kHz (fuera del rango audible) |
| Resolución | 960 niveles de potencia |

| Señal | Pin |
|---|---|
| Motor derecho, entradas 1 / 2 | PB4 / PB5 (timer TIM3) |
| Motor izquierdo, entradas 1 / 2 | PB6 / PB7 (timer TIM4) |

### 3. IMU MPU-6050 (×1)

Sensor de 6 ejes: acelerómetro de 3 ejes y giroscopio de 3 ejes. Es el sensor principal
del robot: sin él no hay equilibrio.

| Dato | Valor |
|---|---|
| Rango del acelerómetro | ±2 g |
| Rango del giroscopio | ±250 °/s |
| Filtro interno (DLPF) | ~44 Hz |
| Frecuencia de lectura | 100 Hz (sincronizada con el control) |
| Dirección I2C | 0x68 |
| Bus | I2C a 400 kHz, lectura por DMA de 14 bytes |

**Para qué se usa:** el ángulo de inclinación (combinando acelerómetro y giroscopio con
un filtro complementario) alimenta el control PID de equilibrio. El giroscopio vertical
mide además los giros del robot: giros de 90° del esquive, rumbo y odometría.

| Señal | Pin |
|---|---|
| SCL / SDA | PB8 / PB9 (compartido con el display) |
| INT (dato listo) | PB12 |

### 4. Display OLED SSD1306 (×1)

Pantalla monocromática de 128×64 píxeles.

| Dato | Valor |
|---|---|
| Resolución | 128 × 64 píxeles |
| Dirección I2C | 0x3C |
| Bus | I2C, compartido con el MPU-6050, envío por DMA |
| Pantallas | 8, se cambian con pulsación larga del botón |

**Para qué se usa:** muestra el modo del robot, el estado del seguidor de línea y del
esquive, los valores de los sensores, los parámetros del PID y los avisos de caída y WiFi.

| Señal | Pin |
|---|---|
| SCL / SDA | PB8 / PB9 |

### 5. Módulo WiFi ESP-01 (×1)

Módulo basado en el chip ESP8266, manejado por comandos AT.

| Dato | Valor |
|---|---|
| Comunicación con la placa | UART a 115.200 baudios |
| Protocolo de red | UDP (escucha en el puerto 30000, envía al 30010) |
| Modos | Station (se conecta a una red) o SoftAP (crea la red `Balancin`) |
| Alimentación | 3,3 V |

**Para qué se usa:** comunicarse con la aplicación Qt sin cables, para enviar telemetría
(ángulo, PID, sensores, odometría) y recibir comandos (cambio de modo, ajuste de
parámetros, control manual).

| Señal | Pin |
|---|---|
| TX / RX | PA9 / PA10 |
| CH_PD (habilitación) | PB2 |

### 6. Sensores de línea infrarrojos (×4)

Sensores reflectivos analógicos, en fila en la parte delantera inferior.

| Dato | Valor |
|---|---|
| Modelo | ⚠️ *a completar* |
| Disposición | 4 en fila, separados 11,5 mm (34,5 mm de ancho total) |
| Lectura | Analógica, 12 bits (0–4095) |
| Valores típicos | piso blanco ~1800 · cinta negra ~3800 · umbral 3000 |

**Para qué se usan:** calcular dónde está la línea respecto del centro del robot. Ese
error alimenta un segundo PID que decide cuánto girar.

| Sensor | Pin |
|---|---|
| Línea 1 a 4 | PA1, PA2, PA3, PA4 |

### 7. Sensores de obstáculos infrarrojos (×4)

Sensores analógicos de largo alcance: dos miran al frente y dos a los costados.

| Dato | Valor |
|---|---|
| Modelo | ⚠️ *a completar* |
| Lectura | Analógica, 12 bits: **cuanto más cerca el objeto, más bajo el valor** |

| Sensor | Ubicación | Pin | Uso |
|---|---|---|---|
| ADC5 | lateral derecho | PA5 | bordear el objeto al esquivar hacia la izquierda |
| ADC6 | frontal | PA6 | detectar el objeto y mantener la distancia |
| ADC7 | lateral izquierdo | PA7 | bordear el objeto al esquivar hacia la derecha |
| ADC8 | frontal | PB0 | detectar el objeto y mantener la distancia |

**Para qué se usan:** detectar un obstáculo sobre la línea, frenar a una distancia fija,
girar 90° y rodearlo siguiendo su costado hasta reencontrar la línea.

### 8. Ruedas (×2)

| Dato | Valor |
|---|---|
| Diámetro | 56,5 mm (radio 2,825 cm) |
| Perímetro | 17,75 cm por vuelta |

### 9. LED indicador (×1)

LED externo que titila mientras el programa está funcionando.

| Señal | Pin |
|---|---|
| LED | PB10 |

### 10. Alimentación

| Dato | Valor |
|---|---|
| Tipo de batería | ⚠️ *a completar* |
| Tensión | ⚠️ *a completar* |
| Regulación | ⚠️ *a completar* (el ESP-01 y el MPU-6050 usan 3,3 V) |

---

## Diagrama de conexiones

```mermaid
flowchart LR
    BP["<b>Black Pill</b><br/>STM32F411"]

    subgraph SENS["Sensores"]
        MPU["MPU-6050<br/>acelerometro + giroscopio"]
        LIN["4 sensores de linea<br/>infrarrojos"]
        OBJ["4 sensores de obstaculos<br/>infrarrojos"]
        ENC["2 encoders<br/>de los motores N20"]
    end

    subgraph ACT["Actuadores"]
        DRV["Driver de motores<br/>puente H doble"]
        MOT["2 motores N20<br/>1000 RPM"]
    end

    subgraph COM["Interfaz y comunicacion"]
        OLED["Display OLED<br/>SSD1306 128x64"]
        ESP["ESP-01<br/>WiFi"]
        LED["LED indicador"]
    end

    QT["App Qt<br/>en la PC"]

    MPU -->|"I2C"| BP
    OLED <-->|"I2C"| BP
    LIN -->|"ADC 1-4"| BP
    OBJ -->|"ADC 5-8"| BP
    ENC -->|"cuadratura"| BP
    BP -->|"4 x PWM"| DRV
    DRV --> MOT
    ESP <-->|"UART"| BP
    BP --> LED
    ESP -.-|"WiFi UDP"| QT
    BP -.-|"USB"| QT
```

> En la placa Black Pill también se usan el **botón KEY** (PA0, para cambiar de modo y
> de pantalla) y su **LED integrado** (PC13). Como son parte de la placa, no aparecen en
> la lista.

---

## Datos a completar

Los modelos marcados con ⚠️ no figuran en el código del firmware, así que hay que
completarlos a mano antes de la presentación:

- [ ] Modelo del **driver de motores** (puente H de dos entradas por motor)
- [ ] Modelo de los **sensores de línea**
- [ ] Modelo de los **sensores de obstáculos**
- [ ] **Batería**: tipo, tensión y capacidad
- [ ] **Regulación de tensión**: cómo se obtienen los 3,3 V del ESP-01 y del MPU-6050
