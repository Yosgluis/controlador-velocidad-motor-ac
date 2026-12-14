# Controlador de Velocidad de Motor AC Monofásico (ESP32)

Controlador digital de potencia por **ángulo de fase (*phase-angle control*)** para motores AC monofásicos de **110V AC @ 60 Hz**, implementado sobre **ESP32 DevKit V1** con doble aislamiento galvánico (**817BX**), etapa de potencia bidireccional con doble MOSFET **IRF740** en configuración anti-serie (*Source* común) sin red *snubber* RC, *watchdog* de red AC y telemetría en tiempo real por pantalla **OLED SSD1306**.

> [!CAUTION]
> **ADVERTENCIA CRÍTICA DE SEGURIDAD — ALTO VOLTAJE (110V AC)**
> Este proyecto interactúa directamente con la red eléctrica de **110V AC** (picos de $\approx 155\text{ V}$). El contacto accidental con la etapa de potencia o el dominio flotante de 12V durante la operación puede causar **lesiones graves o electrocución fatal**.
> - **Nunca** manipules la placa, los MOSFETs o el disipador mientras esté conectada a la red AC.
> - Instala obligatoriamente un **fusible de 1A** en la línea de Fase y utiliza un transformador de aislamiento y sonda diferencial durante pruebas con osciloscopio.
> - Respeta estrictamente la separación física (*creepage* y *clearance*) entre los tres dominios eléctricos del circuito.
> - El uso de este firmware y diseño de hardware es bajo tu propia responsabilidad.

---

## Características Principales

- **Emulación de TRIAC sin red *snubber*:** Los MOSFETs `IRF740` (200V) se disparan tras el retardo de fase $\alpha$ y se mantienen conducidos hasta `8000 µs` (antes del cruce por cero de `8333 µs`), garantizando conmutación suave cerca de corriente cero ($I \approx 0\text{ A}$) sin picos inductivos.
- **Determinismo en tiempo real:** Interrupción externa (`RISING` en `GPIO 27`) y temporizador de hardware de $1\ \mu\text{s}$ (`hw_timer_t`) ejecutados íntegramente en `IRAM_ATTR`, con escritura directa de registros GPIO y secciones críticas (`portMUX_TYPE`).
- **Doble aislamiento galvánico (`817BX`):** Separación total entre el dominio de potencia AC, el dominio flotante de compuerta (`12V DC`) y el dominio lógico del ESP32 (`3.3V DC`).
- **Filtrado y Zona Muerta:** Muestreo ADC de 12 bits (`GPIO 34`) suavizado con filtro EMA ($\alpha = 0.15$) y zona muerta inferior (`< 3%` con histéresis) para apagado limpio del motor.
- **Watchdog de Red AC:** Si dejan de detectarse cruces por cero durante más de **50 ms**, el firmware bloquea inmediatamente `GPIO 18` en `LOW` y exige 3 semiciclos válidos consecutivos para rearmarse.
- **UI OLED No Bloqueante:** Refresco I2C a 400 kHz cada **180 ms** mostrando estado (`RUN`, `STOP`, `NO AC`), porcentaje de velocidad, ángulo $\alpha$ en grados y microsegundos, frecuencia de red y barra de progreso.

---

## Arquitectura de Hardware y Aislamiento Galvánico

El sistema opera sobre **tres dominios eléctricos estrictamente aislados**:

```text
+-----------------------------------+       +----------------------------------+       +----------------------------------+
|    DOMINIO 1: POTENCIA AC         |       |   DOMINIO 2: GATE FLOTANTE       |       |    DOMINIO 3: LÓGICA 3.3V        |
|    (110V AC @ 60 Hz)              |       |   (12V DC Aislados)              |       |    (ESP32 DevKit V1)             |
|                                   |       |                                  |       |                                  |
|  Fase ──[Fusible 1A]──[Motor AC]  |       |                                  |       |                                  |
|                          │        |       |                                  |       |                                  |
|  2x IRF740 (Drain-Drain en serie) |       |  Fuente 12V Iso (0V = Source)    |       |                                  |
|  [Source Común] <─────────────────┼───────┼── 0V AISLADO                     |       |                                  |
|  [Gates]        <─────────────────┼───────┼── R_gate + PullDown 5k + 330Ω <──┼──[817BX #2] <── R 295Ω <── GPIO 18      |
|                                   |       |                                  |       |                                  |
|  Fase/Neutro (4x 10kΩ)            |       |                                  |       |                                  |
|  ──> Puente Rectificador ─────────┼───────┼──────────────────────────────────┼──>[817BX #1] ──> Pull-up 10k ──> GPIO 27|
+-----------------------------------+       +----------------------------------+       +----------------------------------+
                                                                                          │         │
                                                                                       GPIO 34   GPIO 21/22
                                                                                     (Pot 10k)  (OLED 0x3C)
```

---

## Pinout (ESP32 DevKit V1)

| Pin ESP32 | Señal | Tipo | Descripción |
| :---: | :--- | :--- | :--- |
| `GPIO 27` | `PIN_ZC_IN` | `INPUT` (`RISING`) | Detector de cruce por cero (`817BX #1` + pull-up externo de $10\text{ k}\Omega$ a 3.3V). |
| `GPIO 18` | `PIN_GATE_OUT` | `OUTPUT` | Salida de disparo hacia $295\ \Omega \rightarrow$ LED de `817BX #2` $\rightarrow$ driver 12V $\rightarrow$ `IRF740`. |
| `GPIO 34` | `PIN_POT_ADC` | `ADC1_CH6` (12-bit) | Lectura del potenciómetro de $10\text{ k}\Omega$ (`0V`–`3.3V`). |
| `GPIO 21` | `PIN_I2C_SDA` | `I2C SDA` | Bus de datos I2C hacia ST7735 1.8 SPI V1.1
| `GPIO 22` | `PIN_I2C_SCL` | `I2C SCL` | Reloj I2C hacia pantalla ST7735 1.8 SPI V1.1. |

---

## Teoría de Operación y Cálculo del Ángulo de Fase

### 1. Temporización a 60 Hz y Apagado Suave
Para una red de $f = 60\text{ Hz}$, el período completo es $T = 16\,666.7\ \mu\text{s}$ y cada semiciclo dura:

$$T_{\text{half}} = \frac{1}{2 \cdot 60\text{ Hz}} \approx 8333\ \mu\text{s}$$

A diferencia de un TRIAC convencional (que se mantiene en conducción por corriente de mantenimiento hasta el cruce por cero), un MOSFET puede apagarse en cualquier instante. Cortar la corriente en mitad del semiciclo sobre un motor (carga inductiva $L$) sin red *snubber* provocaría un pico de sobretensión destructivo:

$$V_{\text{pico}} = L \cdot \frac{di}{dt}$$

Para evitarlo, el firmware **emula el comportamiento de un TRIAC**:
1. Al detectar el cruce por cero (`RISING` en `GPIO 27`), `GPIO 18` se fuerza a `LOW`.
2. Se espera el retardo de disparo $\alpha$ (`delayUs`, entre `350 µs` y `7550 µs`).
3. Al cumplirse $\alpha$, `GPIO 18` pasa a `HIGH` y enciende ambos MOSFETs `IRF740`.
4. `GPIO 18` **permanece encendido hasta `GATE_OFF_US = 8000 µs`**, momento en que se apaga antes del siguiente cruce por cero (`8333 µs`), permitiendo que la capacitancia de compuerta se descargue por la resistencia *pull-down* de $5\text{ k}\Omega$ justo cuando la corriente sinusoidal tiende a cero.

### 2. Mapeo de Velocidad, Ángulo y Filtrado EMA
- **Filtro EMA en ADC (`GPIO 34`):**
  $$\text{EMA}[n] = 0.15 \cdot x[n] + 0.85 \cdot \text{EMA}[n-1]$$
- **Zona muerta:** Si el porcentaje calculado es `< 3.0%` (con histéresis de reactivación en `3.5%`), el disparo se deshabilita completamente (`GPIO 18 = LOW`).
- **Relación retardo-ángulo:**
  $$\alpha_{\text{deg}} = \left(\frac{t_{\text{delay}}}{8333\ \mu\text{s}}\right) \times 180^\circ$$
- **Voltaje RMS efectivo aproximado aplicado a la carga:**
  $$V_{\text{RMS}}(\alpha) = V_{\text{RMS,red}} \sqrt{1 - \frac{\alpha}{\pi} + \frac{\sin(2\alpha)}{2\pi}}$$

> [!NOTE]
> **Compatibilidad de Motores AC:** El control por ángulo de fase es ideal para **motores universales (con escobillas)** (taladros, amoladoras, licuadoras, routers) y ventiladores de polo sombreado o baja inductancia diseñados para reguladores por fase. No es adecuado para motores de inducción con condensador de arranque permanente que requieran control V/f.

---

## Lista de Materiales (BOM)

| Cantidad | Componente | Especificación / Rol en el Circuito |
| :---: | :--- | :--- |
| 1 | **ESP32 DevKit V1** | Microcontrolador principal (30/38 pines, lógica 3.3V). |
| 2 | **Optoacoplador `817BX`** | Aislamiento galvánico: `#1` cruce por cero, `#2` driver de compuerta. |
| 2 | **MOSFET `IRF740`** | N-Channel 400V, 10A en configuración anti-serie (*Source* común) + disipadores aislados. |
| 1 | **Puente Rectificador** | Onda completa (ej. `DB107` o 4x `1N4007`) para alimentación del LED de `817BX #1`. |
| 1 | **Fuente DC Aislada 12V** | Módulo aislado 12V DC para alimentar el dominio flotante de compuerta. |
| 1 | **Pantalla ST7735 1.8" SPI V1.1** | Display gráfico de 5 pulgadas. |
| 1 | **Potenciómetro $10\text{ k}\Omega$** | Lineal, conectado entre `3.3V`, `GPIO 34` y `GND`. |
| 1 | **Portafusible + Fusible 1A** | Protección contra sobrecorriente en la línea de Fase (110V AC). |
| 4 | **Resistencias $20\text{ k}\Omega$ (1/4W)** | Divisor/limitación en red AC (1 conectada a Fase, 1 con Neutro hacia puente). |
| 3 | **Resistencias $10\text{ k}\Omega$ (1/4W)** | 1x pull-up en `GPIO 27` (`3.3V`); 2x en paralelo ($5\text{ k}\Omega$ eq.) como *pull-down* Gate-Source. |
| 1 | **Resistencia $295\ \Omega$** | Limitación de corriente en LED de `817BX #2` desde `GPIO 18` ($\approx 7.1\text{ mA}$). |
| 1 | **Resistencia $330\ \Omega$** | Limitación de salida en el fototransistor de `817BX #2` hacia los Gates. |
| 2 | **Resistencias de Gate ($10\text{–}47\ \Omega$)** | Amortiguación individual de compuerta para cada `IRF740` (evita oscilaciones parásitas). |

---

## Estructura del Repositorio

```text
controlador-velocidad-motor-ac/
|
└── config.h          # Pinout, constantes de 60 Hz, límites de fase, filtros y timeouts
├── control_motor_ac.ino          # ISRs en IRAM, hw_timer_t, ADC EMA, watchdog AC y UI OLED
├── spec.md               # Especificación técnica y matriz de seguridad
├── plan.md               # Plan de arquitectura e implementación
├── .gitignore            # Exclusión de artefactos de compilación
├── LICENSE               # Licencia MIT
└── README.md             # Documentación técnica completa
```

---

## Compilación y Carga (PlatformIO)

 Clona el repositorio y ábrelo en **VS Code con PlatformIO** (o usa PlatformIO Core CLI):
   ```bash
   git clone https://github.com/Yosgluis/controlador-velocidad-motor-ac.git
   cd controlador-velocidad-motor-ac
   ```

---

## Licencia

Distribuido bajo la licencia **MIT**. Consulta el archivo [LICENSE](LICENSE) para más detalles.
