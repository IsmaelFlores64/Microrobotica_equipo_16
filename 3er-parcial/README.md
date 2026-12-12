# Microrobotica
# Péndulo PID · Control de torque por corriente

Proyecto de control de un péndulo accionado por motorreductor GA25-370 con encoder. El ESP32 mide la corriente del motor con un sensor ACS712-30A, estima el torque a partir de esa corriente y ajusta el PWM mediante un lazo PI de corriente para mantener el torque objetivo. Un sensor FC-51 sirve como referencia de posición del péndulo y el LCD I2C muestra las RPM, el ángulo y la corriente.

---

## 1. Materiales

| Cantidad | Componente | Función en el proyecto |
|---|---|---|
| 1 | ESP32 (DevKit) | Controlador principal: PI, lectura de sensores, PWM |
| 1 | Driver L298N | Puente H para controlar el motor (sentido y PWM) |
| 1 | Motorreductor GA25-370 con encoder, 12 V DC | Actuador del péndulo (versión de 330 RPM en la tabla de Kt) |
| 1 | Sensor de corriente ACS712-30A | Medición de corriente del motor |
| 1 | Sensor FC-51 (infrarrojo) | Detección de la marca de referencia del péndulo (90°) |
| 1 | Pantalla LCD 16x2 con módulo I2C (dirección 0x27) | Visualización de RPM, ángulo y corriente |
| 1 | Fuente de alimentación 12 V DC | Alimentación del motor y del L298N |
| 1 | Protoboard con riel + y riel − | Distribución de 3.3 V y GND |
| Varios | Cables dupont, jumpers | Conexiones |

---

## 2. Diagrama de conexiones

El diagrama completo está en `conexiones_pendulo.png`. A continuación se resumen las conexiones principales.

### 2.1 Alimentación

- La fuente de 12 V alimenta el L298N (borne 12 V) y el motor a través del L298N.
- El GND de la fuente, el riel −, el ESP32, el L298N y el ACS712 están **unidos entre sí** (GND común).
- El 5 V del L298N alimenta el ACS712 y el LCD. El jumper de 5 V del L298N debe quedar **puesto**.
- Encoder y FC-51 se alimentan desde el **riel + a 3.3 V**, no a 5 V, porque sus señales dañarían el ESP32.

### 2.2 Tabla de pines del ESP32

| Pin ESP32 | Conexión | Descripción |
|---|---|---|
| D25 | L298N ENA | PWM del motor (quitar el jumper de ENA) |
| D26 | L298N IN1 | Dirección del motor |
| D27 | L298N IN2 | Dirección del motor |
| D34 (ADC1) | ACS712 OUT | Lectura analógica de corriente |
| D19 | FC-51 OUT | Detección de la marca de referencia |
| D21 | LCD SDA | Bus I2C |
| D22 | LCD SCL | Bus I2C |
| D32 | Encoder C1 (canal A) | Interrupción de encoder |
| D33 | Encoder C2 (canal B) | Interrupción de encoder |
| GND | GND común | Referencia de todo el sistema |
| VIN | 5 V del L298N | Solo si se usa el ESP32 sin cable USB |

### 2.3 Conexión de potencia del motor

- L298N OUT1 → ACS712 IP+ → ACS712 IP− → **motor M1 (M+)**. El ACS712 está en serie con el motor.
- L298N OUT2 → **motor M2 (M−)**.

### 2.4 Notas importantes

- **Quitar el jumper de ENA**: el PWM llega por D25 y no debe haber un puente fijo en ENA.
- **Línea punteada del diagrama**: el 5 V del L298N va al VIN del ESP32 solo cuando ya no se use el cable USB. No conectar ambos al mismo tiempo.
- **Revisar los colores del encoder** antes de conectar. Un cableado invertido no daña el sistema, pero produce conteos incorrectos.
- El ACS712 entrega su salida a D34, que es un pin ADC1. Los pines ADC2 no funcionan correctamente cuando el WiFi está activo.

---

## 3. Cálculo de Kt

La constante de torque Kt relaciona el torque con la corriente: τ = Kt · I. Para el control se usa la relación Kt ≈ τ_bloqueo / I_bloqueo.

### 3.1 Datos de la hoja de datos (motor de 330 RPM)

| Parámetro | Motor 330 RPM |
|---|---|
| Tensión (V) | 12 |
| RPM ±10% sin carga | 330 |
| Corriente sin carga (mA) | 100 |
| Relación de transmisión | 26:1 |
| Carga máxima (kg) | 6.6 |
| Diámetro del eje (mm) | 4 |
| **Torque máximo (N·m)** | **0.13** |
| Corriente a carga máxima (A) | 2.5 |
| **Corriente a eje detenido (A)** | **3** |

### 3.2 Cálculo a partir de la hoja de datos

Como el torque máximo se alcanza con el eje detenido, se toma como torque de bloqueo:

**Kt = τ_bloqueo / I_bloqueo = 0.13 N·m / 3 A ≈ 0.0433 N·m/A**

Equivalente a 43.3 mN·m/A.

Este valor es **efectivo a la salida del reductor**, porque el torque de 0.13 N·m está referido al eje de salida (relación 26:1). Es el valor que usa la ley de control I_ref = τ_ref / Kt.

### 3.3 Método experimental (para validar)

1. Fijar una masa conocida m a un brazo de radio r.
2. Calcular el torque: τ = m · g · r, con g = 9.81 m/s².
3. Aumentar la masa o ajustar el brazo hasta que el eje sostenga el brazo en equilibrio.
4. Leer la corriente I con el ACS712 (promedio de muestras).
5. Calcular Kt = τ / I y compararlo con el valor de la hoja de datos.

Ejemplo: m = 0.1 kg, r = 0.05 m → τ = 0.1 × 9.81 × 0.05 ≈ 0.049 N·m. Si la corriente medida es de 1.1 A, entonces Kt ≈ 0.049 / 1.1 ≈ 0.045 N·m/A, cercano al valor de la hoja de datos.

Este Kt se usa en el código como constante `KT = 0.0433;` (N·m/A), o con el valor experimental si difiere.

---

## 4. Explicación del control

El sistema tiene dos niveles: un **lazo externo de torque** (definido por el usuario) y un **lazo interno PI de corriente** (ejecutado en el ESP32).

### 4.1 Flujo general

1. El usuario define un **torque objetivo** τ_ref (N·m).
2. El ESP32 calcula la **corriente objetivo**:

   I_ref = τ_ref / Kt

3. El ESP32 lee la **corriente medida** I_med desde el ACS712 (pin D34).
4. Se convierte la lectura de mV a amperios con el offset y la sensibilidad calibrados.
5. Se filtra la lectura con un promedio móvil.
6. El controlador PI calcula el ciclo de trabajo del PWM.
7. El PWM sale por D25 (ENA) y el sentido por D26 e D27 (IN1, IN2).

### 4.2 Controlador PI

Error de corriente:

e(k) = I_ref − I_med

Salida de control:

u(k) = Kp · e(k) + Ki · Σ e(k) · Δt

El PWM se obtiene limitando u a [0, 255] (8 bits). Se usa **anti-windup** (congelar la integral cuando la salida está saturada) para evitar sobreimpulsos.

Parámetros iniciales sugeridos: Kp bajo, Ki pequeño, sintonizados por prueba y error. Se recomienda empezar con solo P y agregar I cuando la respuesta sea estable.

### 4.3 Medición de torque estimado

τ_est = Kt · I_med

Este valor se grafica en Teleplot junto con la corriente medida. Con esto se comprueba que el torque estimado sigue al torque objetivo.

### 4.4 Medición de posición y velocidad

- **Encoder (D32, D33)**: cuenta pulsos en interrupciones para calcular las RPM del eje.
- **FC-51 (D19)**: detecta la marca de referencia a 90°. Se usa para reiniciar el conteo del ángulo del péndulo.
- **LCD I2C (D21, D22)**: muestra RPM, ángulo (P) e intensidad (I).

### 4.5 Pruebas

1. **Sin carga**: verificar que el PWM sube y baja con el torque objetivo, y que la corriente sigue a I_ref.
2. **Con carga o frenando el eje con la mano**: la corriente aumenta para mantener el torque. Esto demuestra que el sistema mantiene el torque.
3. **Graficar en Teleplot**: torque objetivo frente a torque estimado. La diferencia debe mantenerse pequeña en régimen permanente.