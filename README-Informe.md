# Challenge #5: Ensamblaje Autónomo del Cohete · Simulador LEGO SPIKE Prime v3

Aplicación web interactiva que amplía el simulador del **Challenge #4: Transporte de componentes espaciales** para simular un robot **LEGO Education SPIKE Prime** ejecutando código Python real con la sintaxis oficial de SPIKE Prime v3 en un escenario 2D configurable (`6×6`) inspirado en *WRO Rocket Assembly*.

---

## 1. Estructura del Proyecto

```text
robotica/
├── app.py                        # Servidor Flask (/, /ejecutar, /compilar_spike, /sensores_preview)
├── compilador_spike.py           # Intérprete Python SPIKE Prime v3, validación AST, guardia de bucles y física 6x6
├── motor_robot.py                # Motor clásico Challenge #4 conservado por continuidad
├── mision_ensamblaje_cohete.py   # Programa autónomo optimizado (v2) listo para cargar y ejecutar
├── mision_inicial_v1.py          # Programa autónomo inicial (v1) para comparación antes/después
├── spike_v3_stubs/               # Stubs oficiales de LEGO Education SPIKE Prime v3 (IntelliSense)
├── templates/
│   └── index.html                # Interfaz 2D interactiva, editor Python, Hub Virtual y tabla comparativa
├── INFORME_CHALLENGE5.md         # Informe breve del Challenge #5 con resultados de pruebas
└── README-Informe.md             # Documentación técnica, ejecución y referencia de API admitida
```

---

## 2. Instrucciones de Instalación y Ejecución

Requisitos: **Python 3.10+** y **Flask**.

```bash
pip install flask
python app.py
```

Luego abre en tu navegador: `http://127.0.0.1:5000`

En la interfaz web puedes:
1. **Configurar obstáculos** en la arena `6×6` antes de ejecutar: *Agregar/Quitar*, *Mover*, *Eliminar*, *Defecto* o *Limpiar*. Las lecturas de sensores se actualizan al instante.
2. **Escribir, pegar o cargar (`.py`)** un programa Python de SPIKE Prime (o elegir uno de los 7 programas integrados de 1 clic).
3. **Ejecutar**, **Detener** en cualquier momento y **Reiniciar** conservando la misma configuración de obstáculos para repetir pruebas o comparar versiones.

---

## 3. Asignación de Puertos Virtuales y Ubicación en el Robot

| Puerto (`hub.port`) | Dispositivo LEGO SPIKE Prime | Ubicación física en el robot | Función en el simulador |
| :---: | :--- | :--- | :--- |
| **`port.A`** | Motor Mediano Izquierdo (`45603`) | Chasis lateral izquierdo | Tracción izquierda de `motor_pair.PAIR_1` |
| **`port.B`** | Motor Mediano Derecho (`45603`) | Chasis lateral derecho | Tracción derecha de `motor_pair.PAIR_1` |
| **`port.C`** | Motor Auxiliar Manipulador (`45603`) | Pinza frontal superior | `+90°` cierra pinza (recoger Sección `S` o Punta `P`); `-90°` abre pinza (ensamblar en `E1` o `E2`) |
| **`port.D`** | Sensor de Distancia Ultrasónica (`45604`) | Frontal, apuntando hacia adelante | Estima distancia en **mm** (`50–850 mm`) al obstáculo o tope frontal. Retorna **`-1`** cuando no hay lectura válida dentro del alcance frontal (`> 850 mm` o espacio abierto). |
| **`port.E`** | Sensor de Color (`45605`) | Inferior-frontal, apuntando al suelo | Detecta la marca de color bajo el robot: `BLUE` salida `(1,1)`, `YELLOW` Sección `(1,4)`, `AZURE` Punta `(5,2)`, `GREEN` Ensamblaje 1 `(3,5)`, `RED` Ensamblaje 2 `(5,5)`, `WHITE` piso libre. |
| **`port.F`** | Sensor de Tacto / Fuerza (`45606`) | Parachoques frontal | `pressed(port.F)` retorna `True` (`65–70 dN`) al entrar en contacto con un obstáculo sólido, borde o tope de la torre de lanzamiento. El robot respeta los obstáculos sólidos y no los atraviesa. |

---

## 4. Subconjunto Documentado de la API Python de SPIKE Prime Admitida

### Estructura y Control de Flujo
- `async def main():` y `runloop.run(main())`
- `await` para llamadas asíncronas, `await runloop.sleep_ms(ms)`, `await runloop.until(fn, timeout)`
- Variables, funciones (`def` / `async def`), condicionales (`if / elif / else`), ciclos (`while`, `for`) con límite de seguridad automático de **400 iteraciones** para evitar bucles infinitos.
- `print(...)` con salida en la consola integrada.

### Par de Motores (`import motor_pair`)
- `motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)` / `motor_pair.unpair(pair)`
- `await motor_pair.move_for_degrees(pair, degrees, steering, velocity=360)` *(360° = 1 celda = 200 mm; `steering = ±100` y `180°` = giro de 90°)*
- `await motor_pair.move_for_time(pair, duration_ms, steering, velocity=360)`
- `await motor_pair.move_tank_for_degrees(pair, degrees, left_vel, right_vel)`
- `await motor_pair.move_tank_for_time(pair, left_vel, right_vel, duration_ms)`
- `motor_pair.stop(pair)`

### Motor Auxiliar de Manipulación (`import motor`)
- `await motor.run_for_degrees(port.C, degrees, velocity)`
- `await motor.run_for_time(port.C, duration_ms, velocity)`
- `await motor.run_to_relative_position(port.C, position, velocity)`
- `motor.stop(port.C)`, `motor.relative_position(port.C)`, `motor.reset_relative_position(port.C, 0)`

### Sensores (`color_sensor`, `force_sensor`, `distance_sensor`, `color`)
- `color_sensor.color(port.E)`, `color_sensor.reflection(port.E)`, `color_sensor.rgbi(port.E)`
- Constantes `color.BLUE`, `color.YELLOW`, `color.AZURE`, `color.GREEN`, `color.RED`, `color.WHITE`, `color.BLACK`, `color.UNKNOWN`
- `force_sensor.pressed(port.F)`, `force_sensor.force(port.F)`, `force_sensor.raw(port.F)`
- `distance_sensor.distance(port.D)` *(en mm; **`-1`** indica ausencia de lectura válida)*

### Hub (`from hub import port, light_matrix, sound, motion_sensor`)
- `light_matrix.show_image(...)`, `await light_matrix.write("OK")`, `light_matrix.clear()`
- `await sound.beep(freq, duration)`
- `motion_sensor.tilt_angles()`, `motion_sensor.reset_yaw(0)`

### Validación de Errores
Cualquier módulo prohibido (`os`, `sys`, etc.), instrucción incompatible (p. ej. `motor_pair.volar_a_marte(...)` o llamadas del modo clásico `mover()`), error de sintaxis o bucle infinito es interceptado e informado con su **número de línea**.
