# Challenge #4: Transporte de Componentes Espaciales + Compilador LEGO SPIKE Prime v3

Aplicación web interactiva con **dos motores integrados**:
1. **Compilador MicroPython LEGO Education SPIKE Prime v3 (`compilador_spike.py`)**: Permite programar en Python real utilizando las **librerías originales de LEGO SPIKE Prime v3** (`hub`, `runloop`, `motor`, `motor_pair`, `color`, `color_sensor`, `distance_sensor`, `force_sensor`, `color_matrix`, `device`, `orientation`, `app`) sobre un **Hub Virtual LEGO SPIKE Prime (Part 45601)** conectado al mapa espacial `5×5`.
2. **Simulador Clásico Challenge #4 (`motor_robot.py`)**: Validador sintáctico puro con `ast.parse` para comandos directos (`mover`, `recoger`, `entregar`).

---

## 1. Estructura del Proyecto

```text
robotica/
├── app.py                  # Servidor Flask (/ejecutar y /compilar_spike)
├── compilador_spike.py     # Compilador Python + Runtime ejecutable de librerías LEGO SPIKE Prime v3
├── motor_robot.py          # Motor clásico Challenge #4 con validación estricta ast.parse
├── spike_v3_stubs/         # Librerías y stubs originales de LEGO Education SPIKE Prime v3 (23 módulos)
│   ├── hub/                # port, light_matrix, motion_sensor, sound, button, light
│   ├── app/                # bargraph, display, linegraph, music, sound
│   ├── motor.py            # Control individual de motores (run_for_degrees, run_for_time, etc.)
│   ├── motor_pair.py       # Tracción diferencial sincronizada (PAIR_1, move_for_degrees, move_tank...)
│   ├── runloop.py          # Bucle asíncrono oficial (runloop.run, sleep_ms, until)
│   ├── color.py            # Constantes oficiales de color (YELLOW, GREEN, BLUE, RED...)
│   ├── color_sensor.py     # Sensor de color (color, reflection, rgbi)
│   ├── distance_sensor.py  # Sensor ultrasónico de distancia en mm
│   ├── force_sensor.py     # Sensor de fuerza/contacto (pressed, force, raw)
│   ├── color_matrix.py     # Matriz LED 3x3
│   ├── device.py           # Consultas LPF-2 de dispositivos por puerto
│   └── orientation.py      # Constantes de orientación del Hub
├── templates/
│   └── index.html          # Interfaz web con Hub Virtual SPIKE Prime v3, Consola Python y Mapa 5x5
└── README.md               # Documentación técnica y evidencia de pruebas
```

---

## 2. Librerías Originales de LEGO SPIKE Prime v3 Incluidas

Las librerías originales de **LEGO Education SPIKE Prime v3** ya fueron descargadas e integradas directamente en el proyecto en dos formatos complementarios:

1. **Definiciones y Stubs Oficiales (`spike_v3_stubs/`)**:
   - Extraídos de la documentación oficial del firmware `lls-help-python` de LEGO SPIKE v3 (`jvolkening/lego-spike-python-v3-docs`), además del paquete `pyhub-stubs` instalado en el entorno Python (`pip install pyhub-stubs`).
   - Permiten autocompletado (IntelliSense) en VS Code o cualquier IDE agregando `"python.analysis.extraPaths": ["./spike_v3_stubs"]`.
2. **Runtime Ejecutable en el Servidor Web (`compilador_spike.py`)**:
   - Como los módulos originales del Hub físico están compilados en el firmware MicroPython del microcontrolador STM32 del Hub LEGO (`Part 45601`), `compilador_spike.py` implementa en Python todos los módulos originales para que el código de **SPIKE App v3** se compile (`compile()` + `ast.parse()`) y se ejecute con `asyncio` directamente en el navegador web.

### Mapeo de Puertos del Hub Virtual SPIKE Prime v3 en el Mapa 5×5

| Puerto (`hub.port`) | Dispositivo LEGO SPIKE Prime | Función en el Simulador Espacial 5×5 |
| :---: | :--- | :--- |
| **`port.A`** | Motor Mediano Izquierdo (`45603`) | Tracción izquierda del par `motor_pair.PAIR_1` |
| **`port.B`** | Motor Mediano Derecho (`45603`) | Tracción derecha del par `motor_pair.PAIR_1` |
| **`port.C`** | Motor de Garra / Pinza (`45603`) | **`+90°`** cierra la garra y **recoge** el módulo en `(1, 3)`; **`-90°`** abre la garra y **entrega** el módulo en `(3, 4)` |
| **`port.D`** | Sensor de Distancia (`45604`) | `distance_sensor.distance(port.D)` mide la distancia real en `mm` hasta el próximo obstáculo o borde |
| **`port.E`** | Sensor de Color (`45605`) | `color_sensor.color(port.E)` detecta `color.BLUE` en `(1,1)`, `color.YELLOW` en `(1,3)` Módulo, `color.GREEN` en `(3,4)` Entrega y `color.WHITE` en ruta |
| **`port.F`** | Sensor de Fuerza (`45606`) | `force_sensor.pressed(port.F)` devuelve `True` (`60 dN`) cuando el módulo está sujeto a bordo |

### Cinemática de `motor_pair` en la Cuadrícula 5×5
- **Avance recto (`steering = 0`)**: Cada **`360` grados** en `await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0)` avanza **1 celda** en la orientación actual del robot (inicia mirando al **ESTE `0°`**), consumiendo `1` unidad de energía.
- **Giro de 90° a la derecha (`steering = 100`)**: `await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100)` o giro Tank `(400, -400)` rota el robot **`+90°` (sentido horario)** y actualiza el giroscopio (`motion_sensor.tilt_angles()`).
- **Giro de 90° a la izquierda (`steering = -100`)**: `await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, -100)` rota el robot **`-90°` (sentido antihorario)**.

---

## 3. Ejemplo de Programa LEGO SPIKE Prime v3 que Resuelve el Challenge #4

```python
from hub import port, light_matrix, sound
import runloop
import motor
import motor_pair

async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)
    light_matrix.show_image(light_matrix.IMAGE_HAPPY)

    # Avanzar 2 celdas al Este hacia (1, 3) [720 grados = 2 celdas]
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 720, 0, velocity=500)

    # Cerrar garra en port.C (+90 grados) para recoger el módulo M
    await motor.run_for_degrees(port.C, 90, 400)
    await sound.beep(880, 200)

    # Avanzar 1 celda al Este a (1, 4) para rodear obstáculo (2, 3)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=500)

    # Girar 90° al Sur (steering=100, 180 grados) y avanzar 2 celdas a (3, 4)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=360)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 720, 0, velocity=500)

    # Abrir garra en port.C (-90 grados) para entregar el módulo en (3, 4)
    await motor.run_for_degrees(port.C, -90, 400)
    await light_matrix.write("OK")
    print("Misión SPIKE Prime v3 completada con éxito!")

runloop.run(main())
```

---

## 4. Instalación y Ejecución

```bash
pip install flask pyhub-stubs
python app.py
```
Abre en tu navegador: `http://127.0.0.1:5000`
