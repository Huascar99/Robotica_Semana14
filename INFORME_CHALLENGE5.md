# Informe Breve · Challenge #5: Ensamblaje Autónomo del Cohete

**Curso:** Fundamentos de Robótica  
**Actividad:** Trabajo Final — Challenge #5: Ensamblaje autónomo del cohete  
**Simulador base:** Challenge #4 (Transporte de componentes espaciales)  

---

## 1. Elementos Reutilizados y Adaptados del Challenge #4

Para mantener continuidad técnica con el Challenge #4, se reutilizaron y ampliaron los siguientes elementos principales:

| Elemento del Challenge #4 | Qué se conservó | Qué se adaptó para Challenge #5 (SPIKE Prime) |
| :--- | :--- | :--- |
| **1. Modelo del mapa 2D y estado del robot** (`motor_robot.py`, `ContextoSimulacionSpikeV3`) | Representación matricial de coordenadas `(fila, columna)`, orientación cardinal (`0°, 90°, 180°, 270°`), seguimiento de posición/rumbo paso a paso y conservación del modo clásico `5×5` en una pestaña dedicada. | Se amplió a una arena **6×6 configurable** (`200 mm/celda`) con **dos componentes del cohete** (Sección `S` en `(1,4)` y Punta `P` en `(5,2)`), **dos zonas de ensamblaje** (`E1` verde en `(3,5)` y `E2` roja en `(5,5)`), **topes sólidos de torre** en `(3,6)` y `(5,6)`, y edición interactiva de obstáculos (agregar, mover, eliminar y reiniciar conservando configuración). |
| **2. Validador AST e intérprete Python SPIKE** (`compilador_spike.py`) | Análisis estático con `ast.parse`, bloqueo de módulos inseguros, ejecución segura con `asyncio` + `runloop.run(main())` y reporte de número de línea. | Se agregó validación explícita de llamadas por módulo contra el subconjunto documentado de la API SPIKE Prime, un **instrumentador AST de bucles** (`InstrumentadorBuclesSPIKE`) que limita ciclos prolongados a **400 iteraciones** informando la línea exacta, y cálculo de **tiempo simulado** en segundos según grados y velocidad. |
| **3. Sensores y manipulación** (`compilador_spike.py`, `templates/index.html`) | Asignación de puertos virtuales `A–F` y panel visual del Hub LEGO SPIKE Prime con matriz LED `5×5`. | El sensor de tacto (`port.F`) pasó a simular un **parachoques frontal físico** que detiene el robot ante obstáculos sólidos sin atravesarlos; el ultrasónico (`port.D`) retorna **`-1`** cuando no hay lectura válida dentro de `850 mm` (estándar oficial SPIKE v3); el manipulador (`port.C`) gestiona dos operaciones verificables y registra errores de alineación. |

---

## 2. Uso de IA Generativa, Prompt Relevante y Ajuste Validado por el Equipo

- **IA generativa utilizada:** Asistente de programación Antigravity (modelo Gemini).
- **Prompt relevante empleado:**
  > *"Amplía el simulador del Challenge #4 en Flask y Python para cumplir el Challenge #5: arena 2D 6×6 con obstáculos configurables (agregar, mover, eliminar y reiniciar manteniendo obstáculos), los tres sensores de LEGO SPIKE Prime (color en port.E, tacto frontal en port.F respetando obstáculos sólidos y ultrasónico en port.D retornando -1 sin lectura válida), límite de ejecución para ciclos mediante AST, y una misión autónoma de dos operaciones de ensamblaje del cohete con versión inicial y versión optimizada."*
- **Ajuste validado por el equipo tras pruebas:**
  Al ejecutar la misión optimizada (`mision_ensamblaje_cohete.py`) eliminando el obstáculo `(1,3)` para comprobar la adaptación del sensor ultrasónico, se detectó que las dos ramas condicionales (`if d_ini <= 300` vs `else`) llegaban a la celda de la Sección `(1,4)` con orientaciones distintas (**Norte** tras rodear vs **Este** al ir directo), lo que desviaba el giro posterior hacia la zona de ensamblaje. El equipo validó el problema en pruebas automatizadas y agregó un giro de normalización al **Este** al cierre de la rama de desvío, logrando que el mismo programa complete las **2/2 operaciones** tanto con obstáculo en `(1,3)` (`16.52 s`) como sin obstáculo (`13.55 s`).

---

## 3. Resultados de las Pruebas Solicitadas

Todas las pruebas se ejecutaron sobre el intérprete real (`compilador_spike.py`) y la interfaz web (`app.py`):

| Prueba | Escenario / Entrada | Resultado Observado | Estado |
| :--- | :--- | :--- | :---: |
| **1. Sensor de Color (`port.E`)** | Recorrido desde Base `(1,1)` hasta `(5,2)` (`prueba_color.py`) | Detecta `color.BLUE (3)` en Base, `color.WHITE (10)` en tránsito y se detiene al reconocer `color.AZURE (4)` (`RGBI: (140, 740, 950, 820)`). | ✓ Aprobada |
| **2. Sensor de Tacto (`port.F`)** | Avance hacia obstáculo sólido en `(1,3)` (`prueba_tacto.py`) | El robot respeta el obstáculo (no entra a `(1,3)`), activa `force_sensor.pressed(port.F) == True` (`65 dN`), retrocede a `(1,1)` y gira al Sur desactivando el sensor (`False`). | ✓ Aprobada |
| **3. Ultrasónico — Posición A (`port.D`)** | Obstáculo en `(1,3)` con robot en `(1,1)` mirando al Este | Lectura en pantalla y programa: **`250 mm`**. El programa frena y desvía al Sur antes del contacto. | ✓ Aprobada |
| **4. Ultrasónico — Obstáculo Movido** | Mismo programa moviendo obstáculo de `(1,3)` a `(1,5)` | La lectura cambia inmediatamente a **`650 mm`** (y si se elimina el obstáculo de fila 1, retorna **`-1`** indicando ausencia de lectura válida). | ✓ Aprobada |
| **5. Instrucción No Compatible** | `await motor_pair.volar_a_marte(motor_pair.PAIR_1, 900)` en línea 6 | Rechazada por validación AST antes de ejecutar: *"Línea 6: Llamada no compatible: 'motor_pair.volar_a_marte()' no forma parte del subconjunto documentado..."* | ✓ Aprobada |
| **6. Límite de Ciclos Prolongados** | `while True: x += 1` en línea 5 | Detenida por el guardia de bucles tras 400 iteraciones: *"Línea 5: Límite de ejecución de ciclos excedido (400 iteraciones)."* | ✓ Aprobada |

---

## 4. Comparación de Optimización: Versión Inicial (v1) vs Versión Optimizada (v2)

Ambas versiones se ejecutaron sobre el **exacto mismo escenario configurable** con obstáculos en `[(1, 3), (3, 3), (4, 4)]` y completaron las **2 operaciones verificables** (*1. Integrar sección del cohete* y *2. Colocar punta del cohete*) en una sola ejecución autónoma utilizando los tres sensores:

| Métrica | Versión Inicial (`mision_inicial_v1.py`) | Versión Optimizada (`mision_ensamblaje_cohete.py`) | Mejora Obtenida |
| :--- | :---: | :---: | :---: |
| **Operaciones logradas** | `2 / 2` | `2 / 2` | 100% cumplimiento |
| **Tiempo simulado (s)** | **29.75 s** | **16.52 s** | **-13.23 s (-44.5%)** |
| **Contactos con obstáculos** | **1** (contacto en `(4,4)`) | **0** | **-100% contactos** |
| **Contactos de alineación (tope torre)** | `2` (confirmación intencional en `E1` y `E2`) | `2` (confirmación intencional en `E1` y `E2`) | Consistente |
| **Errores de alineación** | `0` | `0` | Sin errores |
| **Sensores activos en decisiones** | Color + Tacto + Ultrasónico | Color + Tacto + Ultrasónico | 3 / 3 sensores |

### Principales optimizaciones aplicadas en v2
1. **Detección ultrasónica anticipada (`<= 300 mm` desde `(1,1)`):** evita avanzar hasta `(1,2)` y frenar de emergencia.
2. **Ruta directa por fila 5 hacia la Punta (`(5,2)`):** elimina el contacto innecesario con el obstáculo `(4,4)` que ocurría en v1.
3. **Calibración de velocidades y maniobras:** incremento controlado de velocidades (`720 deg/s` avance, `540 deg/s` giro, `600 deg/s` pinza), eliminación de pausas fijas `sleep_ms(300)` y giro de `180°` en un solo comando (`360°` con `steering=100`).
