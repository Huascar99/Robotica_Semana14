import ast
import asyncio
import builtins
import io
import math
import traceback
import types
from typing import Any, Callable, Dict, List, Optional, Tuple

from motor_robot import (
    COLUMNAS,
    ENERGIA_INICIAL,
    FILAS,
    OBSTACULOS,
    POSICION_ENTREGA,
    POSICION_INICIAL,
    POSICION_MODULO,
    RESULTADO_COMPLETADA,
    RESULTADO_ERROR,
    RESULTADO_INCOMPLETA,
)

MODULOS_SPIKE_PERMITIDOS = {
    "hub",
    "hub.port",
    "hub.light_matrix",
    "hub.motion_sensor",
    "hub.sound",
    "hub.button",
    "hub.light",
    "motor",
    "motor_pair",
    "runloop",
    "color",
    "color_sensor",
    "distance_sensor",
    "force_sensor",
    "color_matrix",
    "device",
    "orientation",
    "app",
    "app.bargraph",
    "app.display",
    "app.linegraph",
    "app.music",
    "app.sound",
    "math",
    "time",
}

MODULOS_PROHIBIDOS = {
    "os",
    "sys",
    "subprocess",
    "shutil",
    "socket",
    "pathlib",
    " ctypes",
    "ctypes",
    "importlib",
    "builtins",
    "multiprocessing",
    "threading",
    "urllib",
    "http",
}

NOMBRES_PUERTOS = {0: "A", 1: "B", 2: "C", 3: "D", 4: "E", 5: "F"}

# Patrones 5x5 (valores 0-100) para la matriz LED del Hub SPIKE Prime v3
IMAGENES_MATRIZ_5X5: Dict[int, List[int]] = {
    1: [  # IMAGE_HEART
        0, 100, 0, 100, 0,
        100, 100, 100, 100, 100,
        100, 100, 100, 100, 100,
        0, 100, 100, 100, 0,
        0, 0, 100, 0, 0,
    ],
    2: [  # IMAGE_HEART_SMALL
        0, 0, 0, 0, 0,
        0, 100, 0, 100, 0,
        0, 100, 100, 100, 0,
        0, 0, 100, 0, 0,
        0, 0, 0, 0, 0,
    ],
    3: [  # IMAGE_HAPPY
        0, 100, 0, 100, 0,
        0, 100, 0, 100, 0,
        0, 0, 0, 0, 0,
        100, 0, 0, 0, 100,
        0, 100, 100, 100, 0,
    ],
    4: [  # IMAGE_SMILE
        0, 0, 0, 0, 0,
        0, 100, 0, 100, 0,
        0, 0, 0, 0, 0,
        0, 100, 100, 100, 0,
        0, 0, 0, 0, 0,
    ],
    5: [  # IMAGE_SAD
        0, 100, 0, 100, 0,
        0, 100, 0, 100, 0,
        0, 0, 0, 0, 0,
        0, 100, 100, 100, 0,
        100, 0, 0, 0, 100,
    ],
    7: [  # IMAGE_ANGRY
        100, 0, 0, 0, 100,
        0, 100, 0, 100, 0,
        0, 0, 0, 0, 0,
        100, 100, 100, 100, 100,
        100, 0, 100, 0, 100,
    ],
    9: [  # IMAGE_SURPRISED
        0, 100, 0, 100, 0,
        0, 0, 0, 0, 0,
        0, 100, 100, 100, 0,
        0, 100, 0, 100, 0,
        0, 100, 100, 100, 0,
    ],
    13: [  # IMAGE_YES
        0, 0, 0, 0, 100,
        0, 0, 0, 100, 0,
        100, 0, 100, 0, 0,
        0, 100, 0, 0, 0,
        0, 0, 0, 0, 0,
    ],
    14: [  # IMAGE_NO
        100, 0, 0, 0, 100,
        0, 100, 0, 100, 0,
        0, 0, 100, 0, 0,
        0, 100, 0, 100, 0,
        100, 0, 0, 0, 100,
    ],
    27: [  # IMAGE_ARROW_N
        0, 0, 100, 0, 0,
        0, 100, 100, 100, 0,
        100, 0, 100, 0, 100,
        0, 0, 100, 0, 0,
        0, 0, 100, 0, 0,
    ],
    29: [  # IMAGE_ARROW_E
        0, 0, 100, 0, 0,
        0, 0, 0, 100, 0,
        100, 100, 100, 100, 100,
        0, 0, 0, 100, 0,
        0, 0, 100, 0, 0,
    ],
    31: [  # IMAGE_ARROW_S
        0, 0, 100, 0, 0,
        0, 0, 100, 0, 0,
        100, 0, 100, 0, 100,
        0, 100, 100, 100, 0,
        0, 0, 100, 0, 0,
    ],
    33: [  # IMAGE_ARROW_W
        0, 0, 100, 0, 0,
        0, 100, 0, 0, 0,
        100, 100, 100, 100, 100,
        0, 100, 0, 0, 0,
        0, 0, 100, 0, 0,
    ],
    54: [  # IMAGE_TARGET
        0, 100, 100, 100, 0,
        100, 0, 0, 0, 100,
        100, 0, 100, 0, 100,
        100, 0, 0, 0, 100,
        0, 100, 100, 100, 0,
    ],
}

# Fuente minimalista 5x5 para light_matrix.write()
LETRAS_5X5: Dict[str, List[int]] = {
    "M": [
        100, 0, 0, 0, 100,
        100, 100, 0, 100, 100,
        100, 0, 100, 0, 100,
        100, 0, 0, 0, 100,
        100, 0, 0, 0, 100,
    ],
    "E": [
        100, 100, 100, 100, 0,
        100, 0, 0, 0, 0,
        100, 100, 100, 0, 0,
        100, 0, 0, 0, 0,
        100, 100, 100, 100, 0,
    ],
    "O": [
        0, 100, 100, 100, 0,
        100, 0, 0, 0, 100,
        100, 0, 0, 0, 100,
        100, 0, 0, 0, 100,
        0, 100, 100, 100, 0,
    ],
    "K": [
        100, 0, 0, 100, 0,
        100, 0, 100, 0, 0,
        100, 100, 0, 0, 0,
        100, 0, 100, 0, 0,
        100, 0, 0, 100, 0,
    ],
}


class ErrorejecucionSpike(Exception):
    def __init__(self, motivo: str, linea: Optional[int] = None):
        super().__init__(motivo)
        self.motivo = motivo
        self.linea = linea


def obtener_linea_usuario() -> int:
    stack = traceback.extract_stack()
    for frame in reversed(stack):
        if frame.filename == "<spike_prime_v3>":
            return frame.lineno or 1
    return 1


def analizar_ast_spike(codigo: str) -> Dict[str, Any]:
    try:
        tree = ast.parse(codigo, filename="<spike_prime_v3>")
    except SyntaxError as exc:
        return {
            "valido": False,
            "linea_error": exc.lineno or 1,
            "motivo": f"Error de sintaxis Python ({exc.msg})",
            "modulos_importados": [],
            "funciones_definidas": [],
            "total_nodos_ast": 0,
        }

    modulos_importados: List[str] = []
    funciones_definidas: List[str] = []
    total_nodos = 0

    for node in ast.walk(tree):
        total_nodos += 1
        linea = getattr(node, "lineno", 1)

        if isinstance(node, ast.Import):
            for alias in node.names:
                nombre = alias.name
                raiz = nombre.split(".")[0]
                if raiz in MODULOS_PROHIBIDOS or nombre not in MODULOS_SPIKE_PERMITIDOS:
                    return {
                        "valido": False,
                        "linea_error": linea,
                        "motivo": (
                            f"Módulo '{nombre}' no permitido en el entorno LEGO SPIKE Prime v3. "
                            "Usa las librerías oficiales: hub, motor, motor_pair, runloop, color, "
                            "color_sensor, distance_sensor, force_sensor, color_matrix, device, orientation, app."
                        ),
                        "modulos_importados": modulos_importados,
                        "funciones_definidas": funciones_definidas,
                        "total_nodos_ast": total_nodos,
                    }
                if nombre not in modulos_importados:
                    modulos_importados.append(nombre)

        elif isinstance(node, ast.ImportFrom):
            modulo_base = node.module or ""
            raiz = modulo_base.split(".")[0]
            if raiz in MODULOS_PROHIBIDOS or modulo_base not in MODULOS_SPIKE_PERMITIDOS:
                return {
                    "valido": False,
                    "linea_error": linea,
                    "motivo": (
                        f"Importación desde '{modulo_base}' no permitida en LEGO SPIKE Prime v3."
                    ),
                    "modulos_importados": modulos_importados,
                    "funciones_definidas": funciones_definidas,
                    "total_nodos_ast": total_nodos,
                }
            for alias in node.names:
                completo = f"{modulo_base}.{alias.name}"
                if completo not in modulos_importados:
                    modulos_importados.append(completo)

        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            prefijo = "async def " if isinstance(node, ast.AsyncFunctionDef) else "def "
            funciones_definidas.append(f"{prefijo}{node.name}()")

        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
            if node.func.id in {"eval", "exec", "open", "__import__", "compile", "input"}:
                return {
                    "valido": False,
                    "linea_error": linea,
                    "motivo": f"La función interna '{node.func.id}()' está bloqueada por seguridad en el compilador SPIKE v3.",
                    "modulos_importados": modulos_importados,
                    "funciones_definidas": funciones_definidas,
                    "total_nodos_ast": total_nodos,
                }

    return {
        "valido": True,
        "linea_error": None,
        "motivo": "Compilación AST exitosa (MicroPython LEGO SPIKE Prime v3).",
        "modulos_importados": modulos_importados,
        "funciones_definidas": funciones_definidas,
        "total_nodos_ast": total_nodos,
    }


class ContextoSimulacionSpikeV3:
    """Estado físico del Robot en el mapa 5x5 + Estado del Hub Virtual LEGO SPIKE Prime v3."""

    def __init__(self) -> None:
        self.posicion: Tuple[int, int] = POSICION_INICIAL
        self.energia: int = ENERGIA_INICIAL
        self.estado_modulo: str = "disponible"
        # Orientación del robot en grados: 0=Este, 90=Sur, 180=Oeste, 270=Norte
        self.angulo_robot: int = 0
        self.yaw_offset: int = 0

        # Estado del Hub Virtual SPIKE Prime v3
        self.matriz_led: List[int] = [0] * 25
        self.texto_matriz: str = ""
        self.orientacion_matriz: int = 0
        self.color_luz_power: int = 6  # color.GREEN
        self.color_luz_connect: int = 3  # color.BLUE
        self.ultimo_sonido: str = "Silencio"
        self.volumen_hub: int = 100

        # Puertos A-F (0..5)
        self.motores: Dict[int, Dict[str, int]] = {
            p: {"pos_relativa": 0, "pos_absoluta": 0, "velocidad": 0, "pwm": 0, "status": 0}
            for p in range(6)
        }
        self.pares_motores: Dict[int, Tuple[int, int]] = {
            0: (0, 1),  # PAIR_1 por defecto en A y B
        }

        self.historial_pasos: List[Dict[str, Any]] = []
        self.consola_stdout: List[str] = []
        self.pasos_ejecutados: int = 0
        self.max_pasos: int = 120

    def direccion_actual_nombre(self) -> str:
        ang = self.angulo_robot % 360
        if ang == 0:
            return "este"
        if ang == 90:
            return "sur"
        if ang == 180:
            return "oeste"
        return "norte"

    def delta_actual(self) -> Tuple[int, int]:
        ang = self.angulo_robot % 360
        if ang == 0:
            return (0, 1)
        if ang == 90:
            return (1, 0)
        if ang == 180:
            return (0, -1)
        return (-1, 0)

    def yaw_decidegrees(self) -> int:
        # En SPIKE v3 tilt_angles()[0] devuelve yaw en decidegrees (-1795 a 1800)
        ang = ((self.angulo_robot + self.yaw_offset + 180) % 360) - 180
        return ang * 10

    def calcular_distancia_mm(self) -> int:
        df, dc = self.delta_actual()
        f, c = self.posicion
        pasos_libres = 0
        while True:
            nf, nc = f + df * (pasos_libres + 1), c + dc * (pasos_libres + 1)
            if not (1 <= nf <= FILAS and 1 <= nc <= COLUMNAS):
                break
            if (nf, nc) in OBSTACULOS:
                break
            pasos_libres += 1
        # Cada celda equivale a 200 mm en la arena
        return pasos_libres * 200 + 50

    def detectar_color_celda(self) -> int:
        # color.YELLOW = 7 en (1,3) Módulo, color.GREEN = 6 en (3,4) Entrega,
        # color.BLUE = 3 en (1,1) Base, color.WHITE = 10 en celda normal
        if self.posicion == POSICION_MODULO:
            return 7  # YELLOW
        if self.posicion == POSICION_ENTREGA:
            return 6  # GREEN
        if self.posicion == POSICION_INICIAL:
            return 3  # BLUE
        return 10  # WHITE

    def snapshot_hub(self) -> Dict[str, Any]:
        return {
            "orientacion": self.direccion_actual_nombre(),
            "angulo_grados": self.angulo_robot % 360,
            "yaw_decidegrees": self.yaw_decidegrees(),
            "matriz_led": list(self.matriz_led),
            "texto_matriz": self.texto_matriz,
            "ultimo_sonido": self.ultimo_sonido,
            "distancia_mm": self.calcular_distancia_mm(),
            "color_detectado": self.detectar_color_celda(),
            "fuerza_presionada": self.estado_modulo == "a bordo",
            "motores": {
                NOMBRES_PUERTOS[p]: dict(self.motores[p]) for p in (0, 1, 2)
            },
        }

    def registrar_paso(
        self,
        instruccion: str,
        mensaje: str,
        error: bool = False,
        linea: Optional[int] = None,
    ) -> None:
        self.pasos_ejecutados += 1
        if self.pasos_ejecutados > self.max_pasos:
            raise ErrorejecucionSpike(
                "Límite de seguridad excedido (más de 120 operaciones en bucle).",
                obtener_linea_usuario(),
            )
        num_linea = linea if linea is not None else obtener_linea_usuario()
        self.historial_pasos.append(
            {
                "linea": num_linea,
                "instruccion": instruccion,
                "posicion": list(self.posicion),
                "energia": self.energia,
                "estado_modulo": self.estado_modulo,
                "mensaje": f"Línea {num_linea}: {mensaje}" if error else mensaje,
                "error": error,
                "hub_state": self.snapshot_hub(),
            }
        )

    def avanzar_celdas(self, num_celdas: int, reversa: bool, instruccion_origen: str) -> None:
        linea = obtener_linea_usuario()
        df, dc = self.delta_actual()
        if reversa:
            df, dc = -df, -dc

        nombre_dir = self.direccion_actual_nombre()
        etiqueta_dir = f"{nombre_dir} (reversa)" if reversa else nombre_dir

        for _ in range(max(1, num_celdas)):
            if self.energia <= 0:
                motivo = "Energía agotada (0 unidades restantes). El robot SPIKE Prime no puede desplazarse más."
                self.registrar_paso(instruccion_origen, motivo, error=True, linea=linea)
                raise ErrorejecucionSpike(motivo, linea)

            nueva_fila = self.posicion[0] + df
            nueva_col = self.posicion[1] + dc
            destino = (nueva_fila, nueva_col)

            if not (1 <= nueva_fila <= FILAS and 1 <= nueva_col <= COLUMNAS):
                motivo = f"Movimiento fuera de los límites del mapa 5x5 hacia {destino}."
                self.registrar_paso(instruccion_origen, motivo, error=True, linea=linea)
                raise ErrorejecucionSpike(motivo, linea)

            if destino in OBSTACULOS:
                motivo = f"Colisión detectada: la celda {destino} contiene un obstáculo espacial."
                self.registrar_paso(instruccion_origen, motivo, error=True, linea=linea)
                raise ErrorejecucionSpike(motivo, linea)

            self.posicion = destino
            self.energia -= 1
            self.registrar_paso(
                instruccion_origen,
                f"Chasis SPIKE avanzó al {etiqueta_dir} -> celda {self.posicion}, energía restante: {self.energia}.",
                error=False,
                linea=linea,
            )

    def girar_robot(self, delta_grados: int, instruccion_origen: str) -> None:
        linea = obtener_linea_usuario()
        self.angulo_robot = (self.angulo_robot + delta_grados) % 360
        sentido = "derecha (horario)" if delta_grados > 0 else "izquierda (antihorario)"
        self.registrar_paso(
            instruccion_origen,
            f"Giro de {abs(delta_grados)}° a la {sentido}. Nueva orientación: {self.direccion_actual_nombre().upper()} ({self.angulo_robot}°).",
            error=False,
            linea=linea,
        )

    def accionar_garra(self, grados: int, velocidad: int, instruccion_origen: str) -> None:
        linea = obtener_linea_usuario()
        esfuerzo = grados * (1 if velocidad >= 0 else -1)
        if esfuerzo > 0:
            if self.posicion != POSICION_MODULO:
                motivo = f"Garra activada en {self.posicion}, pero el módulo de comunicaciones está en {POSICION_MODULO}."
                self.registrar_paso(instruccion_origen, motivo, error=True, linea=linea)
                raise ErrorejecucionSpike(motivo, linea)
            if self.estado_modulo != "disponible":
                motivo = f"El módulo no está disponible para recoger (estado actual: '{self.estado_modulo}')."
                self.registrar_paso(instruccion_origen, motivo, error=True, linea=linea)
                raise ErrorejecucionSpike(motivo, linea)
            self.estado_modulo = "a bordo"
            self.registrar_paso(
                instruccion_origen,
                f"Garra motorizada (port.C) cerró pinza en {self.posicion}: Módulo recogido ('a bordo').",
                error=False,
                linea=linea,
            )
        elif esfuerzo < 0:
            if self.posicion != POSICION_ENTREGA:
                motivo = f"Intento de liberación de carga en {self.posicion}, fuera de la zona de ensamblaje {POSICION_ENTREGA}."
                self.registrar_paso(instruccion_origen, motivo, error=True, linea=linea)
                raise ErrorejecucionSpike(motivo, linea)
            if self.estado_modulo != "a bordo":
                motivo = f"No se puede entregar: la garra no lleva el módulo a bordo (estado actual: '{self.estado_modulo}')."
                self.registrar_paso(instruccion_origen, motivo, error=True, linea=linea)
                raise ErrorejecucionSpike(motivo, linea)
            self.estado_modulo = "entregado"
            self.registrar_paso(
                instruccion_origen,
                f"Garra motorizada (port.C) abrió pinza en {self.posicion}: ¡Módulo entregado exitosamente!",
                error=False,
                linea=linea,
            )


def construir_modulos_spike_v3(ctx: ContextoSimulacionSpikeV3) -> Dict[str, types.ModuleType]:
    modulos: Dict[str, types.ModuleType] = {}

    # 1. Módulo orientation
    mod_orientation = types.ModuleType("orientation")
    mod_orientation.UP = 0
    mod_orientation.RIGHT = 1
    mod_orientation.DOWN = 2
    mod_orientation.LEFT = 3
    modulos["orientation"] = mod_orientation

    # 2. Módulo color
    mod_color = types.ModuleType("color")
    mod_color.BLACK = 0
    mod_color.MAGENTA = 1
    mod_color.PURPLE = 2
    mod_color.BLUE = 3
    mod_color.AZURE = 4
    mod_color.TURQUOISE = 5
    mod_color.GREEN = 6
    mod_color.YELLOW = 7
    mod_color.ORANGE = 8
    mod_color.RED = 9
    mod_color.WHITE = 10
    mod_color.UNKNOWN = -1
    modulos["color"] = mod_color

    # 3. Submódulo hub.port
    mod_port = types.ModuleType("hub.port")
    mod_port.A = 0
    mod_port.B = 1
    mod_port.C = 2
    mod_port.D = 3
    mod_port.E = 4
    mod_port.F = 5
    modulos["hub.port"] = mod_port

    # 4. Submódulo hub.light_matrix
    mod_light_matrix = types.ModuleType("hub.light_matrix")
    mod_light_matrix.IMAGE_HEART = 1
    mod_light_matrix.IMAGE_HEART_SMALL = 2
    mod_light_matrix.IMAGE_HAPPY = 3
    mod_light_matrix.IMAGE_SMILE = 4
    mod_light_matrix.IMAGE_SAD = 5
    mod_light_matrix.IMAGE_CONFUSED = 6
    mod_light_matrix.IMAGE_ANGRY = 7
    mod_light_matrix.IMAGE_ASLEEP = 8
    mod_light_matrix.IMAGE_SURPRISED = 9
    mod_light_matrix.IMAGE_SILLY = 10
    mod_light_matrix.IMAGE_FABULOUS = 11
    mod_light_matrix.IMAGE_MEH = 12
    mod_light_matrix.IMAGE_YES = 13
    mod_light_matrix.IMAGE_NO = 14
    mod_light_matrix.IMAGE_ARROW_N = 27
    mod_light_matrix.IMAGE_ARROW_E = 29
    mod_light_matrix.IMAGE_ARROW_S = 31
    mod_light_matrix.IMAGE_ARROW_W = 33
    mod_light_matrix.IMAGE_GO_RIGHT = 35
    mod_light_matrix.IMAGE_GO_LEFT = 36
    mod_light_matrix.IMAGE_GO_UP = 37
    mod_light_matrix.IMAGE_GO_DOWN = 38
    mod_light_matrix.IMAGE_TARGET = 54
    mod_light_matrix.SHOWING = 0
    mod_light_matrix.SUCCESS = 1
    mod_light_matrix.CANCELLED = 2

    def lm_clear() -> None:
        ctx.matriz_led = [0] * 25
        ctx.texto_matriz = ""

    def lm_get_orientation() -> int:
        return ctx.orientacion_matriz

    def lm_set_orientation(top: int) -> int:
        ctx.orientacion_matriz = int(top)
        return ctx.orientacion_matriz

    def lm_get_pixel(x: int, y: int) -> int:
        if 0 <= x < 5 and 0 <= y < 5:
            return ctx.matriz_led[y * 5 + x]
        return 0

    def lm_set_pixel(x: int, y: int, intensity: int) -> None:
        if 0 <= x < 5 and 0 <= y < 5:
            ctx.matriz_led[y * 5 + x] = max(0, min(100, int(intensity)))

    def lm_show(pixels: List[int]) -> None:
        vals = list(pixels)[:25]
        while len(vals) < 25:
            vals.append(0)
        ctx.matriz_led = [max(0, min(100, int(v))) for v in vals]

    def lm_show_image(image: int) -> None:
        patron = IMAGENES_MATRIZ_5X5.get(int(image))
        if patron:
            ctx.matriz_led = list(patron)
        else:
            ctx.matriz_led = [100 if (i % 2 == 0) else 0 for i in range(25)]
        ctx.registrar_paso(
            f"light_matrix.show_image({image})",
            f"Matriz LED 5x5 del Hub actualizó icono #{image}.",
        )

    async def lm_write(text: str, intensity: int = 100, time_per_character: int = 500) -> int:
        ctx.texto_matriz = str(text)
        ch = str(text).strip().upper()[:1]
        if ch in LETRAS_5X5:
            ctx.matriz_led = [int(v * (intensity / 100.0)) for v in LETRAS_5X5[ch]]
        else:
            ctx.matriz_led = list(IMAGENES_MATRIZ_5X5[3])
        ctx.registrar_paso(
            f'light_matrix.write("{text}")',
            f'Matriz LED 5x5 del Hub mostró texto: "{text}".',
        )
        return mod_light_matrix.SUCCESS

    mod_light_matrix.clear = lm_clear
    mod_light_matrix.get_orientation = lm_get_orientation
    mod_light_matrix.set_orientation = lm_set_orientation
    mod_light_matrix.get_pixel = lm_get_pixel
    mod_light_matrix.set_pixel = lm_set_pixel
    mod_light_matrix.show = lm_show
    mod_light_matrix.show_image = lm_show_image
    mod_light_matrix.write = lm_write
    modulos["hub.light_matrix"] = mod_light_matrix

    # 5. Submódulo hub.motion_sensor
    mod_motion = types.ModuleType("hub.motion_sensor")
    mod_motion.TAPPED = 0
    mod_motion.DOUBLE_TAPPED = 1
    mod_motion.SHAKEN = 2
    mod_motion.FALLING = 3
    mod_motion.UNKNOWN = -1
    mod_motion.TOP = 0
    mod_motion.FRONT = 1
    mod_motion.RIGHT = 2
    mod_motion.BOTTOM = 3
    mod_motion.BACK = 4
    mod_motion.LEFT = 5

    def ms_acceleration(raw_unfiltered: bool = False) -> Tuple[int, int, int]:
        return (0, 0, 1000)

    def ms_angular_velocity(raw_unfiltered: bool = False) -> Tuple[int, int, int]:
        return (0, 0, 0)

    def ms_gesture() -> int:
        return mod_motion.UNKNOWN

    def ms_get_yaw_face() -> int:
        return mod_motion.TOP

    def ms_quaternion() -> Tuple[float, float, float, float]:
        rad = math.radians(ctx.angulo_robot)
        return (math.cos(rad / 2), 0.0, 0.0, math.sin(rad / 2))

    def ms_reset_tap_count() -> None:
        pass

    def ms_reset_yaw(angle: int = 0) -> None:
        ctx.yaw_offset = int(angle) - ctx.angulo_robot

    def ms_set_yaw_face(up: int) -> bool:
        return True

    def ms_stable() -> bool:
        return True

    def ms_tap_count() -> int:
        return 0

    def ms_tilt_angles() -> Tuple[int, int, int]:
        return (ctx.yaw_decidegrees(), 0, 0)

    def ms_up_face() -> int:
        return mod_motion.TOP

    mod_motion.acceleration = ms_acceleration
    mod_motion.angular_velocity = ms_angular_velocity
    mod_motion.gesture = ms_gesture
    mod_motion.get_yaw_face = ms_get_yaw_face
    mod_motion.quaternion = ms_quaternion
    mod_motion.reset_tap_count = ms_reset_tap_count
    mod_motion.reset_yaw = ms_reset_yaw
    mod_motion.set_yaw_face = ms_set_yaw_face
    mod_motion.stable = ms_stable
    mod_motion.tap_count = ms_tap_count
    mod_motion.tilt_angles = ms_tilt_angles
    mod_motion.up_face = ms_up_face
    modulos["hub.motion_sensor"] = mod_motion

    # 6. Submódulo hub.sound
    mod_sound = types.ModuleType("hub.sound")
    mod_sound.ANY = -2
    mod_sound.DEFAULT = -1
    mod_sound.WAVEFORM_SINE = 0
    mod_sound.WAVEFORM_TRIANGLE = 1
    mod_sound.WAVEFORM_SQUARE = 2
    mod_sound.WAVEFORM_SAWTOOTH = 3

    async def snd_beep(
        freq: int = 440,
        duration: int = 500,
        volume: int = 100,
        *,
        attack: int = 0,
        decay: int = 0,
        sustain: int = 100,
        release: int = 0,
        transition: int = 10,
        waveform: int = 0,
        channel: int = -1,
    ) -> int:
        ctx.ultimo_sonido = f"{freq} Hz ({duration} ms)"
        ctx.registrar_paso(
            f"sound.beep({freq}, {duration})",
            f"Altavoz del Hub emitió tono de {freq} Hz durante {duration} ms.",
        )
        return 1

    def snd_stop() -> None:
        ctx.ultimo_sonido = "Silencio"

    def snd_volume(vol: int) -> None:
        ctx.volumen_hub = max(0, min(100, int(vol)))

    mod_sound.beep = snd_beep
    mod_sound.stop = snd_stop
    mod_sound.volume = snd_volume
    modulos["hub.sound"] = mod_sound

    # 7. Submódulo hub.button
    mod_button = types.ModuleType("hub.button")
    mod_button.LEFT = 0
    mod_button.POWER = 1
    mod_button.RIGHT = 2
    mod_button.CONNECT = 3

    def btn_pressed(btn: int) -> int:
        return 0

    mod_button.pressed = btn_pressed
    modulos["hub.button"] = mod_button

    # 8. Submódulo hub.light
    mod_light = types.ModuleType("hub.light")
    mod_light.POWER = 0
    mod_light.CONNECT = 1

    def lgt_color(light_id: int, col: int, *rgb: int) -> None:
        if light_id == mod_light.POWER:
            ctx.color_luz_power = int(col)
        else:
            ctx.color_luz_connect = int(col)

    mod_light.color = lgt_color
    modulos["hub.light"] = mod_light

    # 9. Paquete principal hub
    mod_hub = types.ModuleType("hub")
    mod_hub.port = mod_port
    mod_hub.light_matrix = mod_light_matrix
    mod_hub.motion_sensor = mod_motion
    mod_hub.sound = mod_sound
    mod_hub.button = mod_button
    mod_hub.light = mod_light
    mod_hub.device_uuid = lambda: "SPIKE-V3-SIM-45601"
    mod_hub.hardware_id = lambda: "LEGO-45601-V3"
    mod_hub.temperature = lambda: 265
    mod_hub.power_off = lambda: 0
    mod_hub.battery_voltage = lambda: 8150
    mod_hub.battery_current = lambda: 180
    mod_hub.battery_temperature = lambda: 270
    modulos["hub"] = mod_hub

    # 10. Módulo motor
    mod_motor = types.ModuleType("motor")
    mod_motor.READY = 0
    mod_motor.RUNNING = 1
    mod_motor.STALLED = 2
    mod_motor.CANCELLED = 3
    mod_motor.CANCELED = 3
    mod_motor.ERROR = 4
    mod_motor.DISCONNECTED = 5
    mod_motor.COAST = 0
    mod_motor.BRAKE = 1
    mod_motor.HOLD = 2
    mod_motor.CONTINUE = 3
    mod_motor.SMART_COAST = 4
    mod_motor.SMART_BRAKE = 5
    mod_motor.CLOCKWISE = 0
    mod_motor.COUNTERCLOCKWISE = 1
    mod_motor.SHORTEST_PATH = 2
    mod_motor.LONGEST_PATH = 3

    def m_absolute_position(p: int) -> int:
        return ctx.motores.get(int(p), {}).get("pos_absoluta", 0)

    def m_relative_position(p: int) -> int:
        return ctx.motores.get(int(p), {}).get("pos_relativa", 0)

    def m_reset_relative_position(p: int, position: int = 0) -> None:
        if int(p) in ctx.motores:
            ctx.motores[int(p)]["pos_relativa"] = int(position)

    def m_velocity(p: int) -> int:
        return ctx.motores.get(int(p), {}).get("velocidad", 0)

    def m_get_duty_cycle(p: int) -> int:
        return ctx.motores.get(int(p), {}).get("pwm", 0)

    def m_set_duty_cycle(p: int, pwm: int) -> None:
        if int(p) in ctx.motores:
            ctx.motores[int(p)]["pwm"] = int(pwm)

    def m_stop(p: int = -1, *, stop: int = 1) -> None:
        if p in ctx.motores:
            ctx.motores[int(p)]["velocidad"] = 0

    def m_run(p: int, velocity: int, *, acceleration: int = 1000) -> None:
        p_id = int(p)
        if p_id in ctx.motores:
            ctx.motores[p_id]["velocidad"] = int(velocity)

    async def m_run_for_degrees(
        p: int,
        degrees: int,
        velocity: int,
        *,
        stop: int = 1,
        acceleration: int = 1000,
        deceleration: int = 1000,
    ) -> int:
        p_id = int(p)
        deg = int(degrees)
        vel = int(velocity)
        desplazamiento = deg if vel >= 0 else -deg
        if p_id in ctx.motores:
            ctx.motores[p_id]["pos_relativa"] += desplazamiento
            pos_abs = ((ctx.motores[p_id]["pos_absoluta"] + desplazamiento + 180) % 360) - 180
            ctx.motores[p_id]["pos_absoluta"] = pos_abs

        nombre_p = NOMBRES_PUERTOS.get(p_id, str(p_id))
        instr = f"motor.run_for_degrees(port.{nombre_p}, {deg}, {vel})"

        if p_id == 2:  # port.C: Garra manipuladora del módulo espacial
            ctx.accionar_garra(deg, vel, instr)
        elif p_id == 0:  # port.A solo -> giro derecha
            ctx.girar_robot(90 if desplazamiento >= 0 else -90, instr)
        elif p_id == 1:  # port.B solo -> giro izquierda
            ctx.girar_robot(-90 if desplazamiento >= 0 else 90, instr)
        else:
            ctx.registrar_paso(
                instr,
                f"Motor en puerto {nombre_p} giró {deg}° a {vel} deg/s.",
            )
        return mod_motor.READY

    async def m_run_for_time(
        p: int,
        duration: int,
        velocity: int,
        *,
        stop: int = 1,
        acceleration: int = 1000,
        deceleration: int = 1000,
    ) -> int:
        grados_equiv = int((int(duration) / 1000.0) * abs(int(velocity)))
        return await m_run_for_degrees(p, grados_equiv or 90, velocity, stop=stop)

    async def m_run_to_relative_position(
        p: int,
        position: int,
        velocity: int,
        *,
        stop: int = 1,
        acceleration: int = 1000,
        deceleration: int = 1000,
    ) -> int:
        actual = m_relative_position(p)
        delta = int(position) - actual
        return await m_run_for_degrees(p, delta, abs(int(velocity)), stop=stop)

    async def m_run_to_absolute_position(
        p: int,
        position: int,
        velocity: int,
        *,
        direction: int = 2,
        stop: int = 1,
        acceleration: int = 1000,
        deceleration: int = 1000,
    ) -> int:
        actual = m_absolute_position(p)
        delta = int(position) - actual
        return await m_run_for_degrees(p, delta, abs(int(velocity)), stop=stop)

    mod_motor.absolute_position = m_absolute_position
    mod_motor.relative_position = m_relative_position
    mod_motor.reset_relative_position = m_reset_relative_position
    mod_motor.velocity = m_velocity
    mod_motor.get_duty_cycle = m_get_duty_cycle
    mod_motor.set_duty_cycle = m_set_duty_cycle
    mod_motor.stop = m_stop
    mod_motor.run = m_run
    mod_motor.run_for_degrees = m_run_for_degrees
    mod_motor.run_for_time = m_run_for_time
    mod_motor.run_to_relative_position = m_run_to_relative_position
    mod_motor.run_to_absolute_position = m_run_to_absolute_position
    mod_motor.status = lambda p: mod_motor.READY
    mod_motor.info = lambda p: (48, 1110)
    modulos["motor"] = mod_motor

    # 11. Módulo motor_pair
    mod_pair = types.ModuleType("motor_pair")
    mod_pair.PAIR_1 = 0
    mod_pair.PAIR_2 = 1
    mod_pair.PAIR_3 = 2

    def mp_pair(pair_id: int, left_motor: int, right_motor: int) -> None:
        ctx.pares_motores[int(pair_id)] = (int(left_motor), int(right_motor))

    def mp_unpair(pair_id: int) -> None:
        ctx.pares_motores.pop(int(pair_id), None)

    def mp_stop(pair_id: int, *, stop: int = 1) -> None:
        if int(pair_id) in ctx.pares_motores:
            izq, der = ctx.pares_motores[int(pair_id)]
            ctx.motores[izq]["velocidad"] = 0
            ctx.motores[der]["velocidad"] = 0

    def mp_move(pair_id: int, steering: int, *, velocity: int = 360, acceleration: int = 1000) -> None:
        if int(pair_id) in ctx.pares_motores:
            izq, der = ctx.pares_motores[int(pair_id)]
            ctx.motores[izq]["velocidad"] = int(velocity)
            ctx.motores[der]["velocidad"] = int(velocity)

    async def mp_move_for_degrees(
        pair_id: int,
        degrees: int,
        steering: int,
        *,
        velocity: int = 360,
        stop: int = 1,
        acceleration: int = 1000,
        deceleration: int = 1000,
    ) -> int:
        deg = int(degrees)
        st = int(steering)
        vel = int(velocity)
        instr = f"motor_pair.move_for_degrees(PAIR_{int(pair_id)+1}, {deg}, {st}, velocity={vel})"

        izq, der = ctx.pares_motores.get(int(pair_id), (0, 1))

        if st >= 45:
            pasos_giro = max(1, round(abs(deg) / 180))
            ctx.motores[izq]["pos_relativa"] += abs(deg)
            ctx.motores[der]["pos_relativa"] -= abs(deg)
            ctx.girar_robot(90 * pasos_giro, instr)
        elif st <= -45:
            pasos_giro = max(1, round(abs(deg) / 180))
            ctx.motores[izq]["pos_relativa"] -= abs(deg)
            ctx.motores[der]["pos_relativa"] += abs(deg)
            ctx.girar_robot(-90 * pasos_giro, instr)
        else:
            celdas = max(1, round(abs(deg) / 360))
            reversa = (deg * vel) < 0
            signo = -1 if reversa else 1
            ctx.motores[izq]["pos_relativa"] += signo * abs(deg)
            ctx.motores[der]["pos_relativa"] += signo * abs(deg)
            ctx.avanzar_celdas(celdas, reversa, instr)

        return mod_motor.READY

    async def mp_move_for_time(
        pair_id: int,
        duration: int,
        steering: int,
        *,
        velocity: int = 360,
        stop: int = 1,
        acceleration: int = 1000,
        deceleration: int = 1000,
    ) -> int:
        celdas_o_grados = max(1, round(int(duration) / 1000)) * 360
        if abs(int(steering)) >= 45:
            celdas_o_grados = 180
        return await mp_move_for_degrees(
            pair_id, celdas_o_grados, steering, velocity=velocity, stop=stop
        )

    def mp_move_tank(
        pair_id: int, left_velocity: int, right_velocity: int, *, acceleration: int = 1000
    ) -> None:
        izq, der = ctx.pares_motores.get(int(pair_id), (0, 1))
        ctx.motores[izq]["velocidad"] = int(left_velocity)
        ctx.motores[der]["velocidad"] = int(right_velocity)

    async def mp_move_tank_for_degrees(
        pair_id: int,
        degrees: int,
        left_velocity: int,
        right_velocity: int,
        *,
        stop: int = 1,
        acceleration: int = 1000,
        deceleration: int = 1000,
    ) -> int:
        deg = int(degrees)
        lv = int(left_velocity)
        rv = int(right_velocity)
        instr = f"motor_pair.move_tank_for_degrees(PAIR_{int(pair_id)+1}, {deg}, {lv}, {rv})"
        izq, der = ctx.pares_motores.get(int(pair_id), (0, 1))

        if lv > rv and (lv >= 0 and rv <= 0):
            pasos_giro = max(1, round(abs(deg) / 180))
            ctx.motores[izq]["pos_relativa"] += abs(deg)
            ctx.motores[der]["pos_relativa"] -= abs(deg)
            ctx.girar_robot(90 * pasos_giro, instr)
        elif rv > lv and (rv >= 0 and lv <= 0):
            pasos_giro = max(1, round(abs(deg) / 180))
            ctx.motores[izq]["pos_relativa"] -= abs(deg)
            ctx.motores[der]["pos_relativa"] += abs(deg)
            ctx.girar_robot(-90 * pasos_giro, instr)
        else:
            celdas = max(1, round(abs(deg) / 360))
            reversa = ((lv + rv) * deg) < 0
            signo = -1 if reversa else 1
            ctx.motores[izq]["pos_relativa"] += signo * abs(deg)
            ctx.motores[der]["pos_relativa"] += signo * abs(deg)
            ctx.avanzar_celdas(celdas, reversa, instr)
        return mod_motor.READY

    async def mp_move_tank_for_time(
        pair_id: int,
        left_velocity: int,
        right_velocity: int,
        duration: int,
        *,
        stop: int = 1,
        acceleration: int = 1000,
        deceleration: int = 1000,
    ) -> int:
        grados = max(1, round(int(duration) / 1000)) * 360
        if (left_velocity > 0 and right_velocity <= 0) or (right_velocity > 0 and left_velocity <= 0):
            grados = 180
        return await mp_move_tank_for_degrees(
            pair_id, grados, left_velocity, right_velocity, stop=stop
        )

    mod_pair.pair = mp_pair
    mod_pair.unpair = mp_unpair
    mod_pair.stop = mp_stop
    mod_pair.move = mp_move
    mod_pair.move_for_degrees = mp_move_for_degrees
    mod_pair.move_for_time = mp_move_for_time
    mod_pair.move_tank = mp_move_tank
    mod_pair.move_tank_for_degrees = mp_move_tank_for_degrees
    mod_pair.move_tank_for_time = mp_move_tank_for_time
    modulos["motor_pair"] = mod_pair

    # 12. Módulo color_sensor
    mod_cs = types.ModuleType("color_sensor")

    def cs_color(p: int) -> int:
        return ctx.detectar_color_celda()

    def cs_reflection(p: int) -> int:
        col = ctx.detectar_color_celda()
        if col == 7:  # YELLOW
            return 85
        if col == 6:  # GREEN
            return 65
        return 95

    def cs_rgbi(p: int) -> Tuple[int, int, int, int]:
        col = ctx.detectar_color_celda()
        if col == 7:
            return (950, 880, 120, 900)
        if col == 6:
            return (120, 920, 220, 800)
        return (900, 900, 900, 950)

    mod_cs.color = cs_color
    mod_cs.reflection = cs_reflection
    mod_cs.rgbi = cs_rgbi
    modulos["color_sensor"] = mod_cs

    # 13. Módulo distance_sensor
    mod_ds = types.ModuleType("distance_sensor")
    mod_ds.distance = lambda p: ctx.calcular_distancia_mm()
    mod_ds.clear = lambda p: None
    mod_ds.get_pixel = lambda p, x, y: 100
    mod_ds.set_pixel = lambda p, x, y, intensity: None
    mod_ds.show = lambda p, pixels: None
    modulos["distance_sensor"] = mod_ds

    # 14. Módulo force_sensor
    mod_fs = types.ModuleType("force_sensor")
    mod_fs.pressed = lambda p: ctx.estado_modulo == "a bordo"
    mod_fs.force = lambda p: 60 if ctx.estado_modulo == "a bordo" else 0
    mod_fs.raw = lambda p: 450 if ctx.estado_modulo == "a bordo" else 0
    modulos["force_sensor"] = mod_fs

    # 15. Módulo color_matrix
    mod_cm = types.ModuleType("color_matrix")
    mod_cm.clear = lambda p: None
    mod_cm.get_pixel = lambda p, x, y: (3, 100)
    mod_cm.set_pixel = lambda p, x, y, pixel: None
    mod_cm.show = lambda p, pixels: None
    modulos["color_matrix"] = mod_cm

    # 16. Módulo device
    mod_dev = types.ModuleType("device")
    IDS_DISPOSITIVOS = {0: 48, 1: 48, 2: 48, 3: 62, 4: 61, 5: 63}
    mod_dev.id = lambda p: IDS_DISPOSITIVOS.get(int(p), 48)
    mod_dev.ready = lambda p: True
    mod_dev.data = lambda p: (0,)
    mod_dev.get_duty_cycle = lambda p: 0
    mod_dev.set_duty_cycle = lambda p, dc: None
    modulos["device"] = mod_dev

    # 17. Paquete app
    mod_app = types.ModuleType("app")
    mod_app_bargraph = types.ModuleType("app.bargraph")
    mod_app_bargraph.change = lambda c, v: None
    mod_app_bargraph.clear_all = lambda: None
    mod_app_bargraph.set_value = lambda c, v: None
    mod_app_bargraph.show = lambda fs=False: None
    mod_app_bargraph.hide = lambda: None

    mod_app_display = types.ModuleType("app.display")
    mod_app_display.text = lambda t: ctx.consola_stdout.append(f"[App Display] {t}")
    mod_app_display.image = lambda i: None
    mod_app_display.show = lambda fs=False: None
    mod_app_display.hide = lambda: None

    mod_app_linegraph = types.ModuleType("app.linegraph")
    mod_app_linegraph.plot = lambda c, x, y: None
    mod_app_linegraph.clear = lambda c: None
    mod_app_linegraph.clear_all = lambda: None
    mod_app_linegraph.show = lambda fs=False: None
    mod_app_linegraph.hide = lambda: None

    mod_app_music = types.ModuleType("app.music")
    mod_app_music.play_drum = lambda d: None
    mod_app_music.play_instrument = lambda i, n, dur: None

    mod_app_sound = types.ModuleType("app.sound")

    async def app_snd_play(name: str, volume: int = 100, pitch: int = 0, pan: int = 0) -> None:
        ctx.ultimo_sonido = f"AppSound: {name}"

    mod_app_sound.play = app_snd_play
    mod_app_sound.stop = lambda: None
    mod_app_sound.set_attributes = lambda v, p, pan: None

    mod_app.bargraph = mod_app_bargraph
    mod_app.display = mod_app_display
    mod_app.linegraph = mod_app_linegraph
    mod_app.music = mod_app_music
    mod_app.sound = mod_app_sound

    modulos["app"] = mod_app
    modulos["app.bargraph"] = mod_app_bargraph
    modulos["app.display"] = mod_app_display
    modulos["app.linegraph"] = mod_app_linegraph
    modulos["app.music"] = mod_app_music
    modulos["app.sound"] = mod_app_sound

    # 18. Módulo runloop
    mod_runloop = types.ModuleType("runloop")
    mod_runloop.WAITING = 0
    mod_runloop.SUCCESS = 1
    mod_runloop.TIMEOUT = 2
    mod_runloop.CANCELLED = 3
    mod_runloop._tareas_pendientes = []

    def rl_run(*coroutines: Any) -> None:
        for coro in coroutines:
            if asyncio.iscoroutine(coro):
                mod_runloop._tareas_pendientes.append(coro)

    async def rl_sleep_ms(duration: int) -> None:
        await asyncio.sleep(0)

    async def rl_until(func: Callable[[], bool], timeout: int = 0) -> int:
        intentos = 0
        while not func():
            intentos += 1
            if intentos > 25:
                return mod_runloop.TIMEOUT
            await asyncio.sleep(0)
        return mod_runloop.SUCCESS

    mod_runloop.run = rl_run
    mod_runloop.sleep_ms = rl_sleep_ms
    mod_runloop.until = rl_until
    modulos["runloop"] = mod_runloop

    return modulos


def compilar_y_ejecutar_spike_v3(codigo: str) -> Dict[str, Any]:
    ctx = ContextoSimulacionSpikeV3()

    if not codigo or not codigo.strip():
        return {
            "modo": "spike_v3",
            "resultado": RESULTADO_INCOMPLETA,
            "mensaje_final": "El editor de código LEGO SPIKE Prime v3 está vacío.",
            "linea_error": None,
            "posicion_final": list(ctx.posicion),
            "energia_restante": ctx.energia,
            "estado_modulo": ctx.estado_modulo,
            "historial_pasos": [],
            "consola": [],
            "diagnostico_compilador": {
                "valido": False,
                "motivo": "Sin código para compilar.",
                "modulos_importados": [],
                "funciones_definidas": [],
                "total_nodos_ast": 0,
            },
            "hub_final": ctx.snapshot_hub(),
        }

    diagnostico = analizar_ast_spike(codigo)
    if not diagnostico["valido"]:
        linea_err = diagnostico["linea_error"]
        return {
            "modo": "spike_v3",
            "resultado": RESULTADO_ERROR,
            "mensaje_final": f"Línea {linea_err}: {diagnostico['motivo']}",
            "linea_error": linea_err,
            "posicion_final": list(ctx.posicion),
            "energia_restante": ctx.energia,
            "estado_modulo": ctx.estado_modulo,
            "historial_pasos": [],
            "consola": [f"[Compilador AST Error - Línea {linea_err}] {diagnostico['motivo']}"],
            "diagnostico_compilador": diagnostico,
            "hub_final": ctx.snapshot_hub(),
        }

    try:
        bytecode = compile(codigo, "<spike_prime_v3>", "exec")
    except SyntaxError as exc:
        linea_err = exc.lineno or 1
        return {
            "modo": "spike_v3",
            "resultado": RESULTADO_ERROR,
            "mensaje_final": f"Línea {linea_err}: Error de compilación ({exc.msg}).",
            "linea_error": linea_err,
            "posicion_final": list(ctx.posicion),
            "energia_restante": ctx.energia,
            "estado_modulo": ctx.estado_modulo,
            "historial_pasos": [],
            "consola": [f"[SyntaxError - Línea {linea_err}] {exc.msg}"],
            "diagnostico_compilador": diagnostico,
            "hub_final": ctx.snapshot_hub(),
        }

    modulos_spike = construir_modulos_spike_v3(ctx)

    def importador_spike(name: str, globals_dict=None, locals_dict=None, fromlist=(), level: int = 0):
        if name in modulos_spike:
            mod = modulos_spike[name]
            if fromlist:
                for item in fromlist:
                    sub = f"{name}.{item}"
                    if sub in modulos_spike and not hasattr(mod, item):
                        setattr(mod, item, modulos_spike[sub])
            return mod
        if name == "math":
            return math
        raise ImportError(f"Módulo '{name}' no forma parte del firmware LEGO SPIKE Prime v3.")

    def print_spike(*args: Any, **kwargs: Any) -> None:
        buf = io.StringIO()
        print(*args, file=buf, end="")
        texto = buf.getvalue()
        ctx.consola_stdout.append(texto)

    builtins_seguros = {
        "__import__": importador_spike,
        "print": print_spike,
        "range": builtins.range,
        "len": builtins.len,
        "int": builtins.int,
        "float": builtins.float,
        "str": builtins.str,
        "bool": builtins.bool,
        "list": builtins.list,
        "dict": builtins.dict,
        "tuple": builtins.tuple,
        "set": builtins.set,
        "abs": builtins.abs,
        "min": builtins.min,
        "max": builtins.max,
        "round": builtins.round,
        "sum": builtins.sum,
        "enumerate": builtins.enumerate,
        "zip": builtins.zip,
        "isinstance": builtins.isinstance,
        "Exception": builtins.Exception,
        "ValueError": builtins.ValueError,
        "TypeError": builtins.TypeError,
        "RuntimeError": builtins.RuntimeError,
        "True": True,
        "False": False,
        "None": None,
    }

    entorno_global: Dict[str, Any] = {
        "__builtins__": builtins_seguros,
        "__name__": "__main__",
    }

    async def ejecutar_corutinas_pendientes() -> None:
        tareas = modulos_spike["runloop"]._tareas_pendientes
        for coro in tareas:
            await asyncio.wait_for(coro, timeout=3.0)

    try:
        exec(bytecode, entorno_global)
        if modulos_spike["runloop"]._tareas_pendientes:
            asyncio.run(ejecutar_corutinas_pendientes())
    except ErrorejecucionSpike as err_fisico:
        linea_err = err_fisico.linea or 1
        ctx.consola_stdout.append(f"[Runtime Halt - Línea {linea_err}] {err_fisico.motivo}")
        return {
            "modo": "spike_v3",
            "resultado": RESULTADO_ERROR,
            "mensaje_final": f"Línea {linea_err}: {err_fisico.motivo}",
            "linea_error": linea_err,
            "posicion_final": list(ctx.posicion),
            "energia_restante": ctx.energia,
            "estado_modulo": ctx.estado_modulo,
            "historial_pasos": ctx.historial_pasos,
            "consola": ctx.consola_stdout,
            "diagnostico_compilador": diagnostico,
            "hub_final": ctx.snapshot_hub(),
        }
    except Exception as exc:
        # Cerrar corutinas pendientes si hubo excepción antes de ejecutarlas
        for coro in modulos_spike["runloop"]._tareas_pendientes:
            try:
                coro.close()
            except Exception:
                pass
        tb_list = traceback.extract_tb(exc.__traceback__)
        linea_err = 1
        for frame in reversed(tb_list):
            if frame.filename == "<spike_prime_v3>":
                linea_err = frame.lineno or 1
                break
        motivo = f"{type(exc).__name__}: {exc}"
        ctx.consola_stdout.append(f"[Exception - Línea {linea_err}] {motivo}")
        return {
            "modo": "spike_v3",
            "resultado": RESULTADO_ERROR,
            "mensaje_final": f"Línea {linea_err}: {motivo}",
            "linea_error": linea_err,
            "posicion_final": list(ctx.posicion),
            "energia_restante": ctx.energia,
            "estado_modulo": ctx.estado_modulo,
            "historial_pasos": ctx.historial_pasos,
            "consola": ctx.consola_stdout,
            "diagnostico_compilador": diagnostico,
            "hub_final": ctx.snapshot_hub(),
        }

    if ctx.estado_modulo == "entregado":
        return {
            "modo": "spike_v3",
            "resultado": RESULTADO_COMPLETADA,
            "mensaje_final": "Programa LEGO SPIKE Prime v3 finalizado con éxito: Módulo entregado en la zona de ensamblaje (3, 4).",
            "linea_error": None,
            "posicion_final": list(ctx.posicion),
            "energia_restante": ctx.energia,
            "estado_modulo": ctx.estado_modulo,
            "historial_pasos": ctx.historial_pasos,
            "consola": ctx.consola_stdout,
            "diagnostico_compilador": diagnostico,
            "hub_final": ctx.snapshot_hub(),
        }

    return {
        "modo": "spike_v3",
        "resultado": RESULTADO_INCOMPLETA,
        "mensaje_final": "El script LEGO SPIKE Prime v3 se compiló y ejecutó sin errores, pero el módulo aún no fue entregado en (3, 4).",
        "linea_error": None,
        "posicion_final": list(ctx.posicion),
        "energia_restante": ctx.energia,
        "estado_modulo": ctx.estado_modulo,
        "historial_pasos": ctx.historial_pasos,
        "consola": ctx.consola_stdout,
        "diagnostico_compilador": diagnostico,
        "hub_final": ctx.snapshot_hub(),
    }
