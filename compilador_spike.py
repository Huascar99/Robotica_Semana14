import ast
import asyncio
import builtins
import io
import math
import traceback
import types
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

from motor_robot import (
    RESULTADO_COMPLETADA,
    RESULTADO_ERROR,
    RESULTADO_INCOMPLETA,
)

# ============================================================================
# CONFIGURACIÓN DEL ESCENARIO 2D — CHALLENGE #5: ENSAMBLAJE AUTÓNOMO DEL COHETE
# (Ampliación del modelo de cuadrícula y estado del robot de Challenge #4)
# ============================================================================

FILAS_C5 = 6
COLUMNAS_C5 = 6
CELDA_MM = 200
ALCANCE_ULTRASONICO_CELDAS = 4  # Hasta 850 mm (0..4 celdas libres); fuera de alcance -> -1

POSICION_INICIAL_C5: Tuple[int, int] = (1, 1)            # Zona de Salida (color.BLUE)
POSICION_SECCION: Tuple[int, int] = (1, 4)               # Componente 1: Sección del cohete (color.YELLOW)
POSICION_PUNTA: Tuple[int, int] = (5, 2)                 # Componente 2: Punta del cohete (color.AZURE)
POSICION_ENSAMBLAJE_SECCION: Tuple[int, int] = (3, 5)    # Zona de Ensamblaje 1 (color.GREEN)
POSICION_ENSAMBLAJE_PUNTA: Tuple[int, int] = (5, 5)      # Zona de Ensamblaje 2 (color.RED)
TOPES_ENSAMBLAJE: Set[Tuple[int, int]] = {(3, 6), (5, 6)}  # Topes sólidos de la Torre de Lanzamiento

OBSTACULOS_DEFECTO_C5: List[Tuple[int, int]] = [(1, 3), (3, 3), (4, 4)]

CELDAS_PROTEGIDAS_C5: Set[Tuple[int, int]] = {
    POSICION_INICIAL_C5,
    POSICION_SECCION,
    POSICION_PUNTA,
    POSICION_ENSAMBLAJE_SECCION,
    POSICION_ENSAMBLAJE_PUNTA,
    *TOPES_ENSAMBLAJE,
}

MAX_ITERACIONES_BUCLE = 400
MAX_PASOS_SIMULACION = 220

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
}

MODULOS_PROHIBIDOS = {
    "os",
    "sys",
    "subprocess",
    "shutil",
    "socket",
    "pathlib",
    "ctypes",
    "importlib",
    "builtins",
    "multiprocessing",
    "threading",
    "urllib",
    "http",
    "time",
}

# Subconjunto documentado de llamadas y atributos admitidos por módulo SPIKE Prime
API_ADMITIDA_POR_MODULO: Dict[str, Set[str]] = {
    "motor_pair": {
        "PAIR_1", "PAIR_2", "PAIR_3",
        "pair", "unpair", "stop", "move",
        "move_for_degrees", "move_for_time",
        "move_tank", "move_tank_for_degrees", "move_tank_for_time",
    },
    "motor": {
        "READY", "RUNNING", "STALLED", "CANCELLED", "CANCELED", "ERROR", "DISCONNECTED",
        "COAST", "BRAKE", "HOLD", "CONTINUE", "SMART_COAST", "SMART_BRAKE",
        "CLOCKWISE", "COUNTERCLOCKWISE", "SHORTEST_PATH", "LONGEST_PATH",
        "absolute_position", "relative_position", "reset_relative_position",
        "velocity", "get_duty_cycle", "set_duty_cycle", "stop", "run",
        "run_for_degrees", "run_for_time", "run_to_relative_position",
        "run_to_absolute_position", "status", "info",
    },
    "color_sensor": {"color", "reflection", "rgbi"},
    "distance_sensor": {"distance", "clear", "get_pixel", "set_pixel", "show"},
    "force_sensor": {"pressed", "force", "raw"},
    "runloop": {"run", "sleep_ms", "until", "WAITING", "SUCCESS", "TIMEOUT", "CANCELLED"},
    "color": {
        "BLACK", "MAGENTA", "PURPLE", "BLUE", "AZURE", "TURQUOISE",
        "GREEN", "YELLOW", "ORANGE", "RED", "WHITE", "UNKNOWN",
    },
    "port": {"A", "B", "C", "D", "E", "F"},
    "light_matrix": {
        "IMAGE_HEART", "IMAGE_HEART_SMALL", "IMAGE_HAPPY", "IMAGE_SMILE", "IMAGE_SAD",
        "IMAGE_CONFUSED", "IMAGE_ANGRY", "IMAGE_ASLEEP", "IMAGE_SURPRISED", "IMAGE_SILLY",
        "IMAGE_FABULOUS", "IMAGE_MEH", "IMAGE_YES", "IMAGE_NO", "IMAGE_ARROW_N",
        "IMAGE_ARROW_E", "IMAGE_ARROW_S", "IMAGE_ARROW_W", "IMAGE_GO_RIGHT",
        "IMAGE_GO_LEFT", "IMAGE_GO_UP", "IMAGE_GO_DOWN", "IMAGE_TARGET",
        "SHOWING", "SUCCESS", "CANCELLED",
        "clear", "get_orientation", "set_orientation", "get_pixel", "set_pixel",
        "show", "show_image", "write",
    },
    "sound": {
        "ANY", "DEFAULT", "WAVEFORM_SINE", "WAVEFORM_TRIANGLE",
        "WAVEFORM_SQUARE", "WAVEFORM_SAWTOOTH",
        "beep", "stop", "volume",
    },
    "motion_sensor": {
        "TAPPED", "DOUBLE_TAPPED", "SHAKEN", "FALLING", "UNKNOWN",
        "TOP", "FRONT", "RIGHT", "BOTTOM", "BACK", "LEFT",
        "acceleration", "angular_velocity", "gesture", "get_yaw_face",
        "quaternion", "reset_tap_count", "reset_yaw", "set_yaw_face",
        "stable", "tap_count", "tilt_angles", "up_face",
    },
}

NOMBRES_PUERTOS = {0: "A", 1: "B", 2: "C", 3: "D", 4: "E", 5: "F"}

NOMBRES_COLORES = {
    0: "BLACK",
    1: "MAGENTA",
    2: "PURPLE",
    3: "BLUE",
    4: "AZURE",
    5: "TURQUOISE",
    6: "GREEN",
    7: "YELLOW",
    8: "ORANGE",
    9: "RED",
    10: "WHITE",
    -1: "UNKNOWN",
}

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
    "R": [
        100, 100, 100, 0, 0,
        100, 0, 0, 100, 0,
        100, 100, 100, 0, 0,
        100, 0, 100, 0, 0,
        100, 0, 0, 100, 0,
    ],
}


class ErrorejecucionSpike(Exception):
    def __init__(self, motivo: str, linea: Optional[int] = None):
        super().__init__(motivo)
        self.motivo = motivo
        self.linea = linea


def normalizar_obstaculos(obstaculos_raw: Optional[List[Any]]) -> Set[Tuple[int, int]]:
    if obstaculos_raw is None:
        return set(OBSTACULOS_DEFECTO_C5)
    resultado: Set[Tuple[int, int]] = set()
    for item in obstaculos_raw:
        if isinstance(item, (list, tuple)) and len(item) == 2:
            try:
                f, c = int(item[0]), int(item[1])
            except (TypeError, ValueError):
                continue
            if 1 <= f <= FILAS_C5 and 1 <= c <= COLUMNAS_C5 and (f, c) not in CELDAS_PROTEGIDAS_C5:
                resultado.add((f, c))
    return resultado


def obtener_linea_usuario() -> int:
    stack = traceback.extract_stack()
    for frame in reversed(stack):
        if frame.filename == "<spike_prime_v3>":
            return frame.lineno or 1
    return 1


class InstrumentadorBuclesSPIKE(ast.NodeTransformer):
    """Inserta un guardia de iteraciones en cada ciclo while/for para evitar bucles infinitos."""

    def _crear_guardia(self, lineno: int) -> ast.Expr:
        return ast.Expr(
            value=ast.Call(
                func=ast.Name(id="_spike_loop_guard", ctx=ast.Load()),
                args=[ast.Constant(value=lineno)],
                keywords=[],
            )
        )

    def visit_While(self, node: ast.While) -> ast.AST:
        self.generic_visit(node)
        guard = self._crear_guardia(getattr(node, "lineno", 1))
        node.body.insert(0, guard)
        return node

    def visit_For(self, node: ast.For) -> ast.AST:
        self.generic_visit(node)
        guard = self._crear_guardia(getattr(node, "lineno", 1))
        node.body.insert(0, guard)
        return node

    def visit_AsyncFor(self, node: ast.AsyncFor) -> ast.AST:
        self.generic_visit(node)
        guard = self._crear_guardia(getattr(node, "lineno", 1))
        node.body.insert(0, guard)
        return node


def analizar_ast_spike(codigo: str) -> Dict[str, Any]:
    try:
        tree = ast.parse(codigo, filename="<spike_prime_v3>")
    except SyntaxError as exc:
        return {
            "valido": False,
            "linea_error": exc.lineno or 1,
            "motivo": f"Error de sintaxis Python ({exc.msg}).",
            "modulos_importados": [],
            "funciones_definidas": [],
            "total_nodos_ast": 0,
            "tree": None,
        }

    modulos_importados: List[str] = []
    funciones_definidas: List[str] = []
    alias_a_modulo: Dict[str, str] = {}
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
                            f"Módulo '{nombre}' no compatible con el subconjunto LEGO SPIKE Prime v3. "
                            "Usa las librerías admitidas: hub, motor, motor_pair, runloop, color, "
                            "color_sensor, distance_sensor, force_sensor, orientation, math."
                        ),
                        "modulos_importados": modulos_importados,
                        "funciones_definidas": funciones_definidas,
                        "total_nodos_ast": total_nodos,
                        "tree": None,
                    }
                if nombre not in modulos_importados:
                    modulos_importados.append(nombre)
                alias_a_modulo[alias.asname or nombre] = nombre

        elif isinstance(node, ast.ImportFrom):
            modulo_base = node.module or ""
            raiz = modulo_base.split(".")[0]
            if raiz in MODULOS_PROHIBIDOS or modulo_base not in MODULOS_SPIKE_PERMITIDOS:
                return {
                    "valido": False,
                    "linea_error": linea,
                    "motivo": f"Importación desde '{modulo_base}' no permitida en LEGO SPIKE Prime v3.",
                    "modulos_importados": modulos_importados,
                    "funciones_definidas": funciones_definidas,
                    "total_nodos_ast": total_nodos,
                    "tree": None,
                }
            for alias in node.names:
                completo = f"{modulo_base}.{alias.name}"
                if completo not in modulos_importados:
                    modulos_importados.append(completo)
                alias_a_modulo[alias.asname or alias.name] = alias.name

        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            prefijo = "async def " if isinstance(node, ast.AsyncFunctionDef) else "def "
            funciones_definidas.append(f"{prefijo}{node.name}()")

        elif isinstance(node, ast.Call):
            if isinstance(node.func, ast.Name):
                if node.func.id in {"eval", "exec", "open", "__import__", "compile", "input", "globals", "locals"}:
                    return {
                        "valido": False,
                        "linea_error": linea,
                        "motivo": f"La función interna '{node.func.id}()' no está permitida en el entorno SPIKE Prime.",
                        "modulos_importados": modulos_importados,
                        "funciones_definidas": funciones_definidas,
                        "total_nodos_ast": total_nodos,
                        "tree": None,
                    }
                if node.func.id in {"mover", "recoger", "entregar"}:
                    return {
                        "valido": False,
                        "linea_error": linea,
                        "motivo": (
                            f"Instrucción '{node.func.id}()' no compatible con el modo LEGO SPIKE Prime v3 "
                            "(corresponde al modo clásico del Challenge #4). Usa motor_pair y motor."
                        ),
                        "modulos_importados": modulos_importados,
                        "funciones_definidas": funciones_definidas,
                        "total_nodos_ast": total_nodos,
                        "tree": None,
                    }
            elif isinstance(node.func, ast.Attribute) and isinstance(node.func.value, ast.Name):
                base = node.func.value.id
                attr = node.func.attr
                mod_real = alias_a_modulo.get(base, base)
                if mod_real in API_ADMITIDA_POR_MODULO and attr not in API_ADMITIDA_POR_MODULO[mod_real]:
                    return {
                        "valido": False,
                        "linea_error": linea,
                        "motivo": (
                            f"Llamada no compatible: '{base}.{attr}()' no forma parte del subconjunto "
                            f"documentado de '{mod_real}' en este simulador SPIKE Prime."
                        ),
                        "modulos_importados": modulos_importados,
                        "funciones_definidas": funciones_definidas,
                        "total_nodos_ast": total_nodos,
                        "tree": None,
                    }

    return {
        "valido": True,
        "linea_error": None,
        "motivo": "Validación AST exitosa (MicroPython LEGO SPIKE Prime v3).",
        "modulos_importados": modulos_importados,
        "funciones_definidas": funciones_definidas,
        "total_nodos_ast": total_nodos,
        "tree": tree,
    }


class ContextoSimulacionSpikeV3:
    """Estado físico del Robot en el escenario 2D 6x6 + Hub Virtual LEGO SPIKE Prime v3."""

    def __init__(self, obstaculos: Optional[Set[Tuple[int, int]]] = None) -> None:
        self.filas: int = FILAS_C5
        self.columnas: int = COLUMNAS_C5
        self.obstaculos: Set[Tuple[int, int]] = (
            set(obstaculos) if obstaculos is not None else set(OBSTACULOS_DEFECTO_C5)
        )

        self.posicion: Tuple[int, int] = POSICION_INICIAL_C5
        # Orientación en grados: 0=Este, 90=Sur, 180=Oeste, 270=Norte
        self.angulo_robot: int = 0
        self.yaw_offset: int = 0

        # Estado de componentes del cohete (Challenge #5: 2 operaciones verificables)
        self.estado_seccion: str = "disponible"   # disponible | a_bordo | ensamblada
        self.estado_punta: str = "disponible"     # disponible | a_bordo | ensamblada
        self.carga_actual: Optional[str] = None   # None | "seccion" | "punta"
        self.garra_cerrada: bool = False
        self.operaciones_logradas: List[str] = []

        # Sensores y métricas de optimización
        self.tacto_presionado: bool = False
        self.fuerza_dn: int = 0
        self.contacto_objeto: Optional[str] = None
        self.tiempo_simulado_s: float = 0.0
        self.contactos_obstaculos: int = 0
        self.contactos_tope: int = 0
        self.errores_alineacion: int = 0
        self.celdas_recorridas: int = 0
        self.sensores_usados: Dict[str, bool] = {
            "color": False,
            "tacto": False,
            "ultrasonico": False,
        }

        # Estado del Hub Virtual SPIKE Prime v3
        self.matriz_led: List[int] = [0] * 25
        self.texto_matriz: str = ""
        self.orientacion_matriz: int = 0
        self.color_luz_power: int = 6   # color.GREEN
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
        self.max_pasos: int = MAX_PASOS_SIMULACION
        self.iteraciones_bucle: int = 0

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
        ang = ((self.angulo_robot + self.yaw_offset + 180) % 360) - 180
        return ang * 10

    def calcular_distancia_mm(self) -> int:
        """Sensor ultrasónico frontal (port.D): retorna distancia en mm al primer obstáculo o tope
        dentro del alcance frontal (hasta 850 mm / 4 celdas libres). Si no hay objeto válido en
        alcance, retorna -1 conforme a la API oficial de LEGO SPIKE Prime v3."""
        df, dc = self.delta_actual()
        f, c = self.posicion
        for pasos_libres in range(ALCANCE_ULTRASONICO_CELDAS + 1):
            nf = f + df * (pasos_libres + 1)
            nc = c + dc * (pasos_libres + 1)
            if not (1 <= nf <= self.filas and 1 <= nc <= self.columnas):
                return -1
            if (nf, nc) in self.obstaculos or (nf, nc) in TOPES_ENSAMBLAJE:
                return pasos_libres * CELDA_MM + 50
        return -1

    def detectar_color_celda(self) -> int:
        """Sensor de color inferior-frontal (port.E): detecta la marca bajo el robot."""
        if self.posicion == POSICION_INICIAL_C5:
            return 3   # color.BLUE (Zona de Salida)
        if self.posicion == POSICION_SECCION:
            return 7   # color.YELLOW (Componente Sección del Cohete)
        if self.posicion == POSICION_PUNTA:
            return 4   # color.AZURE (Componente Punta del Cohete)
        if self.posicion == POSICION_ENSAMBLAJE_SECCION:
            return 6   # color.GREEN (Zona de Ensamblaje 1 - Sección)
        if self.posicion == POSICION_ENSAMBLAJE_PUNTA:
            return 9   # color.RED (Zona de Ensamblaje 2 - Punta)
        return 10      # color.WHITE (Piso neutral)

    def reflexion_color_celda(self) -> int:
        col = self.detectar_color_celda()
        mapa = {3: 42, 7: 84, 4: 68, 6: 56, 9: 48, 10: 94}
        return mapa.get(col, 90)

    def rgbi_color_celda(self) -> Tuple[int, int, int, int]:
        col = self.detectar_color_celda()
        mapa = {
            3: (110, 260, 920, 620),   # BLUE
            7: (950, 880, 120, 900),   # YELLOW
            4: (140, 740, 950, 820),   # AZURE
            6: (120, 910, 220, 760),   # GREEN
            9: (940, 140, 140, 720),   # RED
            10: (920, 920, 920, 960),  # WHITE
        }
        return mapa.get(col, (900, 900, 900, 950))

    def resumen_metricas(self) -> Dict[str, Any]:
        return {
            "tiempo_simulado_s": round(self.tiempo_simulado_s, 2),
            "operaciones_logradas": list(self.operaciones_logradas),
            "total_operaciones": len(self.operaciones_logradas),
            "meta_operaciones": 2,
            "estado_seccion": self.estado_seccion,
            "estado_punta": self.estado_punta,
            "carga_actual": self.carga_actual,
            "contactos_obstaculos": self.contactos_obstaculos,
            "contactos_tope": self.contactos_tope,
            "errores_alineacion": self.errores_alineacion,
            "celdas_recorridas": self.celdas_recorridas,
            "sensores_usados": dict(self.sensores_usados),
        }

    def snapshot_hub(self) -> Dict[str, Any]:
        col_id = self.detectar_color_celda()
        return {
            "orientacion": self.direccion_actual_nombre(),
            "angulo_grados": self.angulo_robot % 360,
            "yaw_decidegrees": self.yaw_decidegrees(),
            "matriz_led": list(self.matriz_led),
            "texto_matriz": self.texto_matriz,
            "ultimo_sonido": self.ultimo_sonido,
            "distancia_mm": self.calcular_distancia_mm(),
            "color_detectado": col_id,
            "color_nombre": NOMBRES_COLORES.get(col_id, "UNKNOWN"),
            "reflexion": self.reflexion_color_celda(),
            "fuerza_presionada": self.tacto_presionado,
            "fuerza_dn": self.fuerza_dn,
            "contacto_objeto": self.contacto_objeto,
            "garra_cerrada": self.garra_cerrada,
            "carga_actual": self.carga_actual,
            "estado_seccion": self.estado_seccion,
            "estado_punta": self.estado_punta,
            "operaciones_logradas": list(self.operaciones_logradas),
            "tiempo_simulado_s": round(self.tiempo_simulado_s, 2),
            "contactos_obstaculos": self.contactos_obstaculos,
            "contactos_tope": self.contactos_tope,
            "errores_alineacion": self.errores_alineacion,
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
        tipo_evento: str = "normal",
    ) -> None:
        self.pasos_ejecutados += 1
        if self.pasos_ejecutados > self.max_pasos:
            raise ErrorejecucionSpike(
                f"Límite de seguridad excedido (más de {self.max_pasos} operaciones registradas).",
                obtener_linea_usuario(),
            )
        num_linea = linea if linea is not None else obtener_linea_usuario()
        self.historial_pasos.append(
            {
                "linea": num_linea,
                "instruccion": instruccion,
                "posicion": list(self.posicion),
                "mensaje": f"Línea {num_linea}: {mensaje}" if error else mensaje,
                "error": error,
                "tipo_evento": tipo_evento,
                "hub_state": self.snapshot_hub(),
            }
        )

    def avanzar_celdas(
        self, num_celdas: int, reversa: bool, velocidad: int, instruccion_origen: str
    ) -> int:
        """Desplaza el robot respetando obstáculos sólidos y activando el sensor de tacto frontal."""
        linea = obtener_linea_usuario()
        df, dc = self.delta_actual()
        if reversa:
            df, dc = -df, -dc

        nombre_dir = self.direccion_actual_nombre()
        etiqueta_dir = f"{nombre_dir} (reversa)" if reversa else nombre_dir
        vel_eff = max(120, min(1000, abs(int(velocidad)) or 360))
        dt_celda = (360.0 / vel_eff) + 0.12

        for _ in range(max(1, num_celdas)):
            nueva_fila = self.posicion[0] + df
            nueva_col = self.posicion[1] + dc
            destino = (nueva_fila, nueva_col)

            fuera_limites = not (1 <= nueva_fila <= self.filas and 1 <= nueva_col <= self.columnas)
            en_obstaculo = destino in self.obstaculos
            en_tope = destino in TOPES_ENSAMBLAJE

            if fuera_limites or en_obstaculo or en_tope:
                self.tiempo_simulado_s += 0.35
                if not reversa:
                    self.tacto_presionado = True
                    self.fuerza_dn = 70 if en_tope else 65
                    if en_tope:
                        self.contacto_objeto = "tope_ensamblaje"
                        self.contactos_tope += 1
                        msg = (
                            f"Sensor de tacto (port.F) PRESIONADO contra tope de torre de ensamblaje "
                            f"en {destino}. Robot alineado en {self.posicion}."
                        )
                    elif en_obstaculo:
                        self.contacto_objeto = "obstaculo"
                        self.contactos_obstaculos += 1
                        msg = (
                            f"Contacto físico con obstáculo sólido en {destino}: sensor de tacto (port.F) "
                            f"PRESIONADO (65 dN). Robot detenido en {self.posicion}."
                        )
                    else:
                        self.contacto_objeto = "borde"
                        self.contactos_obstaculos += 1
                        msg = (
                            f"Contacto físico con borde de la arena hacia {destino}: sensor de tacto (port.F) "
                            f"PRESIONADO. Robot detenido en {self.posicion}."
                        )
                    self.registrar_paso(instruccion_origen, msg, error=False, linea=linea, tipo_evento="contacto")
                else:
                    self.contactos_obstaculos += 1
                    msg = f"Reversa bloqueada por límite/obstáculo en {destino}. Robot permanece en {self.posicion}."
                    self.registrar_paso(instruccion_origen, msg, error=False, linea=linea, tipo_evento="contacto")
                return 2  # motor.STALLED

            self.posicion = destino
            self.celdas_recorridas += 1
            self.tiempo_simulado_s += dt_celda
            self.tacto_presionado = False
            self.fuerza_dn = 0
            self.contacto_objeto = None

            col_nombre = NOMBRES_COLORES.get(self.detectar_color_celda(), "WHITE")
            dist_mm = self.calcular_distancia_mm()
            dist_txt = f"{dist_mm} mm" if dist_mm >= 0 else "-1 (sin lectura)"
            self.registrar_paso(
                instruccion_origen,
                f"Avance al {etiqueta_dir} -> {self.posicion} | Color(E): {col_nombre} | Dist(D): {dist_txt}.",
                error=False,
                linea=linea,
            )

        return 0  # motor.READY

    def girar_robot(self, delta_grados: int, velocidad: int, instruccion_origen: str) -> None:
        linea = obtener_linea_usuario()
        self.angulo_robot = (self.angulo_robot + delta_grados) % 360
        vel_eff = max(120, min(1000, abs(int(velocidad)) or 360))
        self.tiempo_simulado_s += (abs(delta_grados) * 2.0 / vel_eff) + 0.10
        # Al girar, el parachoques frontal deja de hacer contacto contra la cara previa
        self.tacto_presionado = False
        self.fuerza_dn = 0
        self.contacto_objeto = None

        sentido = "derecha (horario)" if delta_grados > 0 else "izquierda (antihorario)"
        dist_mm = self.calcular_distancia_mm()
        dist_txt = f"{dist_mm} mm" if dist_mm >= 0 else "-1 (sin lectura)"
        self.registrar_paso(
            instruccion_origen,
            f"Giro de {abs(delta_grados)}° a la {sentido} -> rumbo {self.direccion_actual_nombre().upper()} "
            f"({self.angulo_robot}°) | Dist(D): {dist_txt}.",
            error=False,
            linea=linea,
        )

    def accionar_manipulador(self, grados: int, velocidad: int, instruccion_origen: str) -> int:
        linea = obtener_linea_usuario()
        vel_eff = max(120, min(1000, abs(int(velocidad)) or 360))
        self.tiempo_simulado_s += (abs(grados) / vel_eff) + 0.15
        esfuerzo = grados * (1 if velocidad >= 0 else -1)

        if esfuerzo > 0:
            self.garra_cerrada = True
            if self.carga_actual is not None:
                self.errores_alineacion += 1
                self.registrar_paso(
                    instruccion_origen,
                    f"Aviso de alineación: el manipulador (port.C) ya sostiene '{self.carga_actual}'.",
                    error=False,
                    linea=linea,
                    tipo_evento="alerta",
                )
                return 4  # motor.ERROR

            if self.posicion == POSICION_SECCION and self.estado_seccion == "disponible":
                self.carga_actual = "seccion"
                self.estado_seccion = "a_bordo"
                self.registrar_paso(
                    instruccion_origen,
                    f"Manipulador (port.C) sujetó la SECCIÓN DEL COHETE en {self.posicion}.",
                    error=False,
                    linea=linea,
                    tipo_evento="manipulacion",
                )
                return 0

            if self.posicion == POSICION_PUNTA and self.estado_punta == "disponible":
                self.carga_actual = "punta"
                self.estado_punta = "a_bordo"
                self.registrar_paso(
                    instruccion_origen,
                    f"Manipulador (port.C) sujetó la PUNTA DEL COHETE en {self.posicion}.",
                    error=False,
                    linea=linea,
                    tipo_evento="manipulacion",
                )
                return 0

            self.errores_alineacion += 1
            self.registrar_paso(
                instruccion_origen,
                f"Error de alineación: garra cerrada en {self.posicion}, donde no hay componente disponible.",
                error=False,
                linea=linea,
                tipo_evento="alerta",
            )
            return 4

        elif esfuerzo < 0:
            self.garra_cerrada = False
            if self.carga_actual == "seccion" and self.posicion == POSICION_ENSAMBLAJE_SECCION:
                self.estado_seccion = "ensamblada"
                self.carga_actual = None
                if "Integrar sección del cohete" not in self.operaciones_logradas:
                    self.operaciones_logradas.append("Integrar sección del cohete")
                self.registrar_paso(
                    instruccion_origen,
                    f"¡OPERACIÓN 1 LOGRADA! Sección del cohete integrada en zona verde {self.posicion}.",
                    error=False,
                    linea=linea,
                    tipo_evento="operacion",
                )
                return 0

            if self.carga_actual == "punta" and self.posicion == POSICION_ENSAMBLAJE_PUNTA:
                self.estado_punta = "ensamblada"
                self.carga_actual = None
                if "Colocar punta del cohete" not in self.operaciones_logradas:
                    self.operaciones_logradas.append("Colocar punta del cohete")
                self.registrar_paso(
                    instruccion_origen,
                    f"¡OPERACIÓN 2 LOGRADA! Punta del cohete colocada en zona roja {self.posicion}.",
                    error=False,
                    linea=linea,
                    tipo_evento="operacion",
                )
                return 0

            self.errores_alineacion += 1
            self.registrar_paso(
                instruccion_origen,
                f"Error de alineación al soltar en {self.posicion} (carga actual: {self.carga_actual or 'ninguna'}).",
                error=False,
                linea=linea,
                tipo_evento="alerta",
            )
            return 4

        return 0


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
            f"Matriz LED 5x5 del Hub mostró icono #{image}.",
        )

    async def lm_write(text: str, intensity: int = 100, time_per_character: int = 500) -> int:
        ctx.texto_matriz = str(text)
        ch = str(text).strip().upper()[:1]
        if ch in LETRAS_5X5:
            ctx.matriz_led = [int(v * (intensity / 100.0)) for v in LETRAS_5X5[ch]]
        else:
            ctx.matriz_led = list(IMAGENES_MATRIZ_5X5[3])
        ctx.tiempo_simulado_s += 0.20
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

    mod_motion.acceleration = lambda raw_unfiltered=False: (0, 0, 1000)
    mod_motion.angular_velocity = lambda raw_unfiltered=False: (0, 0, 0)
    mod_motion.gesture = lambda: mod_motion.UNKNOWN
    mod_motion.get_yaw_face = lambda: mod_motion.TOP
    mod_motion.quaternion = lambda: (
        math.cos(math.radians(ctx.angulo_robot) / 2),
        0.0,
        0.0,
        math.sin(math.radians(ctx.angulo_robot) / 2),
    )
    mod_motion.reset_tap_count = lambda: None

    def ms_reset_yaw(angle: int = 0) -> None:
        ctx.yaw_offset = int(angle) - ctx.angulo_robot

    mod_motion.reset_yaw = ms_reset_yaw
    mod_motion.set_yaw_face = lambda up: True
    mod_motion.stable = lambda: True
    mod_motion.tap_count = lambda: 0
    mod_motion.tilt_angles = lambda: (ctx.yaw_decidegrees(), 0, 0)
    mod_motion.up_face = lambda: mod_motion.TOP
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
        ctx.tiempo_simulado_s += max(0, int(duration)) / 1000.0
        ctx.registrar_paso(
            f"sound.beep({freq}, {duration})",
            f"Altavoz del Hub emitió tono de {freq} Hz ({duration} ms).",
        )
        return 1

    mod_sound.beep = snd_beep
    mod_sound.stop = lambda: setattr(ctx, "ultimo_sonido", "Silencio")
    mod_sound.volume = lambda vol: setattr(ctx, "volumen_hub", max(0, min(100, int(vol))))
    modulos["hub.sound"] = mod_sound

    # 7. Submódulo hub.button
    mod_button = types.ModuleType("hub.button")
    mod_button.LEFT = 0
    mod_button.POWER = 1
    mod_button.RIGHT = 2
    mod_button.CONNECT = 3
    mod_button.pressed = lambda btn: 0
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
        if int(p) in ctx.motores:
            ctx.motores[int(p)]["velocidad"] = 0
            nombre_p = NOMBRES_PUERTOS.get(int(p), str(p))
            ctx.registrar_paso(f"motor.stop(port.{nombre_p})", f"Motor en puerto {nombre_p} detenido.")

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

        if p_id == 2:  # port.C: Motor auxiliar manipulador
            return ctx.accionar_manipulador(deg, vel, instr)
        elif p_id == 0:
            ctx.girar_robot(90 if desplazamiento >= 0 else -90, vel, instr)
        elif p_id == 1:
            ctx.girar_robot(-90 if desplazamiento >= 0 else 90, vel, instr)
        else:
            ctx.tiempo_simulado_s += abs(deg) / max(120, abs(vel) or 360)
            ctx.registrar_paso(instr, f"Motor en puerto {nombre_p} giró {deg}° a {vel} deg/s.")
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
        l_nom = NOMBRES_PUERTOS.get(int(left_motor), str(left_motor))
        r_nom = NOMBRES_PUERTOS.get(int(right_motor), str(right_motor))
        ctx.registrar_paso(
            f"motor_pair.pair(PAIR_{int(pair_id)+1}, port.{l_nom}, port.{r_nom})",
            f"Par de motores PAIR_{int(pair_id)+1} emparejado en port.{l_nom} (izq) y port.{r_nom} (der).",
        )

    def mp_unpair(pair_id: int) -> None:
        ctx.pares_motores.pop(int(pair_id), None)

    def mp_stop(pair_id: int, *, stop: int = 1) -> None:
        if int(pair_id) in ctx.pares_motores:
            izq, der = ctx.pares_motores[int(pair_id)]
            ctx.motores[izq]["velocidad"] = 0
            ctx.motores[der]["velocidad"] = 0
            ctx.tiempo_simulado_s += 0.08
            ctx.registrar_paso(
                f"motor_pair.stop(PAIR_{int(pair_id)+1})",
                f"Par de motores PAIR_{int(pair_id)+1} detenido en {ctx.posicion}.",
            )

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
            ctx.girar_robot(90 * pasos_giro, vel, instr)
            return mod_motor.READY
        elif st <= -45:
            pasos_giro = max(1, round(abs(deg) / 180))
            ctx.motores[izq]["pos_relativa"] -= abs(deg)
            ctx.motores[der]["pos_relativa"] += abs(deg)
            ctx.girar_robot(-90 * pasos_giro, vel, instr)
            return mod_motor.READY
        else:
            celdas = max(1, round(abs(deg) / 360))
            reversa = (deg * vel) < 0
            signo = -1 if reversa else 1
            ctx.motores[izq]["pos_relativa"] += signo * abs(deg)
            ctx.motores[der]["pos_relativa"] += signo * abs(deg)
            return ctx.avanzar_celdas(celdas, reversa, vel, instr)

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
        grados = max(1, round((int(duration) / 1000.0) * abs(int(velocity)) / 360.0)) * 360
        if abs(int(steering)) >= 45:
            grados = 180
        return await mp_move_for_degrees(
            pair_id, grados, steering, velocity=velocity, stop=stop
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
        vel_prom = max(120, int((abs(lv) + abs(rv)) / 2))
        instr = f"motor_pair.move_tank_for_degrees(PAIR_{int(pair_id)+1}, {deg}, {lv}, {rv})"
        izq, der = ctx.pares_motores.get(int(pair_id), (0, 1))

        if lv > rv and (lv >= 0 and rv <= 0):
            pasos_giro = max(1, round(abs(deg) / 180))
            ctx.motores[izq]["pos_relativa"] += abs(deg)
            ctx.motores[der]["pos_relativa"] -= abs(deg)
            ctx.girar_robot(90 * pasos_giro, vel_prom, instr)
            return mod_motor.READY
        elif rv > lv and (rv >= 0 and lv <= 0):
            pasos_giro = max(1, round(abs(deg) / 180))
            ctx.motores[izq]["pos_relativa"] -= abs(deg)
            ctx.motores[der]["pos_relativa"] += abs(deg)
            ctx.girar_robot(-90 * pasos_giro, vel_prom, instr)
            return mod_motor.READY
        else:
            celdas = max(1, round(abs(deg) / 360))
            reversa = ((lv + rv) * deg) < 0
            signo = -1 if reversa else 1
            ctx.motores[izq]["pos_relativa"] += signo * abs(deg)
            ctx.motores[der]["pos_relativa"] += signo * abs(deg)
            return ctx.avanzar_celdas(celdas, reversa, vel_prom, instr)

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

    # 12. Módulo color_sensor (port.E — inferior frontal)
    mod_cs = types.ModuleType("color_sensor")

    def cs_color(p: int) -> int:
        ctx.sensores_usados["color"] = True
        return ctx.detectar_color_celda()

    def cs_reflection(p: int) -> int:
        ctx.sensores_usados["color"] = True
        return ctx.reflexion_color_celda()

    def cs_rgbi(p: int) -> Tuple[int, int, int, int]:
        ctx.sensores_usados["color"] = True
        return ctx.rgbi_color_celda()

    mod_cs.color = cs_color
    mod_cs.reflection = cs_reflection
    mod_cs.rgbi = cs_rgbi
    modulos["color_sensor"] = mod_cs

    # 13. Módulo distance_sensor (port.D — frontal)
    mod_ds = types.ModuleType("distance_sensor")

    def ds_distance(p: int) -> int:
        ctx.sensores_usados["ultrasonico"] = True
        return ctx.calcular_distancia_mm()

    mod_ds.distance = ds_distance
    mod_ds.clear = lambda p: None
    mod_ds.get_pixel = lambda p, x, y: 100
    mod_ds.set_pixel = lambda p, x, y, intensity: None
    mod_ds.show = lambda p, pixels: None
    modulos["distance_sensor"] = mod_ds

    # 14. Módulo force_sensor (port.F — parachoques frontal)
    mod_fs = types.ModuleType("force_sensor")

    def fs_pressed(p: int) -> bool:
        ctx.sensores_usados["tacto"] = True
        return ctx.tacto_presionado

    def fs_force(p: int) -> int:
        ctx.sensores_usados["tacto"] = True
        return ctx.fuerza_dn

    def fs_raw(p: int) -> int:
        ctx.sensores_usados["tacto"] = True
        return 520 if ctx.tacto_presionado else 0

    mod_fs.pressed = fs_pressed
    mod_fs.force = fs_force
    mod_fs.raw = fs_raw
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
        ms = max(0, int(duration))
        ctx.tiempo_simulado_s += ms / 1000.0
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


def obtener_preview_sensores(obstaculos_raw: Optional[List[Any]] = None) -> Dict[str, Any]:
    obs = normalizar_obstaculos(obstaculos_raw)
    ctx = ContextoSimulacionSpikeV3(obstaculos=obs)
    return {
        "obstaculos": sorted([list(o) for o in obs]),
        "hub_state": ctx.snapshot_hub(),
    }


def compilar_y_ejecutar_spike_v3(
    codigo: str, obstaculos_raw: Optional[List[Any]] = None
) -> Dict[str, Any]:
    obs = normalizar_obstaculos(obstaculos_raw)
    ctx = ContextoSimulacionSpikeV3(obstaculos=obs)
    obs_lista = sorted([list(o) for o in obs])

    def construir_respuesta(
        resultado: str,
        mensaje_final: str,
        linea_error: Optional[int],
        diagnostico_limpio: Dict[str, Any],
    ) -> Dict[str, Any]:
        return {
            "modo": "spike_v3",
            "resultado": resultado,
            "mensaje_final": mensaje_final,
            "linea_error": linea_error,
            "posicion_final": list(ctx.posicion),
            "obstaculos_usados": obs_lista,
            "metricas": ctx.resumen_metricas(),
            "historial_pasos": ctx.historial_pasos,
            "consola": ctx.consola_stdout,
            "diagnostico_compilador": diagnostico_limpio,
            "hub_final": ctx.snapshot_hub(),
        }

    if not codigo or not codigo.strip():
        return construir_respuesta(
            RESULTADO_INCOMPLETA,
            "El editor de código LEGO SPIKE Prime v3 está vacío.",
            None,
            {
                "valido": False,
                "motivo": "Sin código para compilar.",
                "modulos_importados": [],
                "funciones_definidas": [],
                "total_nodos_ast": 0,
            },
        )

    diagnostico = analizar_ast_spike(codigo)
    tree = diagnostico.pop("tree", None)
    if not diagnostico["valido"] or tree is None:
        linea_err = diagnostico["linea_error"]
        ctx.consola_stdout.append(f"[Compilador AST Error - Línea {linea_err}] {diagnostico['motivo']}")
        return construir_respuesta(
            RESULTADO_ERROR,
            f"Línea {linea_err}: {diagnostico['motivo']}",
            linea_err,
            diagnostico,
        )

    # Instrumentar todos los ciclos while/for con límite de iteraciones
    tree_seguro = InstrumentadorBuclesSPIKE().visit(tree)
    ast.fix_missing_locations(tree_seguro)

    try:
        bytecode = compile(tree_seguro, "<spike_prime_v3>", "exec")
    except SyntaxError as exc:
        linea_err = exc.lineno or 1
        ctx.consola_stdout.append(f"[SyntaxError - Línea {linea_err}] {exc.msg}")
        return construir_respuesta(
            RESULTADO_ERROR,
            f"Línea {linea_err}: Error de compilación ({exc.msg}).",
            linea_err,
            diagnostico,
        )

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
        ctx.consola_stdout.append(buf.getvalue())

    def loop_guard_spike(linea: int) -> None:
        ctx.iteraciones_bucle += 1
        if ctx.iteraciones_bucle > MAX_ITERACIONES_BUCLE:
            raise ErrorejecucionSpike(
                f"Límite de ejecución de ciclos excedido ({MAX_ITERACIONES_BUCLE} iteraciones). "
                "Posible bucle infinito o sin condición de salida.",
                linea,
            )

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
        "_spike_loop_guard": loop_guard_spike,
    }

    async def ejecutar_corutinas_pendientes() -> None:
        tareas = modulos_spike["runloop"]._tareas_pendientes
        for coro in tareas:
            await asyncio.wait_for(coro, timeout=4.0)

    try:
        exec(bytecode, entorno_global)
        if modulos_spike["runloop"]._tareas_pendientes:
            asyncio.run(ejecutar_corutinas_pendientes())
    except ErrorejecucionSpike as err_fisico:
        linea_err = err_fisico.linea or 1
        ctx.consola_stdout.append(f"[Runtime Halt - Línea {linea_err}] {err_fisico.motivo}")
        return construir_respuesta(
            RESULTADO_ERROR,
            f"Línea {linea_err}: {err_fisico.motivo}",
            linea_err,
            diagnostico,
        )
    except Exception as exc:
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
        return construir_respuesta(
            RESULTADO_ERROR,
            f"Línea {linea_err}: {motivo}",
            linea_err,
            diagnostico,
        )

    total_ops = len(ctx.operaciones_logradas)
    if total_ops >= 2:
        return construir_respuesta(
            RESULTADO_COMPLETADA,
            (
                f"¡Misión de Ensamblaje del Cohete completada! 2/2 operaciones logradas en "
                f"{ctx.tiempo_simulado_s:.2f} s simulados "
                f"(contactos obstáculos: {ctx.contactos_obstaculos}, errores alineación: {ctx.errores_alineacion})."
            ),
            None,
            diagnostico,
        )

    return construir_respuesta(
        RESULTADO_INCOMPLETA,
        (
            f"Programa ejecutado sin errores ({total_ops}/2 operaciones logradas en "
            f"{ctx.tiempo_simulado_s:.2f} s). Faltan operaciones para completar el cohete."
        ),
        None,
        diagnostico,
    )
