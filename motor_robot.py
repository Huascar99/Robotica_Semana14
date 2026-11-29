import ast
from typing import Any, Dict, List, Optional, Tuple


FILAS = 5
COLUMNAS = 5
POSICION_INICIAL: Tuple[int, int] = (1, 1)
POSICION_MODULO: Tuple[int, int] = (1, 3)
POSICION_ENTREGA: Tuple[int, int] = (3, 4)
OBSTACULOS = {(2, 3), (4, 2)}
ENERGIA_INICIAL = 8

DIRECCIONES: Dict[str, Tuple[int, int]] = {
    "norte": (-1, 0),
    "sur": (1, 0),
    "oeste": (0, -1),
    "este": (0, 1),
}

FUNCIONES_PERMITIDAS = {"mover", "recoger", "entregar"}

RESULTADO_COMPLETADA = "Misión completada"
RESULTADO_INCOMPLETA = "Misión incompleta"
RESULTADO_ERROR = "Misión detenida por error"


class ErrorValidacionAST(Exception):
    def __init__(self, linea: int, motivo: str):
        super().__init__(f"Línea {linea}: {motivo}")
        self.linea = linea
        self.motivo = motivo


def validar_codigo_ast(codigo: str) -> List[Tuple[int, str, Optional[str]]]:
    try:
        tree = ast.parse(codigo)
    except SyntaxError as exc:
        linea = exc.lineno or 1
        detalle = exc.msg or "Error de sintaxis en el código"
        raise ErrorValidacionAST(linea, f"Error de sintaxis ({detalle}).") from exc

    instrucciones: List[Tuple[int, str, Optional[str]]] = []

    for nodo in tree.body:
        linea = getattr(nodo, "lineno", 1)

        if not isinstance(nodo, ast.Expr) or not isinstance(nodo.value, ast.Call):
            raise ErrorValidacionAST(
                linea,
                "Solo se permiten llamadas directas a funciones del robot (no se permiten variables, bucles, condicionales ni imports).",
            )

        llamada = nodo.value

        if not isinstance(llamada.func, ast.Name):
            raise ErrorValidacionAST(
                linea,
                "Formato de llamada inválido. Usa directamente mover(...), recoger() o entregar().",
            )

        nombre_fn = llamada.func.id

        if nombre_fn not in FUNCIONES_PERMITIDAS:
            raise ErrorValidacionAST(
                linea,
                f"Instrucción desconocida '{nombre_fn}'. Las únicas funciones permitidas son: mover, recoger, entregar.",
            )

        if llamada.keywords:
            raise ErrorValidacionAST(
                linea,
                f"La función '{nombre_fn}' no acepta argumentos con nombre (keywords).",
            )

        if nombre_fn == "mover":
            if len(llamada.args) != 1:
                raise ErrorValidacionAST(
                    linea,
                    f"La función 'mover' exige exactamente 1 argumento de dirección (recibió {len(llamada.args)}).",
                )
            arg = llamada.args[0]
            if not isinstance(arg, ast.Constant) or not isinstance(arg.value, str):
                raise ErrorValidacionAST(
                    linea,
                    "El argumento de 'mover' debe ser una cadena de texto literal (str): 'norte', 'sur', 'este' u 'oeste'.",
                )
            direccion = arg.value
            if direccion not in DIRECCIONES:
                raise ErrorValidacionAST(
                    linea,
                    f"Dirección inválida '{direccion}'. Usa únicamente: 'norte', 'sur', 'este' u 'oeste'.",
                )
            instrucciones.append((linea, nombre_fn, direccion))

        else:
            if len(llamada.args) != 0:
                raise ErrorValidacionAST(
                    linea,
                    f"La función '{nombre_fn}' no acepta argumentos (recibió {len(llamada.args)}).",
                )
            instrucciones.append((linea, nombre_fn, None))

    return instrucciones


def formatear_instruccion(nombre_fn: str, argumento: Optional[str]) -> str:
    if argumento is not None:
        return f'{nombre_fn}("{argumento}")'
    return f"{nombre_fn}()"


def ejecutar_simulacion(codigo: str) -> Dict[str, Any]:
    posicion: Tuple[int, int] = POSICION_INICIAL
    energia: int = ENERGIA_INICIAL
    estado_modulo: str = "disponible"
    historial_pasos: List[Dict[str, Any]] = []

    if not codigo or not codigo.strip():
        return {
            "resultado": RESULTADO_INCOMPLETA,
            "mensaje_final": "No se ingresaron instrucciones para ejecutar.",
            "linea_error": None,
            "posicion_final": list(posicion),
            "energia_restante": energia,
            "estado_modulo": estado_modulo,
            "historial_pasos": historial_pasos,
        }

    try:
        instrucciones = validar_codigo_ast(codigo)
    except ErrorValidacionAST as err:
        return {
            "resultado": RESULTADO_ERROR,
            "mensaje_final": f"Línea {err.linea}: {err.motivo}",
            "linea_error": err.linea,
            "tipo_error": "validacion_ast",
            "posicion_final": list(posicion),
            "energia_restante": energia,
            "estado_modulo": estado_modulo,
            "historial_pasos": historial_pasos,
        }

    if not instrucciones:
        return {
            "resultado": RESULTADO_INCOMPLETA,
            "mensaje_final": "El código no contiene instrucciones ejecutables.",
            "linea_error": None,
            "posicion_final": list(posicion),
            "energia_restante": energia,
            "estado_modulo": estado_modulo,
            "historial_pasos": historial_pasos,
        }

    for linea, nombre_fn, argumento in instrucciones:
        texto_instruccion = formatear_instruccion(nombre_fn, argumento)

        if nombre_fn == "mover":
            assert argumento is not None
            if energia <= 0:
                motivo = "Energía agotada (0 unidades restantes). El robot no puede realizar más movimientos."
                historial_pasos.append(
                    {
                        "linea": linea,
                        "instruccion": texto_instruccion,
                        "posicion": list(posicion),
                        "energia": energia,
                        "estado_modulo": estado_modulo,
                        "mensaje": f"Línea {linea}: {motivo}",
                        "error": True,
                    }
                )
                return {
                    "resultado": RESULTADO_ERROR,
                    "mensaje_final": f"Línea {linea}: {motivo}",
                    "linea_error": linea,
                    "tipo_error": "ejecucion",
                    "posicion_final": list(posicion),
                    "energia_restante": energia,
                    "estado_modulo": estado_modulo,
                    "historial_pasos": historial_pasos,
                }

            df, dc = DIRECCIONES[argumento]
            nueva_fila = posicion[0] + df
            nueva_col = posicion[1] + dc
            destino = (nueva_fila, nueva_col)

            if not (1 <= nueva_fila <= FILAS and 1 <= nueva_col <= COLUMNAS):
                motivo = f"Movimiento fuera de los límites del mapa 5x5 hacia {destino}."
                historial_pasos.append(
                    {
                        "linea": linea,
                        "instruccion": texto_instruccion,
                        "posicion": list(posicion),
                        "energia": energia,
                        "estado_modulo": estado_modulo,
                        "mensaje": f"Línea {linea}: {motivo}",
                        "error": True,
                    }
                )
                return {
                    "resultado": RESULTADO_ERROR,
                    "mensaje_final": f"Línea {linea}: {motivo}",
                    "linea_error": linea,
                    "tipo_error": "ejecucion",
                    "posicion_final": list(posicion),
                    "energia_restante": energia,
                    "estado_modulo": estado_modulo,
                    "historial_pasos": historial_pasos,
                }

            if destino in OBSTACULOS:
                motivo = f"Colisión detectada: la celda {destino} contiene un obstáculo espacial."
                historial_pasos.append(
                    {
                        "linea": linea,
                        "instruccion": texto_instruccion,
                        "posicion": list(posicion),
                        "energia": energia,
                        "estado_modulo": estado_modulo,
                        "mensaje": f"Línea {linea}: {motivo}",
                        "error": True,
                    }
                )
                return {
                    "resultado": RESULTADO_ERROR,
                    "mensaje_final": f"Línea {linea}: {motivo}",
                    "linea_error": linea,
                    "tipo_error": "ejecucion",
                    "posicion_final": list(posicion),
                    "energia_restante": energia,
                    "estado_modulo": estado_modulo,
                    "historial_pasos": historial_pasos,
                }

            posicion = destino
            energia -= 1
            historial_pasos.append(
                {
                    "linea": linea,
                    "instruccion": texto_instruccion,
                    "posicion": list(posicion),
                    "energia": energia,
                    "estado_modulo": estado_modulo,
                    "mensaje": f"Desplazamiento al {argumento} completado -> posición {posicion}, energía restante: {energia}.",
                    "error": False,
                }
            )

        elif nombre_fn == "recoger":
            if posicion != POSICION_MODULO:
                motivo = f"No se puede recoger en {posicion}: el módulo de comunicaciones se encuentra en {POSICION_MODULO}."
                historial_pasos.append(
                    {
                        "linea": linea,
                        "instruccion": texto_instruccion,
                        "posicion": list(posicion),
                        "energia": energia,
                        "estado_modulo": estado_modulo,
                        "mensaje": f"Línea {linea}: {motivo}",
                        "error": True,
                    }
                )
                return {
                    "resultado": RESULTADO_ERROR,
                    "mensaje_final": f"Línea {linea}: {motivo}",
                    "linea_error": linea,
                    "tipo_error": "ejecucion",
                    "posicion_final": list(posicion),
                    "energia_restante": energia,
                    "estado_modulo": estado_modulo,
                    "historial_pasos": historial_pasos,
                }

            if estado_modulo != "disponible":
                motivo = f"El módulo no está disponible para recoger (estado actual: '{estado_modulo}')."
                historial_pasos.append(
                    {
                        "linea": linea,
                        "instruccion": texto_instruccion,
                        "posicion": list(posicion),
                        "energia": energia,
                        "estado_modulo": estado_modulo,
                        "mensaje": f"Línea {linea}: {motivo}",
                        "error": True,
                    }
                )
                return {
                    "resultado": RESULTADO_ERROR,
                    "mensaje_final": f"Línea {linea}: {motivo}",
                    "linea_error": linea,
                    "tipo_error": "ejecucion",
                    "posicion_final": list(posicion),
                    "energia_restante": energia,
                    "estado_modulo": estado_modulo,
                    "historial_pasos": historial_pasos,
                }

            estado_modulo = "a bordo"
            historial_pasos.append(
                {
                    "linea": linea,
                    "instruccion": texto_instruccion,
                    "posicion": list(posicion),
                    "energia": energia,
                    "estado_modulo": estado_modulo,
                    "mensaje": f"Módulo de comunicaciones recogido con éxito en {posicion}. Estado: a bordo.",
                    "error": False,
                }
            )

        elif nombre_fn == "entregar":
            if posicion != POSICION_ENTREGA:
                motivo = f"No se puede entregar en {posicion}: la zona de ensamblaje está en {POSICION_ENTREGA}."
                historial_pasos.append(
                    {
                        "linea": linea,
                        "instruccion": texto_instruccion,
                        "posicion": list(posicion),
                        "energia": energia,
                        "estado_modulo": estado_modulo,
                        "mensaje": f"Línea {linea}: {motivo}",
                        "error": True,
                    }
                )
                return {
                    "resultado": RESULTADO_ERROR,
                    "mensaje_final": f"Línea {linea}: {motivo}",
                    "linea_error": linea,
                    "tipo_error": "ejecucion",
                    "posicion_final": list(posicion),
                    "energia_restante": energia,
                    "estado_modulo": estado_modulo,
                    "historial_pasos": historial_pasos,
                }

            if estado_modulo != "a bordo":
                motivo = f"No se puede entregar: el robot no lleva el módulo a bordo (estado actual: '{estado_modulo}')."
                historial_pasos.append(
                    {
                        "linea": linea,
                        "instruccion": texto_instruccion,
                        "posicion": list(posicion),
                        "energia": energia,
                        "estado_modulo": estado_modulo,
                        "mensaje": f"Línea {linea}: {motivo}",
                        "error": True,
                    }
                )
                return {
                    "resultado": RESULTADO_ERROR,
                    "mensaje_final": f"Línea {linea}: {motivo}",
                    "linea_error": linea,
                    "tipo_error": "ejecucion",
                    "posicion_final": list(posicion),
                    "energia_restante": energia,
                    "estado_modulo": estado_modulo,
                    "historial_pasos": historial_pasos,
                }

            estado_modulo = "entregado"
            historial_pasos.append(
                {
                    "linea": linea,
                    "instruccion": texto_instruccion,
                    "posicion": list(posicion),
                    "energia": energia,
                    "estado_modulo": estado_modulo,
                    "mensaje": f"Módulo entregado exitosamente en la zona de ensamblaje {posicion}. ¡Misión completada!",
                    "error": False,
                }
            )
            return {
                "resultado": RESULTADO_COMPLETADA,
                "mensaje_final": "El módulo de comunicaciones fue transportado y entregado exitosamente en la zona de ensamblaje (3, 4).",
                "linea_error": None,
                "tipo_error": None,
                "posicion_final": list(posicion),
                "energia_restante": energia,
                "estado_modulo": estado_modulo,
                "historial_pasos": historial_pasos,
            }

    return {
        "resultado": RESULTADO_INCOMPLETA,
        "mensaje_final": "Secuencia finalizada sin errores, pero el módulo no fue entregado en la zona de ensamblaje (3, 4).",
        "linea_error": None,
        "tipo_error": None,
        "posicion_final": list(posicion),
        "energia_restante": energia,
        "estado_modulo": estado_modulo,
        "historial_pasos": historial_pasos,
    }
