"""
Challenge #5: Ensamblaje autónomo del cohete (Versión Optimizada v2)
Programa autónomo en Python para LEGO SPIKE Prime v3.

Completa dos operaciones verificables en una sola ejecución autónoma:
  1. Recoger la Sección del Cohete (marca YELLOW) e integrarla en la Zona de Ensamblaje 1 (marca GREEN).
  2. Recoger la Punta del Cohete (marca AZURE) y colocarla en la Zona de Ensamblaje 2 (marca RED).

Decisiones basadas en los tres sensores:
  - Ultrasónico (port.D): detección anticipada de obstáculos configurables (<= 300 mm) para desviar sin contacto.
  - Color (port.E): reconocimiento de zonas de componentes y zonas de ensamblaje por marca de color.
  - Tacto/Fuerza (port.F): confirmación de alineación contra los topes sólidos de la torre de lanzamiento.
"""

from hub import port, light_matrix, sound
import runloop
import motor
import motor_pair
import color
import color_sensor
import distance_sensor
import force_sensor

VEL_AVANCE = 720
VEL_GIRO = 540
VEL_GARRA = 600


async def avanzar_seguro(pasos):
    for _ in range(pasos):
        dist = distance_sensor.distance(port.D)
        if dist != -1 and dist <= 150:
            motor_pair.stop(motor_pair.PAIR_1)
            print("Ultrasónico: obstáculo a", dist, "mm -> frenado preventivo")
            return False
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL_AVANCE)
    return True


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)
    light_matrix.show_image(light_matrix.IMAGE_ARROW_E)

    # === OPERACIÓN 1: RECOGER E INTEGRAR SECCIÓN DEL COHETE ===
    d_ini = distance_sensor.distance(port.D)
    print("Lectura ultrasónica inicial:", d_ini, "mm")
    if d_ini != -1 and d_ini <= 300:
        # Desvío anticipado sin contacto gracias al sensor ultrasónico
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL_GIRO)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL_AVANCE)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, -100, velocity=VEL_GIRO)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 1080, 0, velocity=VEL_AVANCE)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, -100, velocity=VEL_GIRO)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL_AVANCE)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL_GIRO)
    else:
        await avanzar_seguro(3)

    if color_sensor.color(port.E) == color.YELLOW:
        await motor.run_for_degrees(port.C, 90, VEL_GARRA)
        print("Color YELLOW confirmado -> Sección recogida")

    # Navegar hacia la Zona de Ensamblaje 1 (color.GREEN) (robot orientado al ESTE)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL_AVANCE)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL_GIRO)
    while color_sensor.color(port.E) != color.GREEN:
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL_AVANCE)

    # Alinear contra tope de torre con sensor de tacto y ensamblar
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, -100, velocity=VEL_GIRO)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL_AVANCE)
    if force_sensor.pressed(port.F):
        await motor.run_for_degrees(port.C, -90, VEL_GARRA)
        await sound.beep(880, 120)
        print("Tacto confirmado -> Operación 1: Sección integrada")

    # === OPERACIÓN 2: RECOGER Y COLOCAR PUNTA DEL COHETE ===
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL_GIRO)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 720, 0, velocity=VEL_AVANCE)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL_GIRO)

    while color_sensor.color(port.E) != color.AZURE:
        if not await avanzar_seguro(1):
            break

    if color_sensor.color(port.E) == color.AZURE:
        await motor.run_for_degrees(port.C, 90, VEL_GARRA)
        print("Color AZURE confirmado -> Punta recogida")

    # Giro 180° en una sola maniobra y avance directo a Zona 2 (color.RED)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 100, velocity=VEL_GIRO)
    while color_sensor.color(port.E) != color.RED:
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL_AVANCE)

    # Confirmar tope con tacto y colocar punta
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL_AVANCE)
    if force_sensor.pressed(port.F):
        await motor.run_for_degrees(port.C, -90, VEL_GARRA)
        await sound.beep(1046, 150)
        await light_matrix.write("OK")
        print("Operación 2 lograda -> ¡Cohete ensamblado!")


runloop.run(main())
