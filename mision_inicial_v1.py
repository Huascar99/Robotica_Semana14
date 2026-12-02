"""
Challenge #5: Ensamblaje autónomo del cohete (Versión Inicial v1 — Línea Base)
Programa autónomo inicial antes de la optimización de velocidades, desvío
ultrasónico anticipado y eliminación de contacto con obstáculo (4,4).
"""

from hub import port, light_matrix, sound
import runloop
import motor
import motor_pair
import color
import color_sensor
import distance_sensor
import force_sensor

VEL = 360


async def main():
    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)
    light_matrix.show_image(light_matrix.IMAGE_HAPPY)

    # Fase 1: Avanzar al Este y frenar solo cuando el obstáculo esté muy cerca
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)
    d = distance_sensor.distance(port.D)
    print("v1 Ultrasónico en (1,2):", d, "mm")
    if d != -1 and d <= 150:
        motor_pair.stop(motor_pair.PAIR_1)
        await runloop.sleep_ms(300)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, -100, velocity=VEL)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 720, 0, velocity=VEL)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, -100, velocity=VEL)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)

    if color_sensor.color(port.E) == color.YELLOW:
        await motor.run_for_degrees(port.C, 90, 300)
        await runloop.sleep_ms(300)

    # Fase 2: Ir a Zona 1 (GREEN)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL)
    while color_sensor.color(port.E) != color.GREEN:
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)

    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, -100, velocity=VEL)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)
    if force_sensor.pressed(port.F):
        await motor.run_for_degrees(port.C, -90, 300)
        await sound.beep(660, 250)
        print("v1 Operación 1 completada")

    # Fase 3: Bajar a fila 4 e intentar ir al Oeste (choca con obstáculo (4,4) y corrige por tacto)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)
    if force_sensor.pressed(port.F):
        print("v1 Tacto detectó obstáculo en (4,4) -> rodeando por fila 5")
        await runloop.sleep_ms(300)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, -100, velocity=VEL)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL)

    while color_sensor.color(port.E) != color.AZURE:
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)

    await motor.run_for_degrees(port.C, 90, 300)
    await runloop.sleep_ms(300)

    # Fase 4: Dos giros de 90° y avance a Zona 2 (RED)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL)
    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 180, 100, velocity=VEL)
    while color_sensor.color(port.E) != color.RED:
        await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)

    await motor_pair.move_for_degrees(motor_pair.PAIR_1, 360, 0, velocity=VEL)
    if force_sensor.pressed(port.F):
        await motor.run_for_degrees(port.C, -90, 300)
        await sound.beep(880, 250)
        print("v1 Operación 2 completada")


runloop.run(main())
