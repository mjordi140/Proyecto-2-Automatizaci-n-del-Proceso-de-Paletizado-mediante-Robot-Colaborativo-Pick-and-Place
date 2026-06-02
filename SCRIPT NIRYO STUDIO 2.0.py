#!/usr/bin/env python3

from pyniryo import NiryoRobot, ConveyorDirection, PinID, PinState
import time

robot = NiryoRobot("127.0.0.1")

PIN_SENSOR = PinID.DI5

# POSICIONES
initial_pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

atak_pieza1 = [-2.3496, -1.0715, 0.5021, 0, -1.0017, -2.3929]
pieza1_pick = [-2.3602, -1.1943, 0.5854, 0, -0.9618, -0.7638]

atak_pieza2 = [-2.5231, -0.8185, 0.0537, 0, -0.8054, -2.5294]
pieza2_pick = [-2.5429,-0.9685,0.1219,0,-0.7241,0.6581]

atak_pieza3 = [-2.7848, -0.6625, -0.2037, 0, -0.7057, -2.5294]
pieza3_pick = [-2.7833,-0.7943,-0.2143,0,-0.5615,0.4188]

atak_conveyor = [-0.7622, 0.2524, -0.2568, 0.0691, -1.4082, -0.0198]
conveyor_place = [-0.7165, -0.4125, -0.4855, 0.0215, -0.6873, 2.5296]

observation_pose = [0.7809, 0.3479, -0.6825, 0.0522, -1.2917, 2.5296]

atak_afterVision = [0.2285,0.0388,-0.7855,0,-0.8238,-0.2407]
pick_afterVision = [0.2437,-0.2095,-0.8597,0,-0.5001,0.3114]

atak_plataforma = [-1.6023,-0.1944,-0.7173,0,-0.6581,-0.0443]

# Base plataforma (en lugar de 3 posiciones)
plataforma_base = [-1.6008,-0.311,-0.7264,0,-0.5339,-0.0443]


# offsets
offset = [
    [0, 0, 0, 0, 0, 0],
    [-0.3, 0, 0, 0, 0, 0],
    [0.3, 0, 0, 0, 0, 0],
]


def sumar_pose(p1, p2):
    return [
        p1[0] + p2[0],
        p1[1] + p2[1],
        p1[2] + p2[2],
        p1[3] + p2[3],
        p1[4] + p2[4],
        p1[5] + p2[5]
    ]



def esperar_sensor():
    conveyor_id = robot.set_conveyor()
    while True:
        estado = robot.digital_read(PIN_SENSOR)
        
        if estado == PinState.LOW:  # ajusta según tu sensor
            robot.stop_conveyor(conveyor_id)
            break



def Pickandplace(num_obj):
    num_obj = 0

    robot.calibrate_auto()
    robot.update_tool()

    conveyor_id = robot.set_conveyor()
    robot.stop_conveyor(conveyor_id)

    robot.open_gripper(speed=100)

    while num_obj < 3:
        num_obj += 1

        if num_obj == 1:
            robot.move_joints(atak_pieza1)
            robot.move_joints(pieza1_pick)
            robot.close_gripper(speed=100)
            robot.move_joints(atak_pieza1)

            robot.move_joints(atak_conveyor)
            robot.move_joints(conveyor_place)
            robot.open_gripper(speed=100)
            robot.move_joints(atak_conveyor)

            robot.move_joints(observation_pose)
            robot.run_conveyor(conveyor_id, speed=50, direction=ConveyorDirection.FORWARD)

            esperar_sensor()  # ✅ CAMBIO
            robot.stop_conveyor(conveyor_id)

            robot.move_joints(atak_afterVision)
            robot.move_joints(pick_afterVision)
            robot.close_gripper(speed=100)
            robot.move_joints(atak_afterVision)

            robot.move_joints(atak_plataforma)
            robot.move_joints(sumar_pose(plataforma_base, offset[0]))  # ✅ OFFSET
            robot.open_gripper(speed=100)
            robot.move_joints(sumar_pose(atak_plataforma, offset[0]))  # ✅ OFFSET

            robot.move_joints(atak_plataforma)

        elif num_obj == 2:
            robot.move_joints(atak_pieza2)
            robot.move_joints(pieza2_pick)
            robot.close_gripper(speed=100)
            robot.move_joints(atak_pieza2)

            robot.move_joints(atak_conveyor)
            robot.move_joints(conveyor_place)
            robot.open_gripper(speed=100)
            robot.move_joints(atak_conveyor)

            robot.move_joints(observation_pose)
            robot.run_conveyor(conveyor_id, speed=50, direction=ConveyorDirection.FORWARD)

            esperar_sensor()  # ✅ CAMBIO
            robot.stop_conveyor(conveyor_id)

            robot.move_joints(atak_afterVision)
            robot.move_joints(pick_afterVision)
            robot.close_gripper(speed=100)
            robot.move_joints(atak_afterVision)

            robot.move_joints(atak_plataforma)
            robot.move_joints(sumar_pose(plataforma_base, offset[1]))  # ✅ OFFSET
            robot.open_gripper(speed=100)
            robot.move_joints(sumar_pose(atak_plataforma, offset[1]))  # ✅ OFFSET

            robot.move_joints(atak_plataforma)

        else:
            robot.move_joints(atak_pieza3)
            robot.move_joints(pieza3_pick)
            robot.close_gripper(speed=100)
            robot.move_joints(atak_pieza3)

            robot.move_joints(atak_conveyor)
            robot.move_joints(conveyor_place)
            robot.open_gripper(speed=100)
            robot.move_joints(atak_conveyor)

            robot.move_joints(observation_pose)
            robot.run_conveyor(conveyor_id, speed=50, direction=ConveyorDirection.FORWARD)

            esperar_sensor()  # ✅ CAMBIO
            robot.stop_conveyor(conveyor_id)

            robot.move_joints(atak_afterVision)
            robot.move_joints(pick_afterVision)
            robot.close_gripper(speed=100)
            robot.move_joints(atak_afterVision)

            robot.move_joints(atak_plataforma)
            robot.move_joints(sumar_pose(plataforma_base, offset[2]))  # ✅ OFFSET
            robot.open_gripper(speed=100)
            robot.move_joints(sumar_pose(atak_plataforma, offset[2]))  # ✅ OFFSET

            robot.move_joints(atak_plataforma)
            robot.move_joints(initial_pose)

    robot.unset_conveyor(conveyor_id)
    robot.close_connection()


if __name__ == "__main__":
    Pickandplace(0)