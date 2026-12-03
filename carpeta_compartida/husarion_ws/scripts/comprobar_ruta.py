#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose

rclpy.init()

nodo = Node(
    "comprobar_ruta",
    parameter_overrides=[Parameter("use_sim_time", value=True)]
)

cliente = ActionClient(
    nodo,
    ComputePathToPose,
    "/compute_path_to_pose"
)

try:
    if not cliente.wait_for_server(timeout_sec=10.0):
        print("ERROR: El planificador no responde.")
    else:
        objetivo = ComputePathToPose.Goal()

        objetivo.pose.header.frame_id = "map"
        objetivo.pose.header.stamp = nodo.get_clock().now().to_msg()
        objetivo.pose.pose.position.x = -4.3603
        objetivo.pose.pose.position.y = -4.8117
        objetivo.pose.pose.orientation.w = 1.0

        objetivo.planner_id = "GridBased"

        print("Calculando ruta hacia sala_1...")

        futuro = cliente.send_goal_async(objetivo)
        rclpy.spin_until_future_complete(nodo, futuro, timeout_sec=15.0)

        if not futuro.done():
            print("ERROR: No se recibio respuesta al objetivo.")
        elif not futuro.result().accepted:
            print("ERROR: Objetivo rechazado.")
        else:
            resultado_futuro = futuro.result().get_result_async()
            rclpy.spin_until_future_complete(
                nodo, resultado_futuro, timeout_sec=20.0
            )

            if not resultado_futuro.done():
                print("ERROR: La planificacion no ha terminado.")
            else:
                respuesta = resultado_futuro.result()
                ruta = respuesta.result.path.poses

                print("Estado de la accion:", respuesta.status)
                print("Numero de puntos:", len(ruta))

                if ruta:
                    inicio = ruta[0].pose.position
                    fin = ruta[-1].pose.position

                    print(f"INICIO: x={inicio.x:.3f}, y={inicio.y:.3f}")
                    print(f"FINAL:  x={fin.x:.3f}, y={fin.y:.3f}")

finally:
    cliente.destroy()
    nodo.destroy_node()
    rclpy.shutdown()
