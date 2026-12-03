#!/usr/bin/env python3

import argparse
import math
import time
from pathlib import Path

import yaml
import rclpy

from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from catalogo_aulas import grid_desde_mensaje, leer_catalogo, restaurar_catalogo

# Matches goal_checker.xy_goal_tolerance in nav2_params_sim.yaml.
TOLERANCIA_LLEGADA = 0.25


def transformacion_reciente(nodo, transformaciones):
    rclpy.spin_once(nodo, timeout_sec=0.1)
    try:
        pose = transformaciones.lookup_transform("map", "base_link", Time())
    except TransformException:
        return None

    edad = nodo.get_clock().now() - Time.from_msg(pose.header.stamp)
    if abs(edad.nanoseconds) <= 1_000_000_000:
        return pose.transform
    return None


def comprobar_llegada(nodo, transformaciones, sala, x, y):
    limite = time.monotonic() + 3.0
    distancia = None
    while rclpy.ok() and time.monotonic() < limite:
        transformacion = transformacion_reciente(nodo, transformaciones)
        if transformacion is None:
            continue
        posicion = transformacion.translation
        distancia = math.hypot(posicion.x - x, posicion.y - y)
        if distancia <= TOLERANCIA_LLEGADA:
            print(f"El robot ha llegado a {sala}. Distancia al objetivo: {distancia:.3f} m.")
            return 0

    if distancia is None:
        print("Nav2 informó éxito, pero no hay una transformación reciente para verificar la llegada.")
    else:
        print(f"Nav2 informó éxito, pero el robot está a {distancia:.3f} m de {sala}.")
    return 1


def contiene_punto(contorno, x, y):
    dentro = False
    x1, y1 = contorno[-1]
    for x2, y2 in contorno:
        producto_cruzado = (x - x1) * (y2 - y1) - (y - y1) * (x2 - x1)
        if (
            abs(producto_cruzado) < 1e-9
            and min(x1, x2) <= x <= max(x1, x2)
            and min(y1, y2) <= y <= max(y1, y2)
        ):
            return True

        # Count crossings of the horizontal ray to the right of the point.
        if (y1 > y) != (y2 > y):
            cruce_x = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < cruce_x:
                dentro = not dentro
        x1, y1 = x2, y2

    return dentro


def esperar_transformacion(nodo, transformaciones):
    limite = time.monotonic() + 8.0
    while rclpy.ok() and time.monotonic() < limite:
        transformacion = transformacion_reciente(nodo, transformaciones)
        if transformacion is not None:
            return transformacion
    return None


def esperar_mapa(nodo, catalogo):
    mensaje = None

    def recibir(mapa):
        nonlocal mensaje
        mensaje = mapa

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    suscripcion = nodo.create_subscription(OccupancyGrid, "/map", recibir, qos)
    try:
        limite = time.monotonic() + 8.0
        while mensaje is None and rclpy.ok() and time.monotonic() < limite:
            rclpy.spin_once(nodo, timeout_sec=0.1)
        if mensaje is None:
            raise ValueError("No se recibió el mapa de localización.")
        grid = grid_desde_mensaje(mensaje)
        etiquetas, _ = restaurar_catalogo(catalogo, grid, mensaje.header.frame_id or "map")
        return grid, etiquetas
    finally:
        nodo.destroy_subscription(suscripcion)


def consultar_sala(nodo, transformaciones, salas, mapa_guardado=None):
    transformacion = esperar_transformacion(nodo, transformaciones)
    if transformacion is None:
        print("No hay una posición reciente del robot en el mapa.")
        return 1

    posicion = transformacion.translation
    if mapa_guardado is not None:
        grid, etiquetas = mapa_guardado
        fila, col = grid.cell(posicion.x, posicion.y)
        identificador = etiquetas[fila, col] if grid.contains(fila, col) else 0
        if identificador:
            print(f"Estoy en aula_{identificador}.")
        else:
            print("Estoy fuera de las aulas guardadas.")
        return 0

    coincidencias = []
    for nombre, datos in salas.items():
        contorno = datos.get("contorno", [])
        if len(contorno) >= 3 and contiene_punto(contorno, posicion.x, posicion.y):
            coincidencias.append(nombre)

    if len(coincidencias) == 1:
        print(f"Estoy en {coincidencias[0]}.")
    elif coincidencias:
        print(f"Mi posición coincide con varias salas: {', '.join(coincidencias)}.")
    else:
        print("Estoy fuera de los contornos registrados.")
    return 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("destino", nargs="*", help='Nombre de la sala o comando "ve a sala_1"')
    parser.add_argument("--solo-ver", action="store_true")
    parser.add_argument("--donde-estoy", action="store_true", help="Consulta la sala actual")
    parser.add_argument("--salas", type=Path, help="Archivo YAML de aulas del mapa cargado")
    args = parser.parse_args()

    palabras = " ".join(args.destino).lower().split()
    primera_aula = palabras == ["vuelve", "al", "aula", "primera"]
    if args.donde_estoy:
        if args.destino or args.solo_ver:
            parser.error("Usa --donde-estoy sin destino ni --solo-ver.")
        sala = None
    elif len(palabras) == 1:
        sala = palabras[0]
    elif len(palabras) == 3 and palabras[:2] == ["ve", "a"]:
        sala = palabras[2]
    elif primera_aula:
        sala = None
    else:
        parser.error('Indica una sala, "ve a sala_1" o "vuelve al aula primera".')

    config = Path(__file__).resolve().parent.parent / "config"
    archivo = args.salas if args.salas is not None else config / "salas.yaml"

    try:
        catalogo = leer_catalogo(archivo)
        salas = catalogo["salas"]
    except (OSError, TypeError, KeyError, ValueError, yaml.YAMLError) as error:
        print(f"No se pudo leer el archivo de aulas {archivo}: {error}")
        return 1

    if primera_aula:
        sala = next(iter(salas), None)
        if sala is None:
            print("Todavía no hay aulas registradas.")
            return 1

    if sala is not None:
        if sala not in salas:
            print(f"Sala desconocida: {sala}")
            print("Salas disponibles:", ", ".join(
                nombre for nombre, datos in salas.items()
                if isinstance(datos, dict) and datos.get("disponible", True)))
            return 1

        destino = salas[sala]
        if isinstance(destino, dict) and not destino.get("disponible", True):
            print(f"El destino {sala} está deshabilitado.")
            if destino.get("motivo"):
                print(destino["motivo"])
            return 1
        try:
            x, y, yaw = (float(destino[clave]) for clave in ("x", "y", "yaw"))
            if not all(map(math.isfinite, (x, y, yaw))):
                raise ValueError("Las coordenadas deben ser finitas.")
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            print(f"Destino inválido para {sala}: {error}")
            return 1

        print(f"Destino: {sala}")
        print(f"Coordenadas: x={x}, y={y}, yaw={yaw}")

        if args.solo_ver:
            print("Modo comprobacion: no se ha enviado ningun objetivo.")
            return 0

        arbol = config / "navegar_a_sala.xml"
        if not arbol.is_file():
            print(f"ERROR: Falta el árbol de navegación: {arbol}")
            return 1

    rclpy.init(args=[])

    nodo = Node(
        "ir_a_sala",
        parameter_overrides=[Parameter("use_sim_time", value=True)]
    )

    cliente = None
    try:
        transformaciones = Buffer()
        escuchador_tf = TransformListener(transformaciones, nodo)
        mapa_guardado = None
        if "mapa" in catalogo:
            try:
                mapa_guardado = esperar_mapa(nodo, catalogo)
            except (KeyError, TypeError, ValueError, OverflowError) as error:
                print(f"No se puede utilizar el catálogo de aulas: {error}")
                return 1
        if sala is None:
            return consultar_sala(nodo, transformaciones, salas, mapa_guardado)
        if mapa_guardado is not None and esperar_transformacion(nodo, transformaciones) is None:
            print("Fija la pose inicial del robot en RViz antes de enviar el destino.")
            return 1

        cliente = ActionClient(nodo, NavigateToPose, "/navigate_to_pose")

        print("Esperando a Nav2...")
        if not cliente.wait_for_server(timeout_sec=10.0):
            print("ERROR: Nav2 no responde.")
            return 1

        objetivo = NavigateToPose.Goal()
        objetivo.behavior_tree = str(arbol)
        objetivo.pose.header.frame_id = "map"
        objetivo.pose.header.stamp = nodo.get_clock().now().to_msg()

        objetivo.pose.pose.position.x = x
        objetivo.pose.pose.position.y = y

        objetivo.pose.pose.orientation.z = math.sin(yaw / 2.0)
        objetivo.pose.pose.orientation.w = math.cos(yaw / 2.0)

        print(f"Enviando objetivo a Nav2: {sala}")

        futuro = cliente.send_goal_async(objetivo)
        rclpy.spin_until_future_complete(nodo, futuro)

        manejador = futuro.result()

        if not manejador.accepted:
            print("Nav2 ha rechazado el objetivo.")
            return 1

        print("Objetivo aceptado. Robot navegando...")

        resultado_futuro = manejador.get_result_async()
        rclpy.spin_until_future_complete(nodo, resultado_futuro)

        resultado = resultado_futuro.result()

        if resultado.status == GoalStatus.STATUS_SUCCEEDED:
            return comprobar_llegada(nodo, transformaciones, sala, x, y)
        print(f"La navegacion no ha terminado correctamente. Estado: {resultado.status}")
        return 1

    finally:
        try:
            if cliente is not None:
                cliente.destroy()
        finally:
            nodo.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
