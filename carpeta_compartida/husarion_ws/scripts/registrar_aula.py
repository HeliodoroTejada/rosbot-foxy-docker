#!/usr/bin/env python3

import argparse
import math
from pathlib import Path
import re
import subprocess
import tempfile
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import yaml

from ir_a_sala import contiene_punto, esperar_transformacion


def esperar_fin_exploracion(nodo):
    estado = None

    def recibir(mensaje):
        nonlocal estado
        estado = mensaje.data.partition(":")[0]

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    suscripcion = nodo.create_subscription(String, "/exploration/state", recibir, qos)
    try:
        limite = time.monotonic() + 8.0
        while rclpy.ok():
            rclpy.spin_once(nodo, timeout_sec=0.2)
            if estado == "COMPLETED":
                return
            if estado in ("BLOCKED", "STOPPED"):
                raise RuntimeError(f"La exploración terminó con estado {estado}.")
            if estado is None and time.monotonic() >= limite:
                raise RuntimeError("El explorador no publica su estado.")
        raise RuntimeError("ROS se cerró antes de completar la exploración.")
    finally:
        nodo.destroy_subscription(suscripcion)


def guardar_grafo(nodo, archivos):
    cliente = nodo.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
    try:
        if not cliente.wait_for_service(timeout_sec=3.0):
            print("El guardado permite localizarse. No hay un grafo de SLAM para reanudar el mapeo.")
            return
        solicitud = SerializePoseGraph.Request()
        solicitud.filename = str(archivos / "mapa")
        futuro = cliente.call_async(solicitud)
        rclpy.spin_until_future_complete(nodo, futuro, timeout_sec=20.0)
        if not futuro.done() or not all(
            (archivos / nombre).is_file() and (archivos / nombre).stat().st_size > 0
            for nombre in ("mapa.posegraph", "mapa.data")
        ):
            raise RuntimeError("SLAM Toolbox no terminó de guardar el grafo.")
    finally:
        nodo.destroy_client(cliente)


def guardar_mapa_y_aula(nodo, destino, nombre, aula):
    # Publish the map, graph and registry together after a successful save.
    with tempfile.TemporaryDirectory(prefix=".mapa-", dir=str(destino.parent)) as temporal:
        archivos = Path(temporal) / "resultado"
        archivos.mkdir()
        subprocess.run(
            ["ros2", "run", "nav2_map_server", "map_saver_cli", "-t", "/map",
             "-f", str(archivos / "mapa"), "--fmt", "pgm", "--ros-args",
             "-p", "map_subscribe_transient_local:=true"],
            check=True,
            timeout=25,
        )
        if not all((archivos / filename).is_file() for filename in ("mapa.yaml", "mapa.pgm")):
            raise RuntimeError("Nav2 no generó los dos archivos del mapa.")
        guardar_grafo(nodo, archivos)
        # Foxy writes the staging path to image. Keep the saved map relocatable.
        mapa_yaml = archivos / "mapa.yaml"
        with mapa_yaml.open() as archivo:
            mapa = yaml.safe_load(archivo)
        mapa["image"] = "mapa.pgm"
        # Foxy saves unknown PGM pixels as 205 (occupancy about 0.196).
        # A larger free threshold turns those unknown cells into free space on reload.
        mapa["free_thresh"] = min(float(mapa["free_thresh"]), 0.19)
        with mapa_yaml.open("w") as archivo:
            yaml.safe_dump(mapa, archivo, sort_keys=False)
        with (archivos / "aulas.yaml").open("w") as archivo:
            yaml.safe_dump({"salas": {nombre: aula}}, archivo, sort_keys=False)
        if destino.exists():
            raise FileExistsError(f"Ya existe {destino}. Elige otro destino.")
        archivos.rename(destino)


def main():
    parser = argparse.ArgumentParser(description="Registra la pose actual y guarda el mapa de SLAM.")
    parser.add_argument("aula", help="Identificador del aula, por ejemplo aula_1")
    parser.add_argument("destino", type=Path, help="Directorio nuevo para el mapa y aulas.yaml")
    parser.add_argument("--vertice", action="append", nargs=2, type=float,
                        metavar=("X", "Y"), help="Vértice del aula en el mapa, en orden")
    parser.add_argument("--al-completar", action="store_true",
                        help="Guarda los archivos cuando la exploración indique COMPLETED")
    args = parser.parse_args()

    nombre = args.aula.lower()
    if not re.fullmatch(r"[a-z0-9][a-z0-9_-]*", nombre):
        parser.error("El identificador debe contener letras, cifras, guiones o guiones bajos.")
    contorno = args.vertice
    if contorno and (
        len(set(map(tuple, contorno))) < 3
        or any(not math.isfinite(coord) for vertice in contorno for coord in vertice)
    ):
        parser.error("Indica al menos tres vértices distintos con coordenadas finitas.")
    destino = args.destino.absolute()
    if destino.exists() or not destino.parent.is_dir():
        parser.error("El destino debe ser un directorio nuevo dentro de una carpeta existente.")

    rclpy.init(args=[])
    nodo = Node("registrar_aula", parameter_overrides=[Parameter("use_sim_time", value=True)])
    try:
        transformaciones = Buffer()
        escuchador_tf = TransformListener(transformaciones, nodo)
        pose = esperar_transformacion(nodo, transformaciones)
        if pose is None:
            raise RuntimeError("No hay una posición reciente del robot en el mapa.")
        posicion, rotacion = pose.translation, pose.rotation
        yaw = math.atan2(
            2 * (rotacion.w * rotacion.z + rotacion.x * rotacion.y),
            1 - 2 * (rotacion.y ** 2 + rotacion.z ** 2),
        )
        aula = {"x": posicion.x, "y": posicion.y, "yaw": yaw}
        if contorno:
            if not contiene_punto(contorno, posicion.x, posicion.y):
                raise RuntimeError("La posición del robot queda fuera del contorno indicado.")
            aula["contorno"] = contorno
        if args.al_completar:
            print(f"Pose de {nombre} registrada. Esperando a que termine la exploración.", flush=True)
            esperar_fin_exploracion(nodo)
        guardar_mapa_y_aula(nodo, destino, nombre, aula)
        print(f"Mapa y aula {nombre} guardados en {destino}.")
        return 0
    except (OSError, RuntimeError, subprocess.SubprocessError, yaml.YAMLError) as error:
        print(f"No se pudo guardar el aula: {error}")
        return 1
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
