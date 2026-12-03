#!/usr/bin/env python3
"""Detect provisional rooms in a SLAM or saved occupancy map."""

from collections import Counter
from datetime import datetime
import math
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from rosbot_exploration.frontier_search import adjacent, clearance_mask, components

from catalogo_aulas import grid_desde_mensaje, guardar_catalogo, leer_catalogo, restaurar_catalogo


COLORES = (
    (0.14, 0.65, 1.0), (0.82, 0.30, 1.0), (0.0, 0.75, 0.42),
    (1.0, 0.56, 0.16), (1.0, 0.3, 0.47),
)
CONFIRMACION_SEGUNDOS = 8.0


def grupos_compactos(grid, mascara, area_minima):
    for celdas in components(mascara):
        area = len(celdas) * grid.resolution ** 2
        lados = (np.ptp(celdas, axis=0) + 1) * grid.resolution
        if area < area_minima or area / np.prod(lados) < 0.48:
            continue
        # Check elongation along the region's own axes, including diagonal corridors.
        centradas = celdas - celdas.mean(axis=0)
        menor, mayor = np.linalg.eigvalsh(centradas.T @ centradas / len(celdas))
        # A single cell contributes the variance of a unit square on both axes.
        if mayor + 1 / 12 > 9 * (menor + 1 / 12):
            continue
        yield celdas


def recintos_delimitados(datos, etiquetas, cantidad):
    # A passage can have a wide core. A room needs observed walls on several
    # sides and enough of its boundary mapped to judge where it ends.
    exterior = np.pad(datos, 1, constant_values=-1)
    pared = exterior >= 65
    cerca_de_pared = pared | adjacent(pared)
    ampliadas = np.pad(etiquetas, 1)
    lados_con_pared = np.zeros(cantidad + 1, dtype=int)
    perimetro = np.zeros_like(lados_con_pared)
    desconocido = np.zeros_like(lados_con_pared)
    for lado in (np.s_[:-2, 1:-1], np.s_[2:, 1:-1], np.s_[1:-1, :-2], np.s_[1:-1, 2:]):
        borde = (etiquetas > 0) & (ampliadas[lado] != etiquetas)
        conocido = exterior[lado] >= 0
        longitud = np.bincount(etiquetas[borde], minlength=cantidad + 1)
        con_pared = np.bincount(etiquetas[borde & conocido & cerca_de_pared[lado]],
                               minlength=cantidad + 1)
        lados_con_pared += (longitud > 0) & (con_pared >= 0.25 * longitud)
        perimetro += longitud
        desconocido += np.bincount(etiquetas[borde & ~conocido], minlength=cantidad + 1)
    return (lados_con_pared >= 3) & (desconocido <= 0.30 * perimetro)


def segmentar_aulas(grid, radio_paso=0.55, area_minima=0.30):
    libre = (grid.data >= 0) & (grid.data <= 25)
    nucleos = clearance_mask(libre, grid.resolution, radio_paso)
    regiones = list(grupos_compactos(grid, nucleos, area_minima))
    # Recover small interiors without reconnecting them to a wider space.
    radio_pequeno = min(radio_paso, 0.35)
    if radio_pequeno < radio_paso:
        menores = clearance_mask(libre, grid.resolution, radio_pequeno)
        for celdas in grupos_compactos(grid, menores, min(area_minima, 0.18)):
            area = len(celdas) * grid.resolution ** 2
            area_nucleo = np.count_nonzero(nucleos[celdas[:, 0], celdas[:, 1]]) * grid.resolution ** 2
            if area <= 4.0 and area_nucleo < area_minima:
                regiones.append(celdas)

    grupos = []
    for celdas in regiones:
        centro = celdas.mean(axis=0)
        fila, col = celdas[np.argmin(np.sum((celdas - centro) ** 2, axis=1))]
        grupos.append((grid.world(int(fila), int(col)), celdas))

    etiquetas = np.zeros(libre.shape, dtype=np.int32)
    centros = {}
    for etiqueta, (punto, celdas) in enumerate(sorted(grupos, key=lambda grupo: grupo[0]), 1):
        etiquetas[celdas[:, 0], celdas[:, 1]] = etiqueta
        centros[etiqueta] = punto

    # Recover the edge of each room inside known free space without merging rooms.
    for _ in range(math.ceil(radio_paso / grid.resolution)):
        if not centros:
            break
        ampliadas = np.pad(etiquetas, 1)
        propuesta = np.zeros_like(etiquetas)
        conflicto = np.zeros_like(libre)
        for vecino in (ampliadas[:-2, 1:-1], ampliadas[2:, 1:-1],
                       ampliadas[1:-1, :-2], ampliadas[1:-1, 2:]):
            conflicto |= (vecino > 0) & (propuesta > 0) & (vecino != propuesta)
            np.maximum(propuesta, vecino, out=propuesta)
        nuevas = libre & (etiquetas == 0) & (propuesta > 0) & ~conflicto
        if not np.any(nuevas):
            break
        etiquetas[nuevas] = propuesta[nuevas]

    if centros:
        delimitados = recintos_delimitados(grid.data, etiquetas, len(centros))
        etiquetas[~delimitados[etiquetas]] = 0
        centros = {etiqueta: punto for etiqueta, punto in centros.items() if delimitados[etiqueta]}
    return etiquetas, centros


def emparejar_aulas(grid, etiquetas, memoria):
    candidatos = []
    for identificador, muestras in memoria.items():
        votos = Counter()
        for x, y in muestras:
            fila, col = grid.cell(x, y)
            if grid.contains(fila, col) and etiquetas[fila, col]:
                votos[int(etiquetas[fila, col])] += 1
        for etiqueta, cantidad in votos.items():
            cobertura = cantidad / len(muestras)
            if cobertura >= 0.5:
                candidatos.append((-cobertura, identificador, etiqueta))

    identificadores = {}
    usados = set()
    for _, identificador, etiqueta in sorted(candidatos):
        if identificador not in usados and etiqueta not in identificadores:
            identificadores[etiqueta] = identificador
            usados.add(identificador)
    return identificadores


def muestras_del_aula(grid, region):
    celdas = np.argwhere(region)
    indices = np.linspace(0, len(celdas) - 1, min(49, len(celdas)), dtype=int)
    return [grid.world(int(fila), int(col)) for fila, col in celdas[indices]]


def marcador(frame, espacio, identificador, tipo, color):
    marca = Marker()
    marca.header.frame_id = frame
    marca.ns = espacio
    marca.id = identificador
    marca.type = tipo
    marca.action = Marker.ADD
    marca.pose.orientation.w = 1.0
    marca.color.r, marca.color.g, marca.color.b = color
    marca.color.a = 1.0
    return marca


def texto(frame, espacio, identificador, color, x, y, mensaje):
    marca = marcador(frame, espacio, identificador, Marker.TEXT_VIEW_FACING, color)
    marca.pose.position = Point(x=x, y=y, z=0.5)
    marca.scale.z = 0.36
    marca.text = mensaje
    return marca


def borde(grid, celdas, marca):
    horizontales = np.argwhere(np.diff(np.pad(celdas, ((1, 1), (0, 0))), axis=0))
    verticales = np.argwhere(np.diff(np.pad(celdas, ((0, 0), (1, 1))), axis=1))
    for aristas, df, dc in ((horizontales, 0, 1), (verticales, 1, 0)):
        for fila, col in aristas:
            for f, c in ((fila, col), (fila + df, col + dc)):
                # Grid.world gives cell centres. Offset by half a cell for corners.
                x, y = grid.world(f - 0.5, c - 0.5)
                marca.points.append(Point(x=x, y=y, z=0.04))


class DetectorDeAulas(Node):
    def __init__(self):
        super().__init__("detector_de_aulas")
        self.radio = float(self.declare_parameter("radio_paso", 0.55).value)
        self.area = float(self.declare_parameter("area_minima", 0.30).value)
        ruta_catalogo = self.declare_parameter("catalogo", "").value
        self.catalogo = leer_catalogo(ruta_catalogo) if ruta_catalogo else None
        carpeta_mapas = Path(__file__).resolve().parents[1] / "maps"
        self.directorio_guardado = Path(
            self.declare_parameter("directorio_guardado", str(carpeta_mapas)).value).resolve()
        self.transformaciones = Buffer()
        self.escuchador = TransformListener(self.transformaciones, self)
        self.mapa_pendiente = None
        self.grid = None
        self.frame = "map"
        self.etiquetas = None
        self.centros = {}
        self.salas = {}
        self.memoria_aulas = {}
        self.aulas_pendientes = {}
        self.ultimo_id = 0
        self.guardar_al_completar = False
        self.ultimo_guardado = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.recibir_mapa, qos)
        self.marcadores = self.create_publisher(MarkerArray, "/aulas/marcadores", qos)
        self.posicion = self.create_publisher(MarkerArray, "/aulas/posicion", qos)
        self.create_service(Trigger, "/aulas/donde_estoy", self.consultar)
        if self.catalogo is None:
            self.create_service(Trigger, "/aulas/guardar", self.guardar)
            self.create_subscription(String, "/exploration/state", self.recibir_estado, qos)
        self.create_timer(2.0, self.actualizar_mapa)
        self.create_timer(0.5, self.publicar_posicion)

    def recibir_mapa(self, mensaje):
        self.mapa_pendiente = mensaje

    def recibir_estado(self, mensaje):
        self.guardar_al_completar = mensaje.data.partition(":")[0] == "COMPLETED"

    def actualizar_mapa(self):
        mapa = self.mapa_pendiente
        self.mapa_pendiente = None
        cambio = self.segmentar_mapa(mapa)
        if self.catalogo is None and (cambio or self.aulas_pendientes):
            self.publicar_aulas()
        if self.guardar_al_completar and self.salas and not self.aulas_pendientes:
            self.guardar_al_completar = False
            try:
                self.guardar_copia()
            except (OSError, ValueError, yaml.YAMLError) as error:
                self.get_logger().error(f"No se pudieron guardar el mapa y las aulas: {error}")

    def segmentar_mapa(self, mapa):
        if mapa is None or not mapa.data:
            return False
        grid = grid_desde_mensaje(mapa)
        frame = mapa.header.frame_id or "map"
        if self.grid is not None and (
            (grid.origin_x, grid.origin_y, grid.origin_yaw, grid.resolution, frame)
            == (self.grid.origin_x, self.grid.origin_y, self.grid.origin_yaw,
                self.grid.resolution, self.frame)
            and np.array_equal(grid.data, self.grid.data)
        ):
            return False

        if self.catalogo is not None:
            cantidad_anterior = len(self.salas)
            try:
                self.etiquetas, self.salas = restaurar_catalogo(self.catalogo, grid, frame)
            except (KeyError, TypeError, ValueError, OverflowError) as error:
                self.grid, self.etiquetas, self.salas = None, None, {}
                self.get_logger().error(str(error))
            else:
                self.grid, self.frame = grid, frame
            self.publicar_marcadores(cantidad_anterior)
            return True

        if frame != self.frame:
            self.memoria_aulas.clear()
            self.aulas_pendientes.clear()
            self.ultimo_id = 0
        self.etiquetas, self.centros = segmentar_aulas(grid, self.radio, self.area)
        self.grid, self.frame = grid, frame
        return True

    def publicar_aulas(self):
        grid, frame, etiquetas = self.grid, self.frame, self.etiquetas
        identificadores = emparejar_aulas(grid, etiquetas, self.memoria_aulas)
        anteriores = self.aulas_pendientes
        coincidencias = emparejar_aulas(grid, etiquetas, {
            etiqueta: muestras for etiqueta, (muestras, _, _) in anteriores.items()
        })
        ahora = self.get_clock().now().nanoseconds / 1e9
        posicion = self.posicion_robot(frame)
        aulas = list(self.centros.items())
        if posicion is not None:
            aulas.sort(key=lambda aula: math.hypot(aula[1][0] - posicion.x,
                                                  aula[1][1] - posicion.y))

        cantidad_anterior = len(self.salas)
        self.salas = {}
        self.aulas_pendientes = {}
        for etiqueta, (x, y) in aulas:
            identificador = identificadores.get(etiqueta)
            region = etiquetas == etiqueta
            muestras = muestras_del_aula(grid, region)
            if identificador is None:
                _, (x_anterior, y_anterior), desde = anteriores.get(
                    coincidencias.get(etiqueta), (None, (x, y), ahora))
                if math.hypot(x - x_anterior, y - y_anterior) > 0.6:
                    x_anterior, y_anterior, desde = x, y, ahora
                if ahora - desde < CONFIRMACION_SEGUNDOS:
                    self.aulas_pendientes[etiqueta] = (muestras, (x_anterior, y_anterior), desde)
                    continue
                self.ultimo_id += 1
                identificador = self.ultimo_id
                self.get_logger().info(f"Aula {identificador} detectada en ({x:.2f}, {y:.2f})")
            self.salas[etiqueta] = (identificador, (x, y))
            self.memoria_aulas[identificador] = muestras
        self.publicar_marcadores(cantidad_anterior)

    def publicar_marcadores(self, cantidad_anterior):
        marcas = [Marker(action=Marker.DELETEALL)]
        for etiqueta, (identificador, (x, y)) in self.salas.items():
            color = COLORES[(identificador - 1) % len(COLORES)]
            contorno = marcador(self.frame, "contornos", identificador, Marker.LINE_LIST, color)
            contorno.scale.x = 0.05
            borde(self.grid, self.etiquetas == etiqueta, contorno)
            marcas.extend((contorno, texto(self.frame, "nombres", identificador, color, x, y,
                                           f"Aula {identificador}")))
        self.marcadores.publish(MarkerArray(markers=marcas))
        if len(self.salas) != cantidad_anterior:
            estado = "recuperadas" if self.catalogo is not None else "detectadas"
            self.get_logger().info(f"Aulas {estado} en el mapa: {len(self.salas)}")

    def guardar(self, _solicitud, respuesta):
        self.actualizar_mapa()
        if not self.salas:
            respuesta.message = "Todavía no hay aulas confirmadas para guardar."
            return respuesta

        try:
            destino = self.guardar_copia()
        except (OSError, ValueError, yaml.YAMLError) as error:
            respuesta.message = f"No se pudieron guardar el mapa y las aulas: {error}"
            return respuesta
        respuesta.success = True
        respuesta.message = f"Mapa y {len(self.salas)} aula(s) guardados en {destino}"
        return respuesta

    def guardar_copia(self):
        if self.ultimo_guardado is not None:
            grid, salas, destino = self.ultimo_guardado
            if grid is self.grid and salas == self.salas and destino.is_dir():
                return destino
        fecha = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        destino = self.directorio_guardado / f"exploracion_{fecha}"
        guardar_catalogo(destino, self.grid, self.frame, self.etiquetas, self.salas)
        self.ultimo_guardado = (self.grid, self.salas, destino)
        self.get_logger().info(f"Mapa y {len(self.salas)} aula(s) guardados en {destino}")
        return destino

    def posicion_robot(self, frame):
        try:
            pose = self.transformaciones.lookup_transform(frame, "base_link", Time())
        except TransformException:
            return None
        edad = self.get_clock().now() - Time.from_msg(pose.header.stamp)
        if abs(edad.nanoseconds) > 1_000_000_000:
            return None
        return pose.transform.translation

    def sala_actual(self):
        if self.grid is None:
            return None, None
        posicion = self.posicion_robot(self.frame)
        if posicion is None:
            return None, None
        fila, col = self.grid.cell(posicion.x, posicion.y)
        etiqueta = self.etiquetas[fila, col] if self.grid.contains(fila, col) else 0
        sala = self.salas.get(etiqueta)
        return posicion, sala[0] if sala else None

    def consultar(self, _solicitud, respuesta):
        posicion, identificador = self.sala_actual()
        respuesta.success = posicion is not None
        if posicion is None:
            respuesta.message = "El mapa o la posición del robot todavía no están disponibles."
        elif identificador is None:
            respuesta.message = "Estoy fuera de las aulas detectadas."
        else:
            respuesta.message = f"Estoy en el aula detectada {identificador}."
        return respuesta

    def publicar_posicion(self):
        posicion, identificador = self.sala_actual()
        if posicion is None:
            marca = Marker(action=Marker.DELETE, ns="robot", id=0)
        else:
            nombre = f"Aula {identificador}" if identificador is not None else "Sin aula detectada"
            marca = texto(self.frame, "robot", 0, (1.0, 0.86, 0.0),
                          posicion.x + 0.65, posicion.y + 0.65, f"Robot: {nombre}")
        self.posicion.publish(MarkerArray(markers=[marca]))


def main():
    rclpy.init()
    nodo = None
    try:
        nodo = DetectorDeAulas()
        rclpy.spin(nodo)
    except (OSError, ValueError, yaml.YAMLError) as error:
        raise SystemExit(f"No se pudo iniciar el detector de aulas: {error}") from error
    except KeyboardInterrupt:
        pass
    finally:
        if nodo is not None:
            nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
