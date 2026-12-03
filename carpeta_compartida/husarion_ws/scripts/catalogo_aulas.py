"""Save a SLAM snapshot and the room labels that belong to its grid."""

from hashlib import sha256
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import yaml

def grid_desde_mensaje(mapa):
    from rosbot_exploration.frontier_search import Grid

    info = mapa.info
    datos = np.asarray(mapa.data, dtype=np.int8).reshape(info.height, info.width)
    punto, q = info.origin.position, info.origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    return Grid(datos, info.resolution, punto.x, punto.y, yaw)


def trinario(datos):
    libre = (datos >= 0) & (datos <= 25)
    return np.where(libre, 0, np.where(datos >= 65, 100, -1)).astype(np.int8)


def metadatos_mapa(grid, frame):
    alto, ancho = grid.data.shape
    return {
        "frame": frame, "ancho": ancho, "alto": alto, "resolucion": grid.resolution,
        "origen": [grid.origin_x, grid.origin_y, grid.origin_yaw],
        "sha256": sha256(trinario(grid.data).tobytes()).hexdigest(),
    }


def tramos(region):
    cambios = np.argwhere(np.diff(np.pad(region, ((0, 0), (1, 1))), axis=1))
    return [[int(fila), int(inicio), int(fin)]
            for (fila, inicio), (_, fin) in zip(cambios[::2], cambios[1::2])]


def guardar_catalogo(destino, grid, frame, etiquetas, salas):
    catalogo = {"mapa": metadatos_mapa(grid, frame), "salas": {}}
    for etiqueta, (identificador, (x, y)) in sorted(salas.items(), key=lambda aula: aula[1][0]):
        catalogo["salas"][f"aula_{identificador}"] = {
            "id": identificador, "x": float(x), "y": float(y), "yaw": 0.0,
            "tramos": tramos(etiquetas == etiqueta),
        }

    datos = trinario(grid.data)
    alto, ancho = datos.shape
    pixeles = np.where(datos == 0, 254, np.where(datos == 100, 0, 205)).astype(np.uint8)
    mapa = {
        "image": "mapa.pgm", "mode": "trinary", "resolution": grid.resolution,
        "origin": catalogo["mapa"]["origen"], "negate": 0,
        "occupied_thresh": 0.65, "free_thresh": 0.19,
    }
    # Keep the PGM and its catalog together even if one of the writes fails.
    destino = Path(destino)
    with TemporaryDirectory(prefix=".mapa-", dir=str(destino.parent)) as temporal:
        resultado = Path(temporal) / "resultado"
        resultado.mkdir()
        with (resultado / "mapa.pgm").open("wb") as imagen:
            imagen.write(f"P5\n{ancho} {alto}\n255\n".encode("ascii"))
            imagen.write(pixeles[::-1].tobytes())
        for nombre, contenido in (("mapa.yaml", mapa), ("aulas.yaml", catalogo)):
            (resultado / nombre).write_text(yaml.safe_dump(contenido, sort_keys=False), encoding="utf-8")
        if destino.exists():
            raise FileExistsError(f"Ya existe {destino}.")
        resultado.rename(destino)


def leer_catalogo(archivo):
    with Path(archivo).open(encoding="utf-8") as entrada:
        catalogo = yaml.safe_load(entrada)
    if not isinstance(catalogo, dict) or not isinstance(catalogo.get("salas"), dict):
        raise ValueError("El YAML debe contener un diccionario bajo la clave salas.")
    return catalogo


def restaurar_catalogo(catalogo, grid, frame):
    metadatos = catalogo.get("mapa")
    actual = metadatos_mapa(grid, frame)
    try:
        coincide = (all(metadatos[clave] == actual[clave] for clave in ("frame", "ancho", "alto", "sha256"))
                    and math.isclose(metadatos["resolucion"], actual["resolucion"], abs_tol=1e-7)
                    and len(metadatos["origen"]) == 3
                    and all(math.isclose(a, b, abs_tol=1e-7)
                            for a, b in zip(metadatos["origen"], actual["origen"])))
    except (KeyError, TypeError, ValueError):
        coincide = False
    if not coincide:
        raise ValueError("El catálogo de aulas no corresponde al mapa cargado.")

    etiquetas = np.zeros(grid.data.shape, dtype=np.int32)
    libre = trinario(grid.data) == 0
    alto, ancho = etiquetas.shape
    salas = {}
    for nombre, aula in catalogo["salas"].items():
        identificador = aula["id"]
        if type(identificador) is not int or not 0 < identificador <= np.iinfo(np.int32).max:
            raise ValueError(f"Identificador inválido para {nombre}.")
        if nombre != f"aula_{identificador}":
            raise ValueError(f"El nombre {nombre} no coincide con su identificador.")
        for fila, inicio, fin in aula["tramos"]:
            if not (0 <= fila < alto and 0 <= inicio < fin <= ancho
                    and np.all(libre[fila, inicio:fin]) and not np.any(etiquetas[fila, inicio:fin])):
                raise ValueError(f"Contorno inválido para {nombre}.")
            etiquetas[fila, inicio:fin] = identificador
        x, y = float(aula["x"]), float(aula["y"])
        fila, col = grid.cell(x, y)
        if not grid.contains(fila, col) or etiquetas[fila, col] != identificador:
            raise ValueError(f"El destino de {nombre} queda fuera de su contorno.")
        salas[identificador] = (identificador, (x, y))
    return etiquetas, salas
