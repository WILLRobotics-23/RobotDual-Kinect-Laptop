import argparse
import json
import math
import socket
import struct
import time
from pathlib import Path

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision


CARPETA = Path(__file__).resolve().parent
MODELO = CARPETA / "models" / "hand_landmarker.task"
HOST = "127.0.0.1"
PUERTO = 5010
MAXIMO_JPEG = 8 * 1024 * 1024
MAXIMO_METADATOS = 4096
TAMANO_ANALISIS = 384
CONFIRMACIONES_ESTABLES = 2
RETENCION_SEGUNDOS = 0.25

CONEXIONES = (
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (0, 17), (17, 18), (18, 19), (19, 20),
)
DEDOS = (
    (5, 6, 7, 8),
    (9, 10, 11, 12),
    (13, 14, 15, 16),
    (17, 18, 19, 20),
)


def recibir_exacto(conexion, cantidad):
    datos = bytearray()
    while len(datos) < cantidad:
        bloque = conexion.recv(cantidad - len(datos))
        if not bloque:
            raise ConnectionError("El transmisor RGB cerro la conexion.")
        datos.extend(bloque)
    return bytes(datos)


def recibir_bloque(conexion, maximo):
    longitud = struct.unpack("!I", recibir_exacto(conexion, 4))[0]
    if longitud <= 0 or longitud > maximo:
        raise ValueError("Tamano de bloque no valido: %d" % longitud)
    return recibir_exacto(conexion, longitud)


def angulo(a, b, c):
    a = np.array((a.x, a.y, a.z), dtype=np.float32)
    b = np.array((b.x, b.y, b.z), dtype=np.float32)
    c = np.array((c.x, c.y, c.z), dtype=np.float32)
    vector_1 = a - b
    vector_2 = c - b
    norma = float(np.linalg.norm(vector_1) * np.linalg.norm(vector_2))
    if norma < 1e-8:
        return 0.0
    coseno = float(np.clip(np.dot(vector_1, vector_2) / norma, -1.0, 1.0))
    return math.degrees(math.acos(coseno))


def clasificar_mano(puntos):
    extendidos_estrictos = 0
    extendidos_tolerantes = 0
    angulos = []

    for mcp, pip, dip, punta in DEDOS:
        angulo_pip = angulo(puntos[mcp], puntos[pip], puntos[dip])
        angulo_dip = angulo(puntos[pip], puntos[dip], puntos[punta])
        angulo_medio = (angulo_pip + angulo_dip) / 2.0
        angulos.append(angulo_medio)

        # La geometría 3D de los landmarks funciona tanto para la palma
        # como para el dorso; un umbral más tolerante evita perder dedos
        # por pequeñas variaciones de perspectiva.
        if angulo_pip >= 135.0 and angulo_dip >= 135.0:
            extendidos_estrictos += 1

        # En el dorso, una articulación PIP puede quedar por debajo de 135°
        # aunque el dedo siga claramente extendido. Se acepta como tolerante
        # solo si ambas articulaciones conservan una apertura razonable y el
        # promedio sigue indicando un dedo extendido.
        if (
            angulo_pip >= 115.0
            and angulo_dip >= 115.0
            and angulo_medio >= 135.0
        ):
            extendidos_tolerantes += 1

    if extendidos_estrictos >= 4:
        extendidos = 4
        estado = "ABIERTA"
    elif extendidos_estrictos == 3 and extendidos_tolerantes == 4:
        # Tres dedos cumplen el criterio estricto y el cuarto es casi
        # extendido; esto cubre la variación geométrica del dorso sin abrir
        # con una mano parcialmente cerrada.
        extendidos = 4
        estado = "ABIERTA"
    elif extendidos_estrictos <= 1:
        extendidos = extendidos_estrictos
        estado = "CERRADA"
    else:
        extendidos = extendidos_estrictos
        estado = "INDETERMINADA"

    return estado, extendidos, angulos


class Estabilizador:
    def __init__(self):
        self.candidato = None
        self.repeticiones = 0
        self.estable = None
        self.ultima_deteccion_valida = 0.0

    def actualizar(self, estado):
        ahora = time.monotonic()
        if estado in ("ABIERTA", "CERRADA"):
            self.ultima_deteccion_valida = ahora
            if estado == self.candidato:
                self.repeticiones += 1
            else:
                self.candidato = estado
                self.repeticiones = 1

            if self.repeticiones >= CONFIRMACIONES_ESTABLES:
                self.estable = estado
                return self.estable, "CONFIRMADA"

            mostrado = self.estable or "INDETERMINADA"
            return mostrado, "VALIDANDO %d/%d" % (
                self.repeticiones,
                CONFIRMACIONES_ESTABLES,
            )

        if estado == "INDETERMINADA":
            self.candidato = None
            self.repeticiones = 0
            return "INDETERMINADA", "GESTO AMBIGUO"

        self.candidato = None
        self.repeticiones = 0
        transcurrido = ahora - self.ultima_deteccion_valida
        if self.estable and transcurrido <= RETENCION_SEGUNDOS:
            return self.estable, "RETENIDA %.1fs" % RETENCION_SEGUNDOS
        return "NO DETECTADA", "SIN CONFIANZA"


def color_estado(estado):
    return {
        "ABIERTA": (44, 190, 78),
        "CERRADA": (45, 55, 230),
        "INDETERMINADA": (0, 190, 255),
        "NO DETECTADA": (148, 163, 184),
    }.get(estado, (148, 163, 184))


def obtener_recorte(frame, punto):
    alto, ancho = frame.shape[:2]
    x = float(punto.get("x", -1))
    y = float(punto.get("y", -1))
    z = max(0.6, float(punto.get("z", 2.0)))
    if not punto.get("tracked") or x < 0 or y < 0 or x >= ancho or y >= alto:
        return None

    # Un recorte mas pequeno reduce la posibilidad de que la mano contraria
    # entre en la misma ventana cuando ambas manos estan muy juntas.
    lado = int(np.clip(420.0 / z, 170, 320))
    recorte = cv2.getRectSubPix(frame, (lado, lado), (x, y))
    origen_x = int(round(x - lado / 2.0))
    origen_y = int(round(y - lado / 2.0))
    return recorte, origen_x, origen_y, lado


def dibujar_landmarks(frame, mano, origen_x, origen_y, lado, color):
    def convertir(punto):
        return (
            int(origen_x + punto.x * lado),
            int(origen_y + punto.y * lado),
        )

    for origen, destino in CONEXIONES:
        cv2.line(
            frame,
            convertir(mano[origen]),
            convertir(mano[destino]),
            color,
            2,
            cv2.LINE_AA,
        )
    for punto in mano:
        cv2.circle(frame, convertir(punto), 3, (255, 255, 255), -1, cv2.LINE_AA)


def analizar_mano(frame, nombre, punto, detector, estabilizador, fila_texto):
    datos_recorte = obtener_recorte(frame, punto)
    estado_bruto = None
    extendidos = 0
    confianza = 0.0
    mano_detectada = None

    if datos_recorte is not None:
        recorte, origen_x, origen_y, lado = datos_recorte
        ampliado = cv2.resize(
            recorte,
            (TAMANO_ANALISIS, TAMANO_ANALISIS),
            interpolation=cv2.INTER_CUBIC,
        )
        rgb = cv2.cvtColor(ampliado, cv2.COLOR_BGR2RGB)
        imagen_mp = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        resultado = detector.detect(imagen_mp)

        if resultado.hand_landmarks:
            # La imagen RGB de Kinect no esta espejada. MediaPipe documenta
            # handedness como si la imagen fuera tipo selfie, por eso las
            # etiquetas llegan invertidas para una imagen normal.
            mano_esperada = "Left" if "DERECHA" in nombre else "Right"

            candidatos = []
            for indice, _mano in enumerate(resultado.hand_landmarks):
                if (
                    len(resultado.handedness) <= indice
                    or not resultado.handedness[indice]
                ):
                    continue
                etiqueta = resultado.handedness[indice][0].category_name
                if etiqueta == mano_esperada:
                    candidatos.append(indice)

            # Si las dos manos se cruzan, una deteccion de la mano contraria
            # no puede ser usada como sustituta. Es preferible no actualizar
            # el estado durante ese frame y conservar el ultimo estado valido.
            if not candidatos:
                # Con una sola mano visible, la etiqueta de lateralidad no
                # debe bloquear el gesto: puede variar entre palma y dorso.
                if len(resultado.hand_landmarks) == 1:
                    candidatos = [0]
                else:
                    estado_bruto = None
                    candidatos = []

            # Entre detecciones con la identidad correcta, la muñeca mas
            # cercana al punto de referencia Kinect es la mano objetivo.
            def distancia_al_centro(mano):
                muñeca = mano[0]
                return (muñeca.x - 0.5) ** 2 + (muñeca.y - 0.5) ** 2

            if candidatos:
                indice_mano = min(
                    candidatos,
                    key=lambda indice: distancia_al_centro(
                        resultado.hand_landmarks[indice]
                    ),
                )
                mano_detectada = resultado.hand_landmarks[indice_mano]
                puntos_mundo = (
                    resultado.hand_world_landmarks[indice_mano]
                    if len(resultado.hand_world_landmarks) > indice_mano
                    else mano_detectada
                )
                estado_bruto, extendidos, _angulos = clasificar_mano(puntos_mundo)
                confianza = float(
                    resultado.handedness[indice_mano][0].score
                )

        estado, detalle = estabilizador.actualizar(estado_bruto)
        color = color_estado(estado)
        # La ventana de recorte se usa internamente para analizar la mano,
        # pero no se dibuja: la referencia visible debe ser la muñeca Kinect,
        # no un cuadro grande que puede confundirse con la otra mano.
        x_referencia = int(round(float(punto.get("x", -1))))
        y_referencia = int(round(float(punto.get("y", -1))))
        if x_referencia >= 0 and y_referencia >= 0:
            cv2.circle(
                frame,
                (x_referencia, y_referencia),
                9,
                color,
                2,
                cv2.LINE_AA,
            )
            cv2.drawMarker(
                frame,
                (x_referencia, y_referencia),
                color,
                cv2.MARKER_CROSS,
                18,
                2,
                cv2.LINE_AA,
            )
        if mano_detectada is not None:
            dibujar_landmarks(
                frame,
                mano_detectada,
                origen_x,
                origen_y,
                lado,
                color,
            )
    else:
        estado, detalle = estabilizador.actualizar(None)
        color = color_estado(estado)

    bruto_texto = estado_bruto or "NINGUNO"
    texto = "%s | %s | %s | bruto: %s | dedos %d/4 | conf. %.0f%%" % (
        nombre,
        estado,
        detalle,
        bruto_texto,
        extendidos,
        confianza * 100.0,
    )
    cv2.putText(
        frame,
        texto,
        (12, fila_texto),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        color,
        2,
        cv2.LINE_AA,
    )
    return {
        "state": {
            "ABIERTA": "Open",
            "CERRADA": "Closed",
        }.get(estado, "Unknown"),
        "status": detalle,
        "raw": estado_bruto or "Unknown",
        "confidence": round(confianza, 3),
    }


def main():
    argumentos = argparse.ArgumentParser(
        description="Reconocimiento RGB de manos para RobotDual."
    )
    argumentos.add_argument(
        "--destino",
        help="IP de la Raspberry. Si se omite, la prueba no envia comandos.",
    )
    argumentos.add_argument("--puerto", type=int, default=5005)
    configuracion = argumentos.parse_args()

    if not MODELO.exists():
        raise FileNotFoundError("No se encontro el modelo: %s" % MODELO)

    opciones = mp_vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=str(MODELO)),
        running_mode=mp_vision.RunningMode.IMAGE,
        num_hands=2,
        min_hand_detection_confidence=0.35,
        min_hand_presence_confidence=0.35,
        min_tracking_confidence=0.35,
    )

    servidor = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    servidor.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    servidor.bind((HOST, PUERTO))
    servidor.listen(1)
    print("Analizador RGB listo en %s:%d." % (HOST, PUERTO))
    print("Esperando el video RGB de Kinect...")
    salida_udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if configuracion.destino else None

    with mp_vision.HandLandmarker.create_from_options(opciones) as detector:
        estabilizadores = {
            "left": Estabilizador(),
            "right": Estabilizador(),
        }
        conexion, _direccion = servidor.accept()
        conexion.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print("Kinect conectada. Pulse Q en la ventana para terminar.")

        try:
            while True:
                metadatos = json.loads(
                    recibir_bloque(conexion, MAXIMO_METADATOS).decode("utf-8")
                )
                jpeg = recibir_bloque(conexion, MAXIMO_JPEG)
                frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if frame is None:
                    continue

                resultado_izquierdo = analizar_mano(
                    frame,
                    "MANO IZQUIERDA",
                    metadatos.get("left", {}),
                    detector,
                    estabilizadores["left"],
                    58,
                )
                resultado_derecho = analizar_mano(
                    frame,
                    "MANO DERECHA",
                    metadatos.get("right", {}),
                    detector,
                    estabilizadores["right"],
                    84,
                )

                if salida_udp is not None:
                    paquete_manos = {
                        "type": "rgbHands",
                        "timestamp": int(time.time() * 1000),
                        "hands": {
                            "left": resultado_izquierdo,
                            "right": resultado_derecho,
                        },
                    }
                    salida_udp.sendto(
                        json.dumps(paquete_manos, separators=(",", ":")).encode("utf-8"),
                        (configuracion.destino, configuracion.puerto),
                    )

                cv2.rectangle(frame, (0, 0), (frame.shape[1], 34), (10, 28, 48), -1)
                cv2.putText(
                    frame,
                    "PRUEBA RGB - sin movimiento de robots | Q: salir",
                    (12, 23),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.58,
                    (255, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow("RobotDual - prueba RGB del gripper", frame)
                if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q")):
                    break
        except ConnectionError as error:
            print(error)
        finally:
            conexion.close()
            servidor.close()
            if salida_udp is not None:
                salida_udp.close()
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
