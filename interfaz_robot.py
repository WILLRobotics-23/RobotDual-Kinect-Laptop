import sys
import math
import socket
import glob
import time
import json
from statistics import median
from pathlib import Path

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton,
    QVBoxLayout, QHBoxLayout, QGridLayout, QSlider, QGroupBox,
    QListWidget, QFrame, QTabWidget, QScrollArea, QSizePolicy,
    QComboBox, QLineEdit, QTextEdit, QFileDialog, QInputDialog,
    QMessageBox, QSpinBox, QDialog, QCheckBox
)
from PySide6.QtCore import Qt, QTimer, QSize
from PySide6.QtGui import QImage, QPixmap, QPainter, QColor, QPen, QBrush, QIcon

try:
    import cv2
    CV2_DISPONIBLE = True
except ImportError:
    cv2 = None
    CV2_DISPONIBLE = False

try:
    import mediapipe as mp
    from mediapipe.tasks import python as mp_python
    from mediapipe.tasks.python import vision as mp_vision
    MEDIAPIPE_DISPONIBLE = True
except ImportError:
    mp = None
    mp_python = None
    mp_vision = None
    MEDIAPIPE_DISPONIBLE = False

try:
    import serial
    from serial.tools import list_ports
    SERIAL_DISPONIBLE = True
except ImportError:
    serial = None
    list_ports = None
    SERIAL_DISPONIBLE = False


ANCHO = 1100
ALTO = 750
MODELO_POSE = Path(__file__).resolve().parent / "models" / "pose_landmarker_lite.task"
UMBRAL_MANO_ABIERTA = 0.48
LIMITE_BASE_PRUEBA_PASOS = 2900
LIMITE_CODO_PRUEBA_PASOS = 11200
LIMITE_CODO_BRAZO2_NEGATIVO_PASOS = -2265
LIMITE_CODO_BRAZO2_PASOS = 3686  # 65 grados aprox. con la configuracion actual.
RANGO_CODO_BRAZO1_GRADOS = 100
RANGO_CODO_BRAZO2_NEGATIVO_GRADOS = 40
RANGO_CODO_BRAZO2_GRADOS = 65
MAX_SALTO_GIRO_BRAZO2_METROS = 0.025
LIMITE_HOMBRO_BRAZO1_GRADOS = 95
LIMITE_HOMBRO_BRAZO2_GRADOS = 90
LIMITE_HOMBRO_PRUEBA_PASOS = 2280
LIMITE_HOMBRO_BRAZO2_PASOS = 1200
LIMITE_MUNECA_GIRO_HORARIO_PRUEBA_PASOS = 800
LIMITE_MUNECA_GIRO_ANTIHORARIO_PRUEBA_PASOS = 400
# Escala de M4 del brazo 1 con el driver en EX8.
LIMITE_MUNECA_GIRO_HORARIO_BRAZO1_PASOS = 400
LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO1_PASOS = 400
# Escala del M4 del brazo 2: 810 pasos corresponden aproximadamente a 90 grados.
LIMITE_MUNECA_GIRO_HORARIO_BRAZO2_PASOS = 810
LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO2_PASOS = 810
LIMITE_MUNECA_PRUEBA_PASOS = 1820
CAMBIO_MINIMO_BASE_PASOS = 4
CAMBIO_MINIMO_CODO_PASOS = 18
CAMBIO_MINIMO_HOMBRO_PASOS = 4
CAMBIO_MINIMO_MUNECA_GIRO_PASOS = 3
CAMBIO_MINIMO_MUNECA_PASOS = 3
KINECT_VENTANA_MEDIANA_DERECHO = 5
KINECT_EMA_DERECHO = 0.20
KINECT_ZONA_MUERTA_NORMALIZADA_DERECHO = 0.05
KINECT_EMA_MUNECA_DERECHO = 0.15
KINECT_ZONA_MUERTA_MUNECA_DERECHO = 0.08
KINECT_MAX_CAMBIO_MUNECA_DERECHO_PASOS = 80
CAMBIO_MINIMO_MUNECA_KINECT_B1_PASOS = 15
KINECT_PERDIDA_OPERADOR_DERECHO_S = 1.5
KINECT_REANUDACION_PAQUETE_MAX_S = 1.0
KINECT_PREPARACION_CALIBRACION_DERECHO_S = 3.0
KINECT_CAPTURA_CALIBRACION_DERECHO_S = 2.0
KINECT_MIN_MUESTRAS_CALIBRACION_DERECHO = 30
KINECT_VENTANA_MEDIANA_IZQUIERDO = 5
KINECT_EMA_IZQUIERDO = 0.20
KINECT_ZONA_MUERTA_NORMALIZADA_IZQUIERDO = 0.05
KINECT_MAX_CAMBIO_MUNECA_IZQUIERDO_PASOS = 120
CAMBIO_MINIMO_MUNECA_KINECT_B2_PASOS = 3
KINECT_PREPARACION_CALIBRACION_IZQUIERDO_S = 3.0
KINECT_CAPTURA_CALIBRACION_IZQUIERDO_S = 2.0
KINECT_MIN_MUESTRAS_CALIBRACION_IZQUIERDO = 30
KINECT_MARGEN_TIMEOUT_CALIBRACION_S = 2.0
SEPARACION_MINIMA_BASE_DERECHO_METROS = 0.05
SEPARACION_MINIMA_HOMBRO_DERECHO_GRADOS = 10.0
SEPARACION_MINIMA_CODO_DERECHO_GRADOS = 10.0
SEPARACION_MINIMA_MUNECA_DERECHO_METROS = 0.01
PASO_MANUAL_CODO_PASOS = 900
PASO_MANUAL_CODO_BRAZO2_PASOS = 306
PASO_MANUAL_HOMBRO_PASOS = 260
PASO_MANUAL_HOMBRO_BRAZO2_PASOS = 60
PASO_MANUAL_BASE_PASOS = 240
PASO_MANUAL_MUNECA_GIRO_PASOS = 40
PASO_MANUAL_MUNECA_GIRO_BRAZO1_PASOS = 24
PASO_MANUAL_MUNECA_PASOS = 180
ALCANCE_MUNECA_BASE_METROS = 0.45
ALCANCE_MUNECA_FLEXION_METROS = 0.045
ALCANCE_MUNECA_FLEXION_BRAZO2_METROS = 0.035
ALCANCE_MUNECA_GIRO_METROS = 0.055
ALCANCE_MUNECA_GIRO_BRAZO2_METROS = 0.045
VELOCIDAD_EJE_RANGOS = {
    1: {
        "GOTO": (220, 255),
        # El hombro B1 usa más pasos por grado que B2; necesita un techo
        # ligeramente mayor para igualar su velocidad angular.
        "GOTO2": (75, 205),
        "GOTO3": (125, 255),
        # M4 del brazo 1: velocidad máxima moderada para evitar golpes.
        "GOTO4": (10, 50),
        "GOTO5": (130, 255)
    },
    2: {
        "GOTO": (220, 255),
        "GOTO2": (75, 150),
        "GOTO3": (160, 255),
        # M4 del brazo 2 puede trabajar más rápido que el brazo 1.
        "GOTO4": (120, 255),
        "GOTO5": (170, 255)
    }
}
LADO_KINECT_BRAZO_DUAL = {
    1: ("Right", "derecho"),
    2: ("Left", "izquierdo")
}
CODO_EXPERIMENTAL_ACTIVO = {
    1: False,
    2: False
}
CODO_HIBRIDO_ACTIVO = {
    1: False,
    2: False
}
CODO_RECTO_UMBRAL_GRADOS = 16.0
CODO_SIGNO_UMBRAL_METROS = 0.035
CODO_SIGNO_UMBRAL_BRAZO2_METROS = 0.028


class DialogoModalBloqueado(QDialog):
    """Diálogo de seguridad que solo puede cerrarse por una acción controlada."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._cierre_permitido = False

    def permitir_cierre(self):
        self._cierre_permitido = True

    def reject(self):
        if self._cierre_permitido:
            super().reject()

    def closeEvent(self, event):
        if self._cierre_permitido:
            super().closeEvent(event)
        else:
            event.ignore()


class PantallaInicio(QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Sistema de Control - Inicio")
        self.resize(ANCHO, ALTO)
        self.setMinimumSize(520, 420)

        contenedor = QWidget()
        contenedor.setObjectName("contenedorInicio")

        layout = QVBoxLayout()
        layout.setAlignment(Qt.AlignCenter)
        layout.setContentsMargins(20, 20, 20, 20)

        tarjeta = QFrame()
        tarjeta.setObjectName("tarjetaInicio")
        tarjeta.setMaximumWidth(760)
        tarjeta.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)

        tarjeta_layout = QVBoxLayout()
        tarjeta_layout.setAlignment(Qt.AlignCenter)
        tarjeta_layout.setSpacing(10)
        tarjeta_layout.setContentsMargins(35, 25, 35, 25)

        logo = QLabel()
        logo.setAlignment(Qt.AlignCenter)

        pixmap_logo = QPixmap("assets/logo_sucre.png")

        if not pixmap_logo.isNull():
            logo.setPixmap(
                pixmap_logo.scaled(
                    520, 115,
                    Qt.KeepAspectRatio,
                    Qt.SmoothTransformation
                )
            )
        else:
            logo.setText("INSTITUTO SUPERIOR UNIVERSITARIO SUCRE")
            logo.setObjectName("logoTexto")

        titulo = QLabel(
            "INTERFAZ DE CONTROL PARA\n"
            "GEMELOS DIGITALES"
        )
        titulo.setAlignment(Qt.AlignCenter)
        titulo.setObjectName("tituloInicio")
        titulo.setWordWrap(True)

        brazos = QLabel()
        brazos.setAlignment(Qt.AlignCenter)
        brazos.setObjectName("imagenBrazos")
        brazos.setMinimumHeight(140)
        brazos.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        brazos.setScaledContents(False)

        pixmap_brazos = QPixmap("assets/brazos_colaborativos.png")
        self.brazos = brazos
        self.pixmap_brazos_original = pixmap_brazos if not pixmap_brazos.isNull() else None

        if self.pixmap_brazos_original is None:
            brazos.setText("Imagen de brazos no encontrada")

        estado = QLabel(
            "✓ Plataforma preparada para operación\n"
            "Verifique que todos los componentes estén conectados"
        )
        estado.setAlignment(Qt.AlignCenter)
        estado.setObjectName("estadoInicio")
        estado.setWordWrap(True)

        boton = QPushButton("➜  CONTINUAR")
        boton.setObjectName("botonContinuar")
        boton.clicked.connect(self.abrir_interfaz)

        tarjeta_layout.addWidget(logo)
        tarjeta_layout.addWidget(titulo)
        tarjeta_layout.addWidget(brazos)
        tarjeta_layout.addWidget(estado)
        tarjeta_layout.addWidget(boton)

        tarjeta.setLayout(tarjeta_layout)

        layout.addWidget(tarjeta)
        contenedor.setLayout(layout)

        self.setCentralWidget(contenedor)
        self.aplicar_estilo()
        QTimer.singleShot(0, self.actualizar_imagen_brazos)

    def actualizar_imagen_brazos(self):
        if self.pixmap_brazos_original is None:
            return

        ancho = max(1, self.brazos.width() - 16)
        alto = max(1, self.brazos.height() - 16)
        self.brazos.setPixmap(
            self.pixmap_brazos_original.scaled(
                ancho,
                alto,
                Qt.KeepAspectRatio,
                Qt.SmoothTransformation
            )
        )

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.actualizar_imagen_brazos()

    def abrir_interfaz(self):
        self.ventana_principal = VentanaPrincipal()
        self.ventana_principal.setGeometry(self.geometry())
        self.ventana_principal.show()
        self.close()

    def aplicar_estilo(self):
        self.setStyleSheet("""
            QMainWindow {
                background-color: #eef1f4;
            }

            QWidget {
                background-color: #eef1f4;
            }

            #contenedorInicio {
                background-color: #eef1f4;
            }

            #tarjetaInicio {
                background-color: white;
                border-radius: 18px;
                border: 1px solid #dfe3e8;
            }

            #logoTexto {
                color: #0f4c81;
                font-size: 26px;
                font-weight: bold;
            }

            #tituloInicio {
                color: #0b2545;
                background-color: white;
                font-size: 25px;
                font-weight: bold;
            }

            #imagenBrazos {
                background-color: #f4f7fa;
                border-radius: 15px;
                border: 1px solid #d6e4f0;
                padding: 8px;
            }

            #estadoInicio {
                color: #1e3a5f;
                background-color: #f8fbff;
                border: 1px solid #cbddec;
                border-radius: 14px;
                padding: 10px;
                font-size: 15px;
            }

            #botonContinuar {
                background-color: #0f5fb8;
                color: white;
                border-radius: 12px;
                padding: 12px 60px;
                font-size: 21px;
                font-weight: bold;
            }

            #botonContinuar:hover {
                background-color: #0b4d96;
            }
        """)


class PanelBrazo(QGroupBox):
    ARTICULACIONES = [
        ("J1", "Base", -90, 90, 0),
        ("J2", "Hombro", -LIMITE_HOMBRO_BRAZO1_GRADOS, LIMITE_HOMBRO_BRAZO1_GRADOS, 0),
        ("J3", "Codo", -100, 100, 0),
        ("J4", "Giro", -90, 90, 0),
        ("J5", "Rotación", -90, 90, 0)
    ]

    def __init__(self, nombre, brazo=1):
        super().__init__(nombre)
        self.setMinimumWidth(0)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setObjectName("panelBrazo")

        layout = QVBoxLayout()
        layout.setContentsMargins(14, 18, 14, 14)
        layout.setSpacing(10)
        self.layout_brazo = layout
        self.valores = {}
        self.sliders = {}
        self.etiquetas = {}
        self.nombres_articulacion = {}
        self.inputs_valor = {}
        self.filas_articulacion = []
        self.layouts_articulacion = []

        articulaciones = self.ARTICULACIONES
        if brazo == 2:
            articulaciones = [
                (
                    codigo,
                    nombre_articulacion,
                    -RANGO_CODO_BRAZO2_NEGATIVO_GRADOS,
                    RANGO_CODO_BRAZO2_GRADOS,
                    inicial,
                )
                if codigo == "J3"
                else (
                    codigo,
                    nombre_articulacion,
                    -LIMITE_HOMBRO_BRAZO2_GRADOS,
                    LIMITE_HOMBRO_BRAZO2_GRADOS,
                    inicial,
                )
                if codigo == "J2"
                else (
                    (codigo, nombre_articulacion, -90, 90, inicial)
                    if codigo == "J4" else
                    (codigo, nombre_articulacion, minimo, maximo, inicial)
                )
                for codigo, nombre_articulacion, minimo, maximo, inicial in articulaciones
            ]

        for codigo, nombre_articulacion, minimo, maximo, inicial in articulaciones:
            fila_contenedor = QFrame()
            fila_contenedor.setObjectName("filaArticulacion")
            fila_contenedor.setMinimumHeight(54)
            fila_contenedor.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

            fila = QHBoxLayout()
            fila.setContentsMargins(12, 8, 12, 8)
            fila.setSpacing(12)

            label = QLabel(codigo)
            label.setObjectName("etiquetaArticulacion")
            label.setAlignment(Qt.AlignCenter)
            label.setFixedSize(44, 34)
            label.setToolTip(nombre_articulacion)

            nombre_label = QLabel(nombre_articulacion)
            nombre_label.setObjectName("nombreArticulacion")
            nombre_label.setAlignment(Qt.AlignCenter)
            nombre_label.setFixedSize(76, 34)

            slider = QSlider(Qt.Horizontal)
            slider.setObjectName("sliderArticulacion")
            slider.setMinimum(minimo)
            slider.setMaximum(maximo)
            slider.setValue(inicial)
            slider.setMinimumWidth(120)
            slider.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

            valor = QSpinBox()
            valor.setObjectName("valorArticulacion")
            valor.setAlignment(Qt.AlignCenter)
            valor.setMinimum(minimo)
            valor.setMaximum(maximo)
            valor.setValue(inicial)
            valor.setSuffix("°")
            valor.setFixedSize(58, 34)
            valor.setKeyboardTracking(False)

            slider.valueChanged.connect(
                lambda v, spin=valor, motor=codigo: self.actualizar_valor_desde_slider(
                    v, spin, motor
                )
            )
            valor.valueChanged.connect(
                lambda v, sld=slider, motor=codigo: self.actualizar_valor_desde_input(
                    v, sld, motor
                )
            )

            fila.addWidget(label)
            fila.addWidget(nombre_label)
            fila.addWidget(slider)
            fila.addWidget(valor)
            fila.setAlignment(slider, Qt.AlignVCenter)

            fila_contenedor.setLayout(fila)

            layout.addWidget(fila_contenedor)
            self.valores[codigo] = inicial
            self.sliders[codigo] = slider
            self.etiquetas[codigo] = label
            self.nombres_articulacion[codigo] = nombre_label
            self.inputs_valor[codigo] = valor
            self.filas_articulacion.append(fila_contenedor)
            self.layouts_articulacion.append(fila)

        layout.addStretch()

        self.fila_servo_contenedor = QFrame()
        self.fila_servo_contenedor.setObjectName("filaServo")
        self.fila_servo_contenedor.setMinimumHeight(48)

        self.fila_servo = QHBoxLayout()
        self.fila_servo.setContentsMargins(12, 6, 12, 6)
        self.fila_servo.setSpacing(12)

        self.label_servo = QLabel("Servo")
        self.label_servo.setObjectName("etiquetaServo")
        self.label_servo.setAlignment(Qt.AlignCenter)
        self.label_servo.setFixedSize(70, 34)

        self.servo_btn = QPushButton("ABRIR")
        self.servo_btn.setObjectName("botonServo")
        self.servo_btn.setCheckable(True)
        self.servo_btn.setFixedSize(140, 34)
        self.servo_btn.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Fixed)
        self.servo_btn.clicked.connect(self.cambiar_servo)

        self.fila_servo.addWidget(self.label_servo, 1)
        self.fila_servo.addWidget(self.servo_btn)
        self.fila_servo.addStretch(2)

        self.fila_servo_contenedor.setLayout(self.fila_servo)
        layout.addWidget(self.fila_servo_contenedor)
        self.setLayout(layout)
        self.aplicar_densidad(1.0)

    def actualizar_valor_desde_slider(self, valor, input_valor, motor):
        if input_valor.value() != valor:
            input_valor.blockSignals(True)
            input_valor.setValue(valor)
            input_valor.blockSignals(False)

        self.valores[motor] = valor

    def actualizar_valor_desde_input(self, valor, slider, motor):
        if slider.value() != valor:
            slider.setValue(valor)

        self.valores[motor] = valor

    def cambiar_servo(self):
        if self.servo_btn.isChecked():
            self.servo_btn.setText("CERRAR")
        else:
            self.servo_btn.setText("ABRIR")

    def aplicar_densidad(self, escala):
        alto_control = max(28, int(34 * escala))
        alto_fila = max(40, int(54 * escala))
        alto_servo = max(38, int(48 * escala))
        margen_horizontal = max(8, int(12 * escala))
        margen_vertical = max(4, int(8 * escala))
        separacion = max(6, int(12 * escala))
        ancho_etiqueta = max(38, int(44 * escala))
        ancho_nombre = max(64, int(76 * escala))
        ancho_valor = max(64, int(76 * escala))
        ancho_servo = max(58, int(70 * escala))
        ancho_boton_servo = max(104, int(140 * escala))

        self.layout_brazo.setContentsMargins(
            max(10, int(14 * escala)),
            max(12, int(18 * escala)),
            max(10, int(14 * escala)),
            max(10, int(14 * escala))
        )
        self.layout_brazo.setSpacing(max(6, int(10 * escala)))

        for fila, fila_layout in zip(self.filas_articulacion, self.layouts_articulacion):
            fila.setMinimumHeight(alto_fila)
            fila_layout.setContentsMargins(
                margen_horizontal, margen_vertical,
                margen_horizontal, margen_vertical
            )
            fila_layout.setSpacing(separacion)

        for etiqueta in self.etiquetas.values():
            etiqueta.setFixedSize(ancho_etiqueta, alto_control)

        for nombre in self.nombres_articulacion.values():
            nombre.setFixedSize(ancho_nombre, alto_control)

        for valor in self.inputs_valor.values():
            valor.setFixedSize(ancho_valor, alto_control)

        self.fila_servo_contenedor.setMinimumHeight(alto_servo)
        self.fila_servo.setContentsMargins(
            margen_horizontal, max(4, int(6 * escala)),
            margen_horizontal, max(4, int(6 * escala))
        )
        self.fila_servo.setSpacing(separacion)
        self.label_servo.setFixedSize(ancho_servo, alto_control)
        self.servo_btn.setFixedSize(ancho_boton_servo, alto_control)


class LienzoEsqueleto(QWidget):
    HUESOS = [
        ("Head", "Neck"),
        ("Neck", "SpineShoulder"),
        ("SpineShoulder", "SpineMid"),
        ("SpineMid", "SpineBase"),
        ("SpineShoulder", "ShoulderLeft"),
        ("ShoulderLeft", "ElbowLeft"),
        ("ElbowLeft", "WristLeft"),
        ("WristLeft", "HandLeft"),
        ("HandLeft", "HandTipLeft"),
        ("WristLeft", "ThumbLeft"),
        ("SpineShoulder", "ShoulderRight"),
        ("ShoulderRight", "ElbowRight"),
        ("ElbowRight", "WristRight"),
        ("WristRight", "HandRight"),
        ("HandRight", "HandTipRight"),
        ("WristRight", "ThumbRight"),
        ("SpineBase", "HipLeft"),
        ("HipLeft", "KneeLeft"),
        ("KneeLeft", "AnkleLeft"),
        ("AnkleLeft", "FootLeft"),
        ("SpineBase", "HipRight"),
        ("HipRight", "KneeRight"),
        ("KneeRight", "AnkleRight"),
        ("AnkleRight", "FootRight")
    ]

    def __init__(self):
        super().__init__()
        self.cuerpos = []
        self.fps = 0
        self.setMinimumSize(480, 320)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def actualizar_datos(self, paquete):
        self.cuerpos = paquete.get("bodies", [])
        self.fps = paquete.get("fps", 0)
        self.update()

    def limpiar(self):
        self.cuerpos = []
        self.fps = 0
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#05080c"))

        if not self.cuerpos:
            painter.setPen(QColor("#8aa0b5"))
            painter.drawText(self.rect(), Qt.AlignCenter, "Esperando esqueleto desde la laptop")
            return

        for cuerpo in self.cuerpos[:1]:
            self.dibujar_cuerpo(painter, cuerpo)

        painter.setPen(QColor("#cbd5e1"))
        painter.drawText(12, 22, f"Kinect {self.fps:.1f} FPS | Cuerpos: {len(self.cuerpos)}")

    def dibujar_cuerpo(self, painter, cuerpo):
        joints = cuerpo.get("joints", {})
        color_hueso = QColor("#ff2020")
        pen_hueso = QPen(color_hueso, 5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        painter.setPen(pen_hueso)

        for origen, destino in self.HUESOS:
            punto_a = self.punto_pantalla(joints.get(origen))
            punto_b = self.punto_pantalla(joints.get(destino))

            if punto_a is not None and punto_b is not None:
                painter.drawLine(punto_a[0], punto_a[1], punto_b[0], punto_b[1])

        for nombre, joint in joints.items():
            punto = self.punto_pantalla(joint)

            if punto is None:
                continue

            estado = joint.get("state", 0)
            color_punto = QColor("#22c55e") if estado == 2 else QColor("#facc15")
            painter.setPen(QPen(QColor("#111827"), 1))
            painter.setBrush(QBrush(color_punto))
            painter.drawEllipse(punto[0] - 5, punto[1] - 5, 10, 10)

        self.dibujar_estado_mano(painter, joints, "HandLeft", cuerpo.get("handLeft"))
        self.dibujar_estado_mano(painter, joints, "HandRight", cuerpo.get("handRight"))
        self.dibujar_asignacion_robot(
            painter,
            joints,
            "WristLeft",
            "Brazo izquierdo -> Robot 2",
            QColor("#38bdf8")
        )
        self.dibujar_asignacion_robot(
            painter,
            joints,
            "WristRight",
            "Brazo derecho -> Robot 1",
            QColor("#a78bfa")
        )

    def dibujar_asignacion_robot(self, painter, joints, nombre, texto, color):
        punto = self.punto_pantalla(joints.get(nombre))

        if punto is None:
            return

        painter.setPen(QPen(color, 1))
        painter.drawText(punto[0] + 14, punto[1] - 14, texto)

    def dibujar_estado_mano(self, painter, joints, nombre, estado):
        punto = self.punto_pantalla(joints.get(nombre))

        if punto is None:
            return

        colores = {
            "Open": QColor("#22c55e"),
            "Closed": QColor("#ef4444"),
            "Lasso": QColor("#3b82f6")
        }
        color = colores.get(estado, QColor("#94a3b8"))
        painter.setPen(QPen(QColor("#ffffff"), 2))
        painter.setBrush(QBrush(color))
        painter.drawEllipse(punto[0] - 13, punto[1] - 13, 26, 26)

    def punto_pantalla(self, joint):
        if not joint or joint.get("state", 0) == 0:
            return None

        px = joint.get("px", -1)
        py = joint.get("py", -1)

        if px < 0 or py < 0:
            return None

        margen = 16
        ancho_util = max(1, self.width() - margen * 2)
        alto_util = max(1, self.height() - margen * 2)
        x = int(margen + (px / 512.0) * ancho_util)
        y = int(margen + (py / 424.0) * alto_util)
        return x, y


class PanelCamara(QGroupBox):
    def __init__(self, callback_estado_kinect=None, callback_datos_kinect=None):
        super().__init__("Visualización Kinect / Esqueleto")

        self.captura = None
        self.detector = None
        self.procesando_frame = False
        self.callback_estado_kinect = callback_estado_kinect
        self.callback_datos_kinect = callback_datos_kinect
        self.socket_kinect = None
        self.ultimo_paquete_kinect = 0
        self.ultimo_paquete_manos_rgb = 0
        self.estados_manos_rgb = {}
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.actualizar_frame)
        self.timer_red = QTimer(self)
        self.timer_red.timeout.connect(self.recibir_kinect)

        layout = QVBoxLayout()
        layout.setSpacing(6)
        layout.setContentsMargins(5, 5, 5, 5)

        self.video = QLabel("Cámara local detenida")
        self.video.setAlignment(Qt.AlignCenter)
        self.video.setObjectName("visual")
        self.video.setMinimumSize(320, 240)
        self.video.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.video.hide()

        self.lienzo_esqueleto = LienzoEsqueleto()
        self.lienzo_esqueleto.setObjectName("lienzoEsqueleto")

        controles = QHBoxLayout()
        self.btn_iniciar = QPushButton("Iniciar cámara")
        self.btn_detener = QPushButton("Detener cámara")
        self.btn_detener.setEnabled(False)

        self.btn_iniciar.clicked.connect(self.iniciar_camara)
        self.btn_detener.clicked.connect(self.detener_camara)

        controles.addWidget(self.btn_iniciar)
        controles.addWidget(self.btn_detener)

        self.btn_calibrar_cintura = QPushButton("Calibrar base")
        self.btn_calibrar_cintura.setObjectName("botonSecundario")
        self.btn_control_cintura = QPushButton("B1 Base")
        self.btn_control_cintura.setObjectName("botonPrincipal")
        self.btn_control_cintura.setCheckable(True)
        self.btn_calibrar_codo = QPushButton("Calibrar codo")
        self.btn_calibrar_codo.setObjectName("botonSecundario")
        self.btn_control_codo = QPushButton("B1 Codo")
        self.btn_control_codo.setObjectName("botonPrincipal")
        self.btn_control_codo.setCheckable(True)
        self.btn_calibrar_hombro = QPushButton("Calibrar hombro")
        self.btn_calibrar_hombro.setObjectName("botonSecundario")
        self.btn_control_hombro = QPushButton("B1 Hombro")
        self.btn_control_hombro.setObjectName("botonPrincipal")
        self.btn_control_hombro.setCheckable(True)
        self.btn_calibrar_muneca = QPushButton("Calibrar muñeca")
        self.btn_calibrar_muneca.setObjectName("botonSecundario")
        self.btn_control_muneca = QPushButton("B1 Muñeca")
        self.btn_control_muneca.setObjectName("botonPrincipal")
        self.btn_control_muneca.setCheckable(True)
        self.btn_calibrar_muneca_giro = QPushButton("Calibrar giro")
        self.btn_calibrar_muneca_giro.setObjectName("botonSecundario")
        self.btn_calibrar_muneca_giro.setVisible(False)
        self.btn_control_muneca_giro = QPushButton("B1 Giro")
        self.btn_control_muneca_giro.setObjectName("botonPrincipal")
        self.btn_control_muneca_giro.setCheckable(True)
        self.btn_control_muneca_giro.setVisible(False)
        
        self.btn_calibrar_dual = QPushButton("Calibrar dual")
        self.btn_calibrar_dual.setObjectName("botonSecundario")
        self.btn_control_dual = QPushButton("Activar dual")
        self.btn_control_dual.setObjectName("botonPrincipal")
        self.btn_control_dual.setCheckable(True)
        self.btn_drivers_b1_kinect = QPushButton("B1 Drivers OFF")
        self.btn_drivers_b1_kinect.setObjectName("botonSecundario")
        self.btn_reiniciar_calibracion = QPushButton("Reiniciar calibración")
        self.btn_reiniciar_calibracion.setObjectName("botonSecundario")
        self.btn_reiniciar_calibracion.setToolTip(
            "Borra los valores mapeados y permite comenzar nuevamente la calibración"
        )
        self.btn_fijar_centro_kinect = QPushButton("Fijar centro")
        self.btn_fijar_centro_kinect.setObjectName("botonSecundario")
        self.btn_fijar_centro_kinect.setToolTip(
            "Fija el centro lógico de los motores de ambos brazos"
        )
        self.btn_drivers_b2_kinect = QPushButton("B2 Drivers OFF")
        self.btn_drivers_b2_kinect.setObjectName("botonSecundario")
        self.btn_control_b2_cintura = QPushButton("B2 Base")
        self.btn_control_b2_hombro = QPushButton("B2 Hombro")
        self.btn_control_b2_codo = QPushButton("B2 Codo")
        self.btn_control_b2_muneca = QPushButton("B2 Muñeca")
        self.btn_control_b2_muneca_giro = QPushButton("B2 Giro")
        self.btn_control_b2_muneca_giro.setVisible(False)
        
        self.btn_calibrar_b2_base = QPushButton("Calibrar Base B2")
        self.btn_calibrar_b2_hombro = QPushButton("Calibrar Hombro B2")
        self.btn_calibrar_b2_codo = QPushButton("Calibrar Codo B2")
        self.btn_calibrar_b2_muneca = QPushButton("Calibrar Muñeca B2")
        for boton in (
            self.btn_calibrar_b2_base,
            self.btn_calibrar_b2_hombro,
            self.btn_calibrar_b2_codo,
            self.btn_calibrar_b2_muneca
        ):
            boton.setObjectName("botonSecundario")

        botones_kinect = (
            self.btn_control_cintura,
            self.btn_control_hombro,
            self.btn_control_codo,
            self.btn_control_muneca,
            self.btn_control_muneca_giro,
            self.btn_control_b2_cintura,
            self.btn_control_b2_hombro,
            self.btn_control_b2_codo,
            self.btn_control_b2_muneca,
            self.btn_control_b2_muneca_giro,
            self.btn_control_dual
        )

        for boton in botones_kinect:
            boton.setCheckable(True)
            boton.setProperty("botonKinect", True)
            boton.setMinimumWidth(0)
            boton.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

            if not boton.objectName():
                boton.setObjectName("botonPrincipal")

        for boton in (
            self.btn_drivers_b1_kinect,
            self.btn_reiniciar_calibracion,
            self.btn_fijar_centro_kinect,
            self.btn_drivers_b2_kinect
        ):
            boton.setMinimumWidth(0)
            boton.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

        botones_panel_compactos = botones_kinect + (
            self.btn_calibrar_cintura,
            self.btn_calibrar_hombro,
            self.btn_calibrar_codo,
            self.btn_calibrar_muneca,
            self.btn_calibrar_b2_base,
            self.btn_calibrar_b2_hombro,
            self.btn_calibrar_b2_codo,
            self.btn_calibrar_b2_muneca,
            self.btn_drivers_b1_kinect,
            self.btn_reiniciar_calibracion,
            self.btn_fijar_centro_kinect,
            self.btn_drivers_b2_kinect,
        )
        for boton in botones_panel_compactos:
            boton.setFixedHeight(34)

        grupo_brazo_1 = QGroupBox("Brazo 1")
        grupo_brazo_1.setObjectName("grupoKinectBrazo")
        controles_brazo_1 = QGridLayout()
        controles_brazo_1.setSpacing(5)
        controles_brazo_1.setContentsMargins(4, 4, 4, 4)
        controles_brazo_1.addWidget(self.btn_calibrar_cintura, 0, 0)
        controles_brazo_1.addWidget(self.btn_control_cintura, 0, 1)
        controles_brazo_1.addWidget(self.btn_calibrar_hombro, 1, 0)
        controles_brazo_1.addWidget(self.btn_control_hombro, 1, 1)
        controles_brazo_1.addWidget(self.btn_calibrar_codo, 2, 0)
        controles_brazo_1.addWidget(self.btn_control_codo, 2, 1)
        controles_brazo_1.addWidget(self.btn_calibrar_muneca, 3, 0)
        controles_brazo_1.addWidget(self.btn_control_muneca, 3, 1)

        grupo_brazo_2 = QGroupBox("Brazo 2")
        grupo_brazo_2.setObjectName("grupoKinectBrazo")
        controles_brazo_2 = QGridLayout()
        controles_brazo_2.setSpacing(5)
        controles_brazo_2.setContentsMargins(4, 4, 4, 4)
        controles_brazo_2.addWidget(self.btn_calibrar_b2_base, 0, 0)
        controles_brazo_2.addWidget(self.btn_control_b2_cintura, 0, 1)
        controles_brazo_2.addWidget(self.btn_calibrar_b2_hombro, 1, 0)
        controles_brazo_2.addWidget(self.btn_control_b2_hombro, 1, 1)
        controles_brazo_2.addWidget(self.btn_calibrar_b2_codo, 2, 0)
        controles_brazo_2.addWidget(self.btn_control_b2_codo, 2, 1)
        controles_brazo_2.addWidget(self.btn_calibrar_b2_muneca, 3, 0)
        controles_brazo_2.addWidget(self.btn_control_b2_muneca, 3, 1)

        controles_brazos = QHBoxLayout()
        controles_brazos.setSpacing(6)
        controles_brazos.addWidget(grupo_brazo_1, 1)
        controles_brazos.addWidget(grupo_brazo_2, 1)

        controles_dual = QHBoxLayout()
        controles_dual.setSpacing(6)
        controles_dual.addWidget(self.btn_drivers_b1_kinect, 1)
        controles_dual.addWidget(self.btn_reiniciar_calibracion, 1)
        controles_dual.addWidget(self.btn_fijar_centro_kinect, 1)
        controles_dual.addWidget(self.btn_drivers_b2_kinect, 1)

        control_dual_abajo = QHBoxLayout()
        control_dual_abajo.setSpacing(6)
        control_dual_abajo.addWidget(self.btn_control_muneca_giro, 1)
        control_dual_abajo.addWidget(self.btn_control_dual, 1)
        control_dual_abajo.addWidget(self.btn_control_b2_muneca_giro, 1)

        self.estado_cintura = QLabel("Control de base desactivado")
        self.estado_cintura.setObjectName("estadoCamara")
        self.estado_cintura.setWordWrap(True)
        self.estado_codo = QLabel("Control de codo desactivado")
        self.estado_codo.setObjectName("estadoCamara")
        self.estado_codo.setWordWrap(True)
        self.estado_hombro = QLabel("Control de hombro desactivado")
        self.estado_hombro.setObjectName("estadoCamara")
        self.estado_hombro.setWordWrap(True)
        self.estado_muneca = QLabel("Control de muñeca desactivado")
        self.estado_muneca.setObjectName("estadoCamara")
        self.estado_muneca.setWordWrap(True)
        self.estado_muneca_giro = QLabel("Control de giro de muñeca desactivado")
        self.estado_muneca_giro.setObjectName("estadoCamara")
        self.estado_muneca_giro.setWordWrap(True)
        self.estado_b2_base = QLabel("B2 Base desactivado")
        self.estado_b2_hombro = QLabel("B2 Hombro desactivado")
        self.estado_b2_codo = QLabel("B2 Codo desactivado")
        self.estado_b2_giro = QLabel("B2 Giro manual")
        self.estado_b2_muneca = QLabel("B2 Muñeca desactivado")
        for etiqueta_estado in (
            self.estado_b2_base,
            self.estado_b2_hombro,
            self.estado_b2_codo,
            self.estado_b2_giro,
            self.estado_b2_muneca
        ):
            etiqueta_estado.setObjectName("estadoCamara")
            etiqueta_estado.setWordWrap(True)
            etiqueta_estado.setSizePolicy(
                QSizePolicy.Expanding, QSizePolicy.Preferred
            )

        self.estado = QLabel("Use una cámara web temporal para probar antes de integrar Kinect.")
        self.estado.setWordWrap(True)
        self.estado.setObjectName("estadoCamara")

        self.datos_izquierdo = QLabel("Brazo izquierdo: sin detección")
        self.datos_derecho = QLabel("Brazo derecho: sin detección")
        self.datos_izquierdo.setWordWrap(True)
        self.datos_derecho.setWordWrap(True)

        estados_brazo_1 = QGridLayout()
        estados_brazo_1.setSpacing(3)
        estados_brazo_1.setContentsMargins(4, 2, 4, 2)
        for fila, etiqueta_estado in enumerate((
            self.estado_cintura,
            self.estado_hombro,
            self.estado_codo,
            self.estado_muneca_giro,
            self.estado_muneca,
        )):
            estados_brazo_1.addWidget(etiqueta_estado, fila, 0)

        contenido_brazo_1 = QVBoxLayout()
        contenido_brazo_1.setSpacing(3)
        contenido_brazo_1.setContentsMargins(2, 2, 2, 2)
        contenido_brazo_1.addLayout(controles_brazo_1)
        contenido_brazo_1.addLayout(estados_brazo_1)
        grupo_brazo_1.setLayout(contenido_brazo_1)

        estados_brazo_2 = QGridLayout()
        estados_brazo_2.setSpacing(3)
        estados_brazo_2.setContentsMargins(4, 2, 4, 2)
        for fila, etiqueta_estado in enumerate((
            self.estado_b2_base,
            self.estado_b2_hombro,
            self.estado_b2_codo,
            self.estado_b2_giro,
            self.estado_b2_muneca,
        )):
            estados_brazo_2.addWidget(etiqueta_estado, fila, 0)

        contenido_brazo_2 = QVBoxLayout()
        contenido_brazo_2.setSpacing(3)
        contenido_brazo_2.setContentsMargins(2, 2, 2, 2)
        contenido_brazo_2.addLayout(controles_brazo_2)
        contenido_brazo_2.addLayout(estados_brazo_2)
        grupo_brazo_2.setLayout(contenido_brazo_2)

        layout.addWidget(self.lienzo_esqueleto, 1)
        layout.addWidget(self.estado)
        layout.addLayout(controles_dual)
        layout.addLayout(controles_brazos)
        layout.addLayout(control_dual_abajo)
        layout.addWidget(self.datos_izquierdo)
        layout.addWidget(self.datos_derecho)

        self.setLayout(layout)
        self.iniciar_receptor_kinect()

    def iniciar_receptor_kinect(self):
        try:
            self.socket_kinect = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket_kinect.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.socket_kinect.bind(("0.0.0.0", 5005))
            self.socket_kinect.setblocking(False)
            self.estado.setText("Esperando datos Kinect en UDP 5005...")
            # La Kinect envia cerca de 30 FPS; este intervalo deja libre el
            # hilo de la interfaz para responder a los botones.
            self.timer_red.start(33)
        except OSError as error:
            self.socket_kinect = None
            self.estado.setText(f"No se pudo abrir receptor Kinect: {error}")
            self.notificar_estado_kinect(False, "Error de puerto UDP 5005")

    def recibir_kinect(self):
        if self.socket_kinect is None:
            return

        paquete_reciente = None

        while True:
            try:
                datos, origen = self.socket_kinect.recvfrom(65535)
            except BlockingIOError:
                break
            except OSError:
                return

            try:
                paquete = json.loads(datos.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue

            if paquete.get("type") == "rgbHands":
                self.estados_manos_rgb = paquete.get("hands", {})
                self.ultimo_paquete_manos_rgb = time.monotonic()
                continue

            paquete_reciente = paquete

        if paquete_reciente is not None:
            rgb_activo = self.aplicar_estados_manos_rgb(paquete_reciente)
            self.ultimo_paquete_kinect = time.monotonic()
            self.lienzo_esqueleto.actualizar_datos(paquete_reciente)
            self.notificar_datos_kinect(paquete_reciente)
            fps = paquete_reciente.get("fps", 0)
            cuerpos = len(paquete_reciente.get("bodies", []))
            self.estado.setText(
                f"Kinect conectada por Ethernet | {fps:.1f} FPS | {cuerpos} cuerpo(s)"
                + (" | Gripper RGB activo" if rgb_activo else " | Gripper Kinect nativo")
            )
            self.notificar_estado_kinect(True, f"{fps:.1f} FPS")

        if (
            self.ultimo_paquete_kinect
            and time.monotonic() - self.ultimo_paquete_kinect > 1.0
        ):
            self.ultimo_paquete_kinect = 0
            self.lienzo_esqueleto.limpiar()
            self.estado.setText("Sin datos de Kinect. Esperando laptop en UDP 5005...")
            self.notificar_estado_kinect(False, "Sin datos recientes")
            self.notificar_datos_kinect(None)

    def aplicar_estados_manos_rgb(self, paquete):
        if (
            not self.ultimo_paquete_manos_rgb
            or time.monotonic() - self.ultimo_paquete_manos_rgb > 1.0
        ):
            return False

        cuerpos = paquete.get("bodies", [])
        if not cuerpos:
            return True

        cuerpo = cuerpos[0]
        for lado, clave_cuerpo in (("left", "handLeft"), ("right", "handRight")):
            datos = self.estados_manos_rgb.get(lado, {})
            estado = datos.get("state", "Unknown")
            if estado not in ("Open", "Closed"):
                estado = "Unknown"
            cuerpo[f"{clave_cuerpo}Native"] = cuerpo.get(clave_cuerpo, "Unknown")
            cuerpo[clave_cuerpo] = estado
            cuerpo[f"{clave_cuerpo}Source"] = "RGB"
            cuerpo[f"{clave_cuerpo}Confidence"] = datos.get("confidence", 0.0)
            cuerpo[f"{clave_cuerpo}Status"] = datos.get("status", "SIN CONFIANZA")
        return True

    def notificar_estado_kinect(self, conectada, detalle):
        if self.callback_estado_kinect is not None:
            self.callback_estado_kinect(conectada, detalle)

    def notificar_datos_kinect(self, paquete):
        if self.callback_datos_kinect is not None:
            self.callback_datos_kinect(paquete)

    def iniciar_camara(self):
        if not CV2_DISPONIBLE:
            self.estado.setText(
                "OpenCV no está disponible en este entorno. "
                "La interfaz puede ejecutarse, pero la visión artificial debe correr en la laptop."
            )
            return

        if not MEDIAPIPE_DISPONIBLE:
            self.estado.setText(
                "MediaPipe no está disponible en este equipo. "
                "Ejecute la visión artificial en la laptop y envíe los datos a la Raspberry."
            )
            return

        if not MODELO_POSE.exists():
            self.estado.setText("No se encontró el modelo de detección de pose.")
            return

        if self.detector is None:
            base_options = mp_python.BaseOptions(model_asset_path=str(MODELO_POSE))
            options = mp_vision.PoseLandmarkerOptions(
                base_options=base_options,
                running_mode=mp_vision.RunningMode.IMAGE,
                min_pose_detection_confidence=0.5,
                min_pose_presence_confidence=0.5,
                min_tracking_confidence=0.5,
                num_poses=2
            )
            self.detector = mp_vision.PoseLandmarker.create_from_options(options)

        self.captura = cv2.VideoCapture(0, cv2.CAP_DSHOW)
        self.captura.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.captura.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        if not self.captura.isOpened():
            self.estado.setText("No se pudo abrir la cámara web.")
            self.captura.release()
            self.captura = None
            return

        self.btn_iniciar.setEnabled(False)
        self.btn_detener.setEnabled(True)
        self.estado.setText(
            "Cámara activa. Sistema de referencia: cuerpo, hombro, codo, "
            "muñeca, mano y pinza."
        )
        self.timer.start(33)

    def detener_camara(self):
        self.timer.stop()

        if self.captura is not None:
            self.captura.release()
            self.captura = None

        self.btn_iniciar.setEnabled(True)
        self.btn_detener.setEnabled(False)
        self.video.setText("Cámara detenida")
        self.video.setPixmap(QPixmap())
        self.estado.setText("Cámara detenida.")
        self.datos_izquierdo.setText("Brazo izquierdo: sin detección")
        self.datos_derecho.setText("Brazo derecho: sin detección")

    def cerrar_recursos(self):
        self.detener_camara()
        self.timer_red.stop()

        if self.socket_kinect is not None:
            self.socket_kinect.close()
            self.socket_kinect = None

        if self.detector is not None:
            self.detector.close()
            self.detector = None

    def actualizar_frame(self):
        if self.captura is None or self.procesando_frame:
            return

        self.procesando_frame = True

        try:
            self.procesar_frame()
        finally:
            self.procesando_frame = False

    def procesar_frame(self):
        ok, frame_bgr = self.captura.read()

        if not ok:
            self.estado.setText("No se pudo leer imagen de la cámara.")
            return

        frame_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        imagen_mp = mp.Image(image_format=mp.ImageFormat.SRGB, data=frame_rgb)
        resultado = self.detector.detect(imagen_mp)

        if resultado.pose_landmarks:
            landmarks = resultado.pose_landmarks[0]
            datos_izquierdo = self.obtener_referencia_brazo(landmarks, "izquierdo")
            datos_derecho = self.obtener_referencia_brazo(landmarks, "derecho")

            self.dibujar_referencia_brazo(
                frame_rgb,
                datos_izquierdo,
                "izquierdo",
                (40, 160, 255)
            )
            self.dibujar_referencia_brazo(
                frame_rgb,
                datos_derecho,
                "derecho",
                (255, 95, 70)
            )
            self.actualizar_datos_brazos(datos_izquierdo, datos_derecho)
        else:
            self.datos_izquierdo.setText("Brazo izquierdo: sin detección")
            self.datos_derecho.setText("Brazo derecho: sin detección")

        alto, ancho, canales = frame_rgb.shape
        bytes_por_linea = canales * ancho
        imagen_qt = QImage(
            frame_rgb.data,
            ancho,
            alto,
            bytes_por_linea,
            QImage.Format_RGB888
        ).copy()

        pixmap = QPixmap.fromImage(imagen_qt)
        self.video.setPixmap(
            pixmap.scaled(
                self.video.size(),
                Qt.KeepAspectRatio,
                Qt.SmoothTransformation
            )
        )

    def dibujar_referencia_brazo(self, frame, datos, lado, color):
        if datos is None:
            return

        self.convertir_puntos_a_pixeles(frame, datos)
        puntos = datos["puntos"]
        conexiones = [
            ("cuerpo", "hombro"),
            ("hombro", "codo"),
            ("codo", "muneca"),
            ("muneca", "mano"),
            ("pulgar", "indice")
        ]

        for origen, destino in conexiones:
            grosor = 2 if origen in ("muneca", "pulgar") else 4
            cv2.line(frame, puntos[origen], puntos[destino], color, grosor)

        etiquetas = {
            "cuerpo": "Cuerpo",
            "hombro": "Hombro",
            "codo": "Codo",
            "muneca": "Muneca",
            "mano": "Mano",
            "menique": "Menique",
            "pulgar": "Pulgar",
            "indice": "Indice"
        }

        for nombre, punto in puntos.items():
            radio = 4 if nombre in ("mano", "pulgar", "indice") else 8
            borde = 7 if nombre in ("mano", "pulgar", "indice") else 11

            cv2.circle(frame, punto, radio, color, -1)
            cv2.circle(frame, punto, borde, (255, 255, 255), 1)

            if nombre in etiquetas and nombre not in ("pulgar", "indice", "menique"):
                cv2.putText(
                    frame,
                    etiquetas[nombre],
                    (punto[0] + 8, punto[1] - 8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    color,
                    1,
                    cv2.LINE_AA
                )

        self.dibujar_estado_pinza(frame, puntos, datos, color)

        cv2.putText(
            frame,
            f"{lado.capitalize()} | H:{datos['hombro']:.0f} C:{datos['codo']:.0f}",
            puntos["cuerpo"],
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            color,
            2,
            cv2.LINE_AA
        )

    def dibujar_estado_pinza(self, frame, puntos, datos, color):
        muneca = puntos["muneca"]
        indice = puntos["indice"]
        pulgar = puntos["pulgar"]
        pinza = "ABIERTA" if datos["pinza_abierta"] else "CERRADA"

        cv2.line(frame, pulgar, indice, (255, 255, 255), 1)

        if "menique" in puntos:
            menique = puntos["menique"]
            cv2.line(frame, indice, menique, (255, 255, 255), 1)
            cv2.line(frame, menique, pulgar, (255, 255, 255), 1)

        cv2.putText(
            frame,
            pinza,
            (muneca[0] + 12, muneca[1] + 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
            cv2.LINE_AA
        )

        barra_x = muneca[0] + 12
        barra_y = muneca[1] + 36
        ancho_barra = 90
        apertura = max(0, min(1, datos["apertura_mano"]))
        relleno = int(ancho_barra * apertura)

        cv2.rectangle(
            frame,
            (barra_x, barra_y),
            (barra_x + ancho_barra, barra_y + 8),
            (255, 255, 255),
            1
        )
        cv2.rectangle(
            frame,
            (barra_x, barra_y),
            (barra_x + relleno, barra_y + 8),
            color,
            -1
        )

    def actualizar_datos_brazos(self, datos_izquierdo, datos_derecho):
        self.datos_izquierdo.setText(
            self.texto_referencia_brazo("Brazo izquierdo", datos_izquierdo)
        )
        self.datos_derecho.setText(
            self.texto_referencia_brazo("Brazo derecho", datos_derecho)
        )

    def texto_referencia_brazo(self, titulo, datos):
        if datos is None:
            return f"{titulo}: sin detección completa"

        pinza = "abierta" if datos["pinza_abierta"] else "cerrada"

        return (
            f"{titulo}: "
            f"J1 base aprox.={datos['base']}° | "
            f"J2 hombro={datos['hombro']}° | "
            f"J3 codo={datos['codo']}° | "
            f"J4 muñeca={datos['muneca']}° | "
            f"Pinza {pinza} | mano={datos['apertura_mano']:.2f} "
            f"| umbral={UMBRAL_MANO_ABIERTA:.2f} | gesto mano/puño"
        )

    def obtener_referencia_brazo(self, landmarks, lado):
        indices = self.indices_brazo(lado)
        puntos_3d = {}

        for nombre, indice in indices.items():
            punto = landmarks[indice]
            visibilidad = getattr(punto, "visibility", 1.0)

            if visibilidad < 0.35:
                return None

            puntos_3d[nombre] = punto

        mano = self.promediar_landmarks(
            puntos_3d["muneca"],
            puntos_3d["indice"],
            puntos_3d["pulgar"],
            puntos_3d["menique"]
        )

        puntos_3d["mano"] = mano

        angulo_hombro = self.angulo_entre_puntos(
            puntos_3d["cuerpo"],
            puntos_3d["hombro"],
            puntos_3d["codo"]
        )
        angulo_codo = self.angulo_entre_puntos(
            puntos_3d["hombro"],
            puntos_3d["codo"],
            puntos_3d["muneca"]
        )
        angulo_muneca = self.angulo_entre_puntos(
            puntos_3d["codo"],
            puntos_3d["muneca"],
            puntos_3d["mano"]
        )
        base = self.mapear_base(puntos_3d["hombro"], puntos_3d["muneca"])
        apertura_mano = self.calcular_apertura_mano(
            puntos_3d["muneca"],
            puntos_3d["indice"],
            puntos_3d["pulgar"],
            puntos_3d["menique"],
            puntos_3d["codo"]
        )

        return {
            "puntos": puntos_3d,
            "base": round(base),
            "hombro": round(angulo_hombro),
            "codo": round(angulo_codo),
            "muneca": round(angulo_muneca),
            "apertura_mano": apertura_mano,
            "pinza_abierta": apertura_mano >= UMBRAL_MANO_ABIERTA
        }

    def punto_landmark(self, frame, landmarks, indice):
        punto = landmarks[indice]
        visibilidad = getattr(punto, "visibility", 1.0)

        if visibilidad < 0.35:
            return None

        alto, ancho, _ = frame.shape
        x = int(punto.x * ancho)
        y = int(punto.y * alto)

        return x, y

    def indices_brazo(self, lado):
        if lado == "izquierdo":
            return {
                "cuerpo": 23,
                "hombro": 11,
                "codo": 13,
                "muneca": 15,
                "menique": 17,
                "indice": 19,
                "pulgar": 21
            }

        return {
            "cuerpo": 24,
            "hombro": 12,
            "codo": 14,
            "muneca": 16,
            "menique": 18,
            "indice": 20,
            "pulgar": 22
        }

    def promediar_landmarks(self, *landmarks):
        cantidad = len(landmarks)
        punto = type("PuntoPromedio", (), {})()
        punto.x = sum(item.x for item in landmarks) / cantidad
        punto.y = sum(item.y for item in landmarks) / cantidad
        punto.z = sum(item.z for item in landmarks) / cantidad
        punto.visibility = min(getattr(item, "visibility", 1.0) for item in landmarks)
        return punto

    def angulo_entre_puntos(self, punto_a, punto_b, punto_c):
        vector_a = (punto_a.x - punto_b.x, punto_a.y - punto_b.y)
        vector_c = (punto_c.x - punto_b.x, punto_c.y - punto_b.y)

        producto = vector_a[0] * vector_c[0] + vector_a[1] * vector_c[1]
        magnitud_a = math.hypot(*vector_a)
        magnitud_c = math.hypot(*vector_c)

        if magnitud_a == 0 or magnitud_c == 0:
            return 90

        coseno = producto / (magnitud_a * magnitud_c)
        coseno = max(-1, min(1, coseno))
        return math.degrees(math.acos(coseno))

    def distancia_2d(self, punto_a, punto_b):
        return math.hypot(punto_a.x - punto_b.x, punto_a.y - punto_b.y)

    def calcular_apertura_mano(self, muneca, indice, pulgar, menique, codo):
        largo_antebrazo = self.distancia_2d(codo, muneca)

        if largo_antebrazo == 0:
            return 0

        extension_dedos = (
            self.distancia_2d(muneca, indice) +
            self.distancia_2d(muneca, pulgar) +
            self.distancia_2d(muneca, menique)
        ) / (3 * largo_antebrazo)

        separacion_dedos = (
            self.distancia_2d(pulgar, indice) +
            self.distancia_2d(indice, menique) +
            self.distancia_2d(pulgar, menique)
        ) / (3 * largo_antebrazo)

        apertura = (extension_dedos * 0.65) + (separacion_dedos * 0.35)
        return max(0, min(1, apertura))

    def mapear_base(self, hombro, muneca):
        desplazamiento = muneca.x - hombro.x
        normalizado = (desplazamiento + 0.45) / 0.90
        return max(0, min(180, normalizado * 180))

    def convertir_puntos_a_pixeles(self, frame, datos):
        alto, ancho, _ = frame.shape
        puntos = {}

        for nombre, punto in datos["puntos"].items():
            puntos[nombre] = (int(punto.x * ancho), int(punto.y * alto))

        datos["puntos"] = puntos


class VentanaPrincipal(QMainWindow):
    def __init__(self):
        super().__init__()

        self.esp32_serial = None
        self.esp32_serial_2 = None
        self.buffer_serial_esp32 = bytearray()
        self.buffer_serial_esp32_2 = bytearray()
        self.timer_serial_esp32 = QTimer(self)
        self.timer_serial_esp32.setInterval(50)
        self.timer_serial_esp32.timeout.connect(self.procesar_respuestas_esp32)
        self.timer_serial_esp32_2 = QTimer(self)
        self.timer_serial_esp32_2.setInterval(50)
        self.timer_serial_esp32_2.timeout.connect(self.procesar_respuestas_esp32_brazo2)
        self.timer_reproduccion = QTimer(self)
        self.timer_reproduccion.setSingleShot(True)
        self.timer_reproduccion.timeout.connect(self.ejecutar_siguiente_paso)
        # Coalescencia de sliders: evita enviar todos los valores intermedios
        # cuando el usuario arrastra rápidamente un control.
        self.timer_comandos_manual = QTimer(self)
        self.timer_comandos_manual.setInterval(50)
        self.timer_comandos_manual.timeout.connect(self._enviar_comandos_manual_pendientes)
        self.comandos_manual_pendientes = {}
        self.timer_timeout_llegada = QTimer(self)
        self.timer_timeout_llegada.setSingleShot(True)
        self.timer_timeout_llegada.timeout.connect(self.finalizar_espera_llegada_por_timeout)
        self.timer_timeout_recuperacion = QTimer(self)
        self.timer_timeout_recuperacion.setSingleShot(True)
        self.timer_timeout_recuperacion.timeout.connect(
            self.finalizar_recuperacion_por_timeout
        )
        self.timer_calibracion_b1_preparacion = QTimer(self)
        self.timer_calibracion_b1_preparacion.setInterval(1000)
        self.timer_calibracion_b1_preparacion.timeout.connect(
            self.avanzar_preparacion_calibracion_b1
        )
        self.timer_calibracion_b1_captura = QTimer(self)
        self.timer_calibracion_b1_captura.setSingleShot(True)
        self.timer_calibracion_b1_captura.timeout.connect(
            self.finalizar_captura_calibracion_b1
        )
        self.timer_calibracion_b2_preparacion = QTimer(self)
        self.timer_calibracion_b2_preparacion.setInterval(1000)
        self.timer_calibracion_b2_preparacion.timeout.connect(
            self.avanzar_preparacion_calibracion_b2
        )
        self.timer_calibracion_b2_captura = QTimer(self)
        self.timer_calibracion_b2_captura.setSingleShot(True)
        self.timer_calibracion_b2_captura.timeout.connect(
            self.finalizar_captura_calibracion_b2
        )
        self.timer_supervision_calibracion = QTimer(self)
        self.timer_supervision_calibracion.setInterval(250)
        self.timer_supervision_calibracion.timeout.connect(
            self.supervisar_tiempos_calibracion
        )
        self.timer_supervision_calibracion.start()
        self.secuencias_movimientos = {}
        self.secuencia_actual = ""
        self.posiciones_esp32 = {
            "M1": 0,
            "M2": 0,
            "M3": 0,
            "M4": 0,
            "M5": 0
        }
        self.posiciones_esp32_2 = {
            "M1": 0,
            "M2": 0,
            "M3": 0,
            "M4": 0,
            "M5": 0
        }
        self.pinza_actual = "OPEN"
        self.pinza_actual_2 = "OPEN"
        self.esperando_posicion_para_guardar = False
        self.brazos_posicion_para_guardar = set()
        self.brazos_captura_paso = []
        self.fila_reemplazo_pendiente = None
        self.reproduccion_activa = False
        self.reproduccion_pausada = False
        self.indice_reproduccion = 0
        self.motores_pendientes_paso = set()
        self.paso_actual_reproduccion = None
        self.pausa_paso_actual = 0.0
        self.reproduccion_bucle = False
        self.retornando_inicio = False
        self.centro_fijado_rutina = {1: False, 2: False}
        self.centros_pendientes_rutina = set()
        self.emergencia_activa = False
        self.recuperacion_activa = False
        self.recuperacion_manual_activa = False
        self.motores_pendientes_recuperacion = set()
        self.brazos_recuperacion = set()
        self.posiciones_pendientes_emergencia = set()
        self.posturas_recuperacion = {}
        self.ultima_postura_confirmada = {
            1: dict(self.posiciones_esp32),
            2: dict(self.posiciones_esp32_2)
        }
        self.dialogo_recuperacion = None
        self.sincronizando_control_manual = False
        self.ultimo_retorno_kinect_perdida = 0.0
        self.ultima_linea_esp32 = ""
        self.repeticiones_linea_esp32 = 0
        self.lineas_esp32_suprimidas = 0
        self.ultimo_envio_esp32 = {}
        self.ultima_linea_esp32_2 = ""
        self.repeticiones_linea_esp32_2 = 0
        self.lineas_esp32_2_suprimidas = 0
        self.ultimo_envio_esp32_2 = {}
        self.estados_control_esp32 = {
            1: {"drivers": False, "enable": False, "rele1": False, "rele2": False, "pinza": "OPEN"},
            2: {"drivers": False, "enable": False, "rele1": False, "rele2": False, "pinza": "OPEN"}
        }
        self.control_cintura_activo = False
        self.cintura_centro = None
        self.ultimo_yaw_cintura = None
        self.muestras_yaw_cintura = []
        self.ultima_cintura_valida = 0
        self.ultimo_comando_cintura = None
        self.ultimo_envio_cintura = 0
        self.limite_cintura = 0
        self.objetivo_cintura_filtrado = 0.0
        self.ultimo_objetivo_cintura = None
        self.ultimo_error_cintura = None
        self.ultimo_tiempo_cintura = None
        self.velocidad_cintura_filtrada = 40.0
        self.ultimo_movimiento_rapido = 0.0
        self.control_codo_activo = False
        self.codo_centro = None
        self.codo_altura_centro = None
        self.ultimo_angulo_codo = None
        self.ultimo_altura_codo = None
        self.muestras_angulo_codo = []
        self.ultima_codo_valido = 0
        self.ultimo_comando_codo = None
        self.ultimo_envio_codo = 0
        self.objetivo_codo_filtrado = 0.0
        self.ultimo_objetivo_codo = None
        self.ultimo_error_codo = None
        self.ultimo_tiempo_codo = None
        self.velocidad_codo_filtrada = 40.0
        self.ultimo_movimiento_rapido_codo = 0.0
        self.ultimo_debug_codo_experimental = 0.0
        self.signo_codo_hibrido = {"Right": 1, "Left": 1}
        self.control_hombro_activo = False
        self.hombro_centro = None
        self.ultimo_angulo_hombro = None
        self.muestras_angulo_hombro = []
        self.ultima_hombro_valido = 0
        self.ultimo_comando_hombro = None
        self.ultimo_envio_hombro = 0
        self.objetivo_hombro_filtrado = 0.0
        self.ultimo_objetivo_hombro = None
        self.ultimo_error_hombro = None
        self.ultimo_tiempo_hombro = None
        self.velocidad_hombro_filtrada = 30.0
        self.ultimo_movimiento_rapido_hombro = 0.0
        self.control_muneca_activo = False
        self.muneca_centro = None
        self.ultimo_flexion_muneca = None
        self.muestras_muneca = []
        self.ultima_muneca_valida = 0
        self.ultimo_comando_muneca = None
        self.ultimo_envio_muneca = 0
        self.objetivo_muneca_filtrado = 0.0
        self.ultimo_objetivo_muneca = None
        self.velocidad_muneca_filtrada = 35.0
        self.control_muneca_giro_activo = False
        self.muneca_giro_centro = None
        self.ultimo_giro_muneca = None
        self.muestras_muneca_giro = []
        self.ultima_muneca_giro_valida = 0
        self.ultimo_comando_muneca_giro = None
        self.ultimo_envio_muneca_giro = 0
        self.objetivo_muneca_giro_filtrado = 0.0
        self.ultimo_objetivo_muneca_giro = None
        self.velocidad_muneca_giro_filtrada = 35.0
        self.estado_mano_gripper_candidato = None
        self.repeticiones_mano_gripper = 0
        self.ultimo_estado_gripper_enviado = None
        self.ultimo_envio_gripper = 0
        self.control_dual_activo = False
        self.control_dual_individual_activos = set()
        self.ultimo_paquete_dual = None
        self.ultimo_paquete_dual_recibido = None
        self.operador_derecho_id = None
        self.operador_izquierdo_id = None
        self.estado_operador_derecho = "INACTIVO"
        self.estado_operador_izquierdo = "INACTIVO"
        self.inicio_perdida_operador_derecho = None
        self.inicio_perdida_operador_izquierdo = None
        self.calibracion_b1_activa = None
        self.calibracion_b2_activa = None
        self.ultimo_debug_muneca_b1 = 0.0
        self.ultimo_debug_pipeline_j5_b1 = 0.0
        self.ultimo_debug_pipeline_j5_b2 = 0.0
        # Diagnóstico temporal del escalado Kinect. Solo imprime observaciones;
        # no interviene en los objetivos ni en los comandos enviados.
        self.ultimo_diagnostico_dual = 0.0
        self.dual_estados = {
            brazo: self.crear_estado_dual(brazo, lado, etiqueta)
            for brazo, (lado, etiqueta) in LADO_KINECT_BRAZO_DUAL.items()
        }
        self.dual_estados[1]["calibracion_derecha"] = {
            "base": {"izquierda": None, "centro": None, "derecha": None},
            "hombro": {"abajo": None, "arriba": None},
            "codo": {"extendido": None, "flexionado": None},
            "muneca": {"arriba": None, "centro": None, "abajo": None},
        }
        self.dual_estados[2]["calibracion_izquierda"] = {
            "base": {"izquierda": None, "centro": None, "derecha": None},
            "hombro": {"abajo": None, "arriba": None},
            "codo": {"extendido": None, "flexionado": None},
            "muneca": {"arriba": None, "centro": None, "abajo": None},
        }
        self.escala_interfaz_actual = None
        self.interfaz_lista = False

        self.setWindowTitle("Control de Brazos Robóticos - Tesis")
        self.resize(ANCHO, ALTO)
        self.setMinimumSize(480, 360)

        contenedor = QWidget()
        layout_principal = QVBoxLayout()
        self.layout_principal = layout_principal
        layout_principal.setContentsMargins(20, 15, 20, 15)
        layout_principal.setSpacing(15)

        barra_superior = QHBoxLayout()

        titulo = QLabel()
        titulo.setObjectName("logoCabeceraPrincipal")
        titulo.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        titulo.setMinimumWidth(0)
        titulo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        pixmap_logo = QPixmap(str(Path(__file__).resolve().parent / "assets" / "logo_sucre.png"))
        if not pixmap_logo.isNull():
            self.logo_cabecera = titulo
            self.logo_pixmap_original = pixmap_logo
            titulo.setPixmap(
                pixmap_logo.scaled(
                    330, 74, Qt.KeepAspectRatio, Qt.SmoothTransformation
                )
            )
        else:
            self.logo_cabecera = None
            self.logo_pixmap_original = None
            titulo.setText("SISTEMA DE CONTROL DE DOS BRAZOS ROBÓTICOS")
            titulo.setObjectName("tituloPrincipal")
            titulo.setWordWrap(True)

        self.estado_raspberry = QLabel("Raspberry: Verificando...")
        self.estado_raspberry.setObjectName("estadoSistema")
        self.estado_esp32_superior = QLabel("ESP32 B1: Desconectada")
        self.estado_esp32_superior.setObjectName("estadoSistema")
        self.estado_esp32_superior_2 = QLabel("ESP32 B2: Desconectada")
        self.estado_esp32_superior_2.setObjectName("estadoSistema")
        self.estado_kinect = QLabel("Kinect: Inactivo")
        self.estado_kinect.setObjectName("estadoSistema")
        self.estado_raspberry.setMinimumWidth(0)
        self.estado_esp32_superior.setMinimumWidth(0)
        self.estado_esp32_superior_2.setMinimumWidth(0)
        self.estado_kinect.setMinimumWidth(0)
        self.estado_raspberry.setFixedHeight(34)
        self.estado_esp32_superior.setFixedHeight(34)
        self.estado_esp32_superior_2.setFixedHeight(34)
        self.estado_kinect.setFixedHeight(34)

        self.btn_home = QPushButton("Home")
        self.btn_home.setMinimumWidth(0)
        self.btn_home.clicked.connect(self.volver_inicio)

        barra_superior.addWidget(titulo)
        barra_superior.addStretch()
        barra_superior.addWidget(self.estado_raspberry)
        barra_superior.addWidget(self.estado_esp32_superior)
        barra_superior.addWidget(self.estado_esp32_superior_2)
        barra_superior.addWidget(self.estado_kinect)
        barra_superior.addWidget(self.btn_home)

        layout_principal.addLayout(barra_superior)

        self.pestanas = QTabWidget()
        self.pestanas.setObjectName("pestanas")
        self.pestanas.setUsesScrollButtons(True)

        pestana_visual = QWidget()
        pestana_visual_layout = QVBoxLayout()
        pestana_visual_layout.setContentsMargins(5, 5, 5, 5)
        self.panel_camara = PanelCamara(
            self.actualizar_estado_kinect,
            self.procesar_paquete_cintura
        )
        self.panel_camara.btn_detener.clicked.connect(
            self.cancelar_calibraciones_por_salida_kinect
        )
        self.panel_camara.btn_calibrar_cintura.clicked.connect(
            self.calibrar_base_derecha
        )
        self.panel_camara.btn_calibrar_hombro.clicked.connect(
            self.calibrar_hombro_derecho
        )
        self.panel_camara.btn_calibrar_codo.clicked.connect(
            self.calibrar_codo_derecho
        )
        self.panel_camara.btn_calibrar_muneca.clicked.connect(
            self.calibrar_muneca_derecha
        )
        self.panel_camara.btn_calibrar_b2_base.clicked.connect(
            self.calibrar_base_izquierda
        )
        self.panel_camara.btn_calibrar_b2_hombro.clicked.connect(
            self.calibrar_hombro_izquierdo
        )
        self.panel_camara.btn_calibrar_b2_codo.clicked.connect(
            self.calibrar_codo_izquierdo
        )
        self.panel_camara.btn_calibrar_b2_muneca.clicked.connect(
            self.calibrar_muneca_izquierda
        )
        self.botones_control_kinect_individual = {
            (1, "base"): self.panel_camara.btn_control_cintura,
            (1, "hombro"): self.panel_camara.btn_control_hombro,
            (1, "codo"): self.panel_camara.btn_control_codo,
            (1, "giro"): self.panel_camara.btn_control_muneca_giro,
            (1, "muneca"): self.panel_camara.btn_control_muneca,
            (2, "base"): self.panel_camara.btn_control_b2_cintura,
            (2, "hombro"): self.panel_camara.btn_control_b2_hombro,
            (2, "codo"): self.panel_camara.btn_control_b2_codo,
            (2, "giro"): self.panel_camara.btn_control_b2_muneca_giro,
            (2, "muneca"): self.panel_camara.btn_control_b2_muneca
        }

        for (brazo, eje), boton in self.botones_control_kinect_individual.items():
            boton.clicked.connect(
                lambda _marcado, b=brazo, e=eje, btn=boton:
                    self.cambiar_control_dual_individual(
                        b, e, btn, btn.isChecked()
                    )
            )

        self.panel_camara.btn_control_dual.clicked.connect(
            lambda _marcado: self.cambiar_control_dual(
                self.panel_camara.btn_control_dual.isChecked()
            )
        )
        self.panel_camara.btn_drivers_b1_kinect.clicked.connect(
            lambda: self.alternar_drivers_kinect(1)
        )
        self.panel_camara.btn_reiniciar_calibracion.clicked.connect(
            self.reiniciar_calibracion_dual
        )
        self.panel_camara.btn_fijar_centro_kinect.clicked.connect(
            self.fijar_centro_desde_kinect
        )
        self.panel_camara.btn_drivers_b2_kinect.clicked.connect(
            lambda: self.alternar_drivers_kinect(2)
        )
        pestana_visual_layout.addWidget(self.panel_camara)
        pestana_visual.setLayout(pestana_visual_layout)

        pestana_movimientos = QWidget()
        pestana_movimientos.setObjectName("pestanaMovimientos")
        pestana_movimientos.setMinimumSize(0, 0)
        pestana_movimientos_layout = QHBoxLayout()
        pestana_movimientos_layout.setContentsMargins(12, 12, 12, 12)
        pestana_movimientos_layout.setSpacing(14)

        secuencias_box = QGroupBox("Secuencias")
        secuencias_layout = QVBoxLayout()
        secuencias_layout.setContentsMargins(12, 16, 12, 12)
        secuencias_layout.setSpacing(10)

        self.lista_movimientos = QListWidget()
        self.lista_movimientos.setObjectName("listaSecuencias")
        self.lista_movimientos.currentTextChanged.connect(
            self.cambiar_secuencia_movimiento
        )

        self.btn_nueva_secuencia = QPushButton("Nueva secuencia")
        self.btn_nueva_secuencia.setObjectName("botonSecundario")
        self.btn_nueva_secuencia.clicked.connect(self.crear_nueva_secuencia)

        secuencias_layout.addWidget(self.lista_movimientos)
        secuencias_layout.addWidget(self.btn_nueva_secuencia)
        secuencias_box.setLayout(secuencias_layout)

        pasos_box = QGroupBox("Pasos de la secuencia")
        pasos_layout = QVBoxLayout()
        pasos_layout.setContentsMargins(12, 16, 12, 12)
        pasos_layout.setSpacing(10)

        self.lista_pasos = QListWidget()
        self.lista_pasos.setObjectName("listaPasos")

        acciones_pasos = QHBoxLayout()
        acciones_pasos.setSpacing(10)

        self.btn_guardar = QPushButton("Guardar postura actual")
        self.btn_reemplazar = QPushButton("Reemplazar paso")
        self.btn_eliminar = QPushButton("Eliminar paso")
        self.btn_subir = QPushButton("Subir")
        self.btn_bajar = QPushButton("Bajar")
        self.btn_guardar.clicked.connect(self.guardar_postura_actual)
        self.btn_reemplazar.clicked.connect(self.reemplazar_paso_actual)
        self.btn_eliminar.clicked.connect(self.eliminar_paso)
        self.btn_subir.clicked.connect(self.subir_paso)
        self.btn_bajar.clicked.connect(self.bajar_paso)

        captura_layout = QHBoxLayout()
        captura_layout.setSpacing(8)
        captura_layout.addWidget(QLabel("Actúa:"))

        self.combo_brazo_paso = QComboBox()
        self.combo_brazo_paso.addItem("Brazo 1", 1)
        self.combo_brazo_paso.addItem("Brazo 2", 2)
        self.combo_brazo_paso.addItem("Ambos", 0)
        self.combo_brazo_paso.setToolTip("Indica qué brazo se moverá en este paso.")

        captura_layout.addWidget(self.combo_brazo_paso, 1)

        velocidad_rutina_layout = QHBoxLayout()
        velocidad_rutina_layout.setSpacing(8)
        velocidad_rutina_layout.addWidget(QLabel("Velocidad de reproducción:"))
        self.slider_velocidad_rutina = QSlider(Qt.Horizontal)
        self.slider_velocidad_rutina.setObjectName("sliderArticulacion")
        self.slider_velocidad_rutina.setRange(0, 255)
        self.slider_velocidad_rutina.setValue(160)
        self.slider_velocidad_rutina.setSizePolicy(
            QSizePolicy.Expanding,
            QSizePolicy.Fixed
        )
        self.valor_velocidad_rutina = QLabel("160")
        self.valor_velocidad_rutina.setObjectName("valorArticulacion")
        self.valor_velocidad_rutina.setAlignment(Qt.AlignCenter)
        self.valor_velocidad_rutina.setFixedSize(58, 34)
        self.slider_velocidad_rutina.valueChanged.connect(
            lambda valor: self.valor_velocidad_rutina.setText(str(valor))
        )
        velocidad_rutina_layout.addWidget(self.slider_velocidad_rutina)
        velocidad_rutina_layout.addWidget(self.valor_velocidad_rutina)

        control_rutina_layout = QHBoxLayout()
        control_rutina_layout.setSpacing(8)
        self.btn_rutina_abrir = QPushButton("Abrir pinza")
        self.btn_rutina_cerrar = QPushButton("Cerrar pinza")
        self.btn_rutina_home = QPushButton("Home seleccionado")
        self.btn_rutina_fijar_centro = QPushButton("Fijar centro")
        for boton in (
            self.btn_rutina_abrir,
            self.btn_rutina_cerrar,
            self.btn_rutina_home,
            self.btn_rutina_fijar_centro
        ):
            boton.setObjectName("botonSecundario")
            boton.setMinimumWidth(0)
            boton.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

        self.btn_rutina_abrir.clicked.connect(
            lambda: self.controlar_pinza_rutina("OPEN")
        )
        self.btn_rutina_cerrar.clicked.connect(
            lambda: self.controlar_pinza_rutina("CLOSE")
        )
        self.btn_rutina_home.clicked.connect(self.centrar_brazos_rutina)
        self.btn_rutina_fijar_centro.clicked.connect(
            self.fijar_centro_brazos_rutina
        )
        self.combo_brazo_paso.currentIndexChanged.connect(
            self.actualizar_boton_fijar_centro
        )
        control_rutina_layout.addWidget(self.btn_rutina_abrir)
        control_rutina_layout.addWidget(self.btn_rutina_cerrar)
        control_rutina_layout.addWidget(self.btn_rutina_home)
        control_rutina_layout.addWidget(self.btn_rutina_fijar_centro)
        self.actualizar_boton_fijar_centro()

        ajuste_rapido_box = QGroupBox("Ajuste rápido del brazo seleccionado")
        ajuste_rapido_layout = QGridLayout()
        ajuste_rapido_layout.setSpacing(6)
        for columna, (motor, etiqueta) in enumerate(
            (("M1", "Base"), ("M2", "Hombro"), ("M3", "Codo"),
             ("M4", "Giro muñeca"), ("M5", "Muñeca"))
        ):
            etiqueta_motor = QLabel(etiqueta)
            etiqueta_motor.setAlignment(Qt.AlignCenter)
            boton_menos = QPushButton(f"{motor} -")
            boton_mas = QPushButton(f"{motor} +")
            for boton in (boton_menos, boton_mas):
                boton.setObjectName("botonSecundario")
                boton.setMinimumWidth(0)
                boton.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

            boton_menos.clicked.connect(
                lambda _, motor=motor: self.mover_motor_rutina(motor, -1)
            )
            boton_mas.clicked.connect(
                lambda _, motor=motor: self.mover_motor_rutina(motor, 1)
            )
            ajuste_rapido_layout.addWidget(etiqueta_motor, 0, columna)
            ajuste_rapido_layout.addWidget(boton_menos, 1, columna)
            ajuste_rapido_layout.addWidget(boton_mas, 2, columna)

        ajuste_rapido_box.setLayout(ajuste_rapido_layout)

        for boton in (
            self.btn_guardar,
            self.btn_reemplazar,
            self.btn_eliminar,
            self.btn_subir,
            self.btn_bajar
        ):
            boton.setObjectName("botonSecundario")
            boton.setMinimumWidth(0)
            boton.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            acciones_pasos.addWidget(boton)

        pasos_layout.addLayout(captura_layout)
        pasos_layout.addLayout(velocidad_rutina_layout)
        pasos_layout.addLayout(control_rutina_layout)
        pasos_layout.addWidget(ajuste_rapido_box)
        pasos_layout.addWidget(self.lista_pasos, 1)
        pasos_layout.addLayout(acciones_pasos)
        pasos_box.setLayout(pasos_layout)

        ejecucion_box = QGroupBox("Ejecución")
        ejecucion_layout = QVBoxLayout()
        ejecucion_layout.setContentsMargins(12, 16, 12, 12)
        ejecucion_layout.setSpacing(12)

        self.btn_ejecutar = QPushButton("Reproducir")
        self.btn_pausar = QPushButton("Pausar")
        self.btn_bucle = QPushButton("Bucle OFF")
        self.btn_stop = QPushButton("Detener secuencia")
        self.btn_stop_logo = QPushButton()
        self.btn_importar = QPushButton("Importar")
        self.btn_exportar = QPushButton("Exportar")
        self.btn_rutina_drivers_b1 = QPushButton("B1 Drivers OFF")
        self.btn_rutina_drivers_b2 = QPushButton("B2 Drivers OFF")
        self.btn_ejecutar.clicked.connect(self.reproducir_secuencia)
        self.btn_pausar.clicked.connect(self.pausar_o_continuar_secuencia)
        self.btn_bucle.setCheckable(True)
        self.btn_bucle.toggled.connect(self.cambiar_bucle_secuencia)
        self.btn_stop.clicked.connect(lambda: self.detener_secuencia())
        self.btn_stop_logo.clicked.connect(self.activar_parada_emergencia)
        self.btn_importar.clicked.connect(self.importar_secuencias)
        self.btn_exportar.clicked.connect(self.exportar_secuencias)
        self.btn_rutina_drivers_b1.clicked.connect(
            lambda: self.alternar_drivers_kinect(1)
        )
        self.btn_rutina_drivers_b2.clicked.connect(
            lambda: self.alternar_drivers_kinect(2)
        )

        self.btn_ejecutar.setObjectName("botonPrincipal")
        self.btn_bucle.setObjectName("botonSecundario")
        self.btn_stop.setObjectName("botonStop")
        self.btn_stop_logo.setObjectName("botonStopLogo")
        self.btn_stop_logo.setToolTip("Parada de emergencia")
        self.btn_stop_logo.setAccessibleName("Parada de emergencia")
        ruta_stop_logo = (
            Path(__file__).resolve().parent / "assets" / "emergency_stop.png"
        )
        self.pixmap_stop_emergencia = QPixmap(str(ruta_stop_logo))
        if not self.pixmap_stop_emergencia.isNull():
            self.btn_stop_logo.setIcon(QIcon(self.pixmap_stop_emergencia))
        else:
            self.btn_stop_logo.setText("PARADA DE\nEMERGENCIA")
        self.btn_stop_logo.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Fixed)
        self.btn_rutina_drivers_b1.setObjectName("botonSecundario")
        self.btn_rutina_drivers_b2.setObjectName("botonSecundario")

        for boton in (
            self.btn_ejecutar,
            self.btn_pausar,
            self.btn_bucle,
            self.btn_stop,
            self.btn_importar,
            self.btn_exportar,
            self.btn_rutina_drivers_b1,
            self.btn_rutina_drivers_b2
        ):
            boton.setMinimumWidth(0)
            boton.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

        ejecucion_layout.addWidget(self.btn_ejecutar)
        ejecucion_layout.addWidget(self.btn_pausar)
        ejecucion_layout.addWidget(self.btn_bucle)
        ejecucion_layout.addWidget(self.btn_stop)
        ejecucion_layout.addWidget(self.btn_stop_logo, 0, Qt.AlignHCenter)
        ejecucion_layout.addStretch()

        archivo_layout = QHBoxLayout()
        archivo_layout.setSpacing(10)
        archivo_layout.addWidget(self.btn_importar)
        archivo_layout.addWidget(self.btn_exportar)
        ejecucion_layout.addLayout(archivo_layout)

        drivers_rutina_layout = QHBoxLayout()
        drivers_rutina_layout.setSpacing(10)
        drivers_rutina_layout.addWidget(self.btn_rutina_drivers_b1)
        drivers_rutina_layout.addWidget(self.btn_rutina_drivers_b2)
        ejecucion_layout.addLayout(drivers_rutina_layout)

        ejecucion_box.setLayout(ejecucion_layout)

        pestana_movimientos_layout.addWidget(secuencias_box, 2)
        pestana_movimientos_layout.addWidget(pasos_box, 5)
        pestana_movimientos_layout.addWidget(ejecucion_box, 2)
        pestana_movimientos.setLayout(pestana_movimientos_layout)

        pestana_esp32 = QWidget()
        pestana_esp32.setObjectName("pestanaESP32")
        pestana_esp32.setMinimumSize(0, 0)
        pestana_esp32_layout = QHBoxLayout()
        pestana_esp32_layout.setContentsMargins(12, 12, 12, 12)
        pestana_esp32_layout.setSpacing(14)

        conexion_esp_box = QGroupBox("Conexión ESP32")
        conexion_esp_layout = QVBoxLayout()
        conexion_esp_layout.setContentsMargins(12, 16, 12, 12)
        conexion_esp_layout.setSpacing(10)

        self.estado_esp32 = QLabel("Brazo 1: Desconectada")
        self.estado_esp32.setObjectName("estadoSecuencia")
        self.estado_esp32.setWordWrap(True)

        self.combo_puertos_esp32 = QComboBox()
        self.combo_puertos_esp32.setObjectName("comboPuerto")

        self.btn_buscar_puertos = QPushButton("Buscar puertos")
        self.btn_conectar_esp32 = QPushButton("Conectar ESP32")
        self.btn_desconectar_esp32 = QPushButton("Desconectar")
        self.btn_desconectar_esp32.setEnabled(False)

        self.btn_buscar_puertos.setObjectName("botonSecundario")
        self.btn_conectar_esp32.setObjectName("botonPrincipal")
        self.btn_desconectar_esp32.setObjectName("botonSecundario")

        self.btn_buscar_puertos.clicked.connect(self.buscar_puertos_esp32)
        self.btn_conectar_esp32.clicked.connect(self.conectar_esp32)
        self.btn_desconectar_esp32.clicked.connect(self.desconectar_esp32)

        self.estado_esp32_2 = QLabel("Brazo 2: Desconectada")
        self.estado_esp32_2.setObjectName("estadoSecuencia")
        self.estado_esp32_2.setWordWrap(True)

        self.combo_puertos_esp32_2 = QComboBox()
        self.combo_puertos_esp32_2.setObjectName("comboPuerto")

        self.btn_conectar_esp32_2 = QPushButton("Conectar Brazo 2")
        self.btn_desconectar_esp32_2 = QPushButton("Desconectar")
        self.btn_desconectar_esp32_2.setEnabled(False)

        self.btn_conectar_esp32_2.setObjectName("botonPrincipal")
        self.btn_desconectar_esp32_2.setObjectName("botonSecundario")

        self.btn_conectar_esp32_2.clicked.connect(self.conectar_esp32_brazo2)
        self.btn_desconectar_esp32_2.clicked.connect(self.desconectar_esp32_brazo2)

        conexion_esp_layout.addWidget(self.estado_esp32)
        conexion_esp_layout.addWidget(self.combo_puertos_esp32)
        conexion_esp_layout.addWidget(self.btn_conectar_esp32)
        conexion_esp_layout.addWidget(self.btn_desconectar_esp32)
        conexion_esp_layout.addSpacing(8)
        conexion_esp_layout.addWidget(self.estado_esp32_2)
        conexion_esp_layout.addWidget(self.combo_puertos_esp32_2)
        conexion_esp_layout.addWidget(self.btn_conectar_esp32_2)
        conexion_esp_layout.addWidget(self.btn_desconectar_esp32_2)
        conexion_esp_layout.addSpacing(8)
        conexion_esp_layout.addWidget(self.btn_buscar_puertos)
        conexion_esp_layout.addStretch()
        conexion_esp_box.setLayout(conexion_esp_layout)

        pruebas_esp_box = QGroupBox("Pruebas de motores")
        pruebas_esp_layout = QVBoxLayout()
        pruebas_esp_layout.setContentsMargins(12, 16, 12, 12)
        pruebas_esp_layout.setSpacing(12)

        comandos_grid = QGridLayout()
        comandos_grid.setSpacing(10)

        seleccion_brazo_layout = QHBoxLayout()
        seleccion_brazo_layout.setSpacing(10)

        self.label_brazo_esp32 = QLabel("Controlar")
        self.label_brazo_esp32.setObjectName("etiquetaServo")
        self.label_brazo_esp32.setAlignment(Qt.AlignCenter)
        self.label_brazo_esp32.setFixedSize(90, 34)

        self.combo_brazo_esp32 = QComboBox()
        self.combo_brazo_esp32.setObjectName("comboPuerto")
        self.combo_brazo_esp32.addItem("Brazo 1", 1)
        self.combo_brazo_esp32.addItem("Brazo 2", 2)
        self.combo_brazo_esp32.currentIndexChanged.connect(
            lambda _: self.actualizar_botones_estado_esp32()
        )

        seleccion_brazo_layout.addWidget(self.label_brazo_esp32)
        seleccion_brazo_layout.addWidget(self.combo_brazo_esp32, 1)

        velocidad_layout = QHBoxLayout()
        velocidad_layout.setSpacing(10)

        self.velocidad_label_esp32 = QLabel("Velocidad")
        self.velocidad_label_esp32.setObjectName("etiquetaServo")
        self.velocidad_label_esp32.setAlignment(Qt.AlignCenter)
        self.velocidad_label_esp32.setFixedSize(90, 34)

        self.slider_velocidad_m1 = QSlider(Qt.Horizontal)
        self.slider_velocidad_m1.setObjectName("sliderArticulacion")
        self.slider_velocidad_m1.setMinimum(0)
        self.slider_velocidad_m1.setMaximum(255)
        self.slider_velocidad_m1.setValue(160)
        self.slider_velocidad_m1.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

        self.valor_velocidad_m1 = QLabel("160")
        self.valor_velocidad_m1.setObjectName("valorArticulacion")
        self.valor_velocidad_m1.setAlignment(Qt.AlignCenter)
        self.valor_velocidad_m1.setFixedSize(58, 34)
        self.slider_velocidad_m1.valueChanged.connect(
            lambda valor: self.valor_velocidad_m1.setText(str(valor))
        )
        self.slider_velocidad_rutina.setValue(self.slider_velocidad_m1.value())
        self.slider_velocidad_rutina.valueChanged.connect(
            self.slider_velocidad_m1.setValue
        )
        self.slider_velocidad_m1.valueChanged.connect(
            self.slider_velocidad_rutina.setValue
        )

        velocidad_layout.addWidget(self.velocidad_label_esp32)
        velocidad_layout.addWidget(self.slider_velocidad_m1)
        velocidad_layout.addWidget(self.valor_velocidad_m1)

        comandos = [
            ("PING", "PING"),
            ("Fijar centro", "ZERO"),
            ("Ir a 0°", "HOME0"),
            ("Ver posición", "POS"),
            ("Motor 1 +", "M1+"),
            ("Motor 1 -", "M1-"),
            ("Motor 2 +", "M2+"),
            ("Motor 2 -", "M2-"),
            ("Motor 3 +", "M3+"),
            ("Motor 3 -", "M3-"),
            ("Giro codo +", "M4+"),
            ("Giro codo -", "M4-"),
            ("Motor 5 +", "M5+"),
            ("Motor 5 -", "M5-"),
            ("STOP", "STOP")
        ]

        for indice, (texto, comando) in enumerate(comandos):
            boton = QPushButton(texto)
            boton.setObjectName("botonStop" if comando == "STOP" else "botonSecundario")
            boton.clicked.connect(
                lambda _, cmd=comando: self.enviar_comando_rapido_esp32(cmd)
            )
            comandos_grid.addWidget(boton, indice // 2, indice % 2)

        estados_grid = QGridLayout()
        estados_grid.setSpacing(10)
        self.btn_toggle_drivers = self.crear_boton_estado_esp32("drivers")
        self.btn_toggle_enable = self.crear_boton_estado_esp32("enable")
        self.btn_toggle_rele1 = self.crear_boton_estado_esp32("rele1")
        self.btn_toggle_rele2 = self.crear_boton_estado_esp32("rele2")
        self.btn_toggle_pinza = self.crear_boton_estado_esp32("pinza")

        estados_grid.addWidget(self.btn_toggle_drivers, 0, 0)
        estados_grid.addWidget(self.btn_toggle_enable, 0, 1)
        estados_grid.addWidget(self.btn_toggle_rele1, 1, 0)
        estados_grid.addWidget(self.btn_toggle_rele2, 1, 1)
        estados_grid.addWidget(self.btn_toggle_pinza, 2, 0, 1, 2)

        envio_manual_layout = QHBoxLayout()
        envio_manual_layout.setSpacing(10)

        self.entrada_comando_esp32 = QLineEdit()
        self.entrada_comando_esp32.setObjectName("entradaComando")
        self.entrada_comando_esp32.setPlaceholderText("Comando manual, por ejemplo: M1+")
        self.entrada_comando_esp32.returnPressed.connect(
            self.enviar_comando_manual_esp32
        )

        self.btn_enviar_esp32 = QPushButton("Enviar")
        self.btn_enviar_esp32.setObjectName("botonPrincipal")
        self.btn_enviar_esp32.setMinimumWidth(0)
        self.btn_enviar_esp32.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.btn_enviar_esp32.clicked.connect(self.enviar_comando_manual_esp32)

        self.btn_limpiar_log_esp32 = QPushButton("Limpiar")
        self.btn_limpiar_log_esp32.setObjectName("botonSecundario")
        self.btn_limpiar_log_esp32.setMinimumWidth(0)
        self.btn_limpiar_log_esp32.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.btn_limpiar_log_esp32.clicked.connect(self.limpiar_log_esp32)

        envio_manual_layout.addWidget(self.entrada_comando_esp32, 4)
        envio_manual_layout.addWidget(self.btn_enviar_esp32, 1)
        envio_manual_layout.addWidget(self.btn_limpiar_log_esp32, 1)

        self.log_esp32 = QTextEdit()
        self.log_esp32.setObjectName("logESP32")
        self.log_esp32.setReadOnly(True)
        self.log_esp32.setPlaceholderText("Registro de comunicación con ESP32")

        pruebas_esp_layout.addLayout(seleccion_brazo_layout)
        pruebas_esp_layout.addLayout(velocidad_layout)
        pruebas_esp_layout.addLayout(comandos_grid)
        pruebas_esp_layout.addLayout(estados_grid)
        pruebas_esp_layout.addLayout(envio_manual_layout)
        pruebas_esp_layout.addWidget(self.log_esp32, 1)
        pruebas_esp_box.setLayout(pruebas_esp_layout)

        pestana_esp32_layout.addWidget(conexion_esp_box, 2)
        pestana_esp32_layout.addWidget(pruebas_esp_box, 5)
        pestana_esp32.setLayout(pestana_esp32_layout)

        self.pestana_manual = QWidget()
        self.pestana_manual.setObjectName("pestanaManual")
        self.pestana_manual.setMinimumSize(0, 0)
        pestana_manual_layout = QVBoxLayout()
        pestana_manual_layout.setSpacing(18)
        pestana_manual_layout.setContentsMargins(12, 12, 12, 12)

        acciones_manual_layout = QHBoxLayout()
        acciones_manual_layout.setSpacing(10)
        self.btn_manual_guardar = QPushButton("Guardar paso")
        self.btn_manual_reemplazar = QPushButton("Reemplazar paso")
        self.btn_manual_posicion = QPushButton("Actualizar posición")
        self.btn_manual_cero = QPushButton("Ir a 0°")
        self.btn_manual_guardar.clicked.connect(self.guardar_postura_actual)
        self.btn_manual_reemplazar.clicked.connect(self.reemplazar_paso_actual)
        self.btn_manual_posicion.clicked.connect(lambda: self.enviar_comando_esp32_activa("POS"))
        self.btn_manual_cero.clicked.connect(self.enviar_motores_a_cero)

        for boton in (
            self.btn_manual_guardar,
            self.btn_manual_reemplazar,
            self.btn_manual_posicion,
            self.btn_manual_cero
        ):
            boton.setObjectName("botonSecundario")
            boton.setMinimumWidth(0)
            boton.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            acciones_manual_layout.addWidget(boton)

        brazos_manual_layout = QHBoxLayout()
        brazos_manual_layout.setSpacing(18)

        self.brazo_izquierdo = PanelBrazo("Brazo Derecho", brazo=1)
        self.brazo_derecho = PanelBrazo("Brazo Izquierdo", brazo=2)
        self.ultimo_comando_j1 = None
        self.ultimo_comando_manual_articulacion = {}

        for articulacion, slider in self.brazo_izquierdo.sliders.items():
            slider.valueChanged.connect(
                lambda valor, eje=articulacion: self.controlar_articulacion_manual(
                    eje, valor, 1
                )
            )

        for articulacion, slider in self.brazo_derecho.sliders.items():
            slider.valueChanged.connect(
                lambda valor, eje=articulacion: self.controlar_articulacion_manual(
                    eje, valor, 2
                )
            )

        self.brazo_izquierdo.servo_btn.clicked.connect(
            lambda: self.controlar_pinza_manual(1, self.brazo_izquierdo.servo_btn)
        )
        self.brazo_derecho.servo_btn.clicked.connect(
            lambda: self.controlar_pinza_manual(2, self.brazo_derecho.servo_btn)
        )

        brazos_manual_layout.addWidget(self.brazo_izquierdo, 1)
        brazos_manual_layout.addWidget(self.brazo_derecho, 1)
        pestana_manual_layout.addLayout(acciones_manual_layout)
        pestana_manual_layout.addLayout(brazos_manual_layout, 1)
        self.pestana_manual.setLayout(pestana_manual_layout)
        self.sincronizar_control_manual_desde_posiciones()
        self.actualizar_botones_estado_esp32()

        self.pestanas.addTab(
            self.crear_area_desplazable(pestana_visual),
            "Kinect"
        )
        self.pestanas.addTab(
            self.crear_area_desplazable(pestana_movimientos),
            "Movimientos"
        )
        self.pestanas.addTab(
            self.crear_area_desplazable(self.pestana_manual),
            "Control manual"
        )
        self.pestanas.addTab(
            self.crear_area_desplazable(pestana_esp32),
            "ESP32"
        )
        self.pestanas.currentChanged.connect(self.gestionar_cambio_vista_kinect)

        layout_principal.addWidget(self.pestanas, 1)

        contenedor.setLayout(layout_principal)
        self.setCentralWidget(contenedor)

        self.interfaz_lista = True
        self.aplicar_densidad_adaptativa(forzar=True)
        self.actualizar_estado_raspberry()
        self.actualizar_estado_kinect(False, "Esperando datos de laptop")
        self.actualizar_estado_esp32_superior(
            "desconectada",
            "ESP32 aún no conectada."
        )
        self.actualizar_estado_esp32_superior(
            "desconectada",
            "ESP32 del segundo brazo aún no conectada.",
            brazo=2
        )
        self.inicializar_secuencias_movimientos()
        self.buscar_puertos_esp32()

    def gestionar_cambio_vista_kinect(self, indice):
        """Cancela solo capturas temporales al salir de la vista Kinect."""
        if indice != 0:
            self.reset_estado_calibracion(
                1, "B1: calibración cancelada al salir de Kinect"
            )
            self.reset_estado_calibracion(
                2, "B2: calibración cancelada al salir de Kinect"
            )
        else:
            # Si una vista anterior dejó un estado temporal incompleto, la
            # entrada a Kinect siempre comienza en IDLE. Los valores ya
            # guardados no se modifican.
            self.reset_estado_calibracion(1)
            self.reset_estado_calibracion(2)

    def cancelar_calibraciones_por_salida_kinect(self):
        self.reset_estado_calibracion(
            1, "B1: calibración cancelada al detener Kinect"
        )
        self.reset_estado_calibracion(
            2, "B2: calibración cancelada al detener Kinect"
        )

    def registrar_transicion_calibracion(self, brazo, mensaje):
        self.registrar_esp32(f"[CAL B{brazo}] {mensaje}")

    def reset_estado_calibracion(self, brazo, mensaje=None, registrar=True):
        """Deja una calibración temporal en IDLE sin borrar valores guardados."""
        if brazo == 1:
            activa = self.calibracion_b1_activa
            self.timer_calibracion_b1_preparacion.stop()
            self.timer_calibracion_b1_captura.stop()
            self.calibracion_b1_activa = None
        else:
            activa = self.calibracion_b2_activa
            self.timer_calibracion_b2_preparacion.stop()
            self.timer_calibracion_b2_captura.stop()
            self.calibracion_b2_activa = None

        if activa is not None:
            estado_anterior = activa.get("estado", "IDLE")
            activa["estado"] = "IDLE"
            activa["inicio_estado"] = None
            activa["muestras"].clear()
            if registrar:
                self.registrar_transicion_calibracion(
                    brazo,
                    f"{estado_anterior} -> IDLE"
                )

        if mensaje:
            if brazo == 1:
                self.mostrar_estado_calibracion_b1(mensaje)
            else:
                self.mostrar_estado_calibracion_b2(mensaje)

    def supervisar_tiempos_calibracion(self):
        ahora = time.monotonic()
        configuraciones = (
            (
                1,
                self.calibracion_b1_activa,
                KINECT_PREPARACION_CALIBRACION_DERECHO_S,
                KINECT_CAPTURA_CALIBRACION_DERECHO_S,
            ),
            (
                2,
                self.calibracion_b2_activa,
                KINECT_PREPARACION_CALIBRACION_IZQUIERDO_S,
                KINECT_CAPTURA_CALIBRACION_IZQUIERDO_S,
            ),
        )
        for brazo, activa, preparacion, captura in configuraciones:
            if activa is None or activa.get("inicio_estado") is None:
                continue
            limite = preparacion if activa["estado"] == "PREPARANDO" else captura
            if ahora - activa["inicio_estado"] <= limite + KINECT_MARGEN_TIMEOUT_CALIBRACION_S:
                continue
            self.registrar_transicion_calibracion(
                brazo,
                f"{activa['estado']} excedió timeout de seguridad"
            )
            self.reset_estado_calibracion(
                brazo,
                f"CALIBRACIÓN FALLIDA - TIMEOUT B{brazo}"
            )

    def crear_estado_dual(self, brazo, lado, etiqueta):
        return {
            "brazo": brazo,
            "lado": lado,
            "etiqueta": etiqueta,
            "mediciones": {},
            "centros": {},
            "diagnostico": {},
            "ultimo_diagnostico": 0.0,
            "muestras": {
                "base": [],
                "codo": [],
                "hombro": [],
                "muneca": [],
                "giro": []
            },
            "objetivos": {
                "base": 0.0,
                "codo": 0.0,
                "hombro": 0.0,
                "muneca": 0.0,
                "giro": 0.0
            },
            "ultimo_objetivo": {
                "base": None,
                "codo": None,
                "hombro": None,
                "muneca": None,
                "giro": None
            },
            "ultimo_error": {
                "base": None,
                "codo": None,
                "hombro": None
            },
            "ultimo_tiempo": {
                "base": None,
                "codo": None,
                "hombro": None
            },
            "velocidad": {
                "base": 40.0,
                "codo": 40.0,
                "hombro": 30.0,
                "muneca": 35.0,
                "giro": 35.0
            },
            "ultimo_rapido": {
                "base": 0.0,
                "codo": 0.0,
                "hombro": 0.0
            },
            "ultimo_comando": {},
            "ultimo_envio": {},
            "ultima_valida": 0.0,
            "mano_candidata": None,
            "repeticiones_mano": 0,
            "ultimo_gripper": None,
            "ultimo_envio_gripper": 0.0
        }
    def crear_area_desplazable(self, contenido):
        area = QScrollArea()
        area.setWidgetResizable(True)
        area.setFrameShape(QFrame.NoFrame)
        area.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        area.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        area.setMinimumSize(0, 0)
        area.setWidget(contenido)
        return area

    def inicializar_secuencias_movimientos(self):
        self.secuencias_movimientos = {
            "Rutina de prueba": [],
            "Toma y entrega": [],
            "Calibración inicial": [],
            "Saludo Sucre": []
        }
        self.secuencia_actual = "Rutina de prueba"
        self.refrescar_lista_secuencias()

    def refrescar_lista_secuencias(self):
        self.lista_movimientos.blockSignals(True)
        self.lista_movimientos.clear()

        for nombre in self.secuencias_movimientos:
            self.lista_movimientos.addItem(nombre)

        fila = max(0, list(self.secuencias_movimientos).index(self.secuencia_actual))
        self.lista_movimientos.setCurrentRow(fila)
        self.lista_movimientos.blockSignals(False)
        self.refrescar_lista_pasos()

    def cambiar_secuencia_movimiento(self, nombre):
        if not nombre or nombre not in self.secuencias_movimientos:
            return

        self.secuencia_actual = nombre
        self.detener_secuencia(enviar_stop=False)
        self.refrescar_lista_pasos()

    def refrescar_lista_pasos(self):
        self.lista_pasos.clear()
        pasos = self.obtener_pasos_actuales()

        if not pasos:
            self.lista_pasos.addItem("Sin pasos guardados. Use Guardar postura actual.")
            self.lista_pasos.setEnabled(False)
            return

        self.lista_pasos.setEnabled(True)

        for indice, paso in enumerate(pasos, start=1):
            self.lista_pasos.addItem(self.texto_paso(indice, paso))

    def obtener_pasos_actuales(self):
        return self.secuencias_movimientos.setdefault(self.secuencia_actual, [])

    def texto_paso(self, indice, paso):
        acciones = paso.get("acciones")

        if isinstance(acciones, dict):
            actores = []
            for clave in sorted(acciones, key=lambda valor: int(valor)):
                accion = acciones[clave]
                pinza = accion.get("pinza", "KEEP")
                pinza_texto = {
                    "OPEN": "abrir",
                    "CLOSE": "cerrar",
                    "KEEP": "mantener"
                }.get(pinza, "mantener")
                actores.append(f"B{clave} pinza {pinza_texto}")

            duracion = paso.get("duracion", 1.0)
            velocidad = paso.get("velocidad", self.slider_velocidad_m1.value())
            return (
                f"Paso {indice}   "
                f"{' + '.join(actores)}   "
                f"{float(duracion):.1f}s   V{velocidad}"
            )

        posiciones = paso.get("posiciones", {})
        pinza = "abierta" if paso.get("pinza") == "OPEN" else "cerrada"
        duracion = paso.get("duracion", 1.0)
        velocidad = paso.get("velocidad", self.slider_velocidad_m1.value())
        return (
            f"Paso {indice}   "
            f"M1 {posiciones.get('M1', 0):+d}  "
            f"M2 {posiciones.get('M2', 0):+d}  "
            f"M3 {posiciones.get('M3', 0):+d}  "
            f"M4 {posiciones.get('M4', 0):+d}  "
            f"M5 {posiciones.get('M5', 0):+d}   "
            f"Pinza {pinza}   {duracion:.1f}s   V{velocidad}"
        )

    def crear_nueva_secuencia(self):
        nombre, aceptado = QInputDialog.getText(
            self,
            "Nueva secuencia",
            "Nombre de la secuencia:"
        )

        nombre = nombre.strip()

        if not aceptado or not nombre:
            return

        if nombre in self.secuencias_movimientos:
            QMessageBox.information(
                self,
                "Secuencia existente",
                "Ya existe una secuencia con ese nombre."
            )
            return

        self.secuencias_movimientos[nombre] = []
        self.secuencia_actual = nombre
        self.refrescar_lista_secuencias()

    def guardar_postura_actual(self):
        seleccion = self.combo_brazo_paso.currentData()
        brazos = [1, 2] if seleccion == 0 else [int(seleccion)]

        if 1 in brazos and (self.esp32_serial is None or not self.esp32_serial.is_open):
            self.registrar_esp32("Conecte la ESP32 del brazo 1 antes de guardar.")
            return

        if 2 in brazos and (self.esp32_serial_2 is None or not self.esp32_serial_2.is_open):
            self.registrar_esp32("Conecte la ESP32 del brazo 2 antes de guardar.")
            return

        self.esperando_posicion_para_guardar = True
        self.brazos_posicion_para_guardar = set(brazos)
        self.brazos_captura_paso = list(brazos)

        if 1 in brazos:
            self.enviar_comando_esp32("POS")
        if 2 in brazos:
            self.enviar_comando_esp32_brazo2("POS")

        texto_brazos = " y ".join(f"B{brazo}" for brazo in brazos)
        self.registrar_esp32(
            f"Esperando posición actual de {texto_brazos} para guardar paso..."
        )

    def brazos_seleccionados_rutina(self):
        seleccion = self.combo_brazo_paso.currentData()
        return [1, 2] if seleccion == 0 else [int(seleccion)]

    def actualizar_boton_fijar_centro(self, _indice=None):
        if not hasattr(self, "btn_rutina_fijar_centro"):
            return

        brazos = self.brazos_seleccionados_rutina()
        centro_fijado = all(
            self.centro_fijado_rutina.get(brazo, False)
            for brazo in brazos
        )
        confirmando = any(
            brazo in self.centros_pendientes_rutina
            for brazo in brazos
        )
        self.btn_rutina_fijar_centro.setProperty(
            "centroFijado",
            centro_fijado
        )
        self.btn_rutina_fijar_centro.setText(
            "Centro fijado ✓"
            if centro_fijado
            else "Confirmando centro…" if confirmando else "Fijar centro"
        )
        self.btn_rutina_fijar_centro.setToolTip(
            "La referencia central está fijada para el brazo seleccionado."
            if centro_fijado
            else (
                "Esperando confirmación de la ESP32."
                if confirmando
                else "Define la postura física actual como centro lógico (0°)."
            )
        )
        self.btn_rutina_fijar_centro.style().unpolish(
            self.btn_rutina_fijar_centro
        )
        self.btn_rutina_fijar_centro.style().polish(
            self.btn_rutina_fijar_centro
        )

    def marcar_centro_rutina(self, brazo, fijado):
        brazo = int(brazo)
        self.centros_pendientes_rutina.discard(brazo)
        self.centro_fijado_rutina[brazo] = bool(fijado)
        self.actualizar_boton_fijar_centro()

    def fijar_centro_desde_kinect(self):
        """Fija el centro de ambos brazos desde la pestaña Kinect."""
        self.fijar_centro_brazos_rutina(brazos=(1, 2))

    def fijar_centro_brazos_rutina(self, brazos=None):
        brazos_solicitados = []
        brazos_objetivo = (
            list(brazos)
            if brazos is not None
            else self.brazos_seleccionados_rutina()
        )

        for brazo in brazos_objetivo:
            if not self.esp32_brazo_disponible(brazo):
                self.registrar_esp32(
                    f"Conecte la ESP32 del brazo {brazo} antes de fijar el centro."
                )
                continue

            if brazo == 1:
                self.enviar_comando_esp32(
                    "ZERO",
                    leer_respuesta=False
                )
            else:
                self.enviar_comando_esp32_brazo2("ZERO")

            if brazo in self.centros_pendientes_rutina:
                brazos_solicitados.append(f"B{brazo}")

        if brazos_solicitados:
            self.registrar_esp32(
                "Esperando confirmación de centro de "
                + " y ".join(brazos_solicitados)
                + "."
            )

    def mostrar_aviso_centro_no_fijado(self, brazos, operacion="reproduccion"):
        brazos = sorted(brazos)
        referencia = (
            f"del brazo {brazos[0]}"
            if len(brazos) == 1
            else "de los brazos " + " y ".join(str(brazo) for brazo in brazos)
        )
        dialogo = QMessageBox(self)
        dialogo.setWindowTitle("Centro de referencia no fijado")
        dialogo.setIcon(QMessageBox.Warning)
        es_home = operacion == "home"
        dialogo.setText(
            "No se puede ejecutar Home de forma segura."
            if es_home
            else "No se puede iniciar la reproducción de forma segura."
        )
        dialogo.setInformativeText(
            f"Coloque los ejes {referencia} en su posición central verificada "
            "y pulse «Fijar centro» antes de "
            + ("enviar el brazo a Home." if es_home else "reproducir la secuencia.")
            + "\n\n"
            "Esto evita ejecutar movimientos desde una referencia incorrecta."
        )
        dialogo.setStandardButtons(QMessageBox.Ok)
        dialogo.setStyleSheet("""
            QMessageBox {
                background-color: #fff8f8;
                border: 3px solid #c62828;
            }
            QMessageBox QLabel {
                color: #6b1111;
                font-size: 14px;
            }
            QMessageBox QPushButton {
                background-color: #c62828;
                color: white;
                border-radius: 8px;
                padding: 7px 22px;
                min-width: 80px;
            }
            QMessageBox QPushButton:hover {
                background-color: #a91f1f;
            }
        """)
        dialogo.exec()

    def controlar_pinza_rutina(self, estado):
        for brazo in self.brazos_seleccionados_rutina():
            if brazo == 1:
                if self.esp32_serial is None or not self.esp32_serial.is_open:
                    self.registrar_esp32("Conecte la ESP32 del brazo 1.")
                    continue

                self.enviar_comando_esp32(
                    f"GRIP {'OPEN' if estado == 'OPEN' else 'CLOSE'}",
                    leer_respuesta=False
                )
                self.pinza_actual = estado
            else:
                if self.esp32_serial_2 is None or not self.esp32_serial_2.is_open:
                    self.registrar_esp32("Conecte la ESP32 del brazo 2.")
                    continue

                self.enviar_comando_esp32_brazo2(
                    f"GRIP {'OPEN' if estado == 'OPEN' else 'CLOSE'}",
                    registrar_envio=True
                )
                self.pinza_actual_2 = estado

        self.sincronizar_control_manual_desde_posiciones()

    def controlar_pinza_manual(self, brazo, boton):
        estado = "CLOSE" if boton.isChecked() else "OPEN"

        if brazo == 1:
            self.pinza_actual = estado
            self.enviar_comando_esp32(
                f"GRIP {estado}",
                leer_respuesta=False
            )
        else:
            self.pinza_actual_2 = estado
            self.enviar_comando_esp32_brazo2(
                f"GRIP {estado}",
                registrar_envio=True
            )

        self.sincronizar_control_manual_desde_posiciones()

    def mover_motor_rutina(self, motor, signo):
        for brazo in self.brazos_seleccionados_rutina():
            if brazo == 1:
                self.enviar_movimiento_relativo_esp32(motor, signo)
            else:
                self.enviar_movimiento_relativo_esp32_brazo2(motor, signo)

        self.sincronizar_control_manual_desde_posiciones()

    def centrar_brazos_rutina(self):
        brazos = self.brazos_seleccionados_rutina()
        brazos_sin_centro = [
            brazo for brazo in brazos
            if not self.centro_fijado_rutina.get(brazo, False)
        ]
        if brazos_sin_centro:
            self.registrar_esp32(
                "Home bloqueado: falta fijar el centro de "
                + ", ".join(f"B{brazo}" for brazo in brazos_sin_centro)
                + "."
            )
            self.mostrar_aviso_centro_no_fijado(
                brazos_sin_centro,
                operacion="home"
            )
            return

        comandos = (
            ("GOTO", "M1"),
            ("GOTO2", "M2"),
            ("GOTO3", "M3"),
            ("GOTO4", "M4"),
            ("GOTO5", "M5")
        )

        for brazo in brazos:
            serial_abierto = (
                self.esp32_serial is not None and self.esp32_serial.is_open
                if brazo == 1
                else self.esp32_serial_2 is not None and self.esp32_serial_2.is_open
            )

            if not serial_abierto:
                self.registrar_esp32(f"Conecte la ESP32 del brazo {brazo}.")
                continue

            enviar = (
                self.enviar_comando_esp32
                if brazo == 1
                else self.enviar_comando_esp32_brazo2
            )
            posiciones = self.posiciones_esp32 if brazo == 1 else self.posiciones_esp32_2

            for comando, motor in comandos:
                velocidad = self.velocidad_eje(comando, brazo)
                mensaje = f"{comando} 0 {velocidad}"
                es_ultimo_eje = motor == comandos[-1][0]
                if brazo == 1:
                    enviar(mensaje, leer_respuesta=False, flush=es_ultimo_eje)
                else:
                    enviar(mensaje, registrar_envio=False, flush=es_ultimo_eje)
                posiciones[motor] = 0

        self.sincronizar_control_manual_desde_posiciones()
        self.registrar_esp32("Centrado solicitado para el brazo seleccionado.")

    def guardar_paso_desde_posicion_actual(self):
        duracion, aceptado = QInputDialog.getDouble(
            self,
            "Duración del paso",
            "Tiempo de espera para este paso (segundos):",
            1.0,
            0.1,
            30.0,
            1
        )

        if not aceptado:
            self.fila_reemplazo_pendiente = None
            return

        acciones = {}

        for brazo in self.brazos_captura_paso or [1]:
            posiciones = (
                self.posiciones_esp32
                if brazo == 1
                else self.posiciones_esp32_2
            )
            pinza_actual = self.pinza_actual if brazo == 1 else self.pinza_actual_2
            acciones[str(brazo)] = {
                "posiciones": dict(posiciones),
                "pinza": pinza_actual
            }

        paso = {
            "acciones": acciones,
            "duracion": float(duracion),
            "velocidad": int(self.slider_velocidad_m1.value())
        }
        pasos = self.obtener_pasos_actuales()

        if self.fila_reemplazo_pendiente is not None:
            fila = self.fila_reemplazo_pendiente
            self.fila_reemplazo_pendiente = None

            if fila < 0 or fila >= len(pasos):
                self.registrar_esp32("No se pudo reemplazar: seleccione un paso válido.")
                return

            pasos[fila] = paso
            self.refrescar_lista_pasos()
            self.lista_pasos.setCurrentRow(fila)
            self.registrar_esp32(f"Paso {fila + 1} reemplazado en {self.secuencia_actual}.")
            return

        pasos.append(paso)
        self.refrescar_lista_pasos()
        self.lista_pasos.setCurrentRow(len(pasos) - 1)
        self.registrar_esp32(f"Paso guardado en {self.secuencia_actual}.")

    def reemplazar_paso_actual(self):
        pasos = self.obtener_pasos_actuales()
        fila = self.lista_pasos.currentRow()

        if fila < 0 or fila >= len(pasos):
            self.registrar_esp32("Seleccione el paso que desea reemplazar.")
            return

        self.fila_reemplazo_pendiente = fila
        self.guardar_postura_actual()
        if self.esperando_posicion_para_guardar:
            self.registrar_esp32(
                f"Esperando posición actual para reemplazar paso {fila + 1}..."
            )

    def eliminar_paso(self):
        pasos = self.obtener_pasos_actuales()
        fila = self.lista_pasos.currentRow()

        if fila < 0 or fila >= len(pasos):
            return

        pasos.pop(fila)
        self.refrescar_lista_pasos()

        if pasos:
            self.lista_pasos.setCurrentRow(min(fila, len(pasos) - 1))

    def mostrar_aviso_rutina_no_disponible(self, sin_seleccion=False):
        dialogo = QMessageBox(self)
        dialogo.setWindowTitle(
            "Seleccione una rutina" if sin_seleccion else "Rutina sin movimientos"
        )
        dialogo.setIcon(QMessageBox.Warning)
        dialogo.setText(
            "No hay una rutina seleccionada."
            if sin_seleccion
            else "La rutina seleccionada no contiene movimientos."
        )
        dialogo.setInformativeText(
            "Seleccione, importe o cree una rutina antes de reproducir."
            if sin_seleccion
            else "Guarde al menos un paso o seleccione otra rutina antes de reproducir."
        )
        dialogo.setStandardButtons(QMessageBox.Ok)
        dialogo.setStyleSheet("""
            QMessageBox {
                background: #fffaf0;
                border: 3px solid #f59e0b;
            }
            QMessageBox QLabel { color: #5f3b00; font-size: 14px; }
            QMessageBox QPushButton {
                background: #d97706; color: white; border-radius: 8px;
                padding: 7px 22px; min-width: 80px;
            }
        """)
        dialogo.exec()

    def mostrar_aviso_drivers_rutina_apagados(self, brazos):
        brazos = sorted(brazos)
        nombres = ", ".join(f"B{brazo}" for brazo in brazos)
        dialogo = QMessageBox(self)
        dialogo.setWindowTitle("Drivers apagados")
        dialogo.setIcon(QMessageBox.Warning)
        dialogo.setText("No se puede iniciar la reproducción.")
        dialogo.setInformativeText(
            f"Active los drivers de {nombres} antes de reproducir la rutina."
        )
        dialogo.setStandardButtons(QMessageBox.Ok)
        dialogo.setStyleSheet("""
            QMessageBox {
                background: #fffaf0;
                border: 3px solid #f59e0b;
            }
            QMessageBox QLabel { color: #5f3b00; font-size: 14px; }
            QMessageBox QPushButton {
                background: #d97706; color: white; border-radius: 8px;
                padding: 7px 22px; min-width: 80px;
            }
        """)
        dialogo.exec()

    def reproducir_secuencia(self):
        seleccion = self.lista_movimientos.currentItem()
        if (
            seleccion is None or
            seleccion.text() not in self.secuencias_movimientos
        ):
            self.registrar_esp32(
                "Reproducción bloqueada: no hay una rutina seleccionada."
            )
            self.mostrar_aviso_rutina_no_disponible(sin_seleccion=True)
            return

        self.secuencia_actual = seleccion.text()
        pasos = self.secuencias_movimientos.get(self.secuencia_actual, [])
        if not pasos:
            self.registrar_esp32(
                f"La rutina {self.secuencia_actual} no tiene pasos para reproducir."
            )
            self.mostrar_aviso_rutina_no_disponible(sin_seleccion=False)
            return

        brazos_requeridos = set()
        for paso in pasos:
            brazos_requeridos.update(self.acciones_de_paso(paso).keys())

        brazos_sin_centro = [
            brazo for brazo in brazos_requeridos
            if not self.centro_fijado_rutina.get(brazo, False)
        ]
        if brazos_sin_centro:
            self.registrar_esp32(
                "Reproducción bloqueada: falta fijar el centro de "
                + ", ".join(f"B{brazo}" for brazo in brazos_sin_centro)
                + "."
            )
            self.mostrar_aviso_centro_no_fijado(brazos_sin_centro)
            return

        if 1 in brazos_requeridos and (
            self.esp32_serial is None or not self.esp32_serial.is_open
        ):
            self.registrar_esp32("La rutina necesita la ESP32 del brazo 1.")
            return

        if 2 in brazos_requeridos and (
            self.esp32_serial_2 is None or not self.esp32_serial_2.is_open
        ):
            self.registrar_esp32("La rutina necesita la ESP32 del brazo 2.")
            return

        brazos_sin_drivers = [
            brazo for brazo in brazos_requeridos
            if not self.estados_control_esp32[brazo]["drivers"]
        ]
        if brazos_sin_drivers:
            self.registrar_esp32(
                "Reproducción bloqueada: drivers apagados en "
                + ", ".join(f"B{brazo}" for brazo in brazos_sin_drivers)
                + "."
            )
            self.mostrar_aviso_drivers_rutina_apagados(brazos_sin_drivers)
            return

        if self.reproduccion_activa and self.reproduccion_pausada:
            self.reproduccion_pausada = False
            self.btn_pausar.setText("Pausar")
            self.ejecutar_siguiente_paso()
            return

        fila = self.lista_pasos.currentRow()
        self.indice_reproduccion = fila if 0 <= fila < len(pasos) else 0
        self.reproduccion_activa = True
        self.reproduccion_pausada = False
        self.retornando_inicio = False
        self.btn_pausar.setText("Pausar")
        self.registrar_esp32(f"Reproduciendo secuencia: {self.secuencia_actual}")
        self.ejecutar_siguiente_paso()

    def ejecutar_siguiente_paso(self):
        if not self.reproduccion_activa or self.reproduccion_pausada:
            return

        pasos = self.obtener_pasos_actuales()

        if self.indice_reproduccion >= len(pasos):
            if self.reproduccion_bucle:
                self.indice_reproduccion = 0
                self.retornando_inicio = False
                self.registrar_esp32("Bucle activo: repitiendo secuencia.")
                self.ejecutar_siguiente_paso()
                return

            if pasos and not self.retornando_inicio:
                self.retornando_inicio = True
                self.lista_pasos.setCurrentRow(0)
                self.registrar_esp32("Retornando al inicio de la secuencia.")
                self.ejecutar_paso(pasos[0])
                return

            self.reproduccion_activa = False
            self.retornando_inicio = False
            self.btn_pausar.setText("Pausar")
            self.registrar_esp32("Secuencia finalizada en posición inicial.")
            return

        paso = pasos[self.indice_reproduccion]
        self.lista_pasos.setCurrentRow(self.indice_reproduccion)
        self.ejecutar_paso(paso)

    def acciones_de_paso(self, paso):
        acciones = paso.get("acciones")

        if isinstance(acciones, dict) and acciones:
            resultado = {}

            for clave, accion in acciones.items():
                try:
                    brazo = int(clave)
                except (TypeError, ValueError):
                    continue

                if brazo not in (1, 2) or not isinstance(accion, dict):
                    continue

                posiciones = accion.get("posiciones", {})
                if not isinstance(posiciones, dict):
                    posiciones = {}

                resultado[brazo] = {
                    "posiciones": posiciones,
                    "pinza": str(accion.get("pinza", "KEEP")).upper()
                }

            if resultado:
                return resultado

        # Compatibilidad con las rutinas antiguas, que solo guardaban el brazo 1.
        return {
            1: {
                "posiciones": paso.get("posiciones", {}),
                "pinza": str(paso.get("pinza", "OPEN")).upper()
            }
        }

    def ejecutar_paso(self, paso):
        # La velocidad del slider es global y debe poder cambiarse después de
        # guardar la rutina, sin tener que volver a grabar todos sus pasos.
        velocidad_general = int(self.slider_velocidad_m1.value())
        comandos = [
            ("M1", "GOTO"),
            ("M2", "GOTO2"),
            ("M3", "GOTO3"),
            ("M4", "GOTO4"),
            ("M5", "GOTO5")
        ]
        pendientes = set()
        distancia_maxima = 0

        for brazo, accion in sorted(self.acciones_de_paso(paso).items()):
            posiciones = accion.get("posiciones", {})
            posiciones_actuales = (
                self.posiciones_esp32 if brazo == 1 else self.posiciones_esp32_2
            )
            enviar = (
                self.enviar_comando_esp32
                if brazo == 1
                else self.enviar_comando_esp32_brazo2
            )

            for motor, comando in comandos:
                posicion_actual = int(posiciones_actuales.get(motor, 0))
                objetivo = int(posiciones.get(motor, posicion_actual))
                distancia = abs(objetivo - posicion_actual)
                velocidad = self.velocidad_eje(comando, brazo, velocidad_general)

                if distancia > 3:
                    pendientes.add(f"B{brazo}:{motor}")
                    distancia_maxima = max(distancia_maxima, distancia)

                mensaje = f"{comando} {objetivo} {velocidad}"
                if brazo == 1:
                    enviar(mensaje, leer_respuesta=False)
                else:
                    enviar(mensaje, registrar_envio=False)

            pinza = accion.get("pinza", "KEEP")
            if pinza in ("OPEN", "CLOSE"):
                mensaje_pinza = f"GRIP {pinza}"
                if brazo == 1:
                    enviar(mensaje_pinza, leer_respuesta=False)
                    self.pinza_actual = pinza
                else:
                    enviar(mensaje_pinza, registrar_envio=False)
                    self.pinza_actual_2 = pinza

        self.paso_actual_reproduccion = paso
        self.pausa_paso_actual = float(paso.get("duracion", 1.0))
        self.motores_pendientes_paso = pendientes

        if not pendientes:
            self.iniciar_pausa_post_llegada()
            return

        # El hombro M2 necesita más tiempo por su rampa de arranque y porque
        # cada paso completo requiere dos intervalos de pulso. El margen
        # anterior (8 ms/paso) podía vencer antes de recibir OK POS aunque el
        # eje todavía estuviera llegando correctamente.
        timeout_ms = min(90000, max(10000, distancia_maxima * 24))
        pendientes_texto = ", ".join(sorted(pendientes))
        self.registrar_esp32(
            f"Paso {self.indice_reproduccion + 1}: esperando llegada de {pendientes_texto}."
        )
        self.timer_timeout_llegada.start(timeout_ms)

    def iniciar_pausa_post_llegada(self):
        if not self.reproduccion_activa or self.reproduccion_pausada:
            return

        self.timer_timeout_llegada.stop()

        self.guardar_ultima_postura_confirmada()
        self.motores_pendientes_paso.clear()
        pausa_ms = max(100, int(self.pausa_paso_actual * 1000))
        etiqueta = "Retorno al inicio" if self.retornando_inicio else f"Paso {self.indice_reproduccion + 1}"
        self.registrar_esp32(f"{etiqueta} completo. Pausa {self.pausa_paso_actual:.1f}s.")

        if not self.retornando_inicio:
            self.indice_reproduccion += 1

        self.timer_reproduccion.start(pausa_ms)

    def guardar_ultima_postura_confirmada(self):
        if not self.paso_actual_reproduccion:
            return

        for brazo in self.acciones_de_paso(self.paso_actual_reproduccion):
            posiciones = (
                self.posiciones_esp32
                if brazo == 1
                else self.posiciones_esp32_2
            )
            self.ultima_postura_confirmada[brazo] = dict(posiciones)

    def cambiar_bucle_secuencia(self, activo):
        self.reproduccion_bucle = bool(activo)
        self.btn_bucle.setText("Bucle ON" if activo else "Bucle OFF")

    def finalizar_espera_llegada_por_timeout(self):
        if not self.reproduccion_activa or self.reproduccion_pausada:
            return

        if self.motores_pendientes_paso:
            pendientes_lista = sorted(self.motores_pendientes_paso)
            pendientes = ", ".join(pendientes_lista)
            brazos_afectados = {
                int(clave[1])
                for clave in pendientes_lista
                if len(clave) >= 2 and clave[0] == "B" and clave[1].isdigit()
            }
            self.registrar_esp32(
                f"Fallo de seguridad: sin confirmación de {pendientes}. "
                "La secuencia será abortada."
            )
            self.detener_secuencia()

            for brazo in brazos_afectados:
                self.marcar_centro_rutina(brazo, False)

            self.mostrar_aviso_timeout_movimiento(pendientes)
            return

        return

    def mostrar_aviso_timeout_movimiento(self, pendientes):
        dialogo = QMessageBox(self)
        dialogo.setWindowTitle("Secuencia detenida por seguridad")
        dialogo.setIcon(QMessageBox.Critical)
        dialogo.setText("La secuencia fue abortada automáticamente.")
        dialogo.setInformativeText(
            f"No se recibió confirmación de llegada para: {pendientes}.\n\n"
            "Revise la conexión, los drivers, los límites físicos y posibles "
            "obstrucciones. Verifique la postura y vuelva a fijar el centro "
            "antes de reproducir nuevamente."
        )
        dialogo.setStandardButtons(QMessageBox.Ok)
        dialogo.setStyleSheet("""
            QMessageBox {
                background-color: #fff8f8;
                border: 3px solid #c62828;
            }
            QMessageBox QLabel {
                color: #6b1111;
                font-size: 14px;
            }
            QMessageBox QPushButton {
                background-color: #c62828;
                color: white;
                border-radius: 8px;
                padding: 7px 22px;
                min-width: 80px;
            }
            QMessageBox QPushButton:hover {
                background-color: #a91f1f;
            }
        """)
        dialogo.exec()

    def pausar_o_continuar_secuencia(self):
        if not self.reproduccion_activa:
            return

        if self.reproduccion_pausada:
            self.reproduccion_pausada = False
            self.btn_pausar.setText("Pausar")
            self.ejecutar_siguiente_paso()
            return

        self.reproduccion_pausada = True
        self.timer_reproduccion.stop()
        self.timer_timeout_llegada.stop()
        self.motores_pendientes_paso.clear()
        self.btn_pausar.setText("Continuar")
        self.enviar_comando_esp32("STOP", leer_respuesta=False)
        self.enviar_comando_esp32_brazo2("STOP", registrar_envio=False)
        self.registrar_esp32("Secuencia pausada.")

    def detener_secuencia(self, enviar_stop=True):
        self.timer_reproduccion.stop()
        self.timer_timeout_llegada.stop()
        self.reproduccion_activa = False
        self.reproduccion_pausada = False
        self.indice_reproduccion = 0
        self.motores_pendientes_paso.clear()
        self.paso_actual_reproduccion = None
        self.pausa_paso_actual = 0.0
        self.retornando_inicio = False

        if hasattr(self, "btn_pausar"):
            self.btn_pausar.setText("Pausar")

        if hasattr(self, "lista_pasos") and self.lista_pasos.count():
            self.lista_pasos.setCurrentRow(0)

        if enviar_stop:
            self.enviar_comando_esp32("STOP", leer_respuesta=False)
            self.enviar_comando_esp32_brazo2("STOP", registrar_envio=False)
            self.registrar_esp32("Secuencia detenida.")

    def activar_parada_emergencia(self):
        if self.emergencia_activa:
            return

        self.brazos_recuperacion = {
            brazo for brazo in (1, 2)
            if self.esp32_brazo_disponible(brazo)
        }
        self.posturas_recuperacion = {
            brazo: dict(self.ultima_postura_confirmada[brazo])
            for brazo in self.brazos_recuperacion
        }
        self.emergencia_activa = True
        if self.centralWidget() is not None:
            self.centralWidget().setEnabled(False)
        self.recuperacion_activa = False
        self.timer_timeout_recuperacion.stop()
        self.motores_pendientes_recuperacion.clear()

        self.desactivar_control_cintura(
            "Parada de emergencia activa",
            enviar_stop=False
        )
        self.desactivar_control_codo(
            "Parada de emergencia activa",
            enviar_stop=False
        )
        self.desactivar_control_hombro(
            "Parada de emergencia activa",
            enviar_stop=False
        )
        self.desactivar_control_muneca(
            "Parada de emergencia activa",
            enviar_stop=False
        )
        self.desactivar_control_muneca_giro(
            "Parada de emergencia activa",
            enviar_stop=False
        )
        self.desactivar_controles_dual_individuales(
            "Parada de emergencia activa",
            enviar_stop=False
        )
        self.desactivar_control_dual(
            "Parada de emergencia activa",
            enviar_stop=False
        )
        self.detener_secuencia(enviar_stop=True)
        self.posiciones_pendientes_emergencia = set(self.brazos_recuperacion)
        if 1 in self.brazos_recuperacion:
            self.enviar_comando_esp32("POS", registrar_envio=False)
        if 2 in self.brazos_recuperacion:
            self.enviar_comando_esp32_brazo2("POS", registrar_envio=False)
        self.registrar_esp32(
            "PARADA DE EMERGENCIA: controles bloqueados; drivers energizados."
        )
        self.mostrar_dialogo_parada_emergencia()

    def crear_dialogo_parada_emergencia(self):
        dialogo = DialogoModalBloqueado(self)
        dialogo.setObjectName("dialogoEmergencia")
        dialogo.setWindowTitle("Parada de emergencia")
        dialogo.setModal(True)
        dialogo.setMinimumWidth(500)
        dialogo.setWindowFlags(
            Qt.Dialog | Qt.CustomizeWindowHint | Qt.WindowTitleHint
        )

        layout = QVBoxLayout(dialogo)
        layout.setContentsMargins(28, 24, 28, 24)
        layout.setSpacing(16)

        titulo = QLabel("PARADA DE EMERGENCIA ACTIVA")
        titulo.setObjectName("tituloEmergencia")
        titulo.setAlignment(Qt.AlignCenter)
        mensaje = QLabel(
            "Movimiento bloqueado. Verifique que el área esté libre."
        )
        mensaje.setAlignment(Qt.AlignCenter)
        mensaje.setWordWrap(True)
        verificacion = QCheckBox(
            "He verificado que los brazos y el área están seguros."
        )
        boton_recuperar = QPushButton("Iniciar recuperación")
        boton_recuperar.setObjectName("botonRecuperacion")
        boton_recuperar.setEnabled(False)
        verificacion.toggled.connect(boton_recuperar.setEnabled)
        boton_recuperar.clicked.connect(dialogo.accept)

        layout.addWidget(titulo)
        layout.addWidget(mensaje)
        layout.addWidget(verificacion)
        layout.addWidget(boton_recuperar)

        estilos = (
            "#dialogoEmergencia { background: #fff7f7; border: 5px solid #ff1f1f; }",
            "#dialogoEmergencia { background: #fff7f7; border: 5px solid #9b111e; }"
        )
        estilo_interno = """
            #tituloEmergencia {
                color: #b91c1c;
                font-size: 22px;
                font-weight: 900;
            }
            QLabel, QCheckBox { color: #5f1111; font-size: 14px; }
            #botonRecuperacion {
                background: #c62828; color: white; border-radius: 9px;
                padding: 10px 18px; font-weight: 800;
            }
            #botonRecuperacion:disabled { background: #d9a5a5; }
        """
        estado_borde = {"indice": 0}

        def alternar_borde():
            estado_borde["indice"] = 1 - estado_borde["indice"]
            dialogo.setStyleSheet(
                estilos[estado_borde["indice"]] + estilo_interno
            )

        dialogo.setStyleSheet(estilos[0] + estilo_interno)
        timer_borde = QTimer(dialogo)
        timer_borde.setInterval(700)
        timer_borde.timeout.connect(alternar_borde)
        timer_borde.start()
        dialogo.finished.connect(lambda _resultado: timer_borde.stop())
        return dialogo

    def mostrar_dialogo_parada_emergencia(self):
        if not self.emergencia_activa:
            return

        dialogo = self.crear_dialogo_parada_emergencia()
        if dialogo.exec() == QDialog.Accepted:
            self.iniciar_recuperacion_automatica()

    def crear_dialogo_recuperacion_progreso(self):
        dialogo = DialogoModalBloqueado(self)
        dialogo.setObjectName("dialogoRecuperacion")
        dialogo.setWindowTitle("Recuperación de emergencia")
        dialogo.setModal(True)
        dialogo.setMinimumWidth(520)
        dialogo.setWindowFlags(
            Qt.Dialog | Qt.CustomizeWindowHint | Qt.WindowTitleHint
        )
        dialogo.setProperty("resultadoRecuperacion", "")

        layout = QVBoxLayout(dialogo)
        layout.setContentsMargins(28, 24, 28, 24)
        layout.setSpacing(15)
        titulo = QLabel("INICIANDO RECUPERACIÓN")
        titulo.setObjectName("tituloRecuperacion")
        titulo.setAlignment(Qt.AlignCenter)
        estado = QLabel(
            "Los brazos regresan lentamente a la última posición confirmada."
        )
        estado.setObjectName("estadoRecuperacion")
        estado.setAlignment(Qt.AlignCenter)
        estado.setWordWrap(True)
        boton_stop = QPushButton("DETENER RECUPERACIÓN")
        boton_stop.setObjectName("botonStopRecuperacion")
        boton_stop.clicked.connect(self.cancelar_recuperacion_emergencia)
        layout.addWidget(titulo)
        layout.addWidget(estado)
        layout.addWidget(boton_stop)
        dialogo.setStyleSheet("""
            #dialogoRecuperacion {
                background: #f7fbff;
                border: 4px solid #1473c9;
            }
            #tituloRecuperacion {
                color: #0f5fb8;
                font-size: 21px;
                font-weight: 900;
            }
            #estadoRecuperacion { color: #0b2545; font-size: 14px; }
            #botonStopRecuperacion {
                background: #d71920; color: white; border-radius: 9px;
                padding: 10px 18px; font-weight: 900;
            }
            #botonStopRecuperacion:hover { background: #b91017; }
        """)
        return dialogo

    def iniciar_recuperacion_automatica(self):
        if not self.emergencia_activa or self.recuperacion_activa:
            return

        if not self.brazos_recuperacion:
            self.mostrar_fallo_recuperacion("No hay ESP32 conectadas para recuperar.")
            return

        no_disponibles = [
            brazo for brazo in self.brazos_recuperacion
            if not self.esp32_brazo_disponible(brazo)
        ]
        sin_centro = [
            brazo for brazo in self.brazos_recuperacion
            if not self.centro_fijado_rutina.get(brazo, False)
        ]
        sin_drivers = [
            brazo for brazo in self.brazos_recuperacion
            if not self.estados_control_esp32[brazo]["drivers"]
        ]
        sin_posicion = sorted(self.posiciones_pendientes_emergencia)
        if no_disponibles or sin_centro or sin_drivers or sin_posicion:
            detalles = []
            if no_disponibles:
                detalles.append(
                    "ESP32 desconectada: "
                    + ", ".join(f"B{brazo}" for brazo in no_disponibles)
                )
            if sin_centro:
                detalles.append(
                    "centro no confirmado: "
                    + ", ".join(f"B{brazo}" for brazo in sin_centro)
                )
            if sin_drivers:
                detalles.append(
                    "drivers no confirmados: "
                    + ", ".join(f"B{brazo}" for brazo in sin_drivers)
                )
            if sin_posicion:
                for brazo in sin_posicion:
                    self.enviar_comando_control_brazo(
                        brazo,
                        "POS",
                        registrar_envio=False
                    )
                detalles.append(
                    "posición actual no recibida: "
                    + ", ".join(f"B{brazo}" for brazo in sin_posicion)
                )
            self.mostrar_fallo_recuperacion("; ".join(detalles) + ".")
            return

        comandos = (
            ("M1", "GOTO"),
            ("M2", "GOTO2"),
            ("M3", "GOTO3"),
            ("M4", "GOTO4"),
            ("M5", "GOTO5")
        )
        pendientes = set()
        distancia_maxima = 0
        ordenes = []

        for brazo in sorted(self.brazos_recuperacion):
            posiciones_actuales = (
                self.posiciones_esp32
                if brazo == 1
                else self.posiciones_esp32_2
            )
            postura = self.posturas_recuperacion.get(brazo, {})
            for motor, comando in comandos:
                actual = int(posiciones_actuales.get(motor, 0))
                objetivo = int(postura.get(motor, actual))
                distancia = abs(objetivo - actual)
                if distancia > 3:
                    pendientes.add(f"B{brazo}:{motor}")
                    distancia_maxima = max(distancia_maxima, distancia)
                velocidad = self.velocidad_eje(comando, brazo, 0)
                ordenes.append((brazo, f"{comando} {objetivo} {velocidad}"))

        if not pendientes:
            self.completar_recuperacion_exitosa()
            return

        self.recuperacion_activa = True
        self.motores_pendientes_recuperacion = pendientes
        self.dialogo_recuperacion = self.crear_dialogo_recuperacion_progreso()

        for brazo, comando in ordenes:
            self.enviar_comando_control_brazo(
                brazo,
                comando,
                registrar_envio=False
            )

        timeout_ms = min(90000, max(12000, distancia_maxima * 12))
        self.timer_timeout_recuperacion.start(timeout_ms)
        self.registrar_esp32(
            "Recuperación iniciada; esperando "
            + ", ".join(sorted(pendientes))
            + "."
        )
        self.dialogo_recuperacion.exec()
        resultado = self.dialogo_recuperacion.property("resultadoRecuperacion")
        self.dialogo_recuperacion = None

        if resultado == "ok":
            self.completar_recuperacion_exitosa()
        else:
            detalle = (
                "No se confirmó la llegada de: "
                + ", ".join(sorted(self.motores_pendientes_recuperacion))
                + "."
                if self.motores_pendientes_recuperacion
                else "La recuperación fue cancelada."
            )
            self.mostrar_fallo_recuperacion(detalle)

    def cancelar_recuperacion_emergencia(self):
        if not self.recuperacion_activa:
            return

        self.timer_timeout_recuperacion.stop()
        self.recuperacion_activa = False
        self.enviar_comando_esp32("STOP", leer_respuesta=False)
        self.enviar_comando_esp32_brazo2("STOP", registrar_envio=False)
        if self.dialogo_recuperacion is not None:
            self.dialogo_recuperacion.setProperty(
                "resultadoRecuperacion",
                "cancelada"
            )
            self.dialogo_recuperacion.permitir_cierre()
            self.dialogo_recuperacion.reject()

    def finalizar_recuperacion_por_timeout(self):
        if not self.recuperacion_activa:
            return

        self.recuperacion_activa = False
        self.enviar_comando_esp32("STOP", leer_respuesta=False)
        self.enviar_comando_esp32_brazo2("STOP", registrar_envio=False)
        if self.dialogo_recuperacion is not None:
            self.dialogo_recuperacion.setProperty(
                "resultadoRecuperacion",
                "timeout"
            )
            self.dialogo_recuperacion.permitir_cierre()
            self.dialogo_recuperacion.reject()

    def completar_recuperacion_exitosa(self):
        self.timer_timeout_recuperacion.stop()
        self.recuperacion_activa = False
        self.emergencia_activa = False
        self.motores_pendientes_recuperacion.clear()
        if self.centralWidget() is not None:
            self.centralWidget().setEnabled(True)
        if hasattr(self, "lista_pasos") and self.lista_pasos.count():
            self.lista_pasos.setCurrentRow(0)
        self.registrar_esp32("Recuperación de emergencia completada.")

        dialogo = QMessageBox(self)
        dialogo.setWindowTitle("Recuperación completada")
        dialogo.setIcon(QMessageBox.Information)
        dialogo.setText("Recuperación completada")
        dialogo.setInformativeText(
            "Los brazos están en una posición confirmada. El sistema está listo."
        )
        dialogo.setStandardButtons(QMessageBox.Ok)
        dialogo.setStyleSheet("""
            QMessageBox { background: #f4fff7; border: 3px solid #16a34a; }
            QMessageBox QLabel { color: #14532d; font-size: 14px; }
            QMessageBox QPushButton {
                background: #16a34a; color: white; border-radius: 8px;
                padding: 7px 22px; min-width: 80px;
            }
        """)
        dialogo.exec()

    def mostrar_fallo_recuperacion(self, detalle):
        self.recuperacion_activa = False
        self.timer_timeout_recuperacion.stop()
        dialogo = QMessageBox(self)
        dialogo.setWindowTitle("Recuperación fallida")
        dialogo.setIcon(QMessageBox.Critical)
        dialogo.setWindowFlags(
            Qt.Dialog | Qt.CustomizeWindowHint | Qt.WindowTitleHint
        )
        dialogo.setText("No se pudo completar la recuperación.")
        dialogo.setInformativeText(detalle)
        boton_reintentar = dialogo.addButton(
            "Reintentar",
            QMessageBox.ActionRole
        )
        boton_manual = dialogo.addButton(
            "Recuperación manual",
            QMessageBox.ActionRole
        )
        boton_bloquear = dialogo.addButton(
            "Mantener bloqueo",
            QMessageBox.RejectRole
        )
        dialogo.setDefaultButton(boton_reintentar)
        dialogo.setStyleSheet("""
            QMessageBox { background: #fff8f8; border: 3px solid #c62828; }
            QMessageBox QLabel { color: #6b1111; font-size: 14px; }
            QMessageBox QPushButton {
                background: #c62828; color: white; border-radius: 8px;
                padding: 7px 14px; min-width: 110px;
            }
        """)
        dialogo.exec()
        pulsado = dialogo.clickedButton()

        if pulsado is boton_reintentar:
            QTimer.singleShot(0, self.iniciar_recuperacion_automatica)
        elif pulsado is boton_manual:
            QTimer.singleShot(0, self.mostrar_recuperacion_manual)
        elif pulsado is boton_bloquear:
            QTimer.singleShot(0, self.mostrar_dialogo_parada_emergencia)
        else:
            QTimer.singleShot(0, self.mostrar_dialogo_parada_emergencia)

    def mover_eje_recuperacion_manual(self, brazo, motor, signo):
        if not self.esp32_brazo_disponible(brazo):
            self.verificar_esp32_para_activar_drivers(brazo)
            return

        if not self.estados_control_esp32[brazo]["drivers"]:
            self.registrar_esp32(
                f"[B{brazo}] Movimiento {motor} bloqueado: drivers apagados."
            )
            dialogo = QMessageBox(self)
            dialogo.setWindowTitle("Drivers apagados")
            dialogo.setIcon(QMessageBox.Warning)
            dialogo.setText(f"No se puede mover {motor} del brazo {brazo}.")
            dialogo.setInformativeText(
                f"Active primero los drivers del brazo {brazo} desde el botón "
                "Drivers OFF de esta pantalla."
            )
            dialogo.setStandardButtons(QMessageBox.Ok)
            dialogo.setStyleSheet("""
                QMessageBox {
                    background: #fffaf0;
                    border: 3px solid #f59e0b;
                }
                QMessageBox QLabel { color: #5f3b00; font-size: 14px; }
                QMessageBox QPushButton {
                    background: #d97706; color: white; border-radius: 8px;
                    padding: 7px 22px; min-width: 80px;
                }
            """)
            dialogo.exec()
            return

        limites_b1 = {
            "M1": ("GOTO", 60, -LIMITE_BASE_PRUEBA_PASOS, LIMITE_BASE_PRUEBA_PASOS),
            "M2": ("GOTO2", 50, -LIMITE_HOMBRO_PRUEBA_PASOS, LIMITE_HOMBRO_PRUEBA_PASOS),
            "M3": ("GOTO3", 180, -LIMITE_CODO_PRUEBA_PASOS, LIMITE_CODO_PRUEBA_PASOS),
            "M4": ("GOTO4", 10, -LIMITE_MUNECA_GIRO_HORARIO_BRAZO1_PASOS, LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO1_PASOS),
            "M5": ("GOTO5", 45, -LIMITE_MUNECA_PRUEBA_PASOS, LIMITE_MUNECA_PRUEBA_PASOS)
        }
        limites_b2 = {
            "M1": ("GOTO", 60, -LIMITE_BASE_PRUEBA_PASOS, LIMITE_BASE_PRUEBA_PASOS),
            "M2": ("GOTO2", 20, -LIMITE_HOMBRO_BRAZO2_PASOS, LIMITE_HOMBRO_BRAZO2_PASOS),
            "M3": ("GOTO3", 60, LIMITE_CODO_BRAZO2_NEGATIVO_PASOS, LIMITE_CODO_BRAZO2_PASOS),
            "M4": ("GOTO4", 10, -LIMITE_MUNECA_GIRO_HORARIO_BRAZO2_PASOS, LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO2_PASOS),
            "M5": ("GOTO5", 45, -LIMITE_MUNECA_PRUEBA_PASOS, LIMITE_MUNECA_PRUEBA_PASOS)
        }
        configuracion = (limites_b2 if brazo == 2 else limites_b1).get(motor)
        if configuracion is None:
            return

        comando, paso, minimo, maximo = configuracion
        posiciones = self.posiciones_esp32_2 if brazo == 2 else self.posiciones_esp32
        actual = int(posiciones.get(motor, 0))
        objetivo = max(minimo, min(maximo, actual + int(signo) * paso))
        velocidad = self.velocidad_eje(comando, brazo, 0)
        self.enviar_comando_control_brazo(
            brazo,
            f"{comando} {objetivo} {velocidad}",
            registrar_envio=False
        )

    def fijar_centro_recuperacion_manual(self, brazo):
        if not self.esp32_brazo_disponible(brazo):
            self.verificar_esp32_para_activar_drivers(brazo)
            return

        self.marcar_centro_rutina(brazo, False)
        if brazo == 1:
            self.enviar_comando_esp32("ZERO", leer_respuesta=False)
        else:
            self.enviar_comando_esp32_brazo2("ZERO")

    def alternar_conexion_brazo_recuperacion(self, brazo):
        if self.esp32_brazo_disponible(brazo):
            if self.estados_control_esp32[brazo]["drivers"]:
                QMessageBox.warning(
                    self,
                    "Drivers activos",
                    f"Apague primero los drivers del brazo {brazo} antes de desconectar su ESP32."
                )
                return

            if brazo == 1:
                self.desconectar_esp32()
            else:
                self.desconectar_esp32_brazo2()
            return

        if brazo == 1:
            self.conectar_esp32()
        else:
            self.conectar_esp32_brazo2()

    def alternar_drivers_desde_recuperacion(self, brazo):
        activos = self.estados_control_esp32[brazo]["drivers"]
        if activos:
            respuesta = QMessageBox.question(
                self,
                "Apagar drivers",
                f"Sujete el brazo {brazo} antes de apagar los drivers. ¿Desea continuar?",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No
            )
            if respuesta != QMessageBox.Yes:
                return

        self.alternar_drivers_kinect(brazo, activar=not activos)

    def aplicar_estado_boton_recuperacion(
        self,
        boton,
        estado,
        texto,
        tooltip=""
    ):
        boton.setText(texto)
        boton.setToolTip(tooltip)
        estilos = {
            "activo": (
                "background: #16a34a; color: white; border: 1px solid #12843d; "
                "border-radius: 8px; padding: 8px 10px; font-weight: 800;"
            ),
            "pendiente": (
                "background: #f59e0b; color: #3f2a00; border: 1px solid #d88905; "
                "border-radius: 8px; padding: 8px 10px; font-weight: 800;"
            ),
            "inactivo": (
                "background: #e5e7eb; color: #374151; border: 1px solid #c4c9d0; "
                "border-radius: 8px; padding: 8px 10px; font-weight: 800;"
            )
        }
        boton.setStyleSheet(estilos.get(estado, estilos["inactivo"]))

    def crear_dialogo_recuperacion_manual(self):
        dialogo = DialogoModalBloqueado(self)
        dialogo.setObjectName("dialogoRecuperacionManual")
        dialogo.setWindowTitle("Recuperación manual")
        dialogo.setModal(True)
        dialogo.setMinimumWidth(650)
        dialogo.setWindowFlags(
            Qt.Dialog | Qt.CustomizeWindowHint | Qt.WindowTitleHint
        )
        layout = QVBoxLayout(dialogo)
        layout.setContentsMargins(24, 22, 24, 22)
        layout.setSpacing(12)

        titulo = QLabel("RECUPERACIÓN MANUAL SEGURA")
        titulo.setObjectName("tituloRecuperacionManual")
        titulo.setAlignment(Qt.AlignCenter)
        instruccion = QLabel(
            "Mueva lentamente cada eje hasta la posición inicial y fije el centro."
        )
        instruccion.setAlignment(Qt.AlignCenter)
        instruccion.setWordWrap(True)
        estado = QLabel()
        estado.setObjectName("estadoRecuperacionManual")
        estado.setAlignment(Qt.AlignCenter)

        fila_brazo = QHBoxLayout()
        selector = QComboBox()
        selector.setObjectName("selectorBrazoRecuperacion")
        selector.addItem("Brazo 1", 1)
        selector.addItem("Brazo 2", 2)
        btn_conectar = QPushButton("Conectar ESP32")
        btn_conectar.setObjectName("botonConexionRecuperacion")
        btn_drivers = QPushButton("Activar drivers")
        btn_drivers.setObjectName("botonDriversRecuperacion")
        btn_fijar = QPushButton("Fijar centro")
        btn_fijar.setObjectName("botonCentroRecuperacion")
        fila_brazo.addWidget(selector, 1)
        fila_brazo.addWidget(btn_conectar)
        fila_brazo.addWidget(btn_drivers)
        fila_brazo.addWidget(btn_fijar)

        controles = QGridLayout()
        controles.setSpacing(7)
        for columna, (motor, nombre) in enumerate((
            ("M1", "Base"),
            ("M2", "Hombro"),
            ("M3", "Codo"),
            ("M4", "Giro"),
            ("M5", "Muñeca")
        )):
            etiqueta = QLabel(nombre)
            etiqueta.setAlignment(Qt.AlignCenter)
            menos = QPushButton(f"{motor} -")
            mas = QPushButton(f"{motor} +")
            menos.clicked.connect(
                lambda _=False, m=motor: self.mover_eje_recuperacion_manual(
                    int(selector.currentData()), m, -1
                )
            )
            mas.clicked.connect(
                lambda _=False, m=motor: self.mover_eje_recuperacion_manual(
                    int(selector.currentData()), m, 1
                )
            )
            controles.addWidget(etiqueta, 0, columna)
            controles.addWidget(menos, 1, columna)
            controles.addWidget(mas, 2, columna)

        acciones = QHBoxLayout()
        btn_stop = QPushButton("STOP")
        btn_stop.setObjectName("botonStopManual")
        btn_finalizar = QPushButton("Finalizar recuperación")
        btn_finalizar.setObjectName("botonFinalizarRecuperacion")
        btn_mantener = QPushButton("Mantener bloqueo")
        acciones.addWidget(btn_stop)
        acciones.addWidget(btn_mantener)
        acciones.addWidget(btn_finalizar)

        btn_stop.clicked.connect(
            lambda: (
                self.enviar_comando_esp32("STOP", leer_respuesta=False),
                self.enviar_comando_esp32_brazo2(
                    "STOP", registrar_envio=False
                )
            )
        )
        def mantener_bloqueo():
            dialogo.permitir_cierre()
            dialogo.reject()

        btn_mantener.clicked.connect(mantener_bloqueo)

        def intentar_finalizar():
            requeridos = self.brazos_recuperacion or {
                brazo for brazo in (1, 2)
                if self.esp32_brazo_disponible(brazo)
            }
            faltantes = [
                brazo for brazo in requeridos
                if not self.centro_fijado_rutina.get(brazo, False)
            ]
            if faltantes:
                QMessageBox.warning(
                    dialogo,
                    "Centro pendiente",
                    "Falta confirmar el centro de "
                    + ", ".join(f"B{brazo}" for brazo in faltantes)
                    + "."
                )
                return
            dialogo.accept()

        btn_finalizar.clicked.connect(intentar_finalizar)

        def actualizar_estado():
            partes = []
            for brazo in (1, 2):
                conexion = (
                    "ESP conectada"
                    if self.esp32_brazo_disponible(brazo)
                    else "ESP desconectada"
                )
                drivers = (
                    "Drivers ON"
                    if self.estados_control_esp32[brazo]["drivers"]
                    else "Drivers OFF"
                )
                centro = (
                    "Centro OK"
                    if self.centro_fijado_rutina.get(brazo, False)
                    else "Centro pendiente"
                )
                partes.append(f"B{brazo}: {conexion}, {drivers}, {centro}")

            estado.setText(
                "   |   ".join(partes)
                + "\n"
                + self.estado_kinect.text()
            )

            brazo = int(selector.currentData())
            conectado = self.esp32_brazo_disponible(brazo)
            drivers_activos = self.estados_control_esp32[brazo]["drivers"]
            centro_fijado = self.centro_fijado_rutina.get(brazo, False)
            centro_pendiente = brazo in self.centros_pendientes_rutina

            self.aplicar_estado_boton_recuperacion(
                btn_conectar,
                "activo" if conectado else "inactivo",
                f"B{brazo} ESP32 conectada" if conectado else f"Conectar ESP32 B{brazo}",
                "Pulse para desconectar."
                if conectado
                else "Pulse para conectar."
            )
            self.aplicar_estado_boton_recuperacion(
                btn_drivers,
                "activo" if drivers_activos else "inactivo",
                f"B{brazo} Drivers ON" if drivers_activos else f"B{brazo} Drivers OFF",
                "Pulse para apagar los drivers."
                if drivers_activos
                else "Pulse para activar los drivers."
            )
            self.aplicar_estado_boton_recuperacion(
                btn_fijar,
                "activo" if centro_fijado else "pendiente" if centro_pendiente else "inactivo",
                "Centro fijado ✓"
                if centro_fijado
                else "Confirmando centro…" if centro_pendiente else "Fijar centro",
                "Referencia central confirmada."
                if centro_fijado
                else "Define la postura actual como centro."
            )
            btn_fijar.setEnabled(not centro_pendiente)

        btn_conectar.clicked.connect(
            lambda: self.alternar_conexion_brazo_recuperacion(
                int(selector.currentData())
            )
        )
        btn_drivers.clicked.connect(
            lambda: self.alternar_drivers_desde_recuperacion(
                int(selector.currentData())
            )
        )
        btn_fijar.clicked.connect(
            lambda: self.fijar_centro_recuperacion_manual(
                int(selector.currentData())
            )
        )
        selector.currentIndexChanged.connect(lambda _indice: actualizar_estado())

        timer_estado = QTimer(dialogo)
        timer_estado.setInterval(350)
        timer_estado.timeout.connect(actualizar_estado)
        timer_estado.start()
        dialogo.finished.connect(lambda _resultado: timer_estado.stop())

        layout.addWidget(titulo)
        layout.addWidget(instruccion)
        layout.addWidget(estado)
        layout.addLayout(fila_brazo)
        layout.addLayout(controles)
        layout.addLayout(acciones)
        dialogo.setStyleSheet("""
            #dialogoRecuperacionManual {
                background: #f7fbff; border: 4px solid #1473c9;
            }
            #tituloRecuperacionManual {
                color: #0f5fb8; font-size: 20px; font-weight: 900;
            }
            #estadoRecuperacionManual {
                color: #0b2545; background: #e8f2fb; border-radius: 8px;
                padding: 8px; font-weight: 700;
            }
            QPushButton {
                background: #0f5fb8; color: white; border-radius: 8px;
                padding: 8px 10px; font-weight: 700;
            }
            #botonStopManual { background: #d71920; }
            #botonFinalizarRecuperacion { background: #16a34a; }
        """)
        actualizar_estado()
        return dialogo

    def mostrar_recuperacion_manual(self):
        if not self.emergencia_activa:
            return

        for brazo in self.brazos_recuperacion:
            self.marcar_centro_rutina(brazo, False)

        self.recuperacion_manual_activa = True
        dialogo = self.crear_dialogo_recuperacion_manual()
        resultado = dialogo.exec()
        self.recuperacion_manual_activa = False
        if resultado == QDialog.Accepted:
            self.completar_recuperacion_exitosa()
        else:
            QTimer.singleShot(0, self.mostrar_dialogo_parada_emergencia)

    def exportar_secuencias(self):
        ruta, _ = QFileDialog.getSaveFileName(
            self,
            "Exportar secuencias",
            "secuencias_robotdual.json",
            "Archivos JSON (*.json)"
        )

        if not ruta:
            return

        datos = {
            "version": 2,
            "secuencias": self.secuencias_movimientos
        }

        try:
            Path(ruta).write_text(
                json.dumps(datos, indent=2, ensure_ascii=False),
                encoding="utf-8"
            )
            self.registrar_esp32(f"Secuencias exportadas: {ruta}")
        except OSError as error:
            QMessageBox.warning(
                self,
                "Error al exportar",
                f"No se pudo guardar el archivo:\n{error}"
            )

    def normalizar_posiciones_importadas(self, posiciones_originales):
        if not isinstance(posiciones_originales, dict):
            return None

        posiciones = {}

        for motor in ("M1", "M2", "M3", "M4", "M5"):
            try:
                posiciones[motor] = int(posiciones_originales.get(motor, 0))
            except (TypeError, ValueError):
                posiciones[motor] = 0

        return posiciones

    def normalizar_accion_importada(self, accion):
        if not isinstance(accion, dict):
            return None

        posiciones = self.normalizar_posiciones_importadas(
            accion.get("posiciones", {})
        )
        if posiciones is None:
            return None

        pinza = str(accion.get("pinza", "KEEP")).upper()
        if pinza not in ("OPEN", "CLOSE", "KEEP"):
            pinza = "KEEP"

        return {
            "posiciones": posiciones,
            "pinza": pinza
        }

    def normalizar_paso_importado(self, paso):
        if not isinstance(paso, dict):
            return None

        acciones_originales = paso.get("acciones")
        acciones = {}

        if isinstance(acciones_originales, dict):
            for clave, accion in acciones_originales.items():
                try:
                    brazo = int(clave)
                except (TypeError, ValueError):
                    continue

                if brazo not in (1, 2):
                    continue

                accion_normalizada = self.normalizar_accion_importada(accion)
                if accion_normalizada is not None:
                    acciones[str(brazo)] = accion_normalizada

        if not acciones:
            posiciones = self.normalizar_posiciones_importadas(
                paso.get("posiciones", {})
            )
            if posiciones is None:
                return None

            pinza = str(paso.get("pinza", "OPEN")).upper()
            if pinza not in ("OPEN", "CLOSE"):
                pinza = "OPEN"

        try:
            duracion = float(paso.get("duracion", 1.0))
        except (TypeError, ValueError):
            duracion = 1.0

        try:
            velocidad = int(paso.get("velocidad", self.slider_velocidad_m1.value()))
        except (TypeError, ValueError):
            velocidad = self.slider_velocidad_m1.value()

        if acciones:
            return {
                "acciones": acciones,
                "duracion": max(0.1, min(30.0, duracion)),
                "velocidad": max(1, min(255, velocidad))
            }

        return {
            "posiciones": posiciones,
            "pinza": pinza,
            "duracion": max(0.1, min(30.0, duracion)),
            "velocidad": max(1, min(255, velocidad))
        }

    def importar_secuencias(self):
        ruta, _ = QFileDialog.getOpenFileName(
            self,
            "Importar secuencias",
            "",
            "Archivos JSON (*.json)"
        )

        if not ruta:
            return

        try:
            datos = json.loads(Path(ruta).read_text(encoding="utf-8"))
            secuencias = datos.get("secuencias", datos)

            if not isinstance(secuencias, dict):
                raise ValueError("Formato de secuencias inválido.")

            secuencias_normalizadas = {}

            for nombre, pasos in secuencias.items():
                if not isinstance(pasos, list):
                    continue

                pasos_normalizados = []

                for paso in pasos:
                    paso_normalizado = self.normalizar_paso_importado(paso)

                    if paso_normalizado is not None:
                        pasos_normalizados.append(paso_normalizado)

                secuencias_normalizadas[str(nombre)] = pasos_normalizados

            if not secuencias_normalizadas:
                raise ValueError("El archivo no contiene secuencias.")

            self.secuencias_movimientos = secuencias_normalizadas
            self.secuencia_actual = next(
                (
                    nombre
                    for nombre, pasos in self.secuencias_movimientos.items()
                    if pasos
                ),
                next(iter(self.secuencias_movimientos))
            )
            self.refrescar_lista_secuencias()
            total_pasos = sum(len(pasos) for pasos in self.secuencias_movimientos.values())
            self.registrar_esp32(
                f"Secuencias importadas: {len(self.secuencias_movimientos)} rutina(s), "
                f"{total_pasos} paso(s)."
            )
        except (OSError, json.JSONDecodeError, ValueError) as error:
            QMessageBox.warning(
                self,
                "Error al importar",
                f"No se pudo importar el archivo:\n{error}"
            )

    def parsear_posiciones_esp32(self, texto, brazo=1):
        partes = texto.replace("|", " ").split()
        posiciones = {}

        for indice, parte in enumerate(partes[:-1]):
            if parte in ("M1", "M2", "M3", "M4", "M5"):
                try:
                    posiciones[parte] = self.posicion_hardware_a_robodk(
                        parte,
                        int(partes[indice + 1]),
                        brazo
                    )
                except ValueError:
                    pass

        return posiciones

    def parsear_confirmacion_posicion_esp32(self, texto, brazo=1):
        partes = texto.split()

        if len(partes) < 4 or partes[0] != "OK" or partes[1] != "POS":
            return None

        motor = partes[2]

        if motor not in ("M1", "M2", "M3", "M4", "M5"):
            return None

        try:
            posicion = int(partes[3])
        except ValueError:
            return None

        return motor, self.posicion_hardware_a_robodk(motor, posicion, brazo)

    def posicion_hardware_a_robodk(self, motor, posicion, brazo=1):
        """Convierte la posicion fisica al signo usado por RoboDK."""
        if motor == "M4" and brazo == 2:
            return posicion

        if motor == "M4":
            return posicion

        if motor in ("M1", "M2", "M4", "M3", "M5"):
            return -posicion
        return posicion

    def registrar_posicion_capturada(self, brazo):
        if not self.esperando_posicion_para_guardar:
            return

        self.brazos_posicion_para_guardar.discard(brazo)

        if self.brazos_posicion_para_guardar:
            return

        self.esperando_posicion_para_guardar = False
        self.guardar_paso_desde_posicion_actual()

    def confirmar_llegada_motor(self, brazo, motor, posicion):
        posiciones = self.posiciones_esp32 if brazo == 1 else self.posiciones_esp32_2
        posiciones[motor] = posicion
        self.sincronizar_control_manual_desde_posiciones()

        if not self.reproduccion_activa and not self.recuperacion_activa:
            self.ultima_postura_confirmada[brazo][motor] = posicion

        if self.recuperacion_activa:
            clave_recuperacion = f"B{brazo}:{motor}"
            if clave_recuperacion in self.motores_pendientes_recuperacion:
                self.motores_pendientes_recuperacion.discard(clave_recuperacion)
                if self.dialogo_recuperacion is not None:
                    estado = self.dialogo_recuperacion.findChild(
                        QLabel,
                        "estadoRecuperacion"
                    )
                    if estado is not None:
                        pendientes = len(self.motores_pendientes_recuperacion)
                        estado.setText(
                            f"Recuperando posición... {pendientes} eje(s) pendiente(s)."
                        )

                if not self.motores_pendientes_recuperacion:
                    self.timer_timeout_recuperacion.stop()
                    self.recuperacion_activa = False
                    if self.dialogo_recuperacion is not None:
                        self.dialogo_recuperacion.setProperty(
                            "resultadoRecuperacion",
                            "ok"
                        )
                        self.dialogo_recuperacion.accept()
            return

        if not self.reproduccion_activa or self.reproduccion_pausada:
            return

        clave = f"B{brazo}:{motor}"

        if clave not in self.motores_pendientes_paso:
            return

        self.motores_pendientes_paso.discard(clave)

        if self.motores_pendientes_paso:
            pendientes = ", ".join(sorted(self.motores_pendientes_paso))
            self.registrar_esp32(f"Pendientes del paso: {pendientes}.")
            return

        self.iniciar_pausa_post_llegada()

    def subir_paso(self):
        pasos = self.obtener_pasos_actuales()
        fila = self.lista_pasos.currentRow()

        if fila <= 0 or fila >= len(pasos):
            return

        pasos[fila - 1], pasos[fila] = pasos[fila], pasos[fila - 1]
        self.refrescar_lista_pasos()
        self.lista_pasos.setCurrentRow(fila - 1)

    def bajar_paso(self):
        pasos = self.obtener_pasos_actuales()
        fila = self.lista_pasos.currentRow()
        ultima_fila = len(pasos) - 1

        if fila < 0 or fila >= ultima_fila:
            return

        pasos[fila], pasos[fila + 1] = pasos[fila + 1], pasos[fila]
        self.refrescar_lista_pasos()
        self.lista_pasos.setCurrentRow(fila + 1)

    def renumerar_pasos(self):
        self.refrescar_lista_pasos()

    def actualizar_estado_esp32_superior(self, estado, detalle="", brazo=1):
        textos = {
            "desconectada": f"ESP32 B{brazo}: Desconectada",
            "detectada": f"ESP32 B{brazo}: Detectada",
            "conectada": f"ESP32 B{brazo}: Conectada",
            "error": f"ESP32 B{brazo}: Error"
        }
        estilos = {
            "desconectada": (
                "color: #4d5b68; font-weight: 800; "
                "background-color: #eef3f7; border: 1px solid #d2dce5; "
                "border-radius: 10px; padding: 0px 10px;"
            ),
            "detectada": (
                "color: #7a4b00; font-weight: 800; "
                "background-color: #fff6df; border: 1px solid #e5cf91; "
                "border-radius: 10px; padding: 0px 10px;"
            ),
            "conectada": (
                "color: #0f6b2f; font-weight: 800; "
                "background-color: #e9f7ee; border: 1px solid #b9dfc5; "
                "border-radius: 10px; padding: 0px 10px;"
            ),
            "error": (
                "color: #8a1f11; font-weight: 800; "
                "background-color: #fdecea; border: 1px solid #efb4aa; "
                "border-radius: 10px; padding: 0px 10px;"
            )
        }

        etiqueta = self.estado_esp32_superior_2 if brazo == 2 else self.estado_esp32_superior

        etiqueta.setText(textos.get(estado, textos["desconectada"]))
        etiqueta.setStyleSheet(
            estilos.get(estado, estilos["desconectada"])
        )
        etiqueta.setToolTip(detalle)

    def actualizar_estado_kinect(self, conectada, detalle=""):
        if conectada:
            self.estado_kinect.setText("Kinect: Conectada")
            self.estado_kinect.setStyleSheet(
                "color: #0f6b2f; font-weight: 800; "
                "background-color: #e9f7ee; border: 1px solid #b9dfc5; "
                "border-radius: 10px; padding: 0px 10px;"
            )
        else:
            self.estado_kinect.setText("Kinect: Esperando")
            self.estado_kinect.setStyleSheet(
                "color: #7a4b00; font-weight: 800; "
                "background-color: #fff6df; border: 1px solid #e5cf91; "
                "border-radius: 10px; padding: 0px 10px;"
            )

        self.estado_kinect.setToolTip(detalle)

    def buscar_puertos_esp32(self):
        self.combo_puertos_esp32.clear()
        self.combo_puertos_esp32_2.clear()

        if not SERIAL_DISPONIBLE:
            self.estado_esp32.setText(
                "ESP32: pyserial no instalado\n"
                "En Raspberry ejecute: .venv/bin/python -m pip install pyserial"
            )
            self.estado_esp32_2.setText("Brazo 2: pyserial no instalado")
            self.btn_conectar_esp32.setEnabled(False)
            self.btn_conectar_esp32_2.setEnabled(False)
            self.actualizar_estado_esp32_superior(
                "error",
                "pyserial no está instalado en este entorno."
            )
            self.actualizar_estado_esp32_superior(
                "error",
                "pyserial no está instalado en este entorno.",
                brazo=2
            )
            self.registrar_esp32("pyserial no está disponible.")
            return

        puertos = []

        if list_ports is not None:
            puertos = [
                puerto.device for puerto in list_ports.comports()
                if (
                    puerto.device.startswith("/dev/ttyUSB")
                    or puerto.device.startswith("/dev/ttyACM")
                    or puerto.device.startswith("COM")
                )
            ]

        puertos_alias = sorted(glob.glob("/dev/robotdual_brazo*"))

        if not puertos:
            puertos = sorted(
                glob.glob("/dev/ttyUSB*") +
                glob.glob("/dev/ttyACM*") +
                glob.glob("COM*")
            )

        puertos = sorted(dict.fromkeys(puertos_alias + puertos))
        self.combo_puertos_esp32.addItems(puertos)
        self.combo_puertos_esp32_2.addItems(puertos)
        self.seleccionar_puerto_preferido(
            self.combo_puertos_esp32,
            puertos,
            ("/dev/robotdual_brazo1", "/dev/ttyUSB0", "/dev/ttyACM0"),
            0
        )
        self.seleccionar_puerto_preferido(
            self.combo_puertos_esp32_2,
            puertos,
            ("/dev/robotdual_brazo2", "/dev/ttyUSB1", "/dev/ttyACM1"),
            1
        )
        self.btn_conectar_esp32.setEnabled(bool(puertos))
        self.btn_conectar_esp32_2.setEnabled(bool(puertos))

        if puertos:
            self.estado_esp32.setText(f"Brazo 1: {len(puertos)} puerto(s) detectado(s)")
            self.estado_esp32_2.setText(f"Brazo 2: {len(puertos)} puerto(s) detectado(s)")
            self.actualizar_estado_esp32_superior(
                "detectada",
                "Puerto(s): " + ", ".join(puertos)
            )
            self.actualizar_estado_esp32_superior(
                "detectada",
                "Puerto(s): " + ", ".join(puertos),
                brazo=2
            )
            self.registrar_esp32("Puertos detectados: " + ", ".join(puertos))
        else:
            self.estado_esp32.setText("Brazo 1: sin puertos detectados")
            self.estado_esp32_2.setText("Brazo 2: sin puertos detectados")
            self.actualizar_estado_esp32_superior(
                "desconectada",
                "No se detectaron puertos seriales."
            )
            self.actualizar_estado_esp32_superior(
                "desconectada",
                "No se detectaron puertos seriales.",
                brazo=2
            )
            self.registrar_esp32("No se detectaron puertos seriales.")

    def seleccionar_puerto_preferido(self, combo, puertos, preferidos, indice_fallback):
        if not puertos:
            return

        for preferido in preferidos:
            if preferido in puertos:
                combo.setCurrentIndex(puertos.index(preferido))
                return

        indice = min(indice_fallback, len(puertos) - 1)
        combo.setCurrentIndex(indice)

    def conectar_esp32(self):
        if not SERIAL_DISPONIBLE:
            self.buscar_puertos_esp32()
            return

        puerto = self.combo_puertos_esp32.currentText().strip()

        if not puerto:
            self.estado_esp32.setText("Brazo 1: seleccione un puerto")
            self.actualizar_estado_esp32_superior(
                "detectada",
                "Seleccione un puerto serial."
            )
            return

        try:
            opciones_serial = dict(
                port=puerto,
                baudrate=115200,
                timeout=0,
                write_timeout=0.2,
                rtscts=False,
                dsrdtr=False
            )

            if sys.platform.startswith("linux"):
                opciones_serial["exclusive"] = True

            self.esp32_serial = serial.Serial()
            self.esp32_serial.dtr = False
            self.esp32_serial.rts = False

            for clave, valor in opciones_serial.items():
                setattr(self.esp32_serial, clave, valor)

            self.esp32_serial.open()
            self.esp32_serial.dtr = False
            self.esp32_serial.rts = False
            self.esp32_serial.reset_input_buffer()
            self.esp32_serial.reset_output_buffer()
        except serial.SerialException as error:
            self.esp32_serial = None
            self.estado_esp32.setText("Brazo 1: error de conexión")
            self.actualizar_estado_esp32_superior(
                "error",
                f"No se pudo conectar a {puerto}."
            )
            self.registrar_esp32(f"Error conectando a {puerto}: {error}")
            return

        self.estado_esp32.setText(f"Brazo 1: conectada en {puerto}")
        self.actualizar_estado_esp32_superior(
            "conectada",
            f"Conectada en {puerto} a 115200 baudios."
        )
        self.btn_conectar_esp32.setEnabled(False)
        self.btn_desconectar_esp32.setEnabled(True)
        self.ultimo_comando_j1 = None
        self.buffer_serial_esp32.clear()
        self.ultima_linea_esp32 = ""
        self.repeticiones_linea_esp32 = 0
        self.lineas_esp32_suprimidas = 0
        self.ultimo_envio_esp32.clear()
        self.resetear_estado_control_esp32(1)
        self.marcar_centro_rutina(1, False)
        self.registrar_esp32(f"[B1] Conectado a {puerto} a 115200 baudios.")
        self.registrar_esp32("[B1] ESP32 conectada. Lectura serial preparada.")
        QTimer.singleShot(700, self.iniciar_lectura_esp32)

    def conectar_esp32_brazo2(self):
        if not SERIAL_DISPONIBLE:
            self.buscar_puertos_esp32()
            return

        puerto = self.combo_puertos_esp32_2.currentText().strip()

        if not puerto:
            self.estado_esp32_2.setText("Brazo 2: seleccione un puerto")
            self.actualizar_estado_esp32_superior(
                "detectada",
                "Seleccione un puerto serial para el segundo brazo.",
                brazo=2
            )
            return

        try:
            opciones_serial = dict(
                port=puerto,
                baudrate=115200,
                timeout=0,
                write_timeout=0.2,
                rtscts=False,
                dsrdtr=False
            )

            if sys.platform.startswith("linux"):
                opciones_serial["exclusive"] = True

            self.esp32_serial_2 = serial.Serial()
            self.esp32_serial_2.dtr = False
            self.esp32_serial_2.rts = False

            for clave, valor in opciones_serial.items():
                setattr(self.esp32_serial_2, clave, valor)

            self.esp32_serial_2.open()
            self.esp32_serial_2.dtr = False
            self.esp32_serial_2.rts = False
            self.esp32_serial_2.reset_input_buffer()
            self.esp32_serial_2.reset_output_buffer()
        except serial.SerialException as error:
            self.esp32_serial_2 = None
            self.estado_esp32_2.setText("Brazo 2: error de conexión")
            self.actualizar_estado_esp32_superior(
                "error",
                f"No se pudo conectar a {puerto}.",
                brazo=2
            )
            self.registrar_esp32(f"[B2] Error conectando a {puerto}: {error}")
            return

        self.estado_esp32_2.setText(f"Brazo 2: conectada en {puerto}")
        self.actualizar_estado_esp32_superior(
            "conectada",
            f"Conectada en {puerto} a 115200 baudios.",
            brazo=2
        )
        self.btn_conectar_esp32_2.setEnabled(False)
        self.btn_desconectar_esp32_2.setEnabled(True)
        self.buffer_serial_esp32_2.clear()
        self.ultima_linea_esp32_2 = ""
        self.repeticiones_linea_esp32_2 = 0
        self.lineas_esp32_2_suprimidas = 0
        self.ultimo_envio_esp32_2.clear()
        self.resetear_estado_control_esp32(2)
        self.marcar_centro_rutina(2, False)
        self.registrar_esp32(f"[B2] Conectado a {puerto} a 115200 baudios.")
        self.registrar_esp32("[B2] ESP32 conectada. Lectura serial preparada.")
        QTimer.singleShot(700, self.iniciar_lectura_esp32_brazo2)

    def iniciar_lectura_esp32(self):
        if self.esp32_serial is None or not self.esp32_serial.is_open:
            return

        try:
            self.esp32_serial.reset_input_buffer()
        except serial.SerialException as error:
            self.registrar_esp32(f"Error preparando ESP32: {error}")
            self.desconectar_esp32(enviar_stop=False)
            return

        self.buffer_serial_esp32.clear()
        self.timer_serial_esp32.start()
        self.enviar_comando_esp32("RELE1:OFF", registrar_envio=False)
        self.enviar_comando_esp32("RELE2:OFF", registrar_envio=False)
        self.enviar_comando_esp32("DRIVERS OFF", registrar_envio=False)
        self.enviar_comando_esp32("POS", registrar_envio=False)
        self.resetear_estado_control_esp32(1)
        self.registrar_esp32("[B1] ESP32 lista. Posición real solicitada.")

    def iniciar_lectura_esp32_brazo2(self):
        if self.esp32_serial_2 is None or not self.esp32_serial_2.is_open:
            return

        try:
            self.esp32_serial_2.reset_input_buffer()
        except serial.SerialException as error:
            self.registrar_esp32(f"[B2] Error preparando ESP32: {error}")
            self.desconectar_esp32_brazo2(enviar_stop=False)
            return

        self.buffer_serial_esp32_2.clear()
        self.timer_serial_esp32_2.start()
        self.enviar_comando_esp32_brazo2("RELE1:OFF", registrar_envio=False)
        self.enviar_comando_esp32_brazo2("RELE2:OFF", registrar_envio=False)
        self.enviar_comando_esp32_brazo2("DRIVERS OFF", registrar_envio=False)
        self.enviar_comando_esp32_brazo2("POS", registrar_envio=False)
        self.resetear_estado_control_esp32(2)
        self.registrar_esp32("[B2] ESP32 lista. Posición real solicitada.")

    def desconectar_esp32(self, enviar_stop=True):
        self.apagar_salidas_esp32_antes_de_cerrar(1, enviar_stop=enviar_stop)

        if self.control_cintura_activo:
            self.desactivar_control_cintura(
                "ESP32 desconectada: base detenida",
                enviar_stop=False
            )

        if self.control_codo_activo:
            self.desactivar_control_codo(
                "ESP32 desconectada: codo detenido",
                enviar_stop=False
            )

        if self.control_hombro_activo:
            self.desactivar_control_hombro(
                "ESP32 desconectada: hombro detenido",
                enviar_stop=False
            )

        if self.control_muneca_activo:
            self.desactivar_control_muneca(
                "ESP32 desconectada: muñeca detenida",
                enviar_stop=False
            )

        if self.control_muneca_giro_activo:
            self.desactivar_control_muneca_giro(
                "ESP32 desconectada: giro de muñeca detenido",
                enviar_stop=False
            )

        self.timer_serial_esp32.stop()

        if self.esp32_serial is not None:
            try:
                self.esp32_serial.close()
            except serial.SerialException:
                pass

        self.esp32_serial = None
        self.buffer_serial_esp32.clear()
        self.ultimo_comando_j1 = None
        self.ultimo_envio_esp32.clear()
        self.resetear_estado_control_esp32(1)
        self.marcar_centro_rutina(1, False)
        self.btn_conectar_esp32.setEnabled(True)
        self.btn_desconectar_esp32.setEnabled(False)
        self.estado_esp32.setText("ESP32: desconectada")
        self.actualizar_estado_esp32_superior(
            "desconectada",
            "Puerto serial cerrado."
        )
        self.registrar_esp32("Conexión cerrada.")

    def desconectar_esp32_brazo2(self, enviar_stop=True):
        self.timer_serial_esp32_2.stop()
        self.apagar_salidas_esp32_antes_de_cerrar(2, enviar_stop=enviar_stop)

        if self.esp32_serial_2 is not None:
            try:
                self.esp32_serial_2.close()
            except serial.SerialException:
                pass

        self.esp32_serial_2 = None
        self.buffer_serial_esp32_2.clear()
        self.ultimo_envio_esp32_2.clear()
        self.resetear_estado_control_esp32(2)
        self.marcar_centro_rutina(2, False)
        self.btn_conectar_esp32_2.setEnabled(True)
        self.btn_desconectar_esp32_2.setEnabled(False)
        self.estado_esp32_2.setText("Brazo 2: desconectada")
        self.actualizar_estado_esp32_superior(
            "desconectada",
            "Puerto serial cerrado.",
            brazo=2
        )
        self.registrar_esp32("[B2] Conexión cerrada.")

    def apagar_salidas_esp32_antes_de_cerrar(self, brazo, enviar_stop=True):
        puerto = self.esp32_serial_2 if brazo == 2 else self.esp32_serial

        if puerto is None or not puerto.is_open:
            return

        comandos = ["RELE1:OFF", "RELE2:OFF", "DRIVERS OFF"]

        if enviar_stop:
            comandos.insert(0, "STOP")

        try:
            for comando in comandos:
                puerto.write(f"{comando}\n".encode("utf-8"))
                puerto.flush()
                time.sleep(0.03)
        except serial.SerialException:
            pass

    def enviar_comando_manual_esp32(self):
        comando = self.entrada_comando_esp32.text().strip()

        if not comando:
            return

        self.enviar_comando_esp32_activa(comando)
        self.entrada_comando_esp32.clear()

    def limpiar_log_esp32(self):
        self.log_esp32.clear()

    def paquete_tiene_operador(self, paquete):
        if not paquete:
            return False

        cuerpos = paquete.get("bodies", [])
        return bool(cuerpos)

    def control_b1_activo(self):
        return any(brazo == 1 for brazo, _ in self.control_dual_individual_activos)

    def entrar_operador_perdido_derecho(self):
        if self.estado_operador_derecho == "OPERADOR_PERDIDO":
            return

        self.estado_operador_derecho = "OPERADOR_PERDIDO"
        activos_b1 = [
            eje for brazo, eje in self.control_dual_individual_activos
            if brazo == 1
        ]
        if activos_b1:
            self.enviar_comando_kinect_dual(1, "STOP", registrar_envio=True)
            for eje in activos_b1:
                self.desactivar_control_dual_individual(
                    1, eje, "OPERADOR_PERDIDO: B1 detenido", enviar_stop=False
                )

        self.panel_camara.estado_cintura.setText(
            "OPERADOR_PERDIDO: B1 bloqueado; reanude/recalibre explícitamente"
        )

    def obtener_joints_operador_derecho(self, paquete):
        cuerpos = paquete.get("bodies", []) if paquete else []
        ahora = time.monotonic()

        if self.estado_operador_derecho == "OPERADOR_PERDIDO":
            return None

        cuerpo_seleccionado = None
        if self.operador_derecho_id is None:
            if cuerpos:
                cuerpo_seleccionado = cuerpos[0]
                self.operador_derecho_id = cuerpo_seleccionado.get("id")
        else:
            cuerpo_seleccionado = next(
                (
                    cuerpo for cuerpo in cuerpos
                    if cuerpo.get("id") == self.operador_derecho_id
                ),
                None
            )

        if cuerpo_seleccionado is None:
            if self.control_b1_activo():
                if self.inicio_perdida_operador_derecho is None:
                    self.inicio_perdida_operador_derecho = ahora
                    self.estado_operador_derecho = "PERDIDA_TEMPORAL"
                elif (
                    ahora - self.inicio_perdida_operador_derecho
                    >= KINECT_PERDIDA_OPERADOR_DERECHO_S
                ):
                    self.entrar_operador_perdido_derecho()
            return None

        self.inicio_perdida_operador_derecho = None
        self.estado_operador_derecho = "SEGUIMIENTO"
        return cuerpo_seleccionado.get("joints", {})

    def algun_control_kinect_activo(self):
        return any((
            self.control_dual_activo,
            bool(self.control_dual_individual_activos),
            self.control_cintura_activo,
            self.control_codo_activo,
            self.control_hombro_activo,
            self.control_muneca_activo,
            self.control_muneca_giro_activo
        ))

    def control_b2_activo(self):
        return any(brazo == 2 for brazo, _ in self.control_dual_individual_activos)

    def entrar_operador_perdido_izquierdo(self):
        if self.estado_operador_izquierdo == "OPERADOR_PERDIDO":
            return

        self.estado_operador_izquierdo = "OPERADOR_PERDIDO"
        activos_b2 = [
            eje for brazo, eje in self.control_dual_individual_activos
            if brazo == 2
        ]
        if activos_b2:
            self.enviar_comando_kinect_dual(2, "STOP", registrar_envio=True)
            for eje in activos_b2:
                self.desactivar_control_dual_individual(
                    2, eje, "OPERADOR_PERDIDO: B2 detenido", enviar_stop=False
                )

        self.panel_camara.estado_b2_base.setText(
            "B2 OPERADOR_PERDIDO: bloqueado; reanude/recalibre explícitamente"
        )

    def obtener_joints_operador_izquierdo(self, paquete):
        cuerpos = paquete.get("bodies", []) if paquete else []
        ahora = time.monotonic()

        if self.estado_operador_izquierdo == "OPERADOR_PERDIDO":
            return None

        cuerpo_seleccionado = None
        if self.operador_izquierdo_id is None:
            if cuerpos:
                cuerpo_seleccionado = cuerpos[0]
                self.operador_izquierdo_id = cuerpo_seleccionado.get("id")
        else:
            cuerpo_seleccionado = next(
                (
                    cuerpo for cuerpo in cuerpos
                    if cuerpo.get("id") == self.operador_izquierdo_id
                ),
                None
            )

        if cuerpo_seleccionado is None:
            # Durante el arranque o una calibración puede tardar en llegar el
            # primer cuerpo Kinect. No convertir esa espera en un bloqueo
            # permanente que obligue a reiniciar la interfaz.
            if self.control_b2_activo():
                if self.inicio_perdida_operador_izquierdo is None:
                    self.inicio_perdida_operador_izquierdo = ahora
                    self.estado_operador_izquierdo = "PERDIDA_TEMPORAL"
                elif (
                    ahora - self.inicio_perdida_operador_izquierdo
                    >= KINECT_PERDIDA_OPERADOR_DERECHO_S
                ):
                    self.entrar_operador_perdido_izquierdo()
            return None

        self.inicio_perdida_operador_izquierdo = None
        self.estado_operador_izquierdo = "SEGUIMIENTO"
        return cuerpo_seleccionado.get("joints", {})

    def retornar_a_cero_por_kinect_perdida(self):
        ahora = time.monotonic()

        if ahora - self.ultimo_retorno_kinect_perdida < 3.0:
            return

        self.ultimo_retorno_kinect_perdida = ahora
        self.enviar_motores_kinect_a_cero(registrar=False)
        self.registrar_esp32("Kinect perdió el esqueleto: retorno automático a 0°.")

    def enviar_motores_kinect_a_cero(self, registrar=True):
        if self.control_dual_activo or self.control_dual_individual_activos:
            brazos = {brazo for brazo, _ in self.control_dual_individual_activos}

            if self.control_dual_activo or not brazos:
                brazos = {1, 2}

            if any(not self.esp32_brazo_disponible(brazo) for brazo in brazos):
                self.registrar_esp32(
                    "Conecte la ESP32 del brazo activo antes de retornar por Kinect."
                )
                return

            for brazo in sorted(brazos):
                for comando in ("GOTO", "GOTO2", "GOTO3", "GOTO4", "GOTO5"):
                    velocidad = self.velocidad_eje(comando, brazo)
                    self.enviar_comando_kinect_dual(
                        brazo,
                        f"{comando} 0 {velocidad}",
                        registrar_envio=registrar
                    )

            return

        if not self.esp32_kinect_disponible():
            self.registrar_esp32(
                "Conecte la ESP32 seleccionada antes de retornar por Kinect."
            )
            return

        for comando in ("GOTO", "GOTO2", "GOTO3", "GOTO4", "GOTO5"):
            velocidad = self.velocidad_eje(comando, self.brazo_kinect_actual())
            self.enviar_comando_kinect(
                f"{comando} 0 {velocidad}",
                leer_respuesta=False,
                registrar_envio=registrar
            )

    def desactivar_controles_kinect_por_perdida(self):
        self.desactivar_controles_dual_individuales(
            "Operador perdido: controles individuales detenidos",
            enviar_stop=False
        )
        self.desactivar_control_dual(
            "Operador perdido: control dual detenido",
            enviar_stop=False
        )
        self.desactivar_control_cintura(
            "Operador perdido: retornando base a 0°",
            enviar_stop=False
        )
        self.desactivar_control_codo(
            "Operador perdido: retornando codo a 0°",
            enviar_stop=False
        )
        self.desactivar_control_hombro(
            "Operador perdido: retornando hombro a 0°",
            enviar_stop=False
        )
        self.desactivar_control_muneca(
            "Operador perdido: retornando muñeca a 0°",
            enviar_stop=False
        )
        self.desactivar_control_muneca_giro(
            "Operador perdido: retornando giro a 0°",
            enviar_stop=False
        )

    def limite_hombro_por_brazo(self, brazo):
        return LIMITE_HOMBRO_BRAZO2_PASOS if brazo == 2 else LIMITE_HOMBRO_PRUEBA_PASOS

    def rango_hombro_grados_por_brazo(self, brazo):
        return (
            LIMITE_HOMBRO_BRAZO2_GRADOS
            if brazo == 2
            else LIMITE_HOMBRO_BRAZO1_GRADOS
        )

    def limite_codo_por_brazo(self, brazo):
        return LIMITE_CODO_BRAZO2_PASOS if brazo == 2 else LIMITE_CODO_PRUEBA_PASOS

    def limites_codo_por_brazo(self, brazo):
        if brazo == 2:
            return LIMITE_CODO_BRAZO2_NEGATIVO_PASOS, LIMITE_CODO_BRAZO2_PASOS

        return -LIMITE_CODO_PRUEBA_PASOS, LIMITE_CODO_PRUEBA_PASOS

    def rango_velocidad_eje(self, comando_base, brazo=1):
        return VELOCIDAD_EJE_RANGOS.get(brazo, VELOCIDAD_EJE_RANGOS[1]).get(
            comando_base,
            (1, 255)
        )

    def velocidad_eje(self, comando_base, brazo=1, velocidad_general=None):
        if velocidad_general is None:
            velocidad_general = self.slider_velocidad_m1.value()

        minimo, maximo = self.rango_velocidad_eje(comando_base, brazo)
        velocidad_general = max(0, min(255, int(velocidad_general)))
        velocidad = minimo + (velocidad_general / 255.0) * (maximo - minimo)
        return max(minimo, min(maximo, round(velocidad / 5) * 5))

    def grados_a_pasos_manual(self, articulacion, grados, brazo=1):
        if articulacion == "J1":
            return round((grados / 90) * LIMITE_BASE_PRUEBA_PASOS)

        if articulacion == "J2":
            return round(
                (grados / self.rango_hombro_grados_por_brazo(brazo))
                * self.limite_hombro_por_brazo(brazo)
            )

        if articulacion == "J3":
            if brazo == 2:
                if grados < 0:
                    return round(
                        (grados / RANGO_CODO_BRAZO2_NEGATIVO_GRADOS)
                        * abs(LIMITE_CODO_BRAZO2_NEGATIVO_PASOS)
                    )

                return round(
                    (grados / RANGO_CODO_BRAZO2_GRADOS)
                    * LIMITE_CODO_BRAZO2_PASOS
                )

            rango_grados = (
                RANGO_CODO_BRAZO2_GRADOS
                if brazo == 2
                else RANGO_CODO_BRAZO1_GRADOS
            )
            return round((grados / rango_grados) * self.limite_codo_por_brazo(brazo))

        if articulacion == "J4":
            limite_horario = (
                LIMITE_MUNECA_GIRO_HORARIO_BRAZO1_PASOS
                if brazo == 1 else LIMITE_MUNECA_GIRO_HORARIO_BRAZO2_PASOS
            )
            limite_antihorario = (
                LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO1_PASOS
                if brazo == 1 else LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO2_PASOS
            )
            if grados < 0:
                rango_negativo = 90
                return round((grados / rango_negativo) * limite_horario)

            rango_positivo = 90
            return round((grados / rango_positivo) * limite_antihorario)

        if articulacion == "J5":
            return round((grados / 90) * LIMITE_MUNECA_PRUEBA_PASOS)

        return 0

    def pasos_a_grados_manual(self, motor, pasos):
        if motor == "M1":
            return round((pasos / LIMITE_BASE_PRUEBA_PASOS) * 90)

        if motor == "M2":
            return round((pasos / LIMITE_HOMBRO_PRUEBA_PASOS) * LIMITE_HOMBRO_BRAZO1_GRADOS)

        if motor == "M3":
            return round((pasos / LIMITE_CODO_PRUEBA_PASOS) * 100)

        if motor == "M4":
            if pasos < 0:
                return round((pasos / LIMITE_MUNECA_GIRO_HORARIO_BRAZO1_PASOS) * 90)

            return round((pasos / LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO1_PASOS) * 90)

        if motor == "M5":
            return round((pasos / LIMITE_MUNECA_PRUEBA_PASOS) * 90)

        return 0

    def pasos_a_grados_articulacion_manual(self, articulacion, pasos, brazo=1):
        if articulacion == "J1":
            return round((pasos / LIMITE_BASE_PRUEBA_PASOS) * 90)

        if articulacion == "J2":
            return round(
                (pasos / self.limite_hombro_por_brazo(brazo))
                * self.rango_hombro_grados_por_brazo(brazo)
            )

        if articulacion == "J3":
            if brazo == 2:
                if pasos < 0:
                    return round(
                        (pasos / abs(LIMITE_CODO_BRAZO2_NEGATIVO_PASOS))
                        * RANGO_CODO_BRAZO2_NEGATIVO_GRADOS
                    )

                return round(
                    (pasos / LIMITE_CODO_BRAZO2_PASOS)
                    * RANGO_CODO_BRAZO2_GRADOS
                )

            rango_grados = (
                RANGO_CODO_BRAZO2_GRADOS
                if brazo == 2
                else RANGO_CODO_BRAZO1_GRADOS
            )
            return round((pasos / self.limite_codo_por_brazo(brazo)) * rango_grados)

        if articulacion == "J4":
            limite_horario = (
                LIMITE_MUNECA_GIRO_HORARIO_BRAZO1_PASOS
                if brazo == 1 else LIMITE_MUNECA_GIRO_HORARIO_BRAZO2_PASOS
            )
            limite_antihorario = (
                LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO1_PASOS
                if brazo == 1 else LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO2_PASOS
            )
            if pasos < 0:
                rango_negativo = 90
                return round((pasos / limite_horario) * rango_negativo)

            rango_positivo = 90
            return round((pasos / limite_antihorario) * rango_positivo)

        if articulacion == "J5":
            return round((pasos / LIMITE_MUNECA_PRUEBA_PASOS) * 90)

        return 0

    def sincronizar_control_manual_desde_posiciones(self):
        if not hasattr(self, "brazo_izquierdo"):
            return

        configuraciones = (
            (
                self.brazo_izquierdo,
                self.posiciones_esp32,
                self.pinza_actual,
                {
                    "J1": ("M1", -90, 90),
                    "J2": ("M2", -LIMITE_HOMBRO_BRAZO1_GRADOS, LIMITE_HOMBRO_BRAZO1_GRADOS),
                    "J3": ("M3", -RANGO_CODO_BRAZO1_GRADOS, RANGO_CODO_BRAZO1_GRADOS),
                    "J4": ("M4", -180, 90),
                    "J5": ("M5", -90, 90)
                }
            ),
            (
                self.brazo_derecho,
                self.posiciones_esp32_2,
                self.pinza_actual_2,
                {
                    "J1": ("M1", -90, 90),
                    "J2": ("M2", -LIMITE_HOMBRO_BRAZO2_GRADOS, LIMITE_HOMBRO_BRAZO2_GRADOS),
                    "J3": (
                        "M3",
                        -RANGO_CODO_BRAZO2_NEGATIVO_GRADOS,
                        RANGO_CODO_BRAZO2_GRADOS
                    ),
                    "J4": ("M4", -90, 90),
                    "J5": ("M5", -90, 90)
                }
            )
        )
        self.sincronizando_control_manual = True

        try:
            for indice, (panel, posiciones, pinza, conversiones) in enumerate(configuraciones, start=1):
                for articulacion, (motor, minimo, maximo) in conversiones.items():
                    grados = self.pasos_a_grados_articulacion_manual(
                        articulacion,
                        int(posiciones.get(motor, 0)),
                        indice
                    )
                    grados = max(minimo, min(maximo, grados))
                    slider = panel.sliders[articulacion]
                    input_valor = panel.inputs_valor[articulacion]
                    slider.blockSignals(True)
                    input_valor.blockSignals(True)
                    slider.setValue(grados)
                    input_valor.setValue(grados)
                    slider.blockSignals(False)
                    input_valor.blockSignals(False)
                    panel.valores[articulacion] = grados

                panel.servo_btn.blockSignals(True)
                panel.servo_btn.setChecked(pinza == "CLOSE")
                panel.servo_btn.setText("CERRAR" if pinza == "CLOSE" else "ABRIR")
                panel.servo_btn.blockSignals(False)
        finally:
            self.sincronizando_control_manual = False

    def controlar_articulacion_manual(self, articulacion, grados, brazo=1):
        if self.sincronizando_control_manual:
            return

        if brazo == 2:
            comandos = {
                "J1": ("GOTO", "M1"),
                "J2": ("GOTO2", "M2"),
                "J3": ("GOTO3", "M3"),
                "J4": ("GOTO4", "M4"),
                "J5": ("GOTO5", "M5")
            }
            posiciones = self.posiciones_esp32_2
            serial_abierto = self.esp32_serial_2 is not None and self.esp32_serial_2.is_open
            enviar = self.enviar_comando_esp32_brazo2
        else:
            comandos = {
                "J1": ("GOTO", "M1"),
                "J2": ("GOTO2", "M2"),
                "J3": ("GOTO3", "M3"),
                "J4": ("GOTO4", "M4"),
                "J5": ("GOTO5", "M5")
            }
            posiciones = self.posiciones_esp32
            serial_abierto = self.esp32_serial is not None and self.esp32_serial.is_open
            enviar = self.enviar_comando_esp32

        if articulacion not in comandos:
            return

        comando_base, motor = comandos[articulacion]
        pasos = self.grados_a_pasos_manual(articulacion, grados, brazo)
        velocidad = self.velocidad_eje(comando_base, brazo)
        comando = f"{comando_base} {pasos} {velocidad}"

        if not serial_abierto:
            enviar(comando, leer_respuesta=False) if brazo == 1 else enviar(comando)
            return

        clave = f"B{brazo}:{articulacion}"

        if self.ultimo_comando_manual_articulacion.get(clave) == comando:
            return

        self.ultimo_comando_manual_articulacion[clave] = comando
        posiciones[motor] = pasos

        # Solo se conserva el último objetivo de cada eje. Los valores
        # intermedios del arrastre del slider ya no se acumulan en el puerto.
        self.comandos_manual_pendientes[f"B{brazo}:{articulacion}"] = (
            brazo, comando, enviar
        )
        if not self.timer_comandos_manual.isActive():
            self.timer_comandos_manual.start()

    def _enviar_comandos_manual_pendientes(self):
        if not self.comandos_manual_pendientes:
            self.timer_comandos_manual.stop()
            return

        pendientes = self.comandos_manual_pendientes
        self.comandos_manual_pendientes = {}
        for brazo, comando, enviar in pendientes.values():
            if brazo == 2:
                enviar(comando, registrar_envio=False)
            else:
                enviar(comando, leer_respuesta=False, registrar_envio=False)

    def enviar_movimiento_relativo_esp32(self, motor, signo):
        configuracion = {
            "M1": ("GOTO", PASO_MANUAL_BASE_PASOS, -LIMITE_BASE_PRUEBA_PASOS, LIMITE_BASE_PRUEBA_PASOS),
            "M2": ("GOTO2", PASO_MANUAL_HOMBRO_PASOS, -LIMITE_HOMBRO_PRUEBA_PASOS, LIMITE_HOMBRO_PRUEBA_PASOS),
            "M3": ("GOTO3", PASO_MANUAL_CODO_PASOS, -LIMITE_CODO_PRUEBA_PASOS, LIMITE_CODO_PRUEBA_PASOS),
            "M4": (
                "GOTO4",
                PASO_MANUAL_MUNECA_GIRO_BRAZO1_PASOS,
                -LIMITE_MUNECA_GIRO_HORARIO_BRAZO1_PASOS,
                LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO1_PASOS
            ),
            "M5": ("GOTO5", PASO_MANUAL_MUNECA_PASOS, -LIMITE_MUNECA_PRUEBA_PASOS, LIMITE_MUNECA_PRUEBA_PASOS)
        }

        if motor not in configuracion:
            return

        comando_posicion, paso, minimo, maximo = configuracion[motor]
        posicion_actual = int(self.posiciones_esp32.get(motor, 0))
        objetivo = max(minimo, min(maximo, posicion_actual + signo * paso))
        velocidad = self.velocidad_eje(comando_posicion, 1)

        if self.esp32_serial is None or not self.esp32_serial.is_open:
            self.enviar_comando_esp32(f"{comando_posicion} {objetivo} {velocidad}")
            return

        self.posiciones_esp32[motor] = objetivo
        self.sincronizar_control_manual_desde_posiciones()
        self.enviar_comando_esp32(f"{comando_posicion} {objetivo} {velocidad}")

    def enviar_movimiento_relativo_esp32_brazo2(self, motor, signo):
        configuracion = {
            "M1": ("GOTO", PASO_MANUAL_BASE_PASOS, -LIMITE_BASE_PRUEBA_PASOS, LIMITE_BASE_PRUEBA_PASOS),
            "M2": ("GOTO2", PASO_MANUAL_HOMBRO_BRAZO2_PASOS, -LIMITE_HOMBRO_BRAZO2_PASOS, LIMITE_HOMBRO_BRAZO2_PASOS),
            "M3": (
                "GOTO3",
                PASO_MANUAL_CODO_BRAZO2_PASOS,
                LIMITE_CODO_BRAZO2_NEGATIVO_PASOS,
                LIMITE_CODO_BRAZO2_PASOS
            ),
            "M4": (
                "GOTO4",
                PASO_MANUAL_MUNECA_GIRO_PASOS,
                -LIMITE_MUNECA_GIRO_HORARIO_BRAZO2_PASOS,
                LIMITE_MUNECA_GIRO_ANTIHORARIO_BRAZO2_PASOS
            ),
            "M5": ("GOTO5", PASO_MANUAL_MUNECA_PASOS, -LIMITE_MUNECA_PRUEBA_PASOS, LIMITE_MUNECA_PRUEBA_PASOS)
        }

        if motor not in configuracion:
            return

        comando_posicion, paso, minimo, maximo = configuracion[motor]
        posicion_actual = int(self.posiciones_esp32_2.get(motor, 0))
        objetivo = max(minimo, min(maximo, posicion_actual + signo * paso))
        velocidad = self.velocidad_eje(comando_posicion, 2)
        self.posiciones_esp32_2[motor] = objetivo
        self.sincronizar_control_manual_desde_posiciones()
        self.enviar_comando_esp32_brazo2(
            f"{comando_posicion} {objetivo} {velocidad}"
        )

    def enviar_motores_a_cero(self, registrar=True):
        if self.brazo_esp32_actual() == 2:
            if self.esp32_serial_2 is None or not self.esp32_serial_2.is_open:
                self.registrar_esp32("Conecte la ESP32 del brazo 2 antes de enviar motores a 0°.")
                return

            for comando in ("GOTO", "GOTO2", "GOTO3", "GOTO4", "GOTO5"):
                velocidad = self.velocidad_eje(comando, 2)
                self.enviar_comando_esp32_brazo2(
                    f"{comando} 0 {velocidad}",
                    registrar_envio=registrar
                )

            self.posiciones_esp32_2 = {
                "M1": 0,
                "M2": 0,
                "M3": 0,
                "M4": 0,
                "M5": 0
            }
            self.sincronizar_control_manual_desde_posiciones()
            self.registrar_esp32("[B2] Retorno a 0° enviado.")
            return

        if self.esp32_serial is None or not self.esp32_serial.is_open:
            self.registrar_esp32("Conecte la ESP32 antes de enviar motores a 0°.")
            return

        comandos = [
            "GOTO",
            "GOTO2",
            "GOTO3",
            "GOTO4",
            "GOTO5"
        ]

        for comando in comandos:
            velocidad = self.velocidad_eje(comando, 1)
            self.enviar_comando_esp32(
                f"{comando} 0 {velocidad}",
                leer_respuesta=False,
                registrar_envio=registrar
            )

        self.posiciones_esp32 = {
            "M1": 0,
            "M2": 0,
            "M3": 0,
            "M4": 0,
            "M5": 0
        }
        self.sincronizar_control_manual_desde_posiciones()
        self.registrar_esp32("Retorno a 0° enviado.")

    def controlar_motor_1_desde_j1(self, valor):
        if self.control_cintura_activo:
            return

        velocidad = self.velocidad_eje("GOTO", self.brazo_kinect_actual())

        if valor > 95:
            comando = f"M1+ {velocidad}"
        elif valor < 85:
            comando = f"M1- {velocidad}"
        else:
            comando = "STOP"

        if comando == self.ultimo_comando_j1:
            return

        self.ultimo_comando_j1 = comando
        self.enviar_comando_esp32(comando, leer_respuesta=False)

    def actualizar_mediciones_dual(self, paquete):
        for estado in self.dual_estados.values():
            if estado["brazo"] == 1:
                joints = self.obtener_joints_operador_derecho(paquete)
                estado["mediciones"] = self.obtener_mediciones_lado(
                    paquete, estado["lado"], joints_override=joints
                ) if joints is not None else {}
                self.acumular_muestra_calibracion_b1(estado)
                if joints is not None:
                    self.depurar_angulos_codo_experimental(
                        paquete, joints_override=joints
                    )
                    self.depurar_muneca_b1_experimental(
                        joints, estado["mediciones"].get("muneca")
                    )
            else:
                joints = self.obtener_joints_operador_izquierdo(paquete)
                estado["mediciones"] = self.obtener_mediciones_lado(
                    paquete, estado["lado"], joints_override=joints
                ) if joints is not None else {}
                self.acumular_muestra_calibracion_b2(estado)

    def obtener_mediciones_lado(self, paquete, lado, joints_override=None):
        joints = joints_override if joints_override is not None else self.obtener_joints_operador(paquete)

        if joints is None:
            return {}

        hombro = joints.get(f"Shoulder{lado}")
        codo = joints.get(f"Elbow{lado}")
        muneca = joints.get(f"Wrist{lado}")
        punta = joints.get(f"HandTip{lado}")
        pulgar = joints.get(f"Thumb{lado}")
        torso = joints.get("SpineMid") or joints.get("SpineBase")
        mediciones = {}

        if self.joints_validos(hombro, muneca):
            diferencia_x = muneca.get("x", 0) - hombro.get("x", 0)

            if abs(diferencia_x) <= 1.2:
                mediciones["base"] = diferencia_x

        if self.joints_validos(hombro, codo):
            dx = codo.get("x", 0) - hombro.get("x", 0)
            dy = codo.get("y", 0) - hombro.get("y", 0)
            lateral = abs(dx)

            if lateral >= 0.01 or abs(dy) >= 0.01:
                mediciones["hombro"] = math.degrees(math.atan2(dy, lateral))

        if self.joints_validos(torso, hombro, codo):
            hombro_torso = self.calcular_hombro_relativo_torso(torso, hombro, codo)

            if hombro_torso is not None:
                mediciones["hombro_torso"] = hombro_torso

        if self.joints_validos(hombro, codo, muneca):
            angulo_codo = (
                self.calcular_flexion_codo_anatomica(hombro, codo, muneca)
                if lado in ("Right", "Left")
                else self.calcular_angulo_codo_continuo(hombro, codo, muneca)
            )
            angulo_codo_experimental = self.calcular_angulo_codo_experimental(
                hombro,
                codo,
                muneca
            )
            angulo_codo_hibrido = self.calcular_codo_hibrido(
                hombro,
                codo,
                muneca,
                lado
            )

            if angulo_codo is not None:
                mediciones["codo"] = angulo_codo
                mediciones["altura_codo"] = muneca.get("y", 0) - codo.get("y", 0)

            if angulo_codo_experimental is not None:
                mediciones["codo_experimental"] = angulo_codo_experimental

            if angulo_codo_hibrido is not None:
                mediciones["codo_hibrido"] = angulo_codo_hibrido

        if self.joints_validos(muneca, punta):
            if lado == "Right":
                # M5-B1 debe depender de la flexion relativa de la muñeca,
                # no de la altura absoluta de la mano en la imagen.
                mediciones["muneca"] = self.calcular_flexion_muneca_anatomica_b1(
                    codo, muneca, punta
                )
            else:
                # M5-B2 usa la misma referencia anatomica 3D que B1, pero
                # conserva su estado, calibracion y procesamiento propios.
                mediciones["muneca"] = self.calcular_flexion_muneca_anatomica_b2(
                    codo, muneca, punta
                )

        if self.joints_validos(pulgar, punta):
            mediciones["giro"] = pulgar.get("x", 0) - punta.get("x", 0)

        cuerpos = paquete.get("bodies", []) if paquete else []

        if cuerpos:
            mediciones["mano"] = cuerpos[0].get(f"hand{lado}")

        return mediciones

    def esp32_dual_disponible(self):
        return (
            self.esp32_serial is not None and self.esp32_serial.is_open and
            self.esp32_serial_2 is not None and self.esp32_serial_2.is_open
        )

    def esp32_brazo_disponible(self, brazo):
        if brazo == 2:
            return self.esp32_serial_2 is not None and self.esp32_serial_2.is_open

        return self.esp32_serial is not None and self.esp32_serial.is_open

    def enviar_comando_kinect_dual(self, brazo, comando, registrar_envio=False):
        if brazo == 2:
            comando = self.traducir_comando_brazo2(comando)
            self.enviar_comando_esp32_brazo2(
                comando,
                registrar_envio=registrar_envio
            )
            return

        self.enviar_comando_esp32(
            comando,
            leer_respuesta=False,
            registrar_envio=registrar_envio
        )

    def comando_dual(self, estado, eje, comando):
        ahora = time.monotonic()

        # La Kinect puede producir un objetivo ligeramente distinto en cada
        # fotograma. No conviene enviar cada variacion directamente a la
        # ESP32: se conserva el ultimo objetivo y se limita cada eje a 12.5 Hz.
        if ahora - estado["ultimo_envio"].get(eje, 0.0) < 0.08:
            return

        estado["ultimo_comando"][eje] = comando
        estado["ultimo_envio"][eje] = ahora
        self.enviar_comando_kinect_dual(
            estado["brazo"],
            comando,
            registrar_envio=False
        )

    def procesar_paquete_dual(self, paquete):
        self.actualizar_mediciones_dual(paquete)

        for estado in self.dual_estados.values():
            self.procesar_ejes_dual(
                estado,
                ("base", "hombro", "codo", "muneca")
            )
            self.mostrar_diagnostico_dual(estado)
            self.procesar_gripper_dual(estado, paquete)

        self.panel_camara.estado_cintura.setText(
            "Control dual activo | Base: derecha->B1, izquierda->B2"
        )
        self.panel_camara.estado_codo.setText("Control dual activo | M3 codo")
        self.panel_camara.estado_hombro.setText("Control dual activo | M2 hombro")
        self.panel_camara.estado_muneca.setText("Control dual activo | M5 muñeca")
        self.panel_camara.estado_muneca_giro.setText(
            "Control dual activo | M4 giro manual | gripper por puño/mano"
        )

    def procesar_paquete_dual_individual(self, paquete):
        self.actualizar_mediciones_dual(paquete)

        for estado in self.dual_estados.values():
            ejes = {
                eje for brazo, eje in self.control_dual_individual_activos
                if brazo == estado["brazo"]
            }

            if ejes:
                self.procesar_ejes_dual(estado, ejes)
                self.mostrar_diagnostico_dual(estado)
                self.procesar_gripper_dual(estado, paquete)

        activos = [
            f"B{brazo} {eje}"
            for brazo, eje in sorted(self.control_dual_individual_activos)
        ]
        self.panel_camara.estado_cintura.setText(
            "Prueba Kinect activa | " + ", ".join(activos)
        )

    def procesar_ejes_dual(self, estado, ejes_activos=None):
        ejes_activos = set(ejes_activos or ("base", "hombro", "codo", "muneca", "giro"))
        codo_velocidad_min, codo_velocidad_max = self.rango_velocidad_eje(
            "GOTO3",
            estado["brazo"]
        )
        # El codo B1 era el unico eje que enviaba el objetivo practicamente
        # sin zona muerta ni filtrado. Eso convertia el ruido de Kinect en
        # pequenos movimientos del motor cuando el usuario estaba quieto.
        codo_alpha_base = 0.18
        codo_alpha_rapido = 0.55
        codo_cambio_minimo = 8
        codo_zona_muerta = 2.0

        if "base" in ejes_activos:
            base_velocidad_min, base_velocidad_max = self.rango_velocidad_eje(
                "GOTO",
                estado["brazo"]
            )
            base_alpha_base = 0.08
            base_alpha_rapido = 0.45
            base_invertir = estado["brazo"] == 2

            if estado["brazo"] == 2:
                base_alpha_base = 0.14
                base_alpha_rapido = 0.62

            self.procesar_eje_dual(
                estado, "base", "base", "GOTO",
                LIMITE_BASE_PRUEBA_PASOS, ALCANCE_MUNECA_BASE_METROS,
                zona_muerta=0.035, velocidad_min=base_velocidad_min,
                velocidad_max=base_velocidad_max,
                alpha_base=base_alpha_base, alpha_rapido=base_alpha_rapido,
                cambio_minimo=CAMBIO_MINIMO_BASE_PASOS,
                invertir=base_invertir
            )

        if "hombro" in ejes_activos:
            medicion_hombro = "hombro_torso" if estado["brazo"] == 2 else "hombro"
            hombro_alcance = 55.0
            hombro_velocidad_min, hombro_velocidad_max = self.rango_velocidad_eje(
                "GOTO2",
                estado["brazo"]
            )
            # B1 Kinect: compensar la inversion de GOTO2 en la salida hardware.
            hombro_invertir = estado["brazo"] == 1

            self.procesar_eje_dual(
                estado, "hombro", medicion_hombro, "GOTO2",
                LIMITE_HOMBRO_PRUEBA_PASOS, hombro_alcance,
                zona_muerta=1.2, velocidad_min=hombro_velocidad_min, velocidad_max=hombro_velocidad_max,
                alpha_base=0.22, alpha_rapido=0.70,
                cambio_minimo=CAMBIO_MINIMO_HOMBRO_PASOS,
                invertir=hombro_invertir
            )

        if "codo" in ejes_activos:
            if CODO_HIBRIDO_ACTIVO.get(estado["brazo"], False):
                medicion_codo = "codo_hibrido"
            else:
                usar_experimental = CODO_EXPERIMENTAL_ACTIVO.get(estado["brazo"], False)
                medicion_codo = "codo_experimental" if usar_experimental else "codo"

            codo_alcance = 60.0

            if estado["brazo"] == 2:
                codo_alcance = 85.0
                codo_alpha_base = 0.14
                codo_alpha_rapido = 0.50
                codo_cambio_minimo = 32
                codo_zona_muerta = 3.0

            self.procesar_eje_dual(
                estado, "codo", medicion_codo, "GOTO3",
                LIMITE_CODO_PRUEBA_PASOS, codo_alcance,
                zona_muerta=codo_zona_muerta,
                velocidad_min=codo_velocidad_min,
                velocidad_max=codo_velocidad_max,
                alpha_base=codo_alpha_base,
                alpha_rapido=codo_alpha_rapido,
                cambio_minimo=codo_cambio_minimo,
                # En B1 el signo anterior invertía el movimiento vertical:
                # levantar el codo terminaba enviando el M3 hacia abajo.
                invertir=False
            )

        if "muneca" in ejes_activos:
            alcance_muneca = ALCANCE_MUNECA_FLEXION_METROS
            muneca_velocidad_min, muneca_velocidad_max = self.rango_velocidad_eje(
                "GOTO5",
                estado["brazo"]
            )
            muneca_zona_muerta = 0.018
            muneca_alpha_base = 0.86
            muneca_alpha_rapido = 0.97
            muneca_cambio_minimo = 2

            if estado["brazo"] == 2:
                alcance_muneca = ALCANCE_MUNECA_FLEXION_BRAZO2_METROS
                muneca_zona_muerta = 0.010
                muneca_alpha_base = 1.0
                muneca_alpha_rapido = 1.0
                muneca_cambio_minimo = 1

            self.procesar_eje_dual(
                estado, "muneca", "muneca", "GOTO5",
                LIMITE_MUNECA_PRUEBA_PASOS, alcance_muneca,
                zona_muerta=muneca_zona_muerta,
                velocidad_min=muneca_velocidad_min,
                velocidad_max=muneca_velocidad_max,
                alpha_base=muneca_alpha_base,
                alpha_rapido=muneca_alpha_rapido,
                cambio_minimo=muneca_cambio_minimo,
                invertir=True
            )

        if "giro" in ejes_activos:
            self.procesar_giro_dual(estado)

    def procesar_eje_dual(
        self, estado, eje, medicion_key, comando_base, limite, alcance,
        zona_muerta, velocidad_min, velocidad_max, alpha_base, alpha_rapido,
        cambio_minimo, invertir=False
    ):
        valor = estado["mediciones"].get(medicion_key)
        centro = estado["centros"].get(medicion_key, estado["centros"].get(eje))

        if valor is None or centro is None:
            return

        if estado["brazo"] == 1 and eje in ("base", "hombro", "codo", "muneca"):
            self.procesar_eje_derecho_calibrado(
                estado, eje, medicion_key, comando_base, limite, cambio_minimo, invertir
            )
            return

        if estado["brazo"] == 2 and eje in ("base", "hombro", "codo", "muneca"):
            self.procesar_eje_izquierdo_calibrado(
                estado, eje, medicion_key, comando_base, cambio_minimo, invertir
            )
            return

        muestras = estado["muestras"][eje]
        muestras.append(valor)
        ventana_filtro = 3 if eje == "codo" or (estado["brazo"] == 2 and eje == "muneca") else 5
        estado["muestras"][eje] = muestras[-ventana_filtro:]
        valor_filtrado = sorted(estado["muestras"][eje])[len(estado["muestras"][eje]) // 2]
        if eje == "codo":
            error = self.diferencia_angular_grados(valor_filtrado, centro)
        else:
            error = valor_filtrado - centro

        if invertir:
            error = -error

        ahora = time.monotonic()
        ultimo_error = estado["ultimo_error"].get(eje)
        ultimo_tiempo = estado["ultimo_tiempo"].get(eje)

        if ultimo_error is None or ultimo_tiempo is None:
            velocidad_angular = 0.0
        else:
            dt = max(0.001, ahora - ultimo_tiempo)
            velocidad_angular = abs(error - ultimo_error) / dt

        estado["ultimo_error"][eje] = error
        estado["ultimo_tiempo"][eje] = ahora

        if estado["brazo"] == 2 and eje == "muneca":
            error_util = 0 if abs(error) <= zona_muerta else error
            proporcion_sin_clamp = error_util / alcance
            proporcion = max(-1.0, min(1.0, proporcion_sin_clamp))
            objetivo = round(proporcion * limite)
            velocidad = self.velocidad_eje(comando_base, estado["brazo"])
            estado["objetivos"][eje] = objetivo
            estado["ultimo_objetivo"][eje] = objetivo
            estado["velocidad"][eje] = velocidad
            self.registrar_diagnostico_dual(
                estado, eje, valor_filtrado, centro, error,
                proporcion_sin_clamp, proporcion, objetivo
            )
            self.comando_dual(estado, eje, f"{comando_base} {objetivo} {velocidad}")
            return

        zona_muerta_util = zona_muerta
        alcance_util = alcance
        error_util = 0 if abs(error) <= zona_muerta_util else error
        proporcion_sin_clamp = error_util / alcance_util
        proporcion = max(-1.0, min(1.0, proporcion_sin_clamp))
        objetivo_crudo = proporcion * limite
        distancia_cruda = abs(objetivo_crudo - estado["objetivos"][eje])
        divisor_velocidad = 35.0 if eje == "codo" else (1.0 if eje == "base" else 70.0)
        proporcion_velocidad = min(1.0, velocidad_angular / divisor_velocidad)
        alpha = alpha_base + (0.35 * proporcion_velocidad)

        if distancia_cruda > 20:
            alpha = max(alpha, alpha_rapido)

        estado["objetivos"][eje] += alpha * (objetivo_crudo - estado["objetivos"][eje])

        if objetivo_crudo == 0 and abs(estado["objetivos"][eje]) < 1:
            estado["objetivos"][eje] = 0

        objetivo_candidato = round(estado["objetivos"][eje])

        if (
            estado["ultimo_objetivo"][eje] is None
            or abs(objetivo_candidato - estado["ultimo_objetivo"][eje]) >= cambio_minimo
            or objetivo_candidato in (-limite, 0, limite)
        ):
            estado["ultimo_objetivo"][eje] = objetivo_candidato

        objetivo = estado["ultimo_objetivo"][eje]
        velocidad_tope = self.velocidad_eje(comando_base, estado["brazo"])
        velocidad_deseada = velocidad_min + proporcion_velocidad * (velocidad_tope - velocidad_min)
        recorrido_largo = distancia_cruda >= max(cambio_minimo * 2, limite * 0.025)

        if velocidad_angular >= (0.35 if eje == "base" else 8):
            estado["ultimo_rapido"][eje] = ahora

        if recorrido_largo or ahora - estado["ultimo_rapido"].get(eje, 0.0) < 0.70:
            velocidad_deseada = velocidad_tope

        alpha_velocidad = 0.85 if velocidad_deseada > estado["velocidad"][eje] else 0.18
        estado["velocidad"][eje] += alpha_velocidad * (
            velocidad_deseada - estado["velocidad"][eje]
        )
        velocidad = round(estado["velocidad"][eje] / 5) * 5
        self.registrar_diagnostico_dual(
            estado, eje, valor_filtrado, centro, error,
            proporcion_sin_clamp, proporcion, objetivo
        )
        self.comando_dual(estado, eje, f"{comando_base} {objetivo} {velocidad}")

    def comando_dual_b2(self, estado, eje, comando):
        ahora = time.monotonic()
        if ahora - estado["ultimo_envio"].get(eje, 0.0) < 0.08:
            return
        estado["ultimo_comando"][eje] = comando
        estado["ultimo_envio"][eje] = ahora
        self.enviar_comando_esp32_brazo2(
            comando,
            registrar_envio=False
        )

    def procesar_eje_izquierdo_calibrado(
        self, estado, eje, medicion_key, comando_base, cambio_minimo, invertir
    ):
        if (
            self.calibracion_b2_activa is not None
            and self.calibracion_b2_activa["eje"] == eje
        ):
            return

        valor = estado["mediciones"].get(medicion_key)
        calibracion = estado["calibracion_izquierda"].get(eje, {})
        try:
            valor_finito = valor is not None and math.isfinite(float(valor))
        except (TypeError, ValueError):
            valor_finito = False
        if not valor_finito or any(medicion is None for medicion in calibracion.values()):
            return

        muestras = estado["muestras"][eje]
        muestras.append(float(valor))
        estado["muestras"][eje] = muestras[-KINECT_VENTANA_MEDIANA_IZQUIERDO:]
        valor_filtrado = sorted(estado["muestras"][eje])[len(estado["muestras"][eje]) // 2]
        if eje == "codo":
            ema_mediciones = estado.setdefault("ema_mediciones", {})
            previo = ema_mediciones.get("codo")
            valor_filtrado = float(valor_filtrado) if previo is None else previo + KINECT_EMA_IZQUIERDO * (float(valor_filtrado) - previo)
            ema_mediciones["codo"] = valor_filtrado

        if eje == "base":
            centro = calibracion["centro"]
            izquierda = calibracion["izquierda"] - centro
            derecha = calibracion["derecha"] - centro
            diferencia = valor_filtrado - centro
            proporcion = (-abs(diferencia / izquierda) if diferencia * izquierda >= 0 else abs(diferencia / derecha))
            limite_minimo, limite_maximo = -LIMITE_BASE_PRUEBA_PASOS, LIMITE_BASE_PRUEBA_PASOS
        elif eje == "hombro":
            proporcion = 2.0 * (valor_filtrado - calibracion["abajo"]) / (calibracion["arriba"] - calibracion["abajo"]) - 1.0
            limite_minimo, limite_maximo = -LIMITE_HOMBRO_BRAZO2_PASOS, LIMITE_HOMBRO_BRAZO2_PASOS
        elif eje == "codo":
            proporcion = (valor_filtrado - calibracion["extendido"]) / (calibracion["flexionado"] - calibracion["extendido"])
            proporcion = max(0.0, min(1.0, proporcion))
            limite_minimo, limite_maximo = LIMITE_CODO_BRAZO2_NEGATIVO_PASOS, LIMITE_CODO_BRAZO2_PASOS
        else:
            arriba = calibracion["arriba"]
            centro = calibracion["centro"]
            abajo = calibracion["abajo"]
            if valor_filtrado >= centro:
                proporcion = (valor_filtrado - centro) / (arriba - centro)
            else:
                proporcion = -(centro - valor_filtrado) / (centro - abajo)
            # Conserva la orientacion historica de B2 antes del invertir=True
            # que ya existia en la salida Kinect de este brazo.
            proporcion = -proporcion
            limite_minimo, limite_maximo = -LIMITE_MUNECA_PRUEBA_PASOS, LIMITE_MUNECA_PRUEBA_PASOS

        proporcion = max(-1.0, min(1.0, proporcion))
        if abs(proporcion) <= KINECT_ZONA_MUERTA_NORMALIZADA_IZQUIERDO:
            proporcion = 0.0
        if invertir:
            proporcion = -proporcion

        if eje == "codo":
            # Kinect B2: extension starts at zero; flexion uses the positive
            # selected B2 half-range. The final B2 hardware transform inverts
            # this to 0 -> -LIMITE_CODO_BRAZO2_PASOS.
            objetivo_crudo = proporcion * limite_maximo
        else:
            objetivo_crudo = proporcion * limite_maximo
        objetivo_crudo = max(limite_minimo, min(limite_maximo, objetivo_crudo))
        objetivo_previo = estado["objetivos"][eje]
        objetivo_filtrado = objetivo_crudo if eje == "codo" else objetivo_previo + KINECT_EMA_IZQUIERDO * (objetivo_crudo - objetivo_previo)

        if eje == "muneca":
            diferencia = max(
                -KINECT_MAX_CAMBIO_MUNECA_IZQUIERDO_PASOS,
                min(KINECT_MAX_CAMBIO_MUNECA_IZQUIERDO_PASOS, objetivo_filtrado - objetivo_previo)
            )
            objetivo_filtrado = objetivo_previo + diferencia
        estado["objetivos"][eje] = max(limite_minimo, min(limite_maximo, objetivo_filtrado))
        objetivo_candidato = round(estado["objetivos"][eje])
        ultimo_objetivo = estado["ultimo_objetivo"].get(eje)
        cambio_minimo_util = CAMBIO_MINIMO_MUNECA_KINECT_B2_PASOS if eje == "muneca" else cambio_minimo
        if (
            ultimo_objetivo is None
            or abs(objetivo_candidato - ultimo_objetivo) >= cambio_minimo_util
            or objetivo_candidato in (limite_minimo, 0, limite_maximo)
        ):
            estado["ultimo_objetivo"][eje] = objetivo_candidato
        objetivo = estado["ultimo_objetivo"][eje]
        if eje == "muneca":
            ahora_debug = time.monotonic()
            if ahora_debug - self.ultimo_debug_pipeline_j5_b2 >= 0.20:
                print(
                    "J5 B2 raw_deg = "
                    f"{float(valor):+.2f} | "
                    "J5 B2 mediana_deg = "
                    f"{float(valor_filtrado):+.2f} | "
                    "J5 B2 arriba = "
                    f"{calibracion['arriba']:+.2f} | "
                    "J5 B2 centro = "
                    f"{calibracion['centro']:+.2f} | "
                    "J5 B2 abajo = "
                    f"{calibracion['abajo']:+.2f} | "
                    "J5 B2 norm = "
                    f"{proporcion:+.3f} | "
                    "J5 B2 objetivo_pasos = "
                    f"{objetivo:+d}",
                    flush=True
                )
                self.ultimo_debug_pipeline_j5_b2 = ahora_debug
        velocidad = self.velocidad_eje(comando_base, 2)
        objetivo_comando = -objetivo if eje == "codo" else objetivo
        self.comando_dual_b2(
            estado, eje, f"{comando_base} {objetivo_comando} {velocidad}"
        )

    def procesar_eje_derecho_calibrado(
        self, estado, eje, medicion_key, comando_base, limite, cambio_minimo, invertir
    ):
        """Procesamiento nuevo solo para el operador derecho/B1."""
        if (
            self.calibracion_b1_activa is not None
            and self.calibracion_b1_activa["eje"] == eje
        ):
            return

        valor = estado["mediciones"].get(medicion_key)
        calibracion = estado["calibracion_derecha"].get(eje, {})

        try:
            valor_finito = valor is not None and math.isfinite(float(valor))
        except (TypeError, ValueError):
            valor_finito = False

        if not valor_finito or any(medicion is None for medicion in calibracion.values()):
            return

        muestras = estado["muestras"][eje]
        muestras.append(valor)
        estado["muestras"][eje] = muestras[-KINECT_VENTANA_MEDIANA_DERECHO:]
        valor_filtrado = sorted(estado["muestras"][eje])[len(estado["muestras"][eje]) // 2]

        if eje == "codo":
            ema_mediciones = estado.setdefault("ema_mediciones", {})
            valor_ema_previo = ema_mediciones.get("codo")
            if valor_ema_previo is None:
                valor_ema = float(valor_filtrado)
            else:
                valor_ema = valor_ema_previo + KINECT_EMA_DERECHO * (
                    float(valor_filtrado) - valor_ema_previo
                )
            ema_mediciones["codo"] = valor_ema
            valor_filtrado = valor_ema

        if eje == "base":
            izquierda = calibracion["izquierda"]
            centro = calibracion["centro"]
            derecha = calibracion["derecha"]
            diferencia = valor_filtrado - centro
            d_izq = izquierda - centro
            d_der = derecha - centro
            if diferencia * d_izq >= 0:
                proporcion = -abs(diferencia / d_izq)
            else:
                proporcion = abs(diferencia / d_der)
        elif eje == "hombro":
            proporcion = (
                2.0 * (valor_filtrado - calibracion["abajo"])
                / (calibracion["arriba"] - calibracion["abajo"])
                - 1.0
            )
        elif eje == "codo":
            extendido = calibracion["extendido"]
            flexionado = calibracion["flexionado"]
            flexion = (valor_filtrado - extendido) / (flexionado - extendido)
            # Kinect B1: el codo representa solamente extension -> flexion.
            # El objetivo empieza en 0 y termina en el limite positivo.
            proporcion = max(0.0, min(1.0, flexion))
        else:
            arriba = calibracion["arriba"]
            centro = calibracion["centro"]
            abajo = calibracion["abajo"]
            if valor_filtrado >= centro:
                proporcion = (valor_filtrado - centro) / (arriba - centro)
            else:
                proporcion = -(centro - valor_filtrado) / (centro - abajo)
            # La formula de las dos mitades usa arriba como referencia
            # positiva. Se conserva la orientacion historica de J5 B1
            # aplicando la compensacion de signo antes del invertir=True
            # existente en la etapa de salida.
            proporcion = -proporcion

        proporcion = max(-1.0, min(1.0, proporcion))
        proporcion_pre_deadzone = proporcion
        zona_muerta = (
            KINECT_ZONA_MUERTA_MUNECA_DERECHO
            if eje == "muneca"
            else KINECT_ZONA_MUERTA_NORMALIZADA_DERECHO
        )
        if abs(proporcion) <= zona_muerta:
            proporcion = 0.0
        proporcion_post_deadzone = proporcion

        if invertir:
            proporcion = -proporcion

        objetivo_crudo = max(-limite, min(limite, proporcion * limite))
        objetivo_previo = estado["objetivos"][eje]
        if eje == "codo":
            objetivo_filtrado = objetivo_crudo
        else:
            alpha_objetivo = (
                KINECT_EMA_MUNECA_DERECHO
                if eje == "muneca"
                else KINECT_EMA_DERECHO
            )
            objetivo_filtrado = objetivo_previo + alpha_objetivo * (
                objetivo_crudo - objetivo_previo
            )

        if eje == "muneca":
            diferencia = objetivo_filtrado - objetivo_previo
            diferencia = max(
                -KINECT_MAX_CAMBIO_MUNECA_DERECHO_PASOS,
                min(KINECT_MAX_CAMBIO_MUNECA_DERECHO_PASOS, diferencia)
            )
            objetivo_filtrado = objetivo_previo + diferencia

        objetivo_sin_limitador = (
            objetivo_previo + (
                KINECT_EMA_MUNECA_DERECHO
                * (objetivo_crudo - objetivo_previo)
            )
            if eje == "muneca"
            else objetivo_filtrado
        )

        if eje == "codo":
            estado["objetivos"][eje] = max(0.0, min(limite, objetivo_filtrado))
        else:
            estado["objetivos"][eje] = max(-limite, min(limite, objetivo_filtrado))
        objetivo_candidato = round(estado["objetivos"][eje])
        ultimo_objetivo = estado["ultimo_objetivo"].get(eje)
        cambio_minimo_util = (
            CAMBIO_MINIMO_MUNECA_KINECT_B1_PASOS
            if eje == "muneca"
            else cambio_minimo
        )

        if (
            ultimo_objetivo is None
            or abs(objetivo_candidato - ultimo_objetivo) >= cambio_minimo_util
            or objetivo_candidato in (-limite, 0, limite)
        ):
            estado["ultimo_objetivo"][eje] = objetivo_candidato

        objetivo = estado["ultimo_objetivo"][eje]
        if eje == "muneca":
            ahora_debug = time.monotonic()
            if ahora_debug - self.ultimo_debug_pipeline_j5_b1 >= 0.20:
                centro_cal = calibracion["centro"]
                print(
                    "J5_raw_deg = "
                    f"{float(valor):+.2f} | "
                    "J5_mediana_deg = "
                    f"{float(valor_filtrado):+.2f} | "
                    "J5_cal_arriba = "
                    f"{calibracion['arriba']:+.2f} | "
                    "J5_cal_centro = "
                    f"{centro_cal:+.2f} | "
                    "J5_cal_abajo = "
                    f"{calibracion['abajo']:+.2f} | "
                    "J5_norm_pre_deadzone = "
                    f"{proporcion_pre_deadzone:+.3f} | "
                    "J5_norm_post_deadzone = "
                    f"{proporcion_post_deadzone:+.3f} | "
                    "J5_norm_post_ema = "
                    f"{objetivo_sin_limitador / limite:+.3f} | "
                    "J5_objetivo_sin_limitador = "
                    f"{objetivo_sin_limitador:+.1f} | "
                    "J5_objetivo_final = "
                    f"{objetivo:+d}",
                    flush=True
                )
                self.ultimo_debug_pipeline_j5_b1 = ahora_debug
        velocidad = self.velocidad_eje(comando_base, 1)
        self.registrar_diagnostico_dual(
            estado, eje, valor_filtrado, 0.0, proporcion,
            proporcion, proporcion, objetivo
        )
        # enviar_comando_esp32() invierte GOTO3 para el hardware B1. El
        # objetivo interno Kinect sigue siendo [0, 11200]; esta inversion
        # solo compensa esa etapa final del comando B1.
        objetivo_comando = -objetivo if eje == "codo" else objetivo
        self.comando_dual(
            estado, eje, f"{comando_base} {objetivo_comando} {velocidad}"
        )

    def registrar_diagnostico_dual(
        self, estado, eje, valor_humano, centro, error,
        proporcion_sin_clamp, proporcion, pasos_objetivo
    ):
        """Guarda observaciones del escalado sin intervenir en el control."""
        estado["diagnostico"][eje] = {
            "valor": valor_humano,
            "centro": centro,
            "error": error,
            "proporcion_sin_clamp": proporcion_sin_clamp,
            "proporcion": proporcion,
            "pasos": pasos_objetivo,
        }

    def mostrar_diagnostico_dual(self, estado):
        """Muestra los ejes disponibles, como máximo dos veces por segundo."""
        ahora = time.monotonic()
        if ahora - estado["ultimo_diagnostico"] < 0.5:
            return
        estado["ultimo_diagnostico"] = ahora

        partes = []
        for nombre in ("base", "hombro", "codo", "muneca", "giro"):
            datos = estado["diagnostico"].get(nombre)
            if datos is None:
                partes.append("%s sin_dato" % nombre)
                continue
            partes.append(
                "%s v=%+.4f c=%+.4f e=%+.4f p=%+.3f->%+.3f pasos=%+d%s"
                % (
                    nombre, datos["valor"], datos["centro"], datos["error"],
                    datos["proporcion_sin_clamp"], datos["proporcion"],
                    datos["pasos"],
                    " SAT" if abs(datos["proporcion"]) >= 1.0 else "",
                )
            )
        print("[KINECT DIAG B%d] %s" % (estado["brazo"], " | ".join(partes)), flush=True)

    def procesar_giro_dual(self, estado):
        valor = estado["mediciones"].get("giro")

        if valor is None or "giro" not in estado["centros"]:
            return

        muestras = estado["muestras"]["giro"]

        # La mano y el pulgar pueden saltar entre fotogramas. Limitar un
        # salto aislado evita que M4 cambie de sentido por ruido de Kinect.
        if estado["brazo"] == 2 and muestras:
            salto = valor - muestras[-1]
            if abs(salto) > MAX_SALTO_GIRO_BRAZO2_METROS:
                valor = muestras[-1] + math.copysign(
                    MAX_SALTO_GIRO_BRAZO2_METROS,
                    salto
                )

        muestras.append(valor)
        estado["muestras"]["giro"] = muestras[-5:]
        valor_filtrado = sorted(estado["muestras"]["giro"])[len(estado["muestras"]["giro"]) // 2]
        error = valor_filtrado - estado["centros"]["giro"]
        alcance_giro = ALCANCE_MUNECA_GIRO_METROS
        zona_muerta = 0.022
        alpha_giro = 0.22
        cambio_minimo = 4
        velocidad_min, velocidad_max = self.rango_velocidad_eje("GOTO4", estado["brazo"])

        if estado["brazo"] == 2:
            alcance_giro = ALCANCE_MUNECA_GIRO_BRAZO2_METROS
            zona_muerta = 0.026
            alpha_giro = 0.32
            cambio_minimo = 14

        error_util = 0 if abs(error) <= zona_muerta else error
        proporcion_sin_clamp = error_util / alcance_giro
        proporcion = max(-1.0, min(1.0, proporcion_sin_clamp))

        if proporcion >= 0:
            objetivo_crudo = proporcion * LIMITE_MUNECA_GIRO_ANTIHORARIO_PRUEBA_PASOS
        else:
            objetivo_crudo = proporcion * LIMITE_MUNECA_GIRO_HORARIO_PRUEBA_PASOS

        estado["objetivos"]["giro"] += alpha_giro * (objetivo_crudo - estado["objetivos"]["giro"])

        if objetivo_crudo == 0 and abs(estado["objetivos"]["giro"]) < 1:
            estado["objetivos"]["giro"] = 0

        objetivo_candidato = round(estado["objetivos"]["giro"])

        if (
            estado["brazo"] == 2
            and estado["ultimo_objetivo"]["giro"] is not None
            and abs(objetivo_candidato) < 70
            and abs(error) < 0.040
        ):
            objetivo_candidato = 0

        if (
            estado["ultimo_objetivo"]["giro"] is None
            or abs(objetivo_candidato - estado["ultimo_objetivo"]["giro"]) >= cambio_minimo
            or objetivo_candidato in (
                -LIMITE_MUNECA_GIRO_HORARIO_PRUEBA_PASOS,
                0,
                LIMITE_MUNECA_GIRO_ANTIHORARIO_PRUEBA_PASOS
            )
        ):
            estado["ultimo_objetivo"]["giro"] = objetivo_candidato

        self.registrar_diagnostico_dual(
            estado, "giro", valor_filtrado, estado["centros"]["giro"],
            error, proporcion_sin_clamp, proporcion,
            estado["ultimo_objetivo"]["giro"]
        )
        velocidad = self.velocidad_eje("GOTO4", estado["brazo"])
        self.comando_dual(
            estado,
            "giro",
            f"GOTO4 {estado['ultimo_objetivo']['giro']} {velocidad}"
        )

    def procesar_gripper_dual(self, estado, paquete=None):
        estado_mano = self.estado_mano_brazo(paquete, estado["brazo"])

        if estado_mano is None:
            estado_mano = estado["mediciones"].get("mano")

        if estado_mano not in ("Open", "Closed"):
            estado["mano_candidata"] = None
            estado["repeticiones_mano"] = 0
            return

        if estado_mano == estado["mano_candidata"]:
            estado["repeticiones_mano"] += 1
        else:
            estado["mano_candidata"] = estado_mano
            estado["repeticiones_mano"] = 1

        if estado["repeticiones_mano"] < 2:
            return

        comando = "GRIP OPEN" if estado_mano == "Open" else "GRIP CLOSE"
        ahora = time.monotonic()

        if (
            comando == estado["ultimo_gripper"]
            and ahora - estado["ultimo_envio_gripper"] < 0.6
        ):
            return

        estado["ultimo_gripper"] = comando
        estado["ultimo_envio_gripper"] = ahora
        self.enviar_comando_kinect_dual(estado["brazo"], comando, registrar_envio=False)

    def procesar_paquete_cintura(self, paquete):
        self.ultimo_paquete_dual = paquete
        self.ultimo_paquete_dual_recibido = time.monotonic()

        if self.control_b1_activo() or self.calibracion_b1_activa is not None:
            self.actualizar_mediciones_dual(paquete)
            if not self.paquete_tiene_operador(paquete):
                return

            # Durante una calibracion B1 solo se actualizan la medicion y las
            # muestras; no ejecutar procesadores de movimiento ni sobrescribir
            # el estado visible de la captura.
            if (
                self.calibracion_b1_activa is not None
                and not self.control_b2_activo()
                and self.calibracion_b2_activa is None
            ):
                return

            if self.control_dual_activo:
                self.procesar_paquete_dual(paquete)
                return

            self.procesar_paquete_dual_individual(paquete)
            return

        if not self.paquete_tiene_operador(paquete):
            if self.control_b2_activo() or self.calibracion_b2_activa is not None:
                self.actualizar_mediciones_dual(paquete)
                return
            if self.algun_control_kinect_activo():
                self.retornar_a_cero_por_kinect_perdida()
                self.desactivar_controles_kinect_por_perdida()
            return

        self.actualizar_mediciones_dual(paquete)

        if self.calibracion_b2_activa is not None:
            return

        if self.control_dual_activo:
            self.procesar_paquete_dual(paquete)
            return

        if self.control_dual_individual_activos:
            self.procesar_paquete_dual_individual(paquete)
            return

        self.procesar_paquete_codo(paquete)
        self.procesar_paquete_hombro(paquete)
        self.procesar_paquete_muneca(paquete)
        self.procesar_paquete_muneca_giro(paquete)
        self.procesar_gripper_kinect(paquete)
        yaw = self.calcular_yaw_cintura(paquete)
        self.ultimo_yaw_cintura = yaw

        if yaw is None:
            self.muestras_yaw_cintura.clear()

            if self.control_cintura_activo:
                if self.ultimo_comando_cintura != "STOP":
                    self.enviar_comando_kinect("STOP", leer_respuesta=False)
                    self.ultimo_comando_cintura = "STOP"

                if time.monotonic() - self.ultima_cintura_valida > 0.5:
                    self.desactivar_control_cintura("Operador perdido: base detenida")
                else:
                    self.panel_camara.estado_cintura.setText(
                        "Seguimiento de muñeca interrumpido: base detenida"
                    )
            else:
                self.panel_camara.estado_cintura.setText(
                    "Control de base desactivado | Muñeca derecha no detectada"
                )
            return

        self.ultima_cintura_valida = time.monotonic()
        self.muestras_yaw_cintura.append(yaw)
        self.muestras_yaw_cintura = self.muestras_yaw_cintura[-5:]
        yaw_motor = sorted(self.muestras_yaw_cintura)[len(self.muestras_yaw_cintura) // 2]

        if not self.control_cintura_activo:
            self.panel_camara.estado_cintura.setText(
                f"Control de base desactivado | Muñeca derecha {yaw:+.2f} m"
            )
            return

        error = yaw_motor - self.cintura_centro
        ahora = time.monotonic()

        if self.ultimo_error_cintura is None or self.ultimo_tiempo_cintura is None:
            velocidad_angular = 0.0
        else:
            dt = max(0.001, ahora - self.ultimo_tiempo_cintura)
            velocidad_angular = abs(error - self.ultimo_error_cintura) / dt

        self.ultimo_error_cintura = error
        self.ultimo_tiempo_cintura = ahora
        zona_muerta = 0.035
        error_util = 0 if abs(error) <= zona_muerta else error
        objetivo_crudo = (
            -max(-1.0, min(1.0, error_util / ALCANCE_MUNECA_BASE_METROS))
            * LIMITE_BASE_PRUEBA_PASOS
        )
        proporcion_velocidad = min(1.0, velocidad_angular / 1.0)
        alpha_objetivo = 0.08 + (0.27 * proporcion_velocidad)
        distancia_objetivo = abs(
            objetivo_crudo - self.objetivo_cintura_filtrado
        )

        if distancia_objetivo > 20:
            alpha_objetivo = max(alpha_objetivo, 0.45)

        self.objetivo_cintura_filtrado += alpha_objetivo * (
            objetivo_crudo - self.objetivo_cintura_filtrado
        )

        if objetivo_crudo == 0 and abs(self.objetivo_cintura_filtrado) < 1:
            self.objetivo_cintura_filtrado = 0

        objetivo_candidato = round(self.objetivo_cintura_filtrado)

        if (
            self.ultimo_objetivo_cintura is None
            or abs(objetivo_candidato - self.ultimo_objetivo_cintura)
            >= CAMBIO_MINIMO_BASE_PASOS
            or objetivo_candidato in (-LIMITE_BASE_PRUEBA_PASOS, 0, LIMITE_BASE_PRUEBA_PASOS)
        ):
            self.ultimo_objetivo_cintura = objetivo_candidato

        objetivo = self.ultimo_objetivo_cintura
        velocidad_minima, velocidad_maxima = self.rango_velocidad_eje(
            "GOTO",
            self.brazo_kinect_actual()
        )
        velocidad_deseada = velocidad_minima + proporcion_velocidad * (
            velocidad_maxima - velocidad_minima
        )

        if velocidad_angular >= 0.35:
            self.ultimo_movimiento_rapido = ahora

        if ahora - self.ultimo_movimiento_rapido < 0.65:
            velocidad_deseada = velocidad_maxima

        alpha_velocidad = (
            0.65
            if velocidad_deseada > self.velocidad_cintura_filtrada
            else 0.08
        )
        self.velocidad_cintura_filtrada += alpha_velocidad * (
            velocidad_deseada - self.velocidad_cintura_filtrada
        )
        velocidad = round(self.velocidad_cintura_filtrada / 5) * 5
        comando = f"GOTO {objetivo} {velocidad}"
        texto = (
            f"Base objetivo {objetivo:+d} | "
            f"Muñeca derecha {error:+.2f} m | Velocidad {velocidad}"
        )

        requiere_latido = comando.startswith("GOTO")

        if (
            comando != self.ultimo_comando_cintura
            or (requiere_latido and ahora - self.ultimo_envio_cintura >= 0.25)
        ):
            comando_nuevo = comando != self.ultimo_comando_cintura
            self.enviar_comando_kinect(
                comando,
                leer_respuesta=False,
                registrar_envio=comando_nuevo
            )
            self.ultimo_comando_cintura = comando
            self.ultimo_envio_cintura = ahora

        self.panel_camara.estado_cintura.setText(texto)

    def procesar_paquete_muneca(self, paquete):
        flexion = self.calcular_flexion_muneca(paquete)
        self.ultimo_flexion_muneca = flexion

        if flexion is None:
            self.muestras_muneca.clear()

            if self.control_muneca_activo:
                if self.ultimo_comando_muneca != "STOP":
                    self.enviar_comando_kinect("STOP", leer_respuesta=False)
                    self.ultimo_comando_muneca = "STOP"

                if time.monotonic() - self.ultima_muneca_valida > 0.5:
                    self.desactivar_control_muneca("Operador perdido: muñeca detenida")
                else:
                    self.panel_camara.estado_muneca.setText(
                        "Seguimiento de mano interrumpido: muñeca detenida"
                    )
            else:
                self.panel_camara.estado_muneca.setText(
                    "Control de muñeca desactivado | Mano derecha no detectada"
                )
            return

        self.ultima_muneca_valida = time.monotonic()
        self.muestras_muneca.append(flexion)
        self.muestras_muneca = self.muestras_muneca[-3:]
        flexion_filtrada = sorted(self.muestras_muneca)[
            len(self.muestras_muneca) // 2
        ]

        if not self.control_muneca_activo:
            self.panel_camara.estado_muneca.setText(
                f"Control de muñeca desactivado | Flexión {flexion:+.3f} m"
            )
            return

        error = flexion_filtrada - self.muneca_centro
        zona_muerta = 0.016
        error_util = 0 if abs(error) <= zona_muerta else error
        objetivo_crudo = (
            max(-1.0, min(1.0, error_util / ALCANCE_MUNECA_FLEXION_METROS))
            * LIMITE_MUNECA_PRUEBA_PASOS
        )
        self.objetivo_muneca_filtrado += 0.75 * (
            objetivo_crudo - self.objetivo_muneca_filtrado
        )

        if objetivo_crudo == 0 and abs(self.objetivo_muneca_filtrado) < 1:
            self.objetivo_muneca_filtrado = 0

        objetivo_candidato = round(self.objetivo_muneca_filtrado)

        if (
            self.ultimo_objetivo_muneca is None
            or abs(objetivo_candidato - self.ultimo_objetivo_muneca)
            >= 2
            or objetivo_candidato in (-LIMITE_MUNECA_PRUEBA_PASOS, 0, LIMITE_MUNECA_PRUEBA_PASOS)
        ):
            self.ultimo_objetivo_muneca = objetivo_candidato

        objetivo = self.ultimo_objetivo_muneca
        velocidad = self.velocidad_eje("GOTO5", self.brazo_kinect_actual())
        comando = f"GOTO5 {objetivo} {velocidad}"
        ahora = time.monotonic()

        if (
            comando != self.ultimo_comando_muneca
            or ahora - self.ultimo_envio_muneca >= 0.10
        ):
            comando_nuevo = comando != self.ultimo_comando_muneca
            self.enviar_comando_kinect(
                comando,
                leer_respuesta=False,
                registrar_envio=comando_nuevo
            )
            self.ultimo_comando_muneca = comando
            self.ultimo_envio_muneca = ahora

        self.panel_camara.estado_muneca.setText(
            f"Muñeca M5 objetivo {objetivo:+d} | Flexión {error:+.3f} m"
        )

    def procesar_paquete_muneca_giro(self, paquete):
        giro = self.calcular_giro_muneca(paquete)
        self.ultimo_giro_muneca = giro

        if giro is None:
            self.muestras_muneca_giro.clear()

            if self.control_muneca_giro_activo:
                if self.ultimo_comando_muneca_giro != "STOP":
                    self.enviar_comando_kinect("STOP", leer_respuesta=False)
                    self.ultimo_comando_muneca_giro = "STOP"

                if time.monotonic() - self.ultima_muneca_giro_valida > 0.5:
                    self.desactivar_control_muneca_giro(
                        "Operador perdido: giro de muñeca detenido"
                    )
                else:
                    self.panel_camara.estado_muneca_giro.setText(
                        "Seguimiento de giro interrumpido"
                    )
            else:
                self.panel_camara.estado_muneca_giro.setText(
                    "Control de giro desactivado | Pulgar/mano no detectados"
                )
            return

        self.ultima_muneca_giro_valida = time.monotonic()
        self.muestras_muneca_giro.append(giro)
        self.muestras_muneca_giro = self.muestras_muneca_giro[-5:]
        giro_filtrado = sorted(self.muestras_muneca_giro)[
            len(self.muestras_muneca_giro) // 2
        ]

        if not self.control_muneca_giro_activo:
            self.panel_camara.estado_muneca_giro.setText(
                f"Control de giro desactivado | Giro {giro:+.3f} m"
            )
            return

        error = giro_filtrado - self.muneca_giro_centro
        zona_muerta = 0.025
        error_util = 0 if abs(error) <= zona_muerta else error
        proporcion_giro = max(-1.0, min(1.0, error_util / ALCANCE_MUNECA_GIRO_METROS))

        if proporcion_giro >= 0:
            objetivo_crudo = (
                proporcion_giro * LIMITE_MUNECA_GIRO_ANTIHORARIO_PRUEBA_PASOS
            )
        else:
            objetivo_crudo = (
                proporcion_giro * LIMITE_MUNECA_GIRO_HORARIO_PRUEBA_PASOS
            )
        self.objetivo_muneca_giro_filtrado += 0.38 * (
            objetivo_crudo - self.objetivo_muneca_giro_filtrado
        )

        if objetivo_crudo == 0 and abs(self.objetivo_muneca_giro_filtrado) < 1:
            self.objetivo_muneca_giro_filtrado = 0

        objetivo_candidato = round(self.objetivo_muneca_giro_filtrado)

        if (
            self.ultimo_objetivo_muneca_giro is not None
            and abs(objetivo_candidato) < 45
            and abs(error) < 0.035
        ):
            objetivo_candidato = 0

        if (
            self.ultimo_objetivo_muneca_giro is None
            or abs(objetivo_candidato - self.ultimo_objetivo_muneca_giro)
            >= 10
            or objetivo_candidato in (
                -LIMITE_MUNECA_GIRO_HORARIO_PRUEBA_PASOS,
                0,
                LIMITE_MUNECA_GIRO_ANTIHORARIO_PRUEBA_PASOS
            )
        ):
            self.ultimo_objetivo_muneca_giro = objetivo_candidato

        objetivo = self.ultimo_objetivo_muneca_giro
        velocidad = self.velocidad_eje("GOTO4", self.brazo_kinect_actual())
        comando = f"GOTO4 {objetivo} {velocidad}"
        ahora = time.monotonic()

        if (
            comando != self.ultimo_comando_muneca_giro
            or ahora - self.ultimo_envio_muneca_giro >= 0.10
        ):
            comando_nuevo = comando != self.ultimo_comando_muneca_giro
            self.enviar_comando_kinect(
                comando,
                leer_respuesta=False,
                registrar_envio=comando_nuevo
            )
            self.ultimo_comando_muneca_giro = comando
            self.ultimo_envio_muneca_giro = ahora

        self.panel_camara.estado_muneca_giro.setText(
            f"Giro M4 objetivo {objetivo:+d} | Referencia {error:+.3f} m"
        )

    def calcular_flexion_muneca_anatomica_b1(self, codo, muneca, punta):
        """Devuelve la flexion firmada de la mano respecto al antebrazo."""
        if not self.joints_validos(codo, muneca, punta):
            return None

        antebrazo = (
            muneca.get("x", 0) - codo.get("x", 0),
            muneca.get("y", 0) - codo.get("y", 0),
            muneca.get("z", 0) - codo.get("z", 0),
        )
        mano = (
            punta.get("x", 0) - muneca.get("x", 0),
            punta.get("y", 0) - muneca.get("y", 0),
            punta.get("z", 0) - muneca.get("z", 0),
        )
        norma_antebrazo = math.sqrt(
            sum(componente * componente for componente in antebrazo)
        )
        norma_mano = math.sqrt(sum(componente * componente for componente in mano))
        if norma_antebrazo <= 1e-9 or norma_mano <= 1e-9:
            return None

        producto = sum(a * b for a, b in zip(antebrazo, mano))
        # La componente X del producto cruzado representa el sentido de giro
        # en el plano vertical/profundidad (Y-Z). Al usar atan2 se conserva
        # el signo y el calculo queda independiente de la posicion del hombro.
        producto_cruz_x = (
            antebrazo[1] * mano[2] - antebrazo[2] * mano[1]
        )
        return math.degrees(
            math.atan2(producto_cruz_x, producto)
        )

    def calcular_flexion_muneca_anatomica_b2(self, codo, muneca, punta):
        """Devuelve la flexion 3D firmada de la muñeca izquierda."""
        if not self.joints_validos(codo, muneca, punta):
            return None

        antebrazo = (
            muneca.get("x", 0) - codo.get("x", 0),
            muneca.get("y", 0) - codo.get("y", 0),
            muneca.get("z", 0) - codo.get("z", 0),
        )
        mano = (
            punta.get("x", 0) - muneca.get("x", 0),
            punta.get("y", 0) - muneca.get("y", 0),
            punta.get("z", 0) - muneca.get("z", 0),
        )
        norma_antebrazo = math.sqrt(
            sum(componente * componente for componente in antebrazo)
        )
        norma_mano = math.sqrt(sum(componente * componente for componente in mano))
        if norma_antebrazo <= 1e-9 or norma_mano <= 1e-9:
            return None

        producto = sum(a * b for a, b in zip(antebrazo, mano))
        producto_cruz_x = (
            antebrazo[1] * mano[2] - antebrazo[2] * mano[1]
        )
        return math.degrees(
            math.atan2(producto_cruz_x, producto)
        )

    def depurar_muneca_b1_experimental(self, joints, valor_viejo):
        ahora = time.monotonic()
        if ahora - self.ultimo_debug_muneca_b1 < 0.20:
            return

        codo = joints.get("ElbowRight")
        muneca = joints.get("WristRight")
        punta = joints.get("HandTipRight")
        relativo_3d = self.calcular_flexion_muneca_anatomica_b1(
            codo, muneca, punta
        )
        if valor_viejo is None or relativo_3d is None:
            return

        self.ultimo_debug_muneca_b1 = ahora
        print(
            f"J5 DEBUG B1 | viejo={float(valor_viejo):+.4f} m | "
            f"relativo3D={relativo_3d:+.2f}°",
            flush=True
        )

    def calcular_flexion_muneca(self, paquete):
        joints = self.obtener_joints_operador(paquete)

        if joints is None:
            return None

        muneca = joints.get("WristRight")
        punta = joints.get("HandTipRight")

        if not self.joints_validos(muneca, punta):
            return None

        return punta.get("y", 0) - muneca.get("y", 0)

    def calcular_giro_muneca(self, paquete):
        joints = self.obtener_joints_operador(paquete)

        if joints is None:
            return None

        pulgar = joints.get("ThumbRight")
        punta = joints.get("HandTipRight")

        if not self.joints_validos(pulgar, punta):
            return None

        return pulgar.get("x", 0) - punta.get("x", 0)

    def obtener_joints_operador(self, paquete):
        if not paquete:
            return None

        cuerpos = paquete.get("bodies", [])

        if not cuerpos:
            return None

        return cuerpos[0].get("joints", {})

    def joints_validos(self, *joints):
        return all(joint and joint.get("state", 0) != 0 for joint in joints)

    def calcular_angulo_codo_continuo(self, hombro, codo, muneca):
        brazo = (
            hombro.get("x", 0) - codo.get("x", 0),
            hombro.get("y", 0) - codo.get("y", 0)
        )
        antebrazo = (
            muneca.get("x", 0) - codo.get("x", 0),
            muneca.get("y", 0) - codo.get("y", 0)
        )
        largo_brazo = math.hypot(brazo[0], brazo[1])
        largo_antebrazo = math.hypot(antebrazo[0], antebrazo[1])

        if largo_brazo < 0.05 or largo_antebrazo < 0.05:
            return None

        producto = brazo[0] * antebrazo[0] + brazo[1] * antebrazo[1]
        cruz = brazo[0] * antebrazo[1] - brazo[1] * antebrazo[0]
        return math.degrees(math.atan2(cruz, producto))

    def calcular_flexion_codo_anatomica(self, hombro, codo, muneca):
        brazo = (
            hombro.get("x", 0) - codo.get("x", 0),
            hombro.get("y", 0) - codo.get("y", 0),
            hombro.get("z", 0) - codo.get("z", 0)
        )
        antebrazo = (
            muneca.get("x", 0) - codo.get("x", 0),
            muneca.get("y", 0) - codo.get("y", 0),
            muneca.get("z", 0) - codo.get("z", 0)
        )
        largo_brazo = math.sqrt(sum(valor * valor for valor in brazo))
        largo_antebrazo = math.sqrt(sum(valor * valor for valor in antebrazo))

        if largo_brazo < 0.05 or largo_antebrazo < 0.05:
            return None

        producto = sum(brazo[indice] * antebrazo[indice] for indice in range(3))
        coseno = max(-1.0, min(1.0, producto / (largo_brazo * largo_antebrazo)))
        angulo_interno = math.degrees(math.acos(coseno))
        return 180.0 - angulo_interno

    def calcular_hombro_relativo_torso(self, torso, hombro, codo):
        referencia_torso = (
            hombro.get("x", 0) - torso.get("x", 0),
            hombro.get("y", 0) - torso.get("y", 0)
        )
        brazo = (
            codo.get("x", 0) - hombro.get("x", 0),
            codo.get("y", 0) - hombro.get("y", 0)
        )
        largo_torso = math.hypot(referencia_torso[0], referencia_torso[1])
        largo_brazo = math.hypot(brazo[0], brazo[1])

        if largo_torso < 0.05 or largo_brazo < 0.05:
            return None

        producto = (
            referencia_torso[0] * brazo[0] +
            referencia_torso[1] * brazo[1]
        )
        cruz = (
            referencia_torso[0] * brazo[1] -
            referencia_torso[1] * brazo[0]
        )
        return math.degrees(math.atan2(cruz, producto))

    def calcular_codo_hibrido(self, hombro, codo, muneca, lado):
        flexion = self.calcular_flexion_codo_anatomica(hombro, codo, muneca)

        if flexion is None:
            return None

        if flexion < CODO_RECTO_UMBRAL_GRADOS:
            return 0.0

        diferencia_altura = muneca.get("y", 0) - codo.get("y", 0)
        signo = self.signo_codo_hibrido.get(lado, 1)

        umbral_signo = (
            CODO_SIGNO_UMBRAL_BRAZO2_METROS
            if lado == "Left"
            else CODO_SIGNO_UMBRAL_METROS
        )

        if abs(diferencia_altura) >= umbral_signo:
            signo = 1 if diferencia_altura > 0 else -1
            self.signo_codo_hibrido[lado] = signo

        return flexion * signo

    def calcular_angulo_codo_viejo_debug(self, hombro, codo, muneca):
        vector_superior = (
            hombro.get("x", 0) - codo.get("x", 0),
            hombro.get("y", 0) - codo.get("y", 0),
            hombro.get("z", 0) - codo.get("z", 0)
        )
        vector_inferior = (
            muneca.get("x", 0) - codo.get("x", 0),
            muneca.get("y", 0) - codo.get("y", 0),
            muneca.get("z", 0) - codo.get("z", 0)
        )
        largo_superior = math.sqrt(sum(valor * valor for valor in vector_superior))
        largo_inferior = math.sqrt(sum(valor * valor for valor in vector_inferior))

        if largo_superior < 0.05 or largo_inferior < 0.05:
            return None

        producto = sum(
            vector_superior[indice] * vector_inferior[indice]
            for indice in range(3)
        )
        coseno = max(-1.0, min(1.0, producto / (largo_superior * largo_inferior)))
        angulo = math.degrees(math.acos(coseno))
        signo = 1 if muneca.get("y", 0) >= codo.get("y", 0) else -1
        return angulo * signo

    def calcular_angulo_codo_experimental(self, hombro, codo, muneca, eje_referencia=(1.0, 0.0, 0.0)):
        v_superior = (
            hombro.get("x", 0) - codo.get("x", 0),
            hombro.get("y", 0) - codo.get("y", 0),
            hombro.get("z", 0) - codo.get("z", 0)
        )
        v_inferior = (
            muneca.get("x", 0) - codo.get("x", 0),
            muneca.get("y", 0) - codo.get("y", 0),
            muneca.get("z", 0) - codo.get("z", 0)
        )
        largo_superior = math.sqrt(sum(componente * componente for componente in v_superior))
        largo_inferior = math.sqrt(sum(componente * componente for componente in v_inferior))

        if largo_superior < 0.05 or largo_inferior < 0.05:
            return None

        producto_punto = sum(v_superior[indice] * v_inferior[indice] for indice in range(3))
        producto_cruz = (
            v_superior[1] * v_inferior[2] - v_superior[2] * v_inferior[1],
            v_superior[2] * v_inferior[0] - v_superior[0] * v_inferior[2],
            v_superior[0] * v_inferior[1] - v_superior[1] * v_inferior[0]
        )
        componente_eje = sum(
            producto_cruz[indice] * eje_referencia[indice]
            for indice in range(3)
        )
        return math.degrees(math.atan2(componente_eje, producto_punto))

    def depurar_angulos_codo_experimental(self, paquete, joints_override=None):
        ahora = time.monotonic()

        if ahora - self.ultimo_debug_codo_experimental < 0.20:
            return

        joints = (
            joints_override
            if joints_override is not None
            else self.obtener_joints_operador(paquete)
        )

        if joints is None:
            return

        if joints_override is not None:
            hombro = joints.get("ShoulderRight")
            codo = joints.get("ElbowRight")
            muneca = joints.get("WristRight")

            if not self.joints_validos(hombro, codo, muneca):
                return

            continuo = self.calcular_angulo_codo_continuo(
                hombro, codo, muneca
            )
            flexion = self.calcular_flexion_codo_anatomica(
                hombro, codo, muneca
            )

            if continuo is None or flexion is None:
                return

            self.ultimo_debug_codo_experimental = ahora
            print(
                f"J3 DEBUG B1 | XY={continuo:+.2f}° | 3D={flexion:+.2f}°",
                flush=True
            )
            return

        partes = []

        for lado, etiqueta in (("Right", "B1/derecha"), ("Left", "B2/izquierda")):
            hombro = joints.get(f"Shoulder{lado}")
            codo = joints.get(f"Elbow{lado}")
            muneca = joints.get(f"Wrist{lado}")

            if not self.joints_validos(hombro, codo, muneca):
                continue

            viejo = self.calcular_angulo_codo_viejo_debug(hombro, codo, muneca)
            continuo = self.calcular_angulo_codo_continuo(hombro, codo, muneca)
            experimental = self.calcular_angulo_codo_experimental(hombro, codo, muneca)
            flexion = self.calcular_flexion_codo_anatomica(hombro, codo, muneca)
            hibrido = self.calcular_codo_hibrido(hombro, codo, muneca, lado)

            if (
                viejo is None or continuo is None or experimental is None
                or flexion is None or hibrido is None
            ):
                continue

            partes.append(
                f"{etiqueta} viejo={viejo:+6.1f} cont2D={continuo:+6.1f} "
                f"exp3D={experimental:+6.1f} flex3D={flexion:6.1f} "
                f"hib={hibrido:+6.1f}"
            )

        if partes:
            self.ultimo_debug_codo_experimental = ahora
            print("[debug codo] " + " | ".join(partes), flush=True)

    def diferencia_angular_grados(self, valor, centro):
        return ((valor - centro + 180.0) % 360.0) - 180.0

    def estado_mano_brazo(self, paquete, brazo):
        if not paquete:
            return None

        cuerpos = paquete.get("bodies", [])

        if not cuerpos:
            return None

        lado, _ = LADO_KINECT_BRAZO_DUAL.get(brazo, ("Right", "derecho"))
        cuerpo = cuerpos[0]
        posibles_claves = (
            f"hand{lado}",
            f"Hand{lado}",
            f"hand_{lado.lower()}",
            f"{lado.lower()}Hand"
        )

        for clave in posibles_claves:
            estado = cuerpo.get(clave)

            if estado in ("Open", "Closed", "Lasso"):
                return estado

        return None

    def procesar_gripper_kinect(self, paquete):
        brazo = self.brazo_kinect_actual()

        if not paquete or not self.esp32_brazo_disponible(brazo):
            return

        estado_mano = self.estado_mano_brazo(paquete, brazo)

        if estado_mano is None:
            self.estado_mano_gripper_candidato = None
            self.repeticiones_mano_gripper = 0
            return

        if estado_mano not in ("Open", "Closed"):
            self.estado_mano_gripper_candidato = None
            self.repeticiones_mano_gripper = 0
            return

        if estado_mano == self.estado_mano_gripper_candidato:
            self.repeticiones_mano_gripper += 1
        else:
            self.estado_mano_gripper_candidato = estado_mano
            self.repeticiones_mano_gripper = 1

        # MediaPipe ya entrega un estado estabilizado; dos paquetes
        # consecutivos son suficientes y evitan retrasar innecesariamente
        # la respuesta del servo.
        if self.repeticiones_mano_gripper < 2:
            return

        comando = "GRIP OPEN" if estado_mano == "Open" else "GRIP CLOSE"
        ahora = time.monotonic()

        if (
            comando == self.ultimo_estado_gripper_enviado
            and ahora - self.ultimo_envio_gripper < 0.6
        ):
            return

        self.enviar_comando_kinect_dual(
            brazo,
            comando,
            registrar_envio=comando != self.ultimo_estado_gripper_enviado
        )
        self.ultimo_estado_gripper_enviado = comando
        self.ultimo_envio_gripper = ahora

    def calcular_yaw_cintura(self, paquete):
        if not paquete:
            return None

        cuerpos = paquete.get("bodies", [])

        if not cuerpos:
            return None

        joints = cuerpos[0].get("joints", {})
        hombro_derecho = joints.get("ShoulderRight")
        muneca_derecha = joints.get("WristRight")

        if not hombro_derecho or not muneca_derecha:
            return None

        if hombro_derecho.get("state", 0) == 0 or muneca_derecha.get("state", 0) == 0:
            return None

        diferencia_x = muneca_derecha.get("x", 0) - hombro_derecho.get("x", 0)

        if abs(diferencia_x) > 1.2:
            return None

        return diferencia_x

    def procesar_paquete_codo(self, paquete):
        angulo = self.calcular_angulo_codo(paquete)
        altura = self.calcular_altura_codo(paquete)
        self.ultimo_angulo_codo = angulo
        self.ultimo_altura_codo = altura

        if angulo is None:
            self.muestras_angulo_codo.clear()

            if self.control_codo_activo:
                if self.ultimo_comando_codo != "STOP":
                    self.enviar_comando_kinect("STOP", leer_respuesta=False)
                    self.ultimo_comando_codo = "STOP"

                if time.monotonic() - self.ultima_codo_valido > 0.5:
                    self.desactivar_control_codo("Operador perdido: codo detenido")
                else:
                    self.panel_camara.estado_codo.setText(
                        "Seguimiento de codo interrumpido"
                    )
            else:
                self.panel_camara.estado_codo.setText(
                    "Control de codo desactivado | Codo derecho no detectado"
                )
            return

        self.ultima_codo_valido = time.monotonic()
        self.muestras_angulo_codo.append(angulo)
        self.muestras_angulo_codo = self.muestras_angulo_codo[-3:]
        angulo_motor = sorted(self.muestras_angulo_codo)[len(self.muestras_angulo_codo) // 2]

        if not self.control_codo_activo:
            self.panel_camara.estado_codo.setText(
                f"Control de codo desactivado | Codo derecho {angulo:+.1f}°"
            )
            return

        error = self.codo_centro - angulo_motor
        bajada_asistida = False

        if altura is not None and self.codo_altura_centro is not None:
            cambio_altura = self.codo_altura_centro - altura

            if cambio_altura > 0.008:
                ayuda_altura = min(65.0, cambio_altura * 290.0)
                error += ayuda_altura
                bajada_asistida = True
            else:
                ayuda_altura = max(-12.0, cambio_altura * 55.0)

                if abs(error) < 12.0 or (error * ayuda_altura) > 0:
                    error += ayuda_altura

        ahora = time.monotonic()

        if self.ultimo_error_codo is None or self.ultimo_tiempo_codo is None:
            velocidad_angular = 0.0
        else:
            dt = max(0.001, ahora - self.ultimo_tiempo_codo)
            velocidad_angular = abs(error - self.ultimo_error_codo) / dt

        self.ultimo_error_codo = error
        self.ultimo_tiempo_codo = ahora
        zona_muerta = 0.6 if bajada_asistida else 1.5
        flexion_humana_maxima = 62.0 if bajada_asistida else 95.0
        error_util = 0 if abs(error) <= zona_muerta else error
        objetivo_crudo = (
            max(-1.0, min(1.0, error_util / flexion_humana_maxima))
            * LIMITE_CODO_PRUEBA_PASOS
        )
        proporcion_velocidad = min(1.0, velocidad_angular / 55.0)
        alpha_objetivo = 0.35 + (0.35 * proporcion_velocidad)

        if bajada_asistida:
            proporcion_velocidad = max(proporcion_velocidad, 0.45)
            alpha_objetivo = max(alpha_objetivo, 0.88)

        distancia_objetivo = abs(objetivo_crudo - self.objetivo_codo_filtrado)

        if distancia_objetivo > 240:
            alpha_objetivo = max(alpha_objetivo, 0.78)

        self.objetivo_codo_filtrado += alpha_objetivo * (
            objetivo_crudo - self.objetivo_codo_filtrado
        )

        if objetivo_crudo == 0 and abs(self.objetivo_codo_filtrado) < 1:
            self.objetivo_codo_filtrado = 0

        objetivo_candidato = round(self.objetivo_codo_filtrado)

        if (
            self.ultimo_objetivo_codo is None
            or abs(objetivo_candidato - self.ultimo_objetivo_codo)
            >= CAMBIO_MINIMO_CODO_PASOS
            or objetivo_candidato in (-LIMITE_CODO_PRUEBA_PASOS, 0, LIMITE_CODO_PRUEBA_PASOS)
        ):
            self.ultimo_objetivo_codo = objetivo_candidato

        objetivo = self.ultimo_objetivo_codo
        velocidad_minima, velocidad_maxima = self.rango_velocidad_eje(
            "GOTO3",
            self.brazo_kinect_actual()
        )
        velocidad_deseada = velocidad_minima + proporcion_velocidad * (
            velocidad_maxima - velocidad_minima
        )

        if bajada_asistida:
            velocidad_deseada = max(velocidad_deseada, min(110, velocidad_maxima))

        if velocidad_angular >= 12:
            self.ultimo_movimiento_rapido_codo = ahora

        if ahora - self.ultimo_movimiento_rapido_codo < 0.45:
            velocidad_deseada = velocidad_maxima

        alpha_velocidad = (
            0.65
            if velocidad_deseada > self.velocidad_codo_filtrada
            else 0.25
        )
        self.velocidad_codo_filtrada += alpha_velocidad * (
            velocidad_deseada - self.velocidad_codo_filtrada
        )
        velocidad = round(self.velocidad_codo_filtrada / 5) * 5
        comando = f"GOTO3 {objetivo} {velocidad}"

        if (
            comando != self.ultimo_comando_codo
            or ahora - self.ultimo_envio_codo >= 0.08
        ):
            comando_nuevo = comando != self.ultimo_comando_codo
            self.enviar_comando_kinect(
                comando,
                leer_respuesta=False,
                registrar_envio=comando_nuevo
            )
            self.ultimo_comando_codo = comando
            self.ultimo_envio_codo = ahora

        self.panel_camara.estado_codo.setText(
            f"Codo objetivo {objetivo:+d} | "
            f"Ángulo humano {angulo_motor:.1f}° | Velocidad {velocidad}"
        )

    def calcular_altura_codo(self, paquete):
        if not paquete:
            return None

        cuerpos = paquete.get("bodies", [])

        if not cuerpos:
            return None

        joints = cuerpos[0].get("joints", {})
        codo = joints.get("ElbowRight")
        muneca = joints.get("WristRight")

        if not codo or not muneca:
            return None

        if codo.get("state", 0) == 0 or muneca.get("state", 0) == 0:
            return None

        return muneca.get("y", 0) - codo.get("y", 0)

    def calcular_angulo_codo(self, paquete):
        if not paquete:
            return None

        cuerpos = paquete.get("bodies", [])

        if not cuerpos:
            return None

        joints = cuerpos[0].get("joints", {})
        hombro = joints.get("ShoulderRight")
        codo = joints.get("ElbowRight")
        muneca = joints.get("WristRight")

        if not hombro or not codo or not muneca:
            return None

        if (
            hombro.get("state", 0) == 0
            or codo.get("state", 0) == 0
            or muneca.get("state", 0) == 0
        ):
            return None

        vector_superior = (
            hombro.get("x", 0) - codo.get("x", 0),
            hombro.get("y", 0) - codo.get("y", 0),
            hombro.get("z", 0) - codo.get("z", 0)
        )
        vector_inferior = (
            muneca.get("x", 0) - codo.get("x", 0),
            muneca.get("y", 0) - codo.get("y", 0),
            muneca.get("z", 0) - codo.get("z", 0)
        )
        largo_superior = math.sqrt(sum(valor * valor for valor in vector_superior))
        largo_inferior = math.sqrt(sum(valor * valor for valor in vector_inferior))

        if largo_superior < 0.05 or largo_inferior < 0.05:
            return None

        producto = sum(
            vector_superior[indice] * vector_inferior[indice]
            for indice in range(3)
        )
        coseno = max(-1.0, min(1.0, producto / (largo_superior * largo_inferior)))
        angulo = math.degrees(math.acos(coseno))
        signo = 1 if muneca.get("y", 0) >= codo.get("y", 0) else -1
        return angulo * signo

    def procesar_paquete_hombro(self, paquete):
        angulo = self.calcular_angulo_hombro(paquete)
        self.ultimo_angulo_hombro = angulo

        if angulo is None:
            self.muestras_angulo_hombro.clear()

            if self.control_hombro_activo:
                if self.ultimo_comando_hombro != "STOP":
                    self.enviar_comando_kinect("STOP", leer_respuesta=False)
                    self.ultimo_comando_hombro = "STOP"

                if time.monotonic() - self.ultima_hombro_valido > 0.5:
                    self.desactivar_control_hombro("Operador perdido: hombro detenido")
                else:
                    self.panel_camara.estado_hombro.setText(
                        "Seguimiento de hombro interrumpido"
                    )
            else:
                self.panel_camara.estado_hombro.setText(
                    "Control de hombro desactivado | Hombro derecho no detectado"
                )
            return

        self.ultima_hombro_valido = time.monotonic()
        self.muestras_angulo_hombro.append(angulo)
        self.muestras_angulo_hombro = self.muestras_angulo_hombro[-3:]
        angulo_motor = sorted(self.muestras_angulo_hombro)[
            len(self.muestras_angulo_hombro) // 2
        ]

        if not self.control_hombro_activo:
            self.panel_camara.estado_hombro.setText(
                f"Control de hombro desactivado | Hombro derecho {angulo:+.1f}°"
            )
            return

        error = angulo_motor - self.hombro_centro
        ahora = time.monotonic()

        if self.ultimo_error_hombro is None or self.ultimo_tiempo_hombro is None:
            velocidad_angular = 0.0
        else:
            dt = max(0.001, ahora - self.ultimo_tiempo_hombro)
            velocidad_angular = abs(error - self.ultimo_error_hombro) / dt

        self.ultimo_error_hombro = error
        self.ultimo_tiempo_hombro = ahora
        zona_muerta = 1.2
        movimiento_humano_maximo = 55.0
        error_util = 0 if abs(error) <= zona_muerta else error
        objetivo_crudo = (
            max(-1.0, min(1.0, error_util / movimiento_humano_maximo))
            * LIMITE_HOMBRO_PRUEBA_PASOS
        )
        proporcion_velocidad = min(1.0, velocidad_angular / 70.0)
        alpha_objetivo = 0.22 + (0.45 * proporcion_velocidad)

        if abs(objetivo_crudo - self.objetivo_hombro_filtrado) > 15:
            alpha_objetivo = max(alpha_objetivo, 0.70)

        self.objetivo_hombro_filtrado += alpha_objetivo * (
            objetivo_crudo - self.objetivo_hombro_filtrado
        )

        if objetivo_crudo == 0 and abs(self.objetivo_hombro_filtrado) < 1:
            self.objetivo_hombro_filtrado = 0

        objetivo_candidato = round(self.objetivo_hombro_filtrado)

        if (
            self.ultimo_objetivo_hombro is None
            or abs(objetivo_candidato - self.ultimo_objetivo_hombro)
            >= CAMBIO_MINIMO_HOMBRO_PASOS
            or objetivo_candidato in (
                -LIMITE_HOMBRO_PRUEBA_PASOS,
                0,
                LIMITE_HOMBRO_PRUEBA_PASOS
            )
        ):
            self.ultimo_objetivo_hombro = objetivo_candidato

        objetivo = self.ultimo_objetivo_hombro
        velocidad_minima, velocidad_maxima = self.rango_velocidad_eje(
            "GOTO2",
            self.brazo_kinect_actual()
        )
        velocidad_deseada = velocidad_minima + proporcion_velocidad * (
            velocidad_maxima - velocidad_minima
        )

        if velocidad_angular >= 12:
            self.ultimo_movimiento_rapido_hombro = ahora

        if ahora - self.ultimo_movimiento_rapido_hombro < 0.50:
            velocidad_deseada = velocidad_maxima

        alpha_velocidad = (
            0.60
            if velocidad_deseada > self.velocidad_hombro_filtrada
            else 0.22
        )
        self.velocidad_hombro_filtrada += alpha_velocidad * (
            velocidad_deseada - self.velocidad_hombro_filtrada
        )
        velocidad = round(self.velocidad_hombro_filtrada / 5) * 5
        comando = f"GOTO2 {objetivo} {velocidad}"

        if (
            comando != self.ultimo_comando_hombro
            or ahora - self.ultimo_envio_hombro >= 0.10
        ):
            comando_nuevo = comando != self.ultimo_comando_hombro
            self.enviar_comando_kinect(
                comando,
                leer_respuesta=False,
                registrar_envio=comando_nuevo
            )
            self.ultimo_comando_hombro = comando
            self.ultimo_envio_hombro = ahora

        self.panel_camara.estado_hombro.setText(
            f"Hombro objetivo {objetivo:+d} | "
            f"Ángulo humano {angulo_motor:+.1f}° | Velocidad {velocidad}"
        )

    def calcular_angulo_hombro(self, paquete):
        if not paquete:
            return None

        cuerpos = paquete.get("bodies", [])

        if not cuerpos:
            return None

        joints = cuerpos[0].get("joints", {})
        hombro = joints.get("ShoulderRight")
        codo = joints.get("ElbowRight")

        if not hombro or not codo:
            return None

        if hombro.get("state", 0) == 0 or codo.get("state", 0) == 0:
            return None

        dx = codo.get("x", 0) - hombro.get("x", 0)
        dy = codo.get("y", 0) - hombro.get("y", 0)
        lateral = abs(dx)

        if lateral < 0.01 and abs(dy) < 0.01:
            return None

        return math.degrees(math.atan2(dy, lateral))

    def calibrar_cintura(self):
        if self.ultimo_yaw_cintura is None:
            self.panel_camara.estado_cintura.setText(
                "No se puede calibrar: coloque la muñeca derecha frente a Kinect"
            )
            return

        self.cintura_centro = self.ultimo_yaw_cintura
        self.muestras_yaw_cintura = [self.cintura_centro]
        self.objetivo_cintura_filtrado = 0.0
        self.ultimo_objetivo_cintura = 0
        self.ultimo_error_cintura = 0.0
        self.ultimo_tiempo_cintura = time.monotonic()
        self.velocidad_cintura_filtrada = 40.0
        self.ultimo_movimiento_rapido = 0.0
        self.panel_camara.estado_cintura.setText(
            f"Centro de base calibrado con muñeca derecha {self.cintura_centro:+.2f} m"
        )

    def calibrar_codo(self):
        if self.ultimo_angulo_codo is None:
            self.panel_camara.estado_codo.setText(
                "No se puede calibrar: coloque el brazo derecho frente a Kinect"
            )
            return

        self.codo_centro = self.ultimo_angulo_codo
        self.codo_altura_centro = self.ultimo_altura_codo
        self.muestras_angulo_codo = [self.codo_centro]
        self.objetivo_codo_filtrado = 0.0
        self.ultimo_objetivo_codo = 0
        self.ultimo_error_codo = 0.0
        self.ultimo_tiempo_codo = time.monotonic()
        self.velocidad_codo_filtrada = 40.0
        self.ultimo_movimiento_rapido_codo = 0.0
        self.panel_camara.estado_codo.setText(
            f"Codo calibrado en {self.codo_centro:.1f}°"
        )

    def calibrar_hombro(self):
        if self.ultimo_angulo_hombro is None:
            self.panel_camara.estado_hombro.setText(
                "No se puede calibrar: coloque el brazo derecho frente a Kinect"
            )
            return

        self.hombro_centro = self.ultimo_angulo_hombro
        self.muestras_angulo_hombro = [self.hombro_centro]
        self.objetivo_hombro_filtrado = 0.0
        self.ultimo_objetivo_hombro = 0
        self.ultimo_error_hombro = 0.0
        self.ultimo_tiempo_hombro = time.monotonic()
        self.velocidad_hombro_filtrada = 30.0
        self.ultimo_movimiento_rapido_hombro = 0.0
        self.panel_camara.estado_hombro.setText(
            f"Hombro calibrado en {self.hombro_centro:+.1f}°"
        )

    def calibrar_muneca(self):
        if self.ultimo_flexion_muneca is None:
            self.panel_camara.estado_muneca.setText(
                "No se puede calibrar: coloque la mano derecha frente a Kinect"
            )
            return

        self.muneca_centro = self.ultimo_flexion_muneca
        self.muestras_muneca = [self.muneca_centro]
        self.objetivo_muneca_filtrado = 0.0
        self.ultimo_objetivo_muneca = 0
        self.velocidad_muneca_filtrada = 35.0
        self.panel_camara.estado_muneca.setText(
            f"Muñeca calibrada en {self.muneca_centro:+.3f} m"
        )

    def calibrar_muneca_giro(self):
        if self.ultimo_giro_muneca is None:
            self.panel_camara.estado_muneca_giro.setText(
                "No se puede calibrar: coloque pulgar y mano frente a Kinect"
            )
            return

        self.muneca_giro_centro = self.ultimo_giro_muneca
        self.muestras_muneca_giro = [self.muneca_giro_centro]
        self.objetivo_muneca_giro_filtrado = 0.0
        self.ultimo_objetivo_muneca_giro = 0
        self.velocidad_muneca_giro_filtrada = 35.0
        self.panel_camara.estado_muneca_giro.setText(
            f"Giro de muñeca RGB calibrado en {self.muneca_giro_centro:+.3f}"
        )

    def capturar_calibracion_derecha(self, eje, orden, etiqueta):
        if self.calibracion_b1_activa is not None:
            self.registrar_transicion_calibracion(
                1,
                f"inicio rechazado: estado={self.calibracion_b1_activa['estado']} "
                f"eje={self.calibracion_b1_activa['eje']}"
            )
            if self.calibracion_b1_activa["eje"] == eje:
                self.cancelar_calibracion_b1(
                    f"B1 {etiqueta}: calibración cancelada; pulse para reiniciar"
                )
                return
            self.mostrar_estado_calibracion_b1(
                "B1: ya hay una calibración en curso; espere a que termine"
            )
            return

        if self.estado_operador_derecho == "OPERADOR_PERDIDO":
            if not self.reanudar_b1_explicito():
                return

        estado = self.dual_estados[1]
        if eje == "codo":
            self.limpiar_estado_dinamico_codo_b1()
        valor = estado["mediciones"].get(eje)
        try:
            valor_finito = valor is not None and math.isfinite(float(valor))
        except (TypeError, ValueError):
            valor_finito = False

        if not valor_finito:
            self.mostrar_estado_calibracion_b1(
                f"No se puede calibrar B1 {etiqueta}: medición no disponible"
            )
            return

        calibracion = estado["calibracion_derecha"][eje]
        faltante = next(
            (nombre for nombre in orden if calibracion[nombre] is None), None
        )
        if faltante is None:
            faltante = orden[0]
            for nombre in calibracion:
                calibracion[nombre] = None

        self.calibracion_b1_activa = {
            "eje": eje,
            "orden": orden,
            "etiqueta": etiqueta,
            "punto": faltante,
            "estado": "PREPARANDO",
            "inicio_estado": time.monotonic(),
            "tracking_perdido_reportado": False,
            "segundos_restantes": int(KINECT_PREPARACION_CALIBRACION_DERECHO_S),
            "muestras": [],
        }
        self.registrar_transicion_calibracion(
            1, f"IDLE -> PREPARANDO | {etiqueta.upper()}"
        )
        postura = self.texto_postura_calibracion_b1(etiqueta, faltante)
        self.mostrar_estado_calibracion_b1(
            f"{postura} | Prepárese: "
            f"{self.calibracion_b1_activa['segundos_restantes']}"
        )
        self.timer_calibracion_b1_preparacion.start()

    def mostrar_estado_calibracion_b1(self, mensaje, eje=None):
        """Muestra el estado temporal de calibración en el eje correspondiente."""
        activa = self.calibracion_b1_activa
        eje = eje or (activa["eje"] if activa is not None else None)
        etiquetas = {
            "base": self.panel_camara.estado_cintura,
            "hombro": self.panel_camara.estado_hombro,
            "codo": self.panel_camara.estado_codo,
            "muneca": self.panel_camara.estado_muneca,
        }
        etiqueta_estado = etiquetas.get(eje, self.panel_camara.estado_cintura)
        etiqueta_estado.setText(mensaje)

    def texto_postura_calibracion_b1(self, etiqueta, punto):
        return f"{etiqueta.upper()} — {punto.upper()}"

    def formato_valor_calibracion_b1(self, eje, valor):
        if eje in ("hombro", "codo", "muneca"):
            return f"{valor:.2f}°"
        return f"{valor:.3f} m"

    def avanzar_preparacion_calibracion_b1(self):
        activa = self.calibracion_b1_activa
        if activa is None or activa["estado"] != "PREPARANDO":
            self.timer_calibracion_b1_preparacion.stop()
            return

        activa["segundos_restantes"] -= 1
        if activa["segundos_restantes"] > 0:
            postura = self.texto_postura_calibracion_b1(
                activa["etiqueta"], activa["punto"]
            )
            self.mostrar_estado_calibracion_b1(
                f"{postura} | Prepárese: "
                f"{activa['segundos_restantes']}"
            )
            return

        self.timer_calibracion_b1_preparacion.stop()
        activa["estado"] = "CAPTURANDO"
        activa["inicio_estado"] = time.monotonic()
        activa["muestras"].clear()
        self.registrar_transicion_calibracion(1, "PREPARANDO -> CAPTURANDO")
        postura = self.texto_postura_calibracion_b1(
            activa["etiqueta"], activa["punto"]
        )
        self.mostrar_estado_calibracion_b1(
            f"{postura} | MANTENGA POSICIÓN | CAPTURANDO..."
        )
        self.timer_calibracion_b1_captura.start(
            int(KINECT_CAPTURA_CALIBRACION_DERECHO_S * 1000)
        )

    def acumular_muestra_calibracion_b1(self, estado):
        activa = self.calibracion_b1_activa
        if activa is None or activa["estado"] != "CAPTURANDO" or estado["brazo"] != 1:
            return

        valor = estado["mediciones"].get(activa["eje"])
        try:
            valor_valido = valor is not None and math.isfinite(float(valor))
        except (TypeError, ValueError):
            valor_valido = False
        if not valor_valido:
            if not activa["tracking_perdido_reportado"]:
                self.registrar_transicion_calibracion(1, "Tracking perdido")
                activa["tracking_perdido_reportado"] = True
            return
        activa["tracking_perdido_reportado"] = False
        activa["muestras"].append(float(valor))

    def cancelar_calibracion_b1(self, mensaje="Calibración B1 cancelada"):
        activa = self.calibracion_b1_activa
        eje = activa["eje"] if activa is not None else None
        self.reset_estado_calibracion(1, mensaje)
        if eje is not None:
            self.mostrar_estado_calibracion_b1(mensaje, eje=eje)

    def limpiar_estado_dinamico_codo_b1(self):
        estado = self.dual_estados[1]
        estado["muestras"]["codo"].clear()
        estado.setdefault("ema_mediciones", {})["codo"] = None
        estado["objetivos"]["codo"] = 0.0
        estado["ultimo_objetivo"]["codo"] = None

    def finalizar_captura_calibracion_b1(self):
        activa = self.calibracion_b1_activa
        if activa is None or activa["estado"] != "CAPTURANDO":
            return

        muestras = list(activa["muestras"])
        postura = self.texto_postura_calibracion_b1(
            activa["etiqueta"], activa["punto"]
        )
        self.registrar_transicion_calibracion(
            1, f"CAPTURA FINALIZADA | muestras={len(muestras)}"
        )
        self.reset_estado_calibracion(1, registrar=False)
        if len(muestras) < KINECT_MIN_MUESTRAS_CALIBRACION_DERECHO:
            self.registrar_transicion_calibracion(1, "CALIBRACIÓN FALLIDA")
            self.registrar_transicion_calibracion(1, "-> IDLE")
            self.mostrar_estado_calibracion_b1(
                f"CALIBRACIÓN FALLIDA - TRACKING INSUFICIENTE | {postura}",
                eje=activa["eje"]
            )
            return

        valor = median(muestras)

        estado = self.dual_estados[1]
        calibracion = estado["calibracion_derecha"][activa["eje"]]
        calibracion[activa["punto"]] = valor
        estado["muestras"][activa["eje"]].clear()
        estado["objetivos"][activa["eje"]] = 0.0
        estado["ultimo_objetivo"][activa["eje"]] = 0

        restantes = [
            nombre for nombre in activa["orden"] if calibracion[nombre] is None
        ]
        if restantes:
            self.registrar_transicion_calibracion(1, "CAPTURANDO -> IDLE")
            self.mostrar_estado_calibracion_b1(
                f"✓ {postura} CAPTURADO: "
                f"{self.formato_valor_calibracion_b1(activa['eje'], valor)} | "
                f"siguiente: {restantes[0].upper()}"
            )
            return

        valores = list(calibracion.values())
        if any(not math.isfinite(medicion) for medicion in valores):
            self.registrar_transicion_calibracion(1, "CALIBRACIÓN FALLIDA")
            self.registrar_transicion_calibracion(1, "-> IDLE")
            self.rechazar_calibracion_derecha(
                activa["eje"], activa["etiqueta"], "hay una medición no finita"
            )
            return

        if activa["eje"] == "base":
            d_izq = calibracion["izquierda"] - calibracion["centro"]
            d_der = calibracion["derecha"] - calibracion["centro"]
            rango_valido = (
                d_izq * d_der < 0
                and abs(d_izq) >= SEPARACION_MINIMA_BASE_DERECHO_METROS
                and abs(d_der) >= SEPARACION_MINIMA_BASE_DERECHO_METROS
            )
        else:
            if activa["eje"] == "muneca":
                arriba = calibracion["arriba"]
                centro = calibracion["centro"]
                abajo = calibracion["abajo"]
                separacion_arriba = abs(arriba - centro)
                separacion_abajo = abs(centro - abajo)
                self.registrar_transicion_calibracion(
                    1,
                    "J5 rango angular capturado: "
                    f"arriba={arriba:+.2f}°, "
                    f"centro={centro:+.2f}°, "
                    f"abajo={abajo:+.2f}°, "
                    f"rangos={separacion_arriba:.2f}°/{separacion_abajo:.2f}°"
                )
                rango_valido = (
                    arriba != centro
                    and centro != abajo
                    and (arriba - centro) * (abajo - centro) < 0
                )
            else:
                separacion = abs(valores[1] - valores[0])
                umbral = {
                    "hombro": SEPARACION_MINIMA_HOMBRO_DERECHO_GRADOS,
                    "codo": SEPARACION_MINIMA_CODO_DERECHO_GRADOS,
                }[activa["eje"]]
                rango_valido = separacion >= umbral

        if not rango_valido:
            self.registrar_transicion_calibracion(1, "CALIBRACIÓN FALLIDA")
            self.registrar_transicion_calibracion(1, "-> IDLE")
            self.rechazar_calibracion_derecha(
                activa["eje"], activa["etiqueta"],
                "el rango capturado es demasiado pequeño o inválido"
            )
            return

        if activa["eje"] == "base":
            estado["centros"]["base"] = calibracion["centro"]
        elif activa["eje"] == "hombro":
            estado["centros"]["hombro"] = (
                calibracion["abajo"] + calibracion["arriba"]
            ) / 2.0
        elif activa["eje"] == "codo":
            estado["centros"]["codo"] = (
                calibracion["extendido"] + calibracion["flexionado"]
            ) / 2.0
        else:
            estado["centros"]["muneca"] = calibracion["centro"]
            print(
                f"J5 arriba = {calibracion['arriba']:+.2f}° | "
                f"J5 centro = {calibracion['centro']:+.2f}° | "
                f"J5 abajo = {calibracion['abajo']:+.2f}°",
                flush=True
            )

        mensaje_final = (
            "referencias arriba/centro/abajo listas"
            if activa["eje"] == "muneca"
            else "centro automático listo"
        )
        self.mostrar_estado_calibracion_b1(
            f"✓ {postura} CAPTURADO: "
            f"{self.formato_valor_calibracion_b1(activa['eje'], valor)} | "
            f"{mensaje_final}"
        )
        self.registrar_transicion_calibracion(1, "CAPTURANDO -> COMPLETADA")
        self.registrar_transicion_calibracion(1, "-> IDLE")

    def rechazar_calibracion_derecha(self, eje, etiqueta, motivo):
        calibracion = self.dual_estados[1]["calibracion_derecha"][eje]
        for nombre in calibracion:
            calibracion[nombre] = None
        self.dual_estados[1]["centros"].pop(eje, None)
        self.dual_estados[1]["muestras"][eje].clear()
        self.dual_estados[1]["objetivos"][eje] = 0.0
        self.dual_estados[1]["ultimo_objetivo"][eje] = None
        self.panel_camara.estado_cintura.setText(
            f"B1 {etiqueta} no calibrado: {motivo}; repita la calibración"
        )

    def reanudar_b1_explicito(self):
        paquete = self.ultimo_paquete_dual
        recibido = self.ultimo_paquete_dual_recibido
        if (
            paquete is None
            or recibido is None
            or time.monotonic() - recibido > KINECT_REANUDACION_PAQUETE_MAX_S
        ):
            self.panel_camara.estado_cintura.setText(
                "B1 OPERADOR_PERDIDO: espere datos Kinect recientes y pulse calibración"
            )
            return False

        cuerpos = paquete.get("bodies", [])
        cuerpo = next(
            (
                candidato for candidato in cuerpos
                if isinstance(candidato, dict)
                and candidato.get("id") is not None
                and isinstance(candidato.get("joints"), dict)
                and candidato.get("joints")
            ),
            None
        )
        if cuerpo is None:
            self.panel_camara.estado_cintura.setText(
                "B1 OPERADOR_PERDIDO: espere un cuerpo válido y pulse calibración"
            )
            return False

        self.operador_derecho_id = cuerpo.get("id")
        self.estado_operador_derecho = "SEGUIMIENTO"
        self.inicio_perdida_operador_derecho = None
        self.limpiar_estado_dinamico_codo_b1()
        self.actualizar_mediciones_dual(paquete)
        return bool(self.dual_estados[1]["mediciones"])

    def calibrar_base_derecha(self):
        self.capturar_calibracion_derecha(
            "base", ("izquierda", "centro", "derecha"), "Base"
        )

    def calibrar_hombro_derecho(self):
        self.capturar_calibracion_derecha(
            "hombro", ("abajo", "arriba"), "Hombro"
        )

    def calibrar_codo_derecho(self):
        self.capturar_calibracion_derecha(
            "codo", ("extendido", "flexionado"), "Codo"
        )

    def calibrar_muneca_derecha(self):
        self.capturar_calibracion_derecha(
            "muneca", ("arriba", "centro", "abajo"), "Muñeca"
        )

    def texto_postura_calibracion_b2(self, etiqueta, punto):
        return f"B2 {etiqueta.upper()} — {punto.upper()}"

    def mostrar_estado_calibracion_b2(self, mensaje, eje=None):
        activa = self.calibracion_b2_activa
        eje = eje or (activa["eje"] if activa is not None else None)
        etiquetas = {
            "base": self.panel_camara.estado_b2_base,
            "hombro": self.panel_camara.estado_b2_hombro,
            "codo": self.panel_camara.estado_b2_codo,
            "muneca": self.panel_camara.estado_b2_muneca,
        }
        etiquetas.get(eje, self.panel_camara.estado_b2_base).setText(mensaje)

    def capturar_calibracion_izquierda(self, eje, orden, etiqueta):
        if self.calibracion_b2_activa is not None:
            self.registrar_transicion_calibracion(
                2,
                f"inicio rechazado: estado={self.calibracion_b2_activa['estado']} "
                f"eje={self.calibracion_b2_activa['eje']}"
            )
            if self.calibracion_b2_activa["eje"] == eje:
                self.cancelar_calibracion_b2(
                    f"B2 {etiqueta}: calibración cancelada; pulse para reiniciar"
                )
                return
            self.mostrar_estado_calibracion_b2(
                "B2: ya hay una calibración en curso; espere a que termine"
            )
            return

        if self.estado_operador_izquierdo == "OPERADOR_PERDIDO":
            if not self.reanudar_b2_explicito():
                return

        estado = self.dual_estados[2]
        self.limpiar_estado_dinamico_b2(eje)
        medicion_key = "hombro_torso" if eje == "hombro" else eje
        valor = estado["mediciones"].get(medicion_key)
        try:
            valor_finito = valor is not None and math.isfinite(float(valor))
        except (TypeError, ValueError):
            valor_finito = False
        if not valor_finito:
            self.mostrar_estado_calibracion_b2(
                f"No se puede calibrar B2 {etiqueta}: medición no disponible",
                eje=eje
            )
            return

        calibracion = estado["calibracion_izquierda"][eje]
        faltante = next((nombre for nombre in orden if calibracion[nombre] is None), None)
        if faltante is None:
            faltante = orden[0]
            for nombre in calibracion:
                calibracion[nombre] = None

        self.calibracion_b2_activa = {
            "eje": eje,
            "orden": orden,
            "etiqueta": etiqueta,
            "punto": faltante,
            "medicion_key": medicion_key,
            "estado": "PREPARANDO",
            "inicio_estado": time.monotonic(),
            "tracking_perdido_reportado": False,
            "segundos_restantes": int(KINECT_PREPARACION_CALIBRACION_IZQUIERDO_S),
            "muestras": [],
        }
        self.registrar_transicion_calibracion(
            2, f"IDLE -> PREPARANDO | {etiqueta.upper()}"
        )
        postura = self.texto_postura_calibracion_b2(etiqueta, faltante)
        self.mostrar_estado_calibracion_b2(
            f"{postura} | Prepárese: "
            f"{self.calibracion_b2_activa['segundos_restantes']}"
        , eje=eje)
        self.timer_calibracion_b2_preparacion.start()

    def avanzar_preparacion_calibracion_b2(self):
        activa = self.calibracion_b2_activa
        if activa is None or activa["estado"] != "PREPARANDO":
            self.timer_calibracion_b2_preparacion.stop()
            return
        activa["segundos_restantes"] -= 1
        postura = self.texto_postura_calibracion_b2(
            activa["etiqueta"], activa["punto"]
        )
        if activa["segundos_restantes"] > 0:
            self.mostrar_estado_calibracion_b2(
                f"{postura} | Prepárese: {activa['segundos_restantes']}",
                eje=activa["eje"]
            )
            return
        self.timer_calibracion_b2_preparacion.stop()
        activa["estado"] = "CAPTURANDO"
        activa["inicio_estado"] = time.monotonic()
        activa["muestras"].clear()
        self.registrar_transicion_calibracion(2, "PREPARANDO -> CAPTURANDO")
        self.mostrar_estado_calibracion_b2(
            f"{postura} | MANTENGA POSICIÓN | CAPTURANDO...",
            eje=activa["eje"]
        )
        self.timer_calibracion_b2_captura.start(
            int(KINECT_CAPTURA_CALIBRACION_IZQUIERDO_S * 1000)
        )

    def acumular_muestra_calibracion_b2(self, estado):
        activa = self.calibracion_b2_activa
        if activa is None or activa["estado"] != "CAPTURANDO" or estado["brazo"] != 2:
            return
        valor = estado["mediciones"].get(activa["medicion_key"])
        try:
            valor_valido = valor is not None and math.isfinite(float(valor))
        except (TypeError, ValueError):
            valor_valido = False
        if not valor_valido:
            if not activa["tracking_perdido_reportado"]:
                self.registrar_transicion_calibracion(2, "Tracking perdido")
                activa["tracking_perdido_reportado"] = True
            return
        activa["tracking_perdido_reportado"] = False
        activa["muestras"].append(float(valor))

    def cancelar_calibracion_b2(self, mensaje="Calibración B2 cancelada"):
        activa = self.calibracion_b2_activa
        eje = activa["eje"] if activa is not None else None
        self.reset_estado_calibracion(2, mensaje)
        if eje is not None:
            self.mostrar_estado_calibracion_b2(mensaje, eje=eje)

    def finalizar_captura_calibracion_b2(self):
        activa = self.calibracion_b2_activa
        if activa is None or activa["estado"] != "CAPTURANDO":
            return
        muestras = list(activa["muestras"])
        postura = self.texto_postura_calibracion_b2(
            activa["etiqueta"], activa["punto"]
        )
        self.registrar_transicion_calibracion(
            2, f"CAPTURA FINALIZADA | muestras={len(muestras)}"
        )
        self.reset_estado_calibracion(2, registrar=False)
        if len(muestras) < KINECT_MIN_MUESTRAS_CALIBRACION_IZQUIERDO:
            self.registrar_transicion_calibracion(2, "CALIBRACIÓN FALLIDA")
            self.registrar_transicion_calibracion(2, "-> IDLE")
            self.mostrar_estado_calibracion_b2(
                f"CALIBRACIÓN FALLIDA - TRACKING INSUFICIENTE | {postura}",
                eje=activa["eje"]
            )
            return
        valor = median(muestras)
        estado = self.dual_estados[2]
        calibracion = estado["calibracion_izquierda"][activa["eje"]]
        calibracion[activa["punto"]] = valor
        estado["muestras"][activa["eje"]].clear()
        estado["objetivos"][activa["eje"]] = 0.0
        estado["ultimo_objetivo"][activa["eje"]] = None
        restantes = [nombre for nombre in activa["orden"] if calibracion[nombre] is None]
        if restantes:
            self.registrar_transicion_calibracion(2, "CAPTURANDO -> IDLE")
            self.mostrar_estado_calibracion_b2(
                f"✓ {postura} CAPTURADO: {valor:.3f} | siguiente: {restantes[0].upper()}",
                eje=activa["eje"]
            )
            return
        valores = list(calibracion.values())
        if any(not math.isfinite(float(medicion)) for medicion in valores):
            self.registrar_transicion_calibracion(2, "CALIBRACIÓN FALLIDA")
            self.registrar_transicion_calibracion(2, "-> IDLE")
            self.rechazar_calibracion_izquierda(
                activa["eje"], activa["etiqueta"],
                "hay una medición no finita"
            )
            return
        if activa["eje"] == "base":
            d_izq = calibracion["izquierda"] - calibracion["centro"]
            d_der = calibracion["derecha"] - calibracion["centro"]
            valido = (
                d_izq * d_der < 0
                and abs(d_izq) >= SEPARACION_MINIMA_BASE_DERECHO_METROS
                and abs(d_der) >= SEPARACION_MINIMA_BASE_DERECHO_METROS
            )
        else:
            if activa["eje"] == "muneca":
                arriba = calibracion["arriba"]
                centro = calibracion["centro"]
                abajo = calibracion["abajo"]
                separacion_arriba = abs(arriba - centro)
                separacion_abajo = abs(centro - abajo)
                self.registrar_transicion_calibracion(
                    2,
                    "J5 B2 rango angular capturado: "
                    f"arriba={arriba:+.2f}°, "
                    f"centro={centro:+.2f}°, "
                    f"abajo={abajo:+.2f}°, "
                    f"rangos={separacion_arriba:.2f}°/{separacion_abajo:.2f}°"
                )
                valido = (
                    arriba != centro
                    and centro != abajo
                    and (arriba - centro) * (abajo - centro) < 0
                )
            else:
                separacion = abs(valores[1] - valores[0])
                umbral = {
                    "hombro": SEPARACION_MINIMA_HOMBRO_DERECHO_GRADOS,
                    "codo": SEPARACION_MINIMA_CODO_DERECHO_GRADOS,
                }[activa["eje"]]
                valido = separacion >= umbral
        if not valido:
            self.registrar_transicion_calibracion(2, "CALIBRACIÓN FALLIDA")
            self.registrar_transicion_calibracion(2, "-> IDLE")
            self.rechazar_calibracion_izquierda(
                activa["eje"], activa["etiqueta"],
                "el rango capturado es demasiado pequeño o inválido"
            )
            return
        if activa["eje"] == "base":
            estado["centros"]["base"] = calibracion["centro"]
        elif activa["eje"] == "hombro":
            estado["centros"]["hombro_torso"] = (
                calibracion["abajo"] + calibracion["arriba"]
            ) / 2.0
        elif activa["eje"] == "codo":
            estado["centros"]["codo"] = (
                calibracion["extendido"] + calibracion["flexionado"]
            ) / 2.0
        else:
            estado["centros"]["muneca"] = calibracion["centro"]
            print(
                f"J5 B2 arriba = {calibracion['arriba']:+.2f}° | "
                f"J5 B2 centro = {calibracion['centro']:+.2f}° | "
                f"J5 B2 abajo = {calibracion['abajo']:+.2f}°",
                flush=True
            )
        mensaje_final = (
            "referencias arriba/centro/abajo listas"
            if activa["eje"] == "muneca"
            else "centro automático listo"
        )
        self.mostrar_estado_calibracion_b2(
            f"✓ {postura} CAPTURADO: {valor:.3f} | {mensaje_final}",
            eje=activa["eje"]
        )
        self.registrar_transicion_calibracion(2, "CAPTURANDO -> COMPLETADA")
        self.registrar_transicion_calibracion(2, "-> IDLE")

    def rechazar_calibracion_izquierda(self, eje, etiqueta, motivo):
        calibracion = self.dual_estados[2]["calibracion_izquierda"][eje]
        for nombre in calibracion:
            calibracion[nombre] = None
        self.dual_estados[2]["centros"].pop(eje, None)
        self.dual_estados[2]["muestras"][eje].clear()
        self.dual_estados[2]["objetivos"][eje] = 0.0
        self.dual_estados[2]["ultimo_objetivo"][eje] = None
        self.panel_camara.estado_b2_base.setText(
            f"B2 {etiqueta} no calibrado: {motivo}; repita la calibración"
        )

    def limpiar_estado_dinamico_b2(self, eje=None):
        estado = self.dual_estados[2]
        ejes = (eje,) if eje is not None else ("base", "hombro", "codo", "muneca")
        for nombre_eje in ejes:
            estado["muestras"][nombre_eje].clear()
            estado["objetivos"][nombre_eje] = 0.0
            estado["ultimo_objetivo"][nombre_eje] = None
        if eje in (None, "codo"):
            estado.setdefault("ema_mediciones", {})["codo"] = None

    def reanudar_b2_explicito(self):
        paquete = self.ultimo_paquete_dual
        recibido = self.ultimo_paquete_dual_recibido
        if (
            paquete is None or recibido is None
            or time.monotonic() - recibido > KINECT_REANUDACION_PAQUETE_MAX_S
        ):
            self.panel_camara.estado_b2_base.setText(
                "B2 OPERADOR_PERDIDO: espere datos Kinect recientes y pulse calibración"
            )
            return False
        cuerpo = next(
            (
                candidato for candidato in paquete.get("bodies", [])
                if isinstance(candidato, dict)
                and candidato.get("id") is not None
                and isinstance(candidato.get("joints"), dict)
                and candidato.get("joints")
            ),
            None
        )
        if cuerpo is None:
            self.panel_camara.estado_b2_base.setText(
                "B2 OPERADOR_PERDIDO: espere un cuerpo válido y pulse calibración"
            )
            return False
        self.operador_izquierdo_id = cuerpo.get("id")
        self.estado_operador_izquierdo = "SEGUIMIENTO"
        self.inicio_perdida_operador_izquierdo = None
        self.limpiar_estado_dinamico_b2()
        self.actualizar_mediciones_dual(paquete)
        return bool(self.dual_estados[2]["mediciones"])

    def calibracion_b2_completa(self):
        return all(
            all(valor is not None for valor in valores.values())
            for valores in self.dual_estados[2]["calibracion_izquierda"].values()
        )

    def calibrar_base_izquierda(self):
        self.capturar_calibracion_izquierda(
            "base", ("izquierda", "centro", "derecha"), "Base"
        )

    def calibrar_hombro_izquierdo(self):
        self.capturar_calibracion_izquierda(
            "hombro", ("abajo", "arriba"), "Hombro"
        )

    def calibrar_codo_izquierdo(self):
        self.capturar_calibracion_izquierda(
            "codo", ("extendido", "flexionado"), "Codo"
        )

    def calibrar_muneca_izquierda(self):
        self.capturar_calibracion_izquierda(
            "muneca", ("arriba", "centro", "abajo"), "Muñeca"
        )

    def calibrar_dual(self, brazos=None):
        if self.ultimo_paquete_dual is not None:
            self.actualizar_mediciones_dual(self.ultimo_paquete_dual)

        # M4/giro se controla manualmente y no debe bloquear el modo dual.
        requeridos = ("base", "hombro", "codo", "muneca")
        faltantes = []
        brazos_objetivo = set(brazos or self.dual_estados.keys())

        for estado in self.dual_estados.values():
            if estado["brazo"] not in brazos_objetivo:
                continue

            mediciones = estado["mediciones"]
            faltan = [
                nombre for nombre in requeridos
                if mediciones.get(nombre) is None
            ]

            if faltan:
                faltantes.append(f"brazo {estado['etiqueta']}: {', '.join(faltan)}")
                continue

            estado["centros"] = {
                "base": mediciones["base"],
                "hombro": mediciones["hombro"],
                "hombro_torso": mediciones.get("hombro_torso", mediciones["hombro"]),
                "codo": mediciones["codo"],
                "codo_hibrido": mediciones.get("codo_hibrido"),
                "codo_experimental": mediciones.get("codo_experimental"),
                "altura_codo": mediciones.get("altura_codo"),
                "muneca": mediciones["muneca"],
                "giro": mediciones.get("giro")
            }
            estado["muestras"] = {
                "base": [mediciones["base"]],
                "hombro": [mediciones.get("hombro_torso", mediciones["hombro"]) if estado["brazo"] == 2 else mediciones["hombro"]],
                "codo": [mediciones["codo"]],
                "muneca": [mediciones["muneca"]],
                "giro": [mediciones["giro"]] if mediciones.get("giro") is not None else []
            }
            estado["objetivos"] = {
                "base": 0.0,
                "hombro": 0.0,
                "codo": 0.0,
                "muneca": 0.0,
                "giro": 0.0
            }
            estado["ultimo_objetivo"] = {
                "base": 0,
                "hombro": 0,
                "codo": 0,
                "muneca": 0,
                "giro": 0
            }
            estado["diagnostico"].clear()
            estado["ultimo_error"] = {
                "base": 0.0,
                "codo": 0.0,
                "hombro": 0.0
            }
            estado["ultimo_tiempo"] = {
                "base": time.monotonic(),
                "codo": time.monotonic(),
                "hombro": time.monotonic()
            }
            estado["velocidad"] = {
                "base": 40.0,
                "codo": 40.0,
                "hombro": 30.0,
                "muneca": 35.0,
                "giro": 35.0
            }
            estado["ultimo_rapido"] = {
                "base": 0.0,
                "codo": 0.0,
                "hombro": 0.0
            }
            estado["ultimo_comando"].clear()
            estado["ultimo_envio"].clear()
            estado["mano_candidata"] = None
            estado["repeticiones_mano"] = 0
            estado["ultimo_gripper"] = None

        if faltantes:
            self.panel_camara.estado_cintura.setText(
                "No se puede calibrar dual | " + " | ".join(faltantes)
            )
            return False

        if brazos is not None:
            self.panel_camara.estado_cintura.setText(
                "Centro calibrado: " + ", ".join(f"B{brazo}" for brazo in sorted(brazos_objetivo))
            )
            return True

        self.panel_camara.estado_cintura.setText(
            "Centro dual calibrado: brazo derecho -> B1, brazo izquierdo -> B2"
        )
        return True

    def reiniciar_calibracion_dual(self):
        """Borra los mapas de calibración y deja lista una nueva calibración."""
        self.cancelar_calibracion_b1("B1: calibración reiniciada")
        self.cancelar_calibracion_b2("B2: calibración reiniciada")
        self.desactivar_control_dual(
            "Calibración reiniciada; controles desactivados",
            enviar_stop=True
        )
        self.desactivar_controles_dual_individuales(enviar_stop=True)

        for brazo, clave_calibracion in (
            (1, "calibracion_derecha"),
            (2, "calibracion_izquierda")
        ):
            estado = self.dual_estados[brazo]
            for calibracion in estado[clave_calibracion].values():
                for nombre in calibracion:
                    calibracion[nombre] = None

            estado["centros"].clear()
            for muestras in estado["muestras"].values():
                muestras.clear()
            for eje in estado["objetivos"]:
                estado["objetivos"][eje] = 0.0
                estado["ultimo_objetivo"][eje] = None
            estado["diagnostico"].clear()
            estado["ultimo_comando"].clear()
            estado["ultimo_envio"].clear()
            estado["mano_candidata"] = None
            estado["repeticiones_mano"] = 0
            estado["ultimo_gripper"] = None
            estado.setdefault("ema_mediciones", {}).clear()

        self.panel_camara.estado_cintura.setText(
            "Calibración reiniciada: coloque el brazo y pulse sus botones de calibración"
        )
        self.panel_camara.estado_b2_base.setText(
            "B2 sin calibrar: coloque el brazo y pulse sus botones de calibración"
        )

    def cambiar_control_dual(self, activado):
        if not activado:
            self.desactivar_control_dual("Control dual desactivado")
            return

        if not self.esp32_dual_disponible():
            self.panel_camara.estado_cintura.setText(
                "Conecte ambas ESP32 antes de activar control dual"
            )
            self.panel_camara.btn_control_dual.setChecked(False)
            return

        if not self.calibracion_b2_completa():
            self.panel_camara.estado_b2_base.setText(
                "Calibre primero los cuatro ejes de B2 antes de activar control dual"
            )
            self.panel_camara.btn_control_dual.setChecked(False)
            return

        if not self.calibrar_dual():
            self.panel_camara.btn_control_dual.setChecked(False)
            return

        self.desactivar_control_cintura("Control individual pausado por modo dual", enviar_stop=False)
        self.desactivar_control_codo("Control individual pausado por modo dual", enviar_stop=False)
        self.desactivar_control_hombro("Control individual pausado por modo dual", enviar_stop=False)
        self.desactivar_control_muneca("Control individual pausado por modo dual", enviar_stop=False)
        self.desactivar_control_muneca_giro("Control individual pausado por modo dual", enviar_stop=False)
        self.desactivar_controles_dual_individuales(
            "Controles individuales pausados por modo dual",
            enviar_stop=False
        )

        self.control_dual_activo = True

        for estado in self.dual_estados.values():
            estado["ultimo_comando"].clear()
            estado["ultimo_envio"].clear()

        self.panel_camara.btn_control_dual.blockSignals(True)
        self.panel_camara.btn_control_dual.setChecked(True)
        self.panel_camara.btn_control_dual.setText("Desactivar dual")
        self.aplicar_boton_kinect_activo(self.panel_camara.btn_control_dual, True)
        self.panel_camara.btn_control_dual.blockSignals(False)
        self.panel_camara.estado_cintura.setText(
            "Control dual activo | Derecho->B1 e izquierdo->B2"
        )

    def cambiar_control_dual_individual(self, brazo, eje, boton, activado):
        clave = (brazo, eje)

        if not activado:
            self.desactivar_control_dual_individual(
                brazo,
                eje,
                f"B{brazo} {eje} desactivado"
            )
            return

        if self.control_dual_activo:
            self.desactivar_control_dual(
                "Control dual pausado por prueba individual",
                enviar_stop=False
            )

        if not self.esp32_brazo_disponible(brazo):
            self.panel_camara.estado_cintura.setText(
                f"Conecte la ESP32 del brazo {brazo} antes de probar por Kinect"
            )
            boton.blockSignals(True)
            boton.setChecked(False)
            boton.blockSignals(False)
            return

        if brazo == 1 and self.estado_operador_derecho == "OPERADOR_PERDIDO":
            self.panel_camara.estado_cintura.setText(
                "B1 OPERADOR_PERDIDO: reanude mediante una recalibración explícita"
            )
            boton.blockSignals(True)
            boton.setChecked(False)
            boton.blockSignals(False)
            return

        if brazo == 1:
            ejes_requeridos = {
                "base": "Base",
                "hombro": "Hombro",
                "codo": "Codo",
                "muneca": "Muñeca",
            }
            calibracion = self.dual_estados[1]["calibracion_derecha"]
            incompletos = [
                nombre for eje, nombre in ejes_requeridos.items()
                if any(valor is None for valor in calibracion[eje].values())
            ]
            if eje in ejes_requeridos and any(
                valor is None for valor in calibracion[eje].values()
            ):
                self.panel_camara.estado_cintura.setText(
                    f"Calibre primero B1 {ejes_requeridos[eje]}: "
                    + ", ".join(incompletos)
                )
                boton.blockSignals(True)
                boton.setChecked(False)
                boton.blockSignals(False)
                return
        elif brazo == 2:
            if self.estado_operador_izquierdo == "OPERADOR_PERDIDO":
                self.panel_camara.estado_b2_base.setText(
                    "B2 OPERADOR_PERDIDO: reanude mediante una recalibración explícita"
                )
                boton.blockSignals(True)
                boton.setChecked(False)
                boton.blockSignals(False)
                return
            ejes_requeridos = {
                "base": "Base",
                "hombro": "Hombro",
                "codo": "Codo",
                "muneca": "Muñeca",
            }
            calibracion = self.dual_estados[2]["calibracion_izquierda"]
            incompletos = [
                nombre for nombre, valores in calibracion.items()
                if any(valor is None for valor in valores.values())
            ]
            if eje in ejes_requeridos and any(
                valor is None for valor in calibracion[eje].values()
            ):
                self.panel_camara.estado_b2_base.setText(
                    f"Calibre primero B2 {ejes_requeridos[eje]}: "
                    + ", ".join(incompletos)
                )
                boton.blockSignals(True)
                boton.setChecked(False)
                boton.blockSignals(False)
                return
        elif not self.calibrar_dual([brazo]):
            boton.blockSignals(True)
            boton.setChecked(False)
            boton.blockSignals(False)
            return

        estado = self.dual_estados[brazo]
        estado["ultimo_comando"].pop(eje, None)
        estado["ultimo_envio"].pop(eje, None)
        estado["objetivos"][eje] = 0.0
        estado["ultimo_objetivo"][eje] = 0
        estado["velocidad"][eje] = 40.0
        self.control_dual_individual_activos.add(clave)
        boton.setText(f"B{brazo} {self.etiqueta_eje_kinect(eje)} ON")
        self.aplicar_boton_kinect_activo(boton, True)
        self.panel_camara.estado_cintura.setText(
            f"Prueba activa: B{brazo} {self.etiqueta_eje_kinect(eje)}"
        )

    def desactivar_control_dual_individual(self, brazo, eje, mensaje="", enviar_stop=True):
        clave = (brazo, eje)
        estaba_activo = clave in self.control_dual_individual_activos
        self.control_dual_individual_activos.discard(clave)
        boton = getattr(self, "botones_control_kinect_individual", {}).get(clave)

        if estaba_activo and enviar_stop:
            otros_activos_mismo_brazo = any(
                brazo_activo == brazo
                for brazo_activo, _ in self.control_dual_individual_activos
            )

            if not otros_activos_mismo_brazo:
                self.enviar_comando_kinect_dual(brazo, "STOP", registrar_envio=False)

        if boton is not None:
            boton.blockSignals(True)
            boton.setChecked(False)
            boton.setText(f"B{brazo} {self.etiqueta_eje_kinect(eje)}")
            self.aplicar_boton_kinect_activo(boton, False)
            boton.blockSignals(False)

        if mensaje:
            self.panel_camara.estado_cintura.setText(mensaje)

    def desactivar_controles_dual_individuales(self, mensaje="", enviar_stop=True):
        activos = list(self.control_dual_individual_activos)

        for brazo, eje in activos:
            self.desactivar_control_dual_individual(
                brazo,
                eje,
                "",
                enviar_stop=False
            )

        if enviar_stop:
            for brazo in sorted({brazo for brazo, _ in activos}):
                self.enviar_comando_kinect_dual(brazo, "STOP", registrar_envio=False)

        if mensaje and activos:
            self.panel_camara.estado_cintura.setText(mensaje)

    def etiqueta_eje_kinect(self, eje):
        return {
            "base": "Base",
            "hombro": "Hombro",
            "codo": "Codo",
            "muneca": "Muñeca",
            "giro": "Giro"
        }.get(eje, eje.title())

    def aplicar_boton_kinect_activo(self, boton, activo):
        if activo:
            boton.setStyleSheet(
                "background-color: #16a34a; color: white; "
                "border: 1px solid #12803a; border-radius: 10px; "
                "font-weight: 800;"
            )
        else:
            boton.setStyleSheet("")

    def desactivar_control_dual(self, mensaje, enviar_stop=True):
        estaba_activo = self.control_dual_activo
        self.control_dual_activo = False

        if estaba_activo and enviar_stop:
            for brazo in (1, 2):
                self.enviar_comando_kinect_dual(brazo, "STOP", registrar_envio=False)

        self.panel_camara.btn_control_dual.blockSignals(True)
        self.panel_camara.btn_control_dual.setChecked(False)
        self.panel_camara.btn_control_dual.setText("Activar dual")
        self.aplicar_boton_kinect_activo(self.panel_camara.btn_control_dual, False)
        self.panel_camara.btn_control_dual.blockSignals(False)

        if mensaje:
            self.panel_camara.estado_cintura.setText(mensaje)

    def brazo_kinect_actual(self):
        brazo = self.brazo_esp32_actual()

        if brazo == 1 and (
            self.esp32_serial is None or not self.esp32_serial.is_open
        ) and self.esp32_serial_2 is not None and self.esp32_serial_2.is_open:
            return 2

        return brazo

    def esp32_kinect_disponible(self):
        if self.brazo_kinect_actual() == 2:
            return self.esp32_serial_2 is not None and self.esp32_serial_2.is_open

        return self.esp32_serial is not None and self.esp32_serial.is_open

    def enviar_comando_kinect(self, comando, leer_respuesta=True, registrar_envio=True):
        if self.brazo_kinect_actual() == 2:
            comando = self.traducir_comando_brazo2(comando)
            self.enviar_comando_esp32_brazo2(
                comando,
                registrar_envio=registrar_envio
            )
            return

        self.enviar_comando_esp32(
            comando,
            leer_respuesta=leer_respuesta,
            registrar_envio=registrar_envio
        )

    def traducir_comando_brazo2(self, comando):
        partes = comando.split()

        if len(partes) < 2:
            return comando

        comando_base = partes[0].upper()

        if comando_base not in ("GOTO", "GOTO2", "GOTO3", "GOTO4", "GOTO5"):
            return comando

        try:
            objetivo = int(partes[1])
        except ValueError:
            return comando

        if comando_base == "GOTO2":
            objetivo = round(
                objetivo
                * LIMITE_HOMBRO_BRAZO2_PASOS
                / LIMITE_HOMBRO_PRUEBA_PASOS
            )
        elif comando_base == "GOTO3":
            if objetivo < 0:
                objetivo = round(
                    objetivo
                    * abs(LIMITE_CODO_BRAZO2_NEGATIVO_PASOS)
                    / LIMITE_CODO_PRUEBA_PASOS
                )
            else:
                objetivo = round(
                    objetivo
                    * LIMITE_CODO_BRAZO2_PASOS
                    / LIMITE_CODO_PRUEBA_PASOS
                )

        if comando_base != "GOTO4":
            objetivo = -objetivo
        partes[1] = str(objetivo)
        return " ".join(partes)

    def cambiar_control_cintura(self, activado):
        if not activado:
            self.desactivar_control_cintura("Control de base desactivado")
            return

        if not self.esp32_kinect_disponible():
            self.panel_camara.estado_cintura.setText(
                "Conecte la ESP32 seleccionada antes de activar"
            )
            self.panel_camara.btn_control_cintura.setChecked(False)
            return

        if self.ultimo_yaw_cintura is None:
            self.panel_camara.estado_cintura.setText("Kinect no detecta la muñeca derecha")
            self.panel_camara.btn_control_cintura.setChecked(False)
            return

        if self.cintura_centro is None:
            self.calibrar_cintura()

        self.control_cintura_activo = True
        self.ultimo_comando_cintura = None
        self.objetivo_cintura_filtrado = 0.0
        self.ultimo_objetivo_cintura = 0
        self.ultimo_error_cintura = 0.0
        self.ultimo_tiempo_cintura = time.monotonic()
        self.velocidad_cintura_filtrada = 40.0
        self.ultimo_movimiento_rapido = 0.0
        self.panel_camara.btn_control_cintura.setText("Desactivar base")
        self.panel_camara.estado_cintura.setText(
            "Control activo | La base sigue la muñeca derecha"
        )

    def cambiar_control_codo(self, activado):
        if not activado:
            self.desactivar_control_codo("Control de codo desactivado")
            return

        if not self.esp32_kinect_disponible():
            self.panel_camara.estado_codo.setText(
                "Conecte la ESP32 seleccionada antes de activar"
            )
            self.panel_camara.btn_control_codo.setChecked(False)
            return

        if self.ultimo_angulo_codo is None:
            self.panel_camara.estado_codo.setText("Kinect no detecta el codo derecho")
            self.panel_camara.btn_control_codo.setChecked(False)
            return

        if self.codo_centro is None:
            self.calibrar_codo()

        self.control_codo_activo = True
        self.ultimo_comando_codo = None
        self.objetivo_codo_filtrado = 0.0
        self.ultimo_objetivo_codo = 0
        self.ultimo_error_codo = 0.0
        self.ultimo_tiempo_codo = time.monotonic()
        self.velocidad_codo_filtrada = 40.0
        self.ultimo_movimiento_rapido_codo = 0.0
        self.panel_camara.btn_control_codo.setText("Desactivar codo")
        self.panel_camara.estado_codo.setText(
            "Control de codo activo | Mueva suave el brazo derecho"
        )

    def cambiar_control_hombro(self, activado):
        if not activado:
            self.desactivar_control_hombro("Control de hombro desactivado")
            return

        if not self.esp32_kinect_disponible():
            self.panel_camara.estado_hombro.setText(
                "Conecte la ESP32 seleccionada antes de activar"
            )
            self.panel_camara.btn_control_hombro.setChecked(False)
            return

        if self.ultimo_angulo_hombro is None:
            self.panel_camara.estado_hombro.setText("Kinect no detecta el hombro derecho")
            self.panel_camara.btn_control_hombro.setChecked(False)
            return

        if self.hombro_centro is None:
            self.calibrar_hombro()

        self.control_hombro_activo = True
        self.ultimo_comando_hombro = None
        self.objetivo_hombro_filtrado = 0.0
        self.ultimo_objetivo_hombro = 0
        self.ultimo_error_hombro = 0.0
        self.ultimo_tiempo_hombro = time.monotonic()
        self.velocidad_hombro_filtrada = 30.0
        self.ultimo_movimiento_rapido_hombro = 0.0
        self.panel_camara.btn_control_hombro.setText("Desactivar hombro")
        self.panel_camara.estado_hombro.setText(
            "Control de hombro activo | Mueva suave el brazo derecho"
        )

    def cambiar_control_muneca(self, activado):
        if not activado:
            self.desactivar_control_muneca("Control de muñeca desactivado")
            return

        if not self.esp32_kinect_disponible():
            self.panel_camara.estado_muneca.setText(
                "Conecte la ESP32 seleccionada antes de activar"
            )
            self.panel_camara.btn_control_muneca.setChecked(False)
            return

        if self.ultimo_flexion_muneca is None:
            self.panel_camara.estado_muneca.setText("Kinect no detecta la mano derecha")
            self.panel_camara.btn_control_muneca.setChecked(False)
            return

        if self.muneca_centro is None:
            self.calibrar_muneca()

        self.control_muneca_activo = True
        self.ultimo_comando_muneca = None
        self.objetivo_muneca_filtrado = 0.0
        self.ultimo_objetivo_muneca = 0
        self.velocidad_muneca_filtrada = 35.0
        self.panel_camara.btn_control_muneca.setText("Desactivar muñeca")
        self.panel_camara.estado_muneca.setText(
            "Control de muñeca activo | Flexione la mano derecha"
        )

    def cambiar_control_muneca_giro(self, activado):
        if not activado:
            self.desactivar_control_muneca_giro("Control de giro desactivado")
            return

        if not self.esp32_kinect_disponible():
            self.panel_camara.estado_muneca_giro.setText(
                "Conecte la ESP32 seleccionada antes de activar"
            )
            self.panel_camara.btn_control_muneca_giro.setChecked(False)
            return

        if self.ultimo_giro_muneca is None:
            self.panel_camara.estado_muneca_giro.setText(
                "No se detecta orientación RGB de la mano derecha"
            )
            self.panel_camara.btn_control_muneca_giro.setChecked(False)
            return

        if self.muneca_giro_centro is None:
            self.calibrar_muneca_giro()

        self.control_muneca_giro_activo = True
        self.ultimo_comando_muneca_giro = None
        self.objetivo_muneca_giro_filtrado = 0.0
        self.ultimo_objetivo_muneca_giro = 0
        self.velocidad_muneca_giro_filtrada = 35.0
        self.panel_camara.btn_control_muneca_giro.setText("Desactivar giro")
        self.panel_camara.estado_muneca_giro.setText(
            "Control de giro activo | Gire suavemente la mano derecha"
        )

    def desactivar_control_cintura(self, mensaje, enviar_stop=True):
        estaba_activo = self.control_cintura_activo
        self.control_cintura_activo = False
        self.ultimo_comando_cintura = "STOP"

        if estaba_activo and enviar_stop:
            self.enviar_comando_kinect("STOP", leer_respuesta=False)

        self.panel_camara.btn_control_cintura.blockSignals(True)
        self.panel_camara.btn_control_cintura.setChecked(False)
        self.panel_camara.btn_control_cintura.setText("B1 Base")
        self.panel_camara.btn_control_cintura.blockSignals(False)
        self.panel_camara.estado_cintura.setText(mensaje)

    def desactivar_control_codo(self, mensaje, enviar_stop=True):
        estaba_activo = self.control_codo_activo
        self.control_codo_activo = False
        self.ultimo_comando_codo = "STOP"

        if estaba_activo and enviar_stop:
            self.enviar_comando_kinect("STOP", leer_respuesta=False)

        self.panel_camara.btn_control_codo.blockSignals(True)
        self.panel_camara.btn_control_codo.setChecked(False)
        self.panel_camara.btn_control_codo.setText("B1 Codo")
        self.panel_camara.btn_control_codo.blockSignals(False)
        self.panel_camara.estado_codo.setText(mensaje)

    def desactivar_control_hombro(self, mensaje, enviar_stop=True):
        estaba_activo = self.control_hombro_activo
        self.control_hombro_activo = False
        self.ultimo_comando_hombro = "STOP"

        if estaba_activo and enviar_stop:
            self.enviar_comando_kinect("STOP", leer_respuesta=False)

        self.panel_camara.btn_control_hombro.blockSignals(True)
        self.panel_camara.btn_control_hombro.setChecked(False)
        self.panel_camara.btn_control_hombro.setText("B1 Hombro")
        self.panel_camara.btn_control_hombro.blockSignals(False)
        self.panel_camara.estado_hombro.setText(mensaje)

    def desactivar_control_muneca(self, mensaje, enviar_stop=True):
        estaba_activo = self.control_muneca_activo
        self.control_muneca_activo = False
        self.ultimo_comando_muneca = "STOP"

        if estaba_activo and enviar_stop:
            self.enviar_comando_kinect("STOP", leer_respuesta=False)

        self.panel_camara.btn_control_muneca.blockSignals(True)
        self.panel_camara.btn_control_muneca.setChecked(False)
        self.panel_camara.btn_control_muneca.setText("B1 Muñeca")
        self.panel_camara.btn_control_muneca.blockSignals(False)
        self.panel_camara.estado_muneca.setText(mensaje)

    def desactivar_control_muneca_giro(self, mensaje, enviar_stop=True):
        estaba_activo = self.control_muneca_giro_activo
        self.control_muneca_giro_activo = False
        self.ultimo_comando_muneca_giro = "STOP"

        if estaba_activo and enviar_stop:
            self.enviar_comando_kinect("STOP", leer_respuesta=False)

        self.panel_camara.btn_control_muneca_giro.blockSignals(True)
        self.panel_camara.btn_control_muneca_giro.setChecked(False)
        self.panel_camara.btn_control_muneca_giro.setText("B1 Giro")
        self.panel_camara.btn_control_muneca_giro.blockSignals(False)
        self.panel_camara.estado_muneca_giro.setText(mensaje)

    def crear_boton_estado_esp32(self, control):
        boton = QPushButton()
        boton.setObjectName("botonSecundario")
        boton.setMinimumWidth(0)
        boton.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        boton.clicked.connect(lambda _, nombre=control: self.alternar_estado_esp32(nombre))
        return boton

    def actualizar_botones_estado_esp32(self):
        if not hasattr(self, "btn_toggle_drivers"):
            return

        brazo = self.brazo_esp32_actual()
        estados = self.estados_control_esp32[brazo]

        self.aplicar_estado_boton_esp32(
            self.btn_toggle_drivers,
            estados["drivers"],
            "Drivers ON",
            "Drivers OFF"
        )
        self.aplicar_estado_boton_esp32(
            self.btn_toggle_enable,
            estados["enable"],
            "Enable ON",
            "Enable OFF"
        )
        self.aplicar_estado_boton_esp32(
            self.btn_toggle_rele1,
            estados["rele1"],
            "Relé 1 ON",
            "Relé 1 OFF"
        )
        self.aplicar_estado_boton_esp32(
            self.btn_toggle_rele2,
            estados["rele2"],
            "Relé 2 ON",
            "Relé 2 OFF"
        )
        self.aplicar_estado_boton_esp32(
            self.btn_toggle_pinza,
            estados["pinza"] == "OPEN",
            "Pinza abierta",
            "Pinza cerrada"
        )
        self.actualizar_botones_drivers_kinect()

    def actualizar_botones_drivers_kinect(self):
        if not hasattr(self.panel_camara, "btn_drivers_b1_kinect"):
            return

        self.aplicar_estado_boton_esp32(
            self.panel_camara.btn_drivers_b1_kinect,
            self.estados_control_esp32[1]["drivers"],
            "B1 Drivers ON",
            "B1 Drivers OFF"
        )
        self.aplicar_estado_boton_esp32(
            self.panel_camara.btn_drivers_b2_kinect,
            self.estados_control_esp32[2]["drivers"],
            "B2 Drivers ON",
            "B2 Drivers OFF"
        )

        if hasattr(self, "btn_rutina_drivers_b1"):
            self.aplicar_estado_boton_esp32(
                self.btn_rutina_drivers_b1,
                self.estados_control_esp32[1]["drivers"],
                "B1 Drivers ON",
                "B1 Drivers OFF"
            )
            self.aplicar_estado_boton_esp32(
                self.btn_rutina_drivers_b2,
                self.estados_control_esp32[2]["drivers"],
                "B2 Drivers ON",
                "B2 Drivers OFF"
            )

    def resetear_estado_control_esp32(self, brazo):
        self.estados_control_esp32[brazo] = {
            "drivers": False,
            "enable": False,
            "rele1": False,
            "rele2": False,
            "pinza": "OPEN"
        }

        self.actualizar_botones_estado_esp32()

    def aplicar_estado_boton_esp32(self, boton, activo, texto_activo, texto_inactivo):
        boton.setText(texto_activo if activo else texto_inactivo)

        if activo:
            boton.setStyleSheet(
                "QPushButton {"
                "background-color: #16a34a; color: white; "
                "border: 1px solid #12843d; border-radius: 8px; "
                "font-weight: 900;"
                "}"
                "QPushButton:hover { background-color: #15803d; }"
            )
        else:
            boton.setStyleSheet("")

    def verificar_esp32_para_activar_drivers(self, brazo):
        if self.esp32_brazo_disponible(brazo):
            return True

        self.registrar_esp32(
            f"[B{brazo}] Activación de drivers bloqueada: ESP32 no conectada."
        )
        dialogo = QMessageBox(self)
        dialogo.setWindowTitle("ESP32 no conectada")
        dialogo.setIcon(QMessageBox.Warning)
        dialogo.setText(f"No se pueden activar los drivers del brazo {brazo}.")
        dialogo.setInformativeText(
            f"Conecte la ESP32 del brazo {brazo} desde la pestaña ESP32 "
            "y vuelva a intentarlo."
        )
        dialogo.setStandardButtons(QMessageBox.Ok)
        dialogo.setStyleSheet("""
            QMessageBox {
                background-color: #fff8f8;
                border: 3px solid #c62828;
            }
            QMessageBox QLabel {
                color: #6b1111;
                font-size: 14px;
            }
            QMessageBox QPushButton {
                background-color: #c62828;
                color: white;
                border-radius: 8px;
                padding: 7px 22px;
                min-width: 80px;
            }
            QMessageBox QPushButton:hover {
                background-color: #a91f1f;
            }
        """)
        dialogo.exec()
        return False

    def alternar_estado_esp32(self, control):
        if (
            self.emergencia_activa and
            not self.recuperacion_activa and
            not self.recuperacion_manual_activa
        ):
            self.registrar_esp32(
                "Control bloqueado: complete la recuperación de emergencia."
            )
            self.actualizar_botones_estado_esp32()
            return

        brazo = self.brazo_esp32_actual()
        estados = self.estados_control_esp32[brazo]

        comandos = {
            "drivers": ("DRIVERS ON", "DRIVERS OFF"),
            "enable": ("ENABLE ON", "ENABLE OFF"),
            "rele1": ("RELE1:ON", "RELE1:OFF"),
            "rele2": ("RELE2:ON", "RELE2:OFF")
        }

        if control == "pinza":
            cerrar = estados["pinza"] != "CLOSE"
            estados["pinza"] = "CLOSE" if cerrar else "OPEN"
            self.enviar_comando_esp32_activa("GRIP CLOSE" if cerrar else "GRIP OPEN")
            self.actualizar_botones_estado_esp32()
            return

        activar = not estados[control]

        if (
            control == "drivers" and
            activar and
            not self.verificar_esp32_para_activar_drivers(brazo)
        ):
            self.actualizar_botones_estado_esp32()
            return

        estados[control] = activar
        comando_on, comando_off = comandos[control]

        if control == "drivers":
            estados["enable"] = activar
            estados["rele1"] = activar
            estados["rele2"] = activar

            if activar:
                for comando in ("RELE1:ON", "RELE2:ON", "ENABLE ON", "DRIVERS ON"):
                    self.enviar_comando_esp32_activa(comando)
            else:
                for comando in ("STOP", "RELE1:OFF", "RELE2:OFF", "ENABLE OFF", "DRIVERS OFF"):
                    self.enviar_comando_esp32_activa(comando)

            self.actualizar_botones_estado_esp32()
            return

        self.enviar_comando_esp32_activa(comando_on if activar else comando_off)
        self.actualizar_botones_estado_esp32()

    def enviar_comando_control_brazo(self, brazo, comando, registrar_envio=True):
        if brazo == 2:
            self.enviar_comando_esp32_brazo2(
                comando,
                registrar_envio=registrar_envio
            )
            return

        self.enviar_comando_esp32(
            comando,
            leer_respuesta=False,
            registrar_envio=registrar_envio
        )

    def alternar_drivers_kinect(self, brazo, activar=None):
        if (
            self.emergencia_activa and
            not self.recuperacion_activa and
            not self.recuperacion_manual_activa
        ):
            self.registrar_esp32(
                "Control bloqueado: complete la recuperación de emergencia."
            )
            self.actualizar_botones_estado_esp32()
            return

        estados = self.estados_control_esp32[brazo]
        if activar is None:
            activar = not estados["drivers"]

        if activar and not self.verificar_esp32_para_activar_drivers(brazo):
            self.actualizar_botones_estado_esp32()
            return

        estados["drivers"] = activar
        estados["enable"] = activar
        estados["rele1"] = activar
        estados["rele2"] = activar

        if activar:
            comandos = ("RELE1:ON", "RELE2:ON", "ENABLE ON", "DRIVERS ON")
        else:
            comandos = ("STOP", "RELE1:OFF", "RELE2:OFF", "ENABLE OFF", "DRIVERS OFF")

        for comando in comandos:
            self.enviar_comando_control_brazo(
                brazo,
                comando,
                registrar_envio=False
            )

        self.actualizar_botones_estado_esp32()
        self.registrar_esp32(
            f"[B{brazo}] Drivers {'activados' if activar else 'apagados'} desde Kinect."
        )

    def enviar_comando_rapido_esp32(self, comando):
        brazo = self.brazo_esp32_actual()

        if comando == "ZERO":
            self.limite_cintura = 0

        if comando == "HOME0":
            if brazo == 2:
                for cmd in ("GOTO", "GOTO2", "GOTO3", "GOTO4", "GOTO5"):
                    velocidad = self.velocidad_eje(cmd, 2)
                    cmd = f"{cmd} 0 {velocidad}"
                    self.enviar_comando_esp32_brazo2(cmd)
                return

            self.enviar_motores_a_cero()
            return

        if comando in (
            "M1+", "M1-",
            "M2+", "M2-",
            "M3+", "M3-",
            "M4+", "M4-",
            "M5+", "M5-"
        ):
            motor = comando[:2]
            signo = 1 if comando.endswith("+") else -1

            if brazo == 2:
                self.enviar_movimiento_relativo_esp32_brazo2(motor, signo)
                return

            self.enviar_movimiento_relativo_esp32(motor, signo)
            return

        self.enviar_comando_esp32_activa(comando)

    def brazo_esp32_actual(self):
        if not hasattr(self, "combo_brazo_esp32"):
            return 1

        return int(self.combo_brazo_esp32.currentData() or 1)

    def enviar_comando_esp32_activa(self, comando):
        if self.brazo_esp32_actual() == 2:
            self.enviar_comando_esp32_brazo2(comando)
        else:
            self.enviar_comando_esp32(comando)

    def comando_robodk_a_hardware(self, comando, invertir_m4=True):
        """Invierte los ejes cuya direccion fisica difiere de RoboDK."""
        partes = comando.split()
        if not partes:
            return comando

        comando_base = partes[0].upper()
        motores_invertidos = {
            "GOTO": "M1",
            "GOTO2": "M2",
            "GOTO3": "M3",
            "GOTO4": "M4",
            "GOTO5": "M5",
        }

        motor = motores_invertidos.get(comando_base)
        if motor is None or len(partes) < 2:
            return comando

        if motor == "M4" and not invertir_m4:
            return comando

        try:
            partes[1] = str(-int(partes[1]))
        except ValueError:
            return comando

        return " ".join(partes)

    def enviar_comando_esp32(
        self,
        comando,
        leer_respuesta=True,
        registrar_envio=True,
        flush=True
    ):
        # M4 ya coincide con RoboDK en el Brazo 1; los demas ejes mantienen
        # la inversion de sentido necesaria por su montaje.
        comando = self.comando_robodk_a_hardware(comando, invertir_m4=False)

        if self.esp32_serial is None or not self.esp32_serial.is_open:
            self.registrar_esp32(f"No conectado. Comando no enviado: {comando}")
            return

        normalizado = " ".join(comando.upper().split())
        if (
            self.emergencia_activa and
            not self.recuperacion_activa and
            not self.recuperacion_manual_activa and
            normalizado not in ("STOP", "PING", "POS") and
            not normalizado.endswith(" OFF") and
            not normalizado.endswith(":OFF")
        ):
            self.registrar_esp32(
                f"Comando bloqueado por parada de emergencia: {comando}"
            )
            return

        ahora = time.monotonic()
        intervalo_minimo = 0.0

        if normalizado == "PING":
            intervalo_minimo = 2.0
        elif normalizado == "STOP":
            self.comandos_manual_pendientes.clear()
            self.timer_comandos_manual.stop()
            intervalo_minimo = 0.4
        elif normalizado.startswith((
            "M1+", "M1-",
            "M2+", "M2-",
            "M3+", "M3-",
            "M4+", "M4-",
            "M5+", "M5-"
        )):
            intervalo_minimo = 0.25

        ultimo_envio = self.ultimo_envio_esp32.get(normalizado, 0.0)

        if intervalo_minimo and ahora - ultimo_envio < intervalo_minimo:
            return

        if normalizado in ("GRIP OPEN", "PINZA ABRIR", "SERVO OPEN"):
            self.pinza_actual = "OPEN"
            self.sincronizar_control_manual_desde_posiciones()
        elif normalizado in ("GRIP CLOSE", "PINZA CERRAR", "SERVO CLOSE"):
            self.pinza_actual = "CLOSE"
            self.sincronizar_control_manual_desde_posiciones()
        elif normalizado == "ZERO":
            self.posiciones_esp32 = {
                "M1": 0,
                "M2": 0,
                "M3": 0,
                "M4": 0,
                "M5": 0
            }
            self.sincronizar_control_manual_desde_posiciones()

        self.ultimo_envio_esp32[normalizado] = ahora
        mensaje = f"{comando}\n"

        try:
            self.esp32_serial.write(mensaje.encode("utf-8"))
            if flush:
                self.esp32_serial.flush()

            if normalizado == "ZERO":
                self.centros_pendientes_rutina.add(1)
                self.actualizar_boton_fijar_centro()

            if registrar_envio:
                self.registrar_esp32(f"> {comando}")
        except serial.SerialException as error:
            self.registrar_esp32(f"Error enviando comando: {error}")
            self.desconectar_esp32(enviar_stop=False)

    def enviar_comando_esp32_brazo2(
        self,
        comando,
        registrar_envio=True,
        flush=True
    ):
        # En B2, M4/GOTO4 ya usa el signo del firmware: -810 representa
        # -90 grados y +810 representa +90 grados. Los demas ejes mantienen
        # la inversion necesaria por su montaje.
        es_goto4_b2 = comando.strip().upper().startswith("GOTO4 ")
        comando = self.comando_robodk_a_hardware(
            comando,
            invertir_m4=not es_goto4_b2
        )

        if self.esp32_serial_2 is None or not self.esp32_serial_2.is_open:
            self.registrar_esp32(f"[B2] No conectado. Comando no enviado: {comando}")
            return

        normalizado = " ".join(comando.upper().split())
        if (
            self.emergencia_activa and
            not self.recuperacion_activa and
            not self.recuperacion_manual_activa and
            normalizado not in ("STOP", "PING", "POS") and
            not normalizado.endswith(" OFF") and
            not normalizado.endswith(":OFF")
        ):
            self.registrar_esp32(
                f"[B2] Comando bloqueado por parada de emergencia: {comando}"
            )
            return

        ahora = time.monotonic()
        intervalo_minimo = 0.0

        if normalizado == "PING":
            intervalo_minimo = 2.0
        elif normalizado == "STOP":
            self.comandos_manual_pendientes.clear()
            self.timer_comandos_manual.stop()
            intervalo_minimo = 0.4
        elif normalizado.startswith((
            "M1+", "M1-",
            "M2+", "M2-",
            "M3+", "M3-",
            "M4+", "M4-",
            "M5+", "M5-"
        )):
            intervalo_minimo = 0.25

        ultimo_envio = self.ultimo_envio_esp32_2.get(normalizado, 0.0)

        if intervalo_minimo and ahora - ultimo_envio < intervalo_minimo:
            return

        if normalizado in ("GRIP OPEN", "PINZA ABRIR", "SERVO OPEN"):
            self.pinza_actual_2 = "OPEN"
            self.sincronizar_control_manual_desde_posiciones()
        elif normalizado in ("GRIP CLOSE", "PINZA CERRAR", "SERVO CLOSE"):
            self.pinza_actual_2 = "CLOSE"
            self.sincronizar_control_manual_desde_posiciones()
        elif normalizado == "ZERO":
            self.posiciones_esp32_2 = {
                "M1": 0,
                "M2": 0,
                "M3": 0,
                "M4": 0,
                "M5": 0
            }
            self.sincronizar_control_manual_desde_posiciones()

        self.ultimo_envio_esp32_2[normalizado] = ahora
        mensaje = f"{comando}\n"

        try:
            self.esp32_serial_2.write(mensaje.encode("utf-8"))
            if flush:
                self.esp32_serial_2.flush()

            if normalizado == "ZERO":
                self.centros_pendientes_rutina.add(2)
                self.actualizar_boton_fijar_centro()

            if registrar_envio:
                self.registrar_esp32(f"[B2] > {comando}")
        except serial.SerialException as error:
            self.registrar_esp32(f"[B2] Error enviando comando: {error}")
            self.desconectar_esp32_brazo2(enviar_stop=False)

    def procesar_respuestas_esp32(self):
        if self.esp32_serial is None or not self.esp32_serial.is_open:
            return

        try:
            disponibles = self.esp32_serial.in_waiting

            if disponibles:
                self.buffer_serial_esp32.extend(self.esp32_serial.read(disponibles))
        except serial.SerialException as error:
            self.registrar_esp32(f"Error leyendo ESP32: {error}")
            self.desconectar_esp32(enviar_stop=False)
            return

        lineas_procesadas = 0
        max_lineas_por_ciclo = 25

        while b"\n" in self.buffer_serial_esp32 and lineas_procesadas < max_lineas_por_ciclo:
            linea, _, restante = self.buffer_serial_esp32.partition(b"\n")
            self.buffer_serial_esp32 = bytearray(restante)
            texto = linea.decode("utf-8", errors="ignore").strip()
            lineas_procesadas += 1

            if texto:
                self.registrar_respuesta_esp32(texto)

                if texto.upper().startswith("OK ZERO"):
                    self.marcar_centro_rutina(1, True)
                    self.ultima_postura_confirmada[1] = {
                        "M1": 0, "M2": 0, "M3": 0, "M4": 0, "M5": 0
                    }
                    self.registrar_esp32("[B1] Centro lógico confirmado.")

                confirmacion = self.parsear_confirmacion_posicion_esp32(texto, brazo=1)

                if confirmacion:
                    motor, posicion = confirmacion
                    self.confirmar_llegada_motor(1, motor, posicion)

                if texto.startswith("POS"):
                    posiciones = self.parsear_posiciones_esp32(texto, brazo=1)

                    if posiciones:
                        self.posiciones_esp32.update(posiciones)
                        self.posiciones_pendientes_emergencia.discard(1)
                        self.sincronizar_control_manual_desde_posiciones()

                        self.registrar_posicion_capturada(1)

                if texto.startswith("LIMIT"):
                    try:
                        partes = texto.split()
                        posicion = int(partes[-1])
                        self.limite_cintura = 1 if posicion > 0 else -1
                    except (IndexError, ValueError):
                        self.limite_cintura = 0

                    self.panel_camara.estado_cintura.setText(
                        f"Límite provisional alcanzado ({texto})"
                    )

        if len(self.buffer_serial_esp32) > 4096:
            self.buffer_serial_esp32.clear()
            self.registrar_esp32("Buffer serial limpiado por exceso de datos.")

    def procesar_respuestas_esp32_brazo2(self):
        if self.esp32_serial_2 is None or not self.esp32_serial_2.is_open:
            return

        try:
            disponibles = self.esp32_serial_2.in_waiting

            if disponibles:
                self.buffer_serial_esp32_2.extend(self.esp32_serial_2.read(disponibles))
        except serial.SerialException as error:
            self.registrar_esp32(f"[B2] Error leyendo ESP32: {error}")
            self.desconectar_esp32_brazo2(enviar_stop=False)
            return

        lineas_procesadas = 0
        max_lineas_por_ciclo = 25

        while b"\n" in self.buffer_serial_esp32_2 and lineas_procesadas < max_lineas_por_ciclo:
            linea, _, restante = self.buffer_serial_esp32_2.partition(b"\n")
            self.buffer_serial_esp32_2 = bytearray(restante)
            texto = linea.decode("utf-8", errors="ignore").strip()
            lineas_procesadas += 1

            if texto:
                self.registrar_respuesta_esp32_brazo2(texto)

                if texto.upper().startswith("OK ZERO"):
                    self.marcar_centro_rutina(2, True)
                    self.ultima_postura_confirmada[2] = {
                        "M1": 0, "M2": 0, "M3": 0, "M4": 0, "M5": 0
                    }
                    self.registrar_esp32("[B2] Centro lógico confirmado.")

                confirmacion = self.parsear_confirmacion_posicion_esp32(texto, brazo=2)

                if confirmacion:
                    motor, posicion = confirmacion
                    self.confirmar_llegada_motor(2, motor, posicion)

                if texto.startswith("POS"):
                    posiciones = self.parsear_posiciones_esp32(texto, brazo=2)

                    if posiciones:
                        self.posiciones_esp32_2.update(posiciones)
                        self.posiciones_pendientes_emergencia.discard(2)
                        self.sincronizar_control_manual_desde_posiciones()
                        self.registrar_posicion_capturada(2)

        if len(self.buffer_serial_esp32_2) > 4096:
            self.buffer_serial_esp32_2.clear()
            self.registrar_esp32("[B2] Buffer serial limpiado por exceso de datos.")

    def registrar_respuesta_esp32(self, texto):
        if texto == self.ultima_linea_esp32:
            self.repeticiones_linea_esp32 += 1

            if self.repeticiones_linea_esp32 > 3:
                self.lineas_esp32_suprimidas += 1
                return
        else:
            if self.lineas_esp32_suprimidas:
                self.registrar_esp32(
                    f"< ... {self.lineas_esp32_suprimidas} respuestas repetidas ocultas"
                )
                self.lineas_esp32_suprimidas = 0

            self.ultima_linea_esp32 = texto
            self.repeticiones_linea_esp32 = 1

        self.registrar_esp32(f"< {texto}")

    def registrar_respuesta_esp32_brazo2(self, texto):
        if texto == self.ultima_linea_esp32_2:
            self.repeticiones_linea_esp32_2 += 1

            if self.repeticiones_linea_esp32_2 > 3:
                self.lineas_esp32_2_suprimidas += 1
                return
        else:
            if self.lineas_esp32_2_suprimidas:
                self.registrar_esp32(
                    f"[B2] < ... {self.lineas_esp32_2_suprimidas} respuestas repetidas ocultas"
                )
                self.lineas_esp32_2_suprimidas = 0

            self.ultima_linea_esp32_2 = texto
            self.repeticiones_linea_esp32_2 = 1

        self.registrar_esp32(f"[B2] < {texto}")

    def registrar_esp32(self, texto):
        if hasattr(self, "log_esp32"):
            self.log_esp32.append(texto)

    def actualizar_estado_raspberry(self):
        if self.es_raspberry_local():
            self.estado_raspberry.setText("Raspberry: Conectada")
            self.estado_raspberry.setStyleSheet(
                "color: #0f6b2f; font-weight: 800; "
                "background-color: #e9f7ee; border: 1px solid #b9dfc5; "
                "border-radius: 10px; padding: 0px 10px;"
            )
        else:
            self.estado_raspberry.setText("Raspberry: Remota")
            self.estado_raspberry.setStyleSheet(
                "color: #7a4b00; font-weight: 800; "
                "background-color: #fff6df; border: 1px solid #e5cf91; "
                "border-radius: 10px; padding: 0px 10px;"
            )

    def es_raspberry_local(self):
        if not sys.platform.startswith("linux"):
            return False

        rutas_modelo = [
            Path("/proc/device-tree/model"),
            Path("/sys/firmware/devicetree/base/model")
        ]

        for ruta in rutas_modelo:
            try:
                modelo = ruta.read_text(errors="ignore").lower()

                if "raspberry" in modelo:
                    return True
            except OSError:
                pass

        nombre_equipo = socket.gethostname().lower()
        return "raspi" in nombre_equipo or "raspberry" in nombre_equipo

    def volver_inicio(self):
        self.panel_camara.cerrar_recursos()
        self.desconectar_esp32()
        self.desconectar_esp32_brazo2()
        self.pantalla_inicio = PantallaInicio()
        self.pantalla_inicio.setGeometry(self.geometry())
        self.pantalla_inicio.show()
        self.close()

    def closeEvent(self, event):
        self.reset_estado_calibracion(1)
        self.reset_estado_calibracion(2)
        self.panel_camara.cerrar_recursos()
        self.desconectar_esp32()
        self.desconectar_esp32_brazo2()
        super().closeEvent(event)

    def resizeEvent(self, event):
        super().resizeEvent(event)

        if getattr(self, "interfaz_lista", False):
            self.aplicar_densidad_adaptativa()

    def calcular_escala_interfaz(self):
        ancho = max(1, self.width())
        alto = max(1, self.height())
        escala = min(ancho / 1250, alto / 760)
        return max(0.72, min(1.0, escala))

    def aplicar_densidad_adaptativa(self, forzar=False):
        escala = self.calcular_escala_interfaz()

        if (
            not forzar and
            self.escala_interfaz_actual is not None and
            abs(escala - self.escala_interfaz_actual) < 0.04
        ):
            return

        self.escala_interfaz_actual = escala
        self.aplicar_estilo(escala)

        boton_alto = max(28, int(34 * escala))
        margen_horizontal = max(10, int(20 * escala))
        margen_vertical = max(8, int(15 * escala))
        separacion = max(8, int(15 * escala))

        self.layout_principal.setContentsMargins(
            margen_horizontal, margen_vertical,
            margen_horizontal, margen_vertical
        )
        self.layout_principal.setSpacing(separacion)

        for estado in (
            self.estado_raspberry,
            self.estado_esp32_superior,
            self.estado_esp32_superior_2,
            self.estado_kinect
        ):
            estado.setFixedHeight(boton_alto)

        if self.logo_cabecera is not None and self.logo_pixmap_original is not None:
            self.logo_cabecera.setPixmap(
                self.logo_pixmap_original.scaled(
                    max(220, int(330 * escala)),
                    max(48, int(74 * escala)),
                    Qt.KeepAspectRatio,
                    Qt.SmoothTransformation
                )
            )

        self.velocidad_label_esp32.setFixedSize(
            max(72, int(90 * escala)),
            boton_alto
        )
        self.valor_velocidad_m1.setFixedSize(
            max(48, int(58 * escala)),
            boton_alto
        )
        lado_stop_logo = max(140, int(190 * escala))
        self.btn_stop_logo.setFixedSize(lado_stop_logo, lado_stop_logo)
        self.btn_stop_logo.setIconSize(
            QSize(lado_stop_logo - 8, lado_stop_logo - 8)
        )
        self.brazo_izquierdo.aplicar_densidad(escala)
        self.brazo_derecho.aplicar_densidad(escala)

    def aplicar_estilo(self, escala=None):
        if escala is None:
            escala = self.calcular_escala_interfaz()

        boton_alto = max(28, int(34 * escala))
        boton_padding_v = max(6, int(10 * escala))
        boton_padding_h = max(8, int(12 * escala))
        fuente_boton = max(12, int(14 * escala))
        fuente_normal = max(12, int(14 * escala))
        tab_padding_v = max(6, int(9 * escala))
        tab_padding_h = max(12, int(22 * escala))
        item_lista_alto = max(28, int(34 * escala))
        grupo_padding = max(7, int(10 * escala))
        grupo_margen = max(6, int(10 * escala))
        slider_alto = max(7, int(10 * escala))
        slider_handle = max(16, int(22 * escala))
        slider_margin = -max(5, int(7 * escala))

        base_style = """
            QMainWindow {
                background-color: #eef1f4;
            }

            QWidget {
                background-color: #eef1f4;
            }

            QLabel {
                color: #0b2545;
            }

            #pestanaManual {
                background-color: #eef1f4;
            }

            #pestanaMovimientos {
                background-color: #eef1f4;
            }

            #pestanaESP32 {
                background-color: #eef1f4;
            }

            #tituloPrincipal {
                font-size: 24px;
                font-weight: bold;
            }

            QGroupBox {
                color: #0b2545;
                font-weight: bold;
                border: 2px solid #b7cfe5;
                border-radius: 12px;
                margin-top: 10px;
                padding: 10px;
                background-color: white;
            }

            #panelBrazo {
                font-size: 17px;
                border: 2px solid #b7cfe5;
                border-radius: 14px;
                margin-top: 12px;
                padding-top: 14px;
                background-color: #ffffff;
            }

            #filaArticulacion,
            #filaServo {
                background-color: #f8fbff;
                border: 1px solid #d9e6f2;
                border-radius: 12px;
            }

            #etiquetaArticulacion {
                background-color: #0f5fb8;
                color: white;
                border-radius: 10px;
                font-size: 16px;
                font-weight: 800;
                font-family: "Segoe UI Semibold", "Segoe UI", Arial;
            }

            #nombreArticulacion {
                background-color: #e8f2fb;
                color: #0b2545;
                border: 1px solid #c9ddec;
                border-radius: 10px;
                font-size: 13px;
                font-weight: 800;
                font-family: "Segoe UI Semibold", "Segoe UI", Arial;
            }

            #valorArticulacion {
                background-color: #ffffff;
                color: #0b2545;
                border: 1px solid #c9ddec;
                border-radius: 10px;
                font-size: 15px;
                font-weight: 700;
                font-family: "Segoe UI", Arial;
            }

            #etiquetaServo {
                background-color: #e8f2fb;
                color: #0b2545;
                border: 1px solid #c9ddec;
                border-radius: 10px;
                font-size: 15px;
                font-weight: 800;
                font-family: "Segoe UI Semibold", "Segoe UI", Arial;
            }

            #botonServo {
                min-height: 34px;
                max-height: 34px;
                border-radius: 10px;
                padding: 0px 12px;
            }

            QPushButton {
                background-color: #0f5fb8;
                color: white;
                border-radius: 10px;
                padding: 10px 12px;
                font-weight: bold;
                min-height: 34px;
                max-height: 34px;
                font-size: 14px;
            }

            QPushButton:hover {
                background-color: #0b4d96;
            }

            #botonPrincipal {
                background-color: #0f5fb8;
                color: white;
            }

            QPushButton[botonKinect="true"]:checked {
                background-color: #16a34a;
                color: white;
                border: 1px solid #12803a;
            }

            QPushButton[botonKinect="true"]:checked:hover {
                background-color: #15803d;
            }

            #botonSecundario {
                background-color: #e8f2fb;
                color: #0b2545;
                border: 1px solid #bfd5ea;
                border-radius: 10px;
                font-weight: 700;
            }

            #botonSecundario:hover {
                background-color: #d7e9f8;
            }

            #botonSecundario[centroFijado="true"] {
                background-color: #dcfce7;
                color: #166534;
                border: 1px solid #86d5a2;
            }

            #botonSecundario[centroFijado="true"]:hover {
                background-color: #c8f5d6;
            }

            #botonStop {
                background-color: red;
                color: white;
                font-weight: bold;
            }

            #botonStopLogo {
                background-color: transparent;
                border: 2px solid transparent;
                border-radius: 12px;
                padding: 2px;
                min-height: 0px;
                max-height: 220px;
            }

            #botonStopLogo:hover {
                background-color: #fff4c2;
                border-color: #f2b705;
            }

            #botonStopLogo:pressed {
                background-color: #ffd966;
                border-color: #d99b00;
            }

            #visual {
                background-color: #f4f9fd;
                color: #0f4c81;
                font-size: 18px;
                border-radius: 12px;
            }

            QSlider::groove:horizontal {
                height: 10px;
                background: #d8e7f3;
                border-radius: 5px;
            }

            QSlider::handle:horizontal {
                background: #2fa9df;
                border: 2px solid white;
                width: 22px;
                height: 22px;
                margin: -7px 0;
                border-radius: 11px;
            }

            QSlider::sub-page:horizontal {
                background: #0f5fb8;
                border-radius: 5px;
            }

            QSlider::handle:horizontal:hover {
                background: #128ad0;
            }

            QListWidget {
                background-color: #f4f9fd;
                color: #0b2545;
                border-radius: 8px;
                padding: 8px;
            }

            #listaSecuencias,
            #listaPasos {
                background-color: #f8fbff;
                border: 1px solid #d9e6f2;
                border-radius: 12px;
                padding: 8px;
                font-size: 14px;
                outline: 0;
            }

            #listaSecuencias::item,
            #listaPasos::item {
                min-height: 34px;
                border-radius: 8px;
                padding: 6px 8px;
            }

            #listaSecuencias::item:selected,
            #listaPasos::item:selected {
                background-color: #dceaf6;
                color: #0b2545;
            }

            #estadoSecuencia {
                background-color: #f8fbff;
                color: #0b2545;
                border: 1px solid #d9e6f2;
                border-radius: 12px;
                padding: 12px;
                font-size: 14px;
                font-weight: 700;
            }

            #comboPuerto,
            #entradaComando {
                background-color: #ffffff;
                color: #0b2545;
                border: 1px solid #bfd5ea;
                border-radius: 10px;
                padding: 9px;
                font-size: 14px;
            }

            #logESP32 {
                background-color: #f8fbff;
                color: #0b2545;
                border: 1px solid #d9e6f2;
                border-radius: 12px;
                padding: 8px;
                font-family: Consolas, "Courier New", monospace;
                font-size: 13px;
            }

            QTabWidget::pane {
                border: 2px solid #b7cfe5;
                border-radius: 12px;
                background-color: white;
                padding: 8px;
            }

            QTabBar::tab {
                background-color: #dceaf6;
                color: #0b2545;
                border: 1px solid #b7cfe5;
                border-bottom: none;
                border-top-left-radius: 8px;
                border-top-right-radius: 8px;
                padding: 9px 22px;
                font-weight: bold;
            }

            QTabBar::tab:selected {
                background-color: white;
                color: #0f5fb8;
            }
        """

        estilo_adaptativo = f"""
            QGroupBox {{
                margin-top: {grupo_margen}px;
                padding: {grupo_padding}px;
            }}

            QPushButton {{
                padding: {boton_padding_v}px {boton_padding_h}px;
                min-height: {boton_alto}px;
                max-height: {boton_alto}px;
                font-size: {fuente_boton}px;
            }}

            #botonServo {{
                min-height: {boton_alto}px;
                max-height: {boton_alto}px;
                padding: 0px {boton_padding_h}px;
            }}

            #comboPuerto,
            #entradaComando {{
                min-height: {boton_alto}px;
                max-height: {boton_alto}px;
                padding: 0px {boton_padding_h}px;
                font-size: {fuente_normal}px;
            }}

            QTabBar::tab {{
                padding: {tab_padding_v}px {tab_padding_h}px;
            }}

            #listaSecuencias,
            #listaPasos {{
                font-size: {fuente_normal}px;
            }}

            #listaSecuencias::item,
            #listaPasos::item {{
                min-height: {item_lista_alto}px;
                padding: {max(4, int(6 * escala))}px {max(6, int(8 * escala))}px;
            }}

            QSlider::groove:horizontal {{
                height: {slider_alto}px;
            }}

            QSlider::handle:horizontal {{
                width: {slider_handle}px;
                height: {slider_handle}px;
                margin: {slider_margin}px 0;
            }}
        """

        self.setStyleSheet(base_style + estilo_adaptativo)


if __name__ == "__main__":
    app = QApplication(sys.argv)

    inicio = PantallaInicio()
    inicio.show()

    sys.exit(app.exec())
