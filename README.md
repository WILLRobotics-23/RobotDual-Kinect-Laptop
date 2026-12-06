# RobotDual Kinect

Proyecto final para controlar los brazos roboticos RobotDual mediante la interfaz principal, ESP32 y Kinect v2.

## Componentes

- `interfaz_robot.py`: interfaz principal de control.
- `esp32_brazo2/`: firmware del segundo brazo.
- `esp32_tb6560_base/`: firmware de la base con TB6560.
- `kinect_sender/`: emisor de esqueleto y color de Kinect para Windows.
- `analizador_gripper_rgb.py`: reconocimiento RGB de las manos durante la operacion normal.
- `models/`: modelos requeridos por MediaPipe.
- `assets/`: imagenes utilizadas por la interfaz.
- `requirements.txt`: dependencias de la laptop con Kinect.
- `requirements_raspberry.txt`: dependencias de la computadora que ejecuta la interfaz y controla los brazos.

## Preparar una laptop nueva

Requisitos:

- Windows de 64 bits.
- Kinect v2 conectada directamente por USB 3.0.
- Kinect for Windows SDK 2.0 instalado.
- Python 3.12 de 64 bits.
- .NET Framework con `csc.exe` para compilar el emisor si es necesario.

Instalar las dependencias de Python desde la carpeta del proyecto:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

El SDK debe proporcionar `Microsoft.Kinect.dll` en la ruta estándar de Kinect for Windows SDK 2.0. La interfaz y la Kinect deben estar conectadas a la misma red que la computadora de control.

## Operacion normal de Kinect

Cerrar Kinect Studio y Body Basics. Ejecutar el emisor indicando la IP de la computadora que controla los brazos:

```powershell
powershell -ExecutionPolicy Bypass -File .\kinect_sender\iniciar_kinect_sender.ps1 <IP_CONTROLADOR> 5005
```

El emisor transmite el esqueleto y los estados RGB de las manos por UDP al puerto `5005`. El analizador RGB usa el puerto local `5010` para recibir los cuadros de color de Kinect.

## Interfaz y ESP32

En la computadora de control, instalar las dependencias correspondientes:

```bash
python3 -m pip install -r requirements_raspberry.txt
python3 interfaz_robot.py
```

Los archivos `.ino` contienen el firmware de las placas. Abrir cada proyecto en Arduino IDE, seleccionar la placa y el puerto correspondiente, y cargar el firmware indicado para cada controlador.

## Nota

No se incluyen entornos virtuales, archivos temporales, respaldos, versiones de prueba ni herramientas de desarrollo.
