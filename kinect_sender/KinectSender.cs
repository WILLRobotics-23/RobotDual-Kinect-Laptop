using System;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Runtime.InteropServices;
using System.Threading;
using Microsoft.Kinect;

namespace RobotDual.KinectSender
{
    internal static class Program
    {
        private static KinectSensor sensor;
        private static BodyFrameReader bodyReader;
        private static ColorFrameReader colorReader;
        private static CoordinateMapper coordinateMapper;
        private static Body[] bodies;
        private static UdpClient udp;
        private static IPEndPoint destino;
        private static readonly object candadoUdp = new object();
        private static DateTime ultimoFrame = DateTime.UtcNow;
        private static double fps;
        private const int AnchoRgb = 1280;
        private const int AltoRgb = 720;
        private const int IntervaloRgbMs = 100;
        private static TcpClient clienteRgb;
        private static NetworkStream redRgb;
        private static byte[] pixelesBgra;
        private static int anchoColorOrigen;
        private static int altoColorOrigen;
        private static DateTime ultimoRgb = DateTime.MinValue;
        private static readonly object candadoRgb = new object();
        private static readonly object candadoManos = new object();
        private static PuntoMano manoIzquierda = new PuntoMano();
        private static PuntoMano manoDerecha = new PuntoMano();

        private sealed class PuntoMano
        {
            public bool Seguida;
            public float X;
            public float Y;
            public float Z;
        }

        private static int Main(string[] args)
        {
            string ipRaspberry = args.Length > 0 ? args[0] : "192.168.50.20";
            int puerto = args.Length > 1 ? int.Parse(args[1]) : 5005;
            int puertoRgb = args.Length > 2 ? int.Parse(args[2]) : 5010;

            destino = new IPEndPoint(IPAddress.Parse(ipRaspberry), puerto);
            udp = new UdpClient();
            sensor = KinectSensor.GetDefault();

            if (sensor == null)
            {
                Console.WriteLine("No se encontro una Kinect v2.");
                return 1;
            }

            coordinateMapper = sensor.CoordinateMapper;
            bodies = new Body[sensor.BodyFrameSource.BodyCount];
            bodyReader = sensor.BodyFrameSource.OpenReader();
            bodyReader.FrameArrived += AlLlegarBodyFrame;

            if (ConectarAnalizadorRgb("127.0.0.1", puertoRgb))
            {
                FrameDescription descripcion = sensor.ColorFrameSource.CreateFrameDescription(
                    ColorImageFormat.Bgra
                );
                anchoColorOrigen = descripcion.Width;
                altoColorOrigen = descripcion.Height;
                pixelesBgra = new byte[anchoColorOrigen * altoColorOrigen * 4];
                colorReader = sensor.ColorFrameSource.OpenReader();
                colorReader.FrameArrived += AlLlegarColorFrame;
                Console.WriteLine("Reconocimiento RGB conectado en 127.0.0.1:{0}", puertoRgb);
            }
            else
            {
                Console.WriteLine("Analizador RGB no disponible; se usara HandState nativo.");
            }

            sensor.Open();
            Console.WriteLine("RobotDual Kinect Sender");
            Console.WriteLine("Destino: {0}:{1}", ipRaspberry, puerto);
            Console.WriteLine("Esperando cuerpos. Ctrl+C para salir.");

            Console.CancelKeyPress += delegate(object sender, ConsoleCancelEventArgs eventArgs)
            {
                eventArgs.Cancel = true;
                Cerrar();
                Environment.Exit(0);
            };

            Console.ReadLine();
            Cerrar();
            return 0;
        }

        private static void AlLlegarBodyFrame(object sender, BodyFrameArrivedEventArgs eventArgs)
        {
            using (BodyFrame frame = eventArgs.FrameReference.AcquireFrame())
            {
                if (frame == null)
                {
                    return;
                }

                frame.GetAndRefreshBodyData(bodies);
                DateTime ahora = DateTime.UtcNow;
                double milisegundos = (ahora - ultimoFrame).TotalMilliseconds;
                ultimoFrame = ahora;

                if (milisegundos > 0)
                {
                    double fpsInstantaneo = 1000.0 / milisegundos;
                    fps = fps == 0 ? fpsInstantaneo : (fps * 0.9) + (fpsInstantaneo * 0.1);
                }

                Body[] rastreados = bodies
                    .Where(body => body != null && body.IsTracked)
                    .OrderBy(body => body.Joints[JointType.SpineBase].Position.Z)
                    .Take(1)
                    .ToArray();

                ActualizarPuntosManos(rastreados.FirstOrDefault());

                string json = CrearJson(rastreados, ahora);
                byte[] datos = Encoding.UTF8.GetBytes(json);
                lock (candadoUdp)
                {
                    udp.Send(datos, datos.Length, destino);
                }

                Console.Title = string.Format(
                    CultureInfo.InvariantCulture,
                    "Kinect Sender | FPS {0:0.0} | Cuerpos {1}",
                    fps,
                    rastreados.Length
                );
            }
        }

        private static bool ConectarAnalizadorRgb(string host, int puerto)
        {
            for (int intento = 0; intento < 30; intento++)
            {
                try
                {
                    clienteRgb = new TcpClient();
                    clienteRgb.NoDelay = true;
                    clienteRgb.Connect(host, puerto);
                    redRgb = clienteRgb.GetStream();
                    return true;
                }
                catch (SocketException)
                {
                    if (clienteRgb != null)
                    {
                        clienteRgb.Close();
                        clienteRgb = null;
                    }
                    Thread.Sleep(250);
                }
            }
            return false;
        }

        private static void ActualizarPuntosManos(Body cuerpo)
        {
            PuntoMano izquierda = CrearPuntoMano(cuerpo, JointType.HandLeft);
            PuntoMano derecha = CrearPuntoMano(cuerpo, JointType.HandRight);
            lock (candadoManos)
            {
                manoIzquierda = izquierda;
                manoDerecha = derecha;
            }
        }

        private static PuntoMano CrearPuntoMano(Body cuerpo, JointType tipo)
        {
            PuntoMano resultado = new PuntoMano();
            if (cuerpo == null)
            {
                return resultado;
            }

            Joint joint = cuerpo.Joints[tipo];
            if (joint.TrackingState == TrackingState.NotTracked || joint.Position.Z < 0.1f)
            {
                return resultado;
            }

            ColorSpacePoint color = coordinateMapper.MapCameraPointToColorSpace(joint.Position);
            if (!EsFinito(color.X) || !EsFinito(color.Y))
            {
                return resultado;
            }

            resultado.Seguida = true;
            resultado.X = color.X * AnchoRgb / anchoColorOrigen;
            resultado.Y = color.Y * AltoRgb / altoColorOrigen;
            resultado.Z = joint.Position.Z;
            return resultado;
        }

        private static void AlLlegarColorFrame(object sender, ColorFrameArrivedEventArgs eventArgs)
        {
            DateTime ahora = DateTime.UtcNow;
            if ((ahora - ultimoRgb).TotalMilliseconds < IntervaloRgbMs)
            {
                return;
            }

            lock (candadoRgb)
            {
                if (redRgb == null)
                {
                    return;
                }

                using (ColorFrame frame = eventArgs.FrameReference.AcquireFrame())
                {
                    if (frame == null)
                    {
                        return;
                    }

                    ultimoRgb = ahora;
                    frame.CopyConvertedFrameDataToArray(pixelesBgra, ColorImageFormat.Bgra);
                    try
                    {
                        EnviarBloqueRgb(Encoding.UTF8.GetBytes(CrearMetadatosRgb()));
                        EnviarBloqueRgb(CrearJpegRgb());
                        redRgb.Flush();
                    }
                    catch (Exception ex)
                    {
                        Console.WriteLine("Analizador RGB desconectado: {0}", ex.Message);
                        redRgb.Close();
                        redRgb = null;
                    }
                }
            }
        }

        private static string CrearMetadatosRgb()
        {
            PuntoMano izquierda;
            PuntoMano derecha;
            lock (candadoManos)
            {
                izquierda = manoIzquierda;
                derecha = manoDerecha;
            }

            return string.Format(
                CultureInfo.InvariantCulture,
                "{{\"left\":{{\"tracked\":{0},\"x\":{1:0.0},\"y\":{2:0.0},\"z\":{3:0.000}}}," +
                "\"right\":{{\"tracked\":{4},\"x\":{5:0.0},\"y\":{6:0.0},\"z\":{7:0.000}}}}}",
                izquierda.Seguida ? "true" : "false",
                izquierda.X,
                izquierda.Y,
                izquierda.Z,
                derecha.Seguida ? "true" : "false",
                derecha.X,
                derecha.Y,
                derecha.Z
            );
        }

        private static void EnviarBloqueRgb(byte[] datos)
        {
            int longitudRed = IPAddress.HostToNetworkOrder(datos.Length);
            byte[] cabecera = BitConverter.GetBytes(longitudRed);
            redRgb.Write(cabecera, 0, cabecera.Length);
            redRgb.Write(datos, 0, datos.Length);
        }

        private static byte[] CrearJpegRgb()
        {
            using (Bitmap original = new Bitmap(
                anchoColorOrigen,
                altoColorOrigen,
                PixelFormat.Format32bppArgb
            ))
            {
                Rectangle rectangulo = new Rectangle(0, 0, anchoColorOrigen, altoColorOrigen);
                BitmapData datos = original.LockBits(
                    rectangulo,
                    ImageLockMode.WriteOnly,
                    PixelFormat.Format32bppArgb
                );
                Marshal.Copy(pixelesBgra, 0, datos.Scan0, pixelesBgra.Length);
                original.UnlockBits(datos);

                using (Bitmap reducido = new Bitmap(original, AnchoRgb, AltoRgb))
                using (MemoryStream memoria = new MemoryStream())
                {
                    ImageCodecInfo codec = ImageCodecInfo.GetImageEncoders()
                        .First(elemento => elemento.FormatID == ImageFormat.Jpeg.Guid);
                    using (EncoderParameters parametros = new EncoderParameters(1))
                    {
                        parametros.Param[0] = new EncoderParameter(
                            System.Drawing.Imaging.Encoder.Quality,
                            72L
                        );
                        reducido.Save(memoria, codec, parametros);
                    }
                    return memoria.ToArray();
                }
            }
        }

        private static string CrearJson(Body[] rastreados, DateTime ahora)
        {
            StringBuilder json = new StringBuilder(8192);
            json.Append("{\"timestamp\":")
                .Append(DateTimeOffset.UtcNow.ToUnixTimeMilliseconds())
                .Append(",\"fps\":")
                .Append(Formato(fps))
                .Append(",\"bodies\":[");

            for (int indiceCuerpo = 0; indiceCuerpo < rastreados.Length; indiceCuerpo++)
            {
                if (indiceCuerpo > 0)
                {
                    json.Append(',');
                }

                Body body = rastreados[indiceCuerpo];
                json.Append("{\"id\":")
                    .Append(body.TrackingId)
                    .Append(",\"handLeft\":\"")
                    .Append(body.HandLeftState)
                    .Append("\",\"handRight\":\"")
                    .Append(body.HandRightState)
                    .Append("\",\"joints\":{");

                bool primerJoint = true;

                foreach (var entrada in body.Joints)
                {
                    if (!primerJoint)
                    {
                        json.Append(',');
                    }

                    primerJoint = false;
                    Joint joint = entrada.Value;
                    CameraSpacePoint posicion = joint.Position;

                    if (posicion.Z < 0.1f)
                    {
                        posicion.Z = 0.1f;
                    }

                    DepthSpacePoint profundidad = coordinateMapper.MapCameraPointToDepthSpace(posicion);
                    float px = EsFinito(profundidad.X) ? profundidad.X : -1;
                    float py = EsFinito(profundidad.Y) ? profundidad.Y : -1;

                    json.Append('\"').Append(entrada.Key).Append("\":{")
                        .Append("\"x\":").Append(Formato(posicion.X)).Append(',')
                        .Append("\"y\":").Append(Formato(posicion.Y)).Append(',')
                        .Append("\"z\":").Append(Formato(posicion.Z)).Append(',')
                        .Append("\"px\":").Append(Formato(px)).Append(',')
                        .Append("\"py\":").Append(Formato(py)).Append(',')
                        .Append("\"state\":").Append((int)joint.TrackingState)
                        .Append('}');
                }

                json.Append("}}");
            }

            json.Append("]}");
            return json.ToString();
        }

        private static string Formato(double valor)
        {
            return valor.ToString("0.####", CultureInfo.InvariantCulture);
        }

        private static bool EsFinito(float valor)
        {
            return !float.IsNaN(valor) && !float.IsInfinity(valor);
        }

        private static void Cerrar()
        {
            if (colorReader != null)
            {
                colorReader.Dispose();
                colorReader = null;
            }
            if (bodyReader != null)
            {
                bodyReader.Dispose();
                bodyReader = null;
            }

            if (sensor != null)
            {
                sensor.Close();
                sensor = null;
            }

            if (udp != null)
            {
                udp.Close();
                udp = null;
            }
            if (redRgb != null)
            {
                redRgb.Close();
                redRgb = null;
            }
            if (clienteRgb != null)
            {
                clienteRgb.Close();
                clienteRgb = null;
            }
        }
    }
}
