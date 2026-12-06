#include <ESP32Servo.h>

const int PIN_STEP_BASE = 18;
const int PIN_DIR_BASE = 19;
const int PIN_STEP_HOMBRO = 21;
const int PIN_DIR_HOMBRO = 22;
const int PIN_STEP_CODO = 23;
const int PIN_DIR_CODO = 25;
const int PIN_STEP_MUNECA_GIRO = 26;
const int PIN_DIR_MUNECA_GIRO = 27;
const int PIN_STEP_MUNECA = 32;
const int PIN_DIR_MUNECA = 33;
const int PIN_RELE_DRIVERS_1 = 13;
const int PIN_RELE_DRIVERS_2 = 16;
const int PIN_SERVO_GRIPPER = 4;
const int PIN_ENABLE_DRIVERS = 15;
const int PIN_HOME_MUNECA = 39;  // M5. Requiere pull-up externo de 10k a 3.3V.
const int PIN_HOME_CODO = 35;    // M3. Requiere pull-up externo de 10k a 3.3V.
const int PIN_HOME_HOMBRO = 34;  // M2. Requiere pull-up externo de 10k a 3.3V.

String comando = "";
const unsigned long TIMEOUT_MOVIMIENTO_MS = 1000;
const unsigned long BLOQUEO_PING_REPETIDO_MS = 10000;
const unsigned long BLOQUEO_STOP_REPETIDO_MS = 1500;
const unsigned long BLOQUEO_MANUAL_REPETIDO_MS = 250;
const long LIMITE_BASE_PASOS = 2900;  // Limite temporal con excitacion 8.
const long LIMITE_CODO_NEGATIVO_PASOS = 2265; // Limite de seguridad del lado sin final de carrera.
const long LIMITE_CODO_PASOS = 3686; // 65 grados aprox. con la configuracion actual.
const long LIMITE_HOMBRO_GRADOS = 90;
const long LIMITE_HOMBRO_PASOS = 1200; // 90 grados aprox.; pasos calibrados por separado.
const long LIMITE_MUNECA_GIRO_HORARIO_PASOS = 810;      // -90 grados aprox.
const long LIMITE_MUNECA_GIRO_ANTIHORARIO_PASOS = 810;  // +90 grados aprox.
const long LIMITE_MUNECA_GIRO_PASOS = LIMITE_MUNECA_GIRO_ANTIHORARIO_PASOS;
const long LIMITE_MUNECA_PASOS = 1820;       // 90 grados aprox. por lado.
const long TOLERANCIA_POSICION_PASOS = 3;
const int SERVO_ABIERTO_GRADOS = 0;
const int SERVO_CERRADO_GRADOS = 90;
const int SERVO_PRUEBA_MIN_GRADOS = 0;
const int SERVO_PRUEBA_MAX_GRADOS = 90;
const int SERVO_FRECUENCIA_HZ = 50;
const int SERVO_MIN_SEGURO_US = 500;
const int SERVO_MAX_SEGURO_US = 2400;
const int SERVO_GRADO_MIN = 0;
const int SERVO_GRADO_MAX = 180;
const bool RELE_ACTIVO_ALTO = true; // Con etapa transistor: GPIO HIGH activa el rele, GPIO LOW lo apaga.
const bool ENABLE_ACTIVO_BAJO = true;
const bool HOME_AUTOMATICO_ACTIVO = false; // Finales activos solo como limites fisicos; sin rutina home al encender.
const bool HOME_SWITCH_ACTIVO_ALTO = true; // NC a GND + pull-up: presionado/cable abierto = HIGH.
const unsigned long HOME_ESPERA_INICIO_MS = 3000;
const unsigned long HOME_SWITCH_ESTABLE_MS = 8;
const unsigned long HOME_MUNECA_MEDIO_PULSO_BUSQUEDA_US = 1000; // Busqueda rapida controlada para M5.
const unsigned long HOME_CODO_MEDIO_PULSO_BUSQUEDA_US = 650;    // Busqueda rapida controlada para M3.
const unsigned long HOME_HOMBRO_MEDIO_PULSO_BUSQUEDA_US = 2400; // Busqueda lenta con mas torque para M2 en excitacion 4.
const long HOME_MAX_PASOS_BUSQUEDA = 30000;
const long HOME_MUNECA_OFFSET_CERO = -LIMITE_MUNECA_PASOS; // Switch en +90; cero queda a -90 grados.
const long HOME_CODO_OFFSET_CERO = -LIMITE_CODO_NEGATIVO_PASOS;
const long HOME_HOMBRO_OFFSET_CERO = -((LIMITE_HOMBRO_PASOS * 90L) / LIMITE_HOMBRO_GRADOS);
String ultimoComandoProtegido = "";
unsigned long ultimoComandoProtegidoMs = 0;

struct MotorControl;

enum EstadoHome {
  HOME_INACTIVO,
  HOME_ESPERANDO_INICIO,
  HOME_BUSCAR_MUNECA,
  HOME_RETIRAR_MUNECA,
  HOME_BUSCAR_CODO,
  HOME_RETIRAR_CODO,
  HOME_BUSCAR_HOMBRO,
  HOME_RETIRAR_HOMBRO
};

EstadoHome estadoHome = HOME_INACTIVO;
MotorControl *motorHomeBusqueda = nullptr;
int pinHomeBusqueda = -1;
int sentidoHomeBusqueda = 1;
long pasosHomeBusqueda = 0;
bool estadoStepHomeBusqueda = false;
unsigned long ultimoStepHomeBusqueda = 0;
unsigned long inicioHomeMs = 0;
unsigned long medioPulsoHomeBusquedaUs = HOME_MUNECA_MEDIO_PULSO_BUSQUEDA_US;
unsigned long homeSwitchActivoDesdeMs = 0;
Servo gripperServo;

struct MotorControl {
  const char *nombre;
  int pinStep;
  int pinDir;
  long limitePasos;
  bool activo;
  bool estadoStep;
  unsigned long ultimoCambioStep;
  unsigned long intervaloMedioPulsoUs;
  unsigned long intervaloObjetivoMedioPulsoUs;
  unsigned long ultimoComandoMovimientoMs;
  long posicionPasos;
  int sentidoActual;
  bool modoPosicion;
  long posicionObjetivo;
};

MotorControl motorBase = {
  "M1", PIN_STEP_BASE, PIN_DIR_BASE, LIMITE_BASE_PASOS,
  false, false, 0, 2000, 2000, 0, 0, 1, false, 0
};

MotorControl motorCodo = {
  "M3", PIN_STEP_CODO, PIN_DIR_CODO, LIMITE_CODO_PASOS,
  false, false, 0, 2000, 2000, 0, 0, 1, false, 0
};

MotorControl motorHombro = {
  "M2", PIN_STEP_HOMBRO, PIN_DIR_HOMBRO, LIMITE_HOMBRO_PASOS,
  false, false, 0, 2000, 2000, 0, 0, 1, false, 0
};

MotorControl motorMunecaGiro = {
  "M4", PIN_STEP_MUNECA_GIRO, PIN_DIR_MUNECA_GIRO, LIMITE_MUNECA_GIRO_PASOS,
  false, false, 0, 2000, 2000, 0, 0, 1, false, 0
};

MotorControl motorMuneca = {
  "M5", PIN_STEP_MUNECA, PIN_DIR_MUNECA, LIMITE_MUNECA_PASOS,
  false, false, 0, 2000, 2000, 0, 0, 1, false, 0
};

void setup() {
  configurarRelayDrivers();
  configurarEnableDrivers();

  Serial.begin(115200);

  configurarServoGripper();
  configurarMotor(motorBase);
  configurarMotor(motorCodo);
  configurarMotor(motorHombro);
  configurarMotor(motorMunecaGiro);
  configurarMotor(motorMuneca);
  configurarFinalesCarreraHome();
  activarDrivers(false);
  habilitarDrivers(false);

  Serial.println("ESP32 TB6560 lista");
}

void loop() {
  leerComandos();
  actualizarHome();
  generarPasos(motorBase);
  generarPasos(motorCodo);
  generarPasos(motorHombro);
  generarPasos(motorMunecaGiro);
  generarPasos(motorMuneca);
  revisarWatchdog(motorBase);
  revisarWatchdog(motorCodo);
  revisarWatchdog(motorHombro);
  revisarWatchdog(motorMunecaGiro);
  revisarWatchdog(motorMuneca);
}

void configurarFinalesCarreraHome() {
  pinMode(PIN_HOME_MUNECA, INPUT);
  pinMode(PIN_HOME_CODO, INPUT);
  pinMode(PIN_HOME_HOMBRO, INPUT);
}

void configurarMotor(MotorControl &motor) {
  pinMode(motor.pinStep, OUTPUT);
  pinMode(motor.pinDir, OUTPUT);
  digitalWrite(motor.pinStep, LOW);
  digitalWrite(motor.pinDir, LOW);
}

void configurarServoGripper() {
  ESP32PWM::allocateTimer(0);
  gripperServo.setPeriodHertz(SERVO_FRECUENCIA_HZ);
  gripperServo.attach(PIN_SERVO_GRIPPER, SERVO_MIN_SEGURO_US, SERVO_MAX_SEGURO_US);
  gripperServo.write(SERVO_ABIERTO_GRADOS);
}

void moverServoGrados(int grados) {
  grados = constrain(grados, SERVO_GRADO_MIN, SERVO_GRADO_MAX);
  gripperServo.write(grados);
}

void moverServoUs(int microsegundos) {
  microsegundos = constrain(microsegundos, SERVO_MIN_SEGURO_US, SERVO_MAX_SEGURO_US);
  int grados = map(microsegundos, SERVO_MIN_SEGURO_US, SERVO_MAX_SEGURO_US, SERVO_GRADO_MIN, SERVO_GRADO_MAX);
  moverServoGrados(grados);
}

void probarServoBarrido() {
  moverServoGrados(SERVO_ABIERTO_GRADOS);
  delay(700);
  moverServoGrados(SERVO_PRUEBA_MIN_GRADOS);
  delay(700);
  moverServoGrados(SERVO_PRUEBA_MAX_GRADOS);
  delay(700);
  moverServoGrados(SERVO_ABIERTO_GRADOS);
}

void configurarRelayDrivers() {
  bool nivelApagado = RELE_ACTIVO_ALTO ? LOW : HIGH;
  digitalWrite(PIN_RELE_DRIVERS_1, nivelApagado);
  digitalWrite(PIN_RELE_DRIVERS_2, nivelApagado);
  pinMode(PIN_RELE_DRIVERS_1, OUTPUT);
  pinMode(PIN_RELE_DRIVERS_2, OUTPUT);
  activarDrivers(false);
}

void activarDrivers(bool activo) {
  activarRelayDrivers(1, activo);
  activarRelayDrivers(2, activo);
}

void activarRelayDrivers(int relay, bool activo) {
  bool nivel = RELE_ACTIVO_ALTO ? activo : !activo;
  int pin = relay == 1 ? PIN_RELE_DRIVERS_1 : PIN_RELE_DRIVERS_2;
  digitalWrite(pin, nivel ? HIGH : LOW);
}

void configurarEnableDrivers() {
  pinMode(PIN_ENABLE_DRIVERS, OUTPUT);
  habilitarDrivers(false);
}

void habilitarDrivers(bool activo) {
  bool nivel = ENABLE_ACTIVO_BAJO ? !activo : activo;
  digitalWrite(PIN_ENABLE_DRIVERS, nivel ? HIGH : LOW);
}

void leerComandos() {
  while (Serial.available()) {
    char caracter = Serial.read();

    if (caracter == '\n') {
      comando.trim();

      if (comando.length() > 0) {
        if (!comandoRepetidoBloqueado(comando)) {
          procesarComando(comando);
        }
      }

      comando = "";
    } else if (caracter != '\r') {
      comando += caracter;
    }
  }
}

bool comandoRepetidoBloqueado(const String &cmd) {
  String normalizado = cmd;
  normalizado.trim();
  normalizado.toUpperCase();

  unsigned long ventanaBloqueo = 0;

  if (normalizado == "PING") {
    ventanaBloqueo = BLOQUEO_PING_REPETIDO_MS;
  } else if (normalizado == "STOP") {
    ventanaBloqueo = BLOQUEO_STOP_REPETIDO_MS;
  } else if (
    normalizado.startsWith("M1+") ||
    normalizado.startsWith("M1-") ||
    normalizado.startsWith("M2+") ||
    normalizado.startsWith("M2-") ||
    normalizado.startsWith("M3+") ||
    normalizado.startsWith("M3-") ||
    normalizado.startsWith("M4+") ||
    normalizado.startsWith("M4-") ||
    normalizado.startsWith("M5+") ||
    normalizado.startsWith("M5-")
  ) {
    ventanaBloqueo = BLOQUEO_MANUAL_REPETIDO_MS;
  }

  if (ventanaBloqueo == 0) {
    ultimoComandoProtegido = normalizado;
    ultimoComandoProtegidoMs = millis();
    return false;
  }

  unsigned long ahora = millis();

  if (
    normalizado == ultimoComandoProtegido &&
    ahora - ultimoComandoProtegidoMs < ventanaBloqueo
  ) {
    return true;
  }

  ultimoComandoProtegido = normalizado;
  ultimoComandoProtegidoMs = ahora;
  return false;
}

void procesarComando(String cmd) {
  cmd.trim();
  cmd.toUpperCase();

  if (cmd == "PING") {
    Serial.println("OK PING");
    return;
  }

  if (cmd == "HOME STATUS") {
    informarEstadoHomeSwitches();
    return;
  }

  if (cmd == "STOP") {
    cancelarHome();
    detenerTodos();
    Serial.println("OK STOP");
    return;
  }

  if (
    homeActivo() &&
    cmd != "POS" &&
    cmd != "HOME STATUS" &&
    cmd != "DRIVERS OFF" &&
    cmd != "RELAY OFF" &&
    cmd != "ENABLE OFF" &&
    cmd != "RELE1:OFF" &&
    cmd != "RELE2:OFF" &&
    cmd != "RELAY1:OFF" &&
    cmd != "RELAY2:OFF" &&
    cmd != "RELE1 OFF" &&
    cmd != "RELE2 OFF" &&
    cmd != "RELAY1 OFF" &&
    cmd != "RELAY2 OFF"
  ) {
    Serial.println("BUSY HOME");
    return;
  }

  if (cmd == "DRIVERS ON" || cmd == "RELAY ON") {
    activarDrivers(true);
    habilitarDrivers(true);
    Serial.println("OK DRIVERS ON");
    if (HOME_AUTOMATICO_ACTIVO) {
      iniciarHomeAutomatico();
    }
    return;
  }

  if (cmd == "RELAY1 ON" || cmd == "RELE1 ON" || cmd == "RELE1:ON" || cmd == "RELAY1:ON") {
    activarRelayDrivers(1, true);
    Serial.println("OK RELE1 ON");
    return;
  }

  if (cmd == "RELAY1 OFF" || cmd == "RELE1 OFF" || cmd == "RELE1:OFF" || cmd == "RELAY1:OFF") {
    cancelarHome();
    detenerTodos();
    activarRelayDrivers(1, false);
    Serial.println("OK RELE1 OFF");
    return;
  }

  if (cmd == "RELAY2 ON" || cmd == "RELE2 ON" || cmd == "RELE2:ON" || cmd == "RELAY2:ON") {
    activarRelayDrivers(2, true);
    Serial.println("OK RELE2 ON");
    return;
  }

  if (cmd == "RELAY2 OFF" || cmd == "RELE2 OFF" || cmd == "RELE2:OFF" || cmd == "RELAY2:OFF") {
    cancelarHome();
    detenerTodos();
    activarRelayDrivers(2, false);
    Serial.println("OK RELE2 OFF");
    return;
  }

  if (cmd == "HOME") {
    if (HOME_AUTOMATICO_ACTIVO) {
      activarDrivers(true);
      habilitarDrivers(true);
      iniciarHomeAutomatico();
    } else {
      Serial.println("HOME DISABLED");
    }
    return;
  }

  if (cmd == "DRIVERS OFF" || cmd == "RELAY OFF") {
    cancelarHome();
    detenerTodos();
    habilitarDrivers(false);
    activarDrivers(false);
    Serial.println("OK DRIVERS OFF");
    return;
  }

  if (cmd == "ENABLE ON") {
    habilitarDrivers(true);
    Serial.println("OK ENABLE ON");
    return;
  }

  if (cmd == "ENABLE OFF") {
    cancelarHome();
    detenerTodos();
    habilitarDrivers(false);
    Serial.println("OK ENABLE OFF");
    return;
  }

  if (cmd == "GRIP OPEN" || cmd == "PINZA ABRIR" || cmd == "SERVO OPEN" || cmd == "A") {
    moverServoGrados(SERVO_ABIERTO_GRADOS);
    Serial.println("OK GRIP OPEN");
    return;
  }

  if (cmd == "GRIP CLOSE" || cmd == "PINZA CERRAR" || cmd == "SERVO CLOSE" || cmd == "C") {
    moverServoGrados(SERVO_CERRADO_GRADOS);
    Serial.println("OK GRIP CLOSE");
    return;
  }

  if (cmd == "SERVO TEST") {
    probarServoBarrido();
    Serial.println("OK SERVO TEST");
    return;
  }

  if (cmd.startsWith("SERVO ")) {
    if (cmd.startsWith("SERVO DEG ")) {
      int grados = constrain(
        cmd.substring(10).toInt(),
        SERVO_GRADO_MIN,
        SERVO_GRADO_MAX
      );
      moverServoGrados(grados);
      Serial.print("OK SERVO DEG ");
      Serial.println(grados);
      return;
    }

    int microsegundos = constrain(
      cmd.substring(6).toInt(),
      SERVO_MIN_SEGURO_US,
      SERVO_MAX_SEGURO_US
    );
    moverServoUs(microsegundos);
    Serial.print("OK SERVO ");
    Serial.println(microsegundos);
    return;
  }

  if (cmd.toInt() > 0 || cmd == "0") {
    int grados = constrain(cmd.toInt(), SERVO_GRADO_MIN, SERVO_GRADO_MAX);
    moverServoGrados(grados);
    Serial.print("OK SERVO DEG ");
    Serial.println(grados);
    return;
  }

  if (cmd == "ZERO") {
    detenerTodos();
    motorBase.posicionPasos = 0;
    motorCodo.posicionPasos = 0;
    motorHombro.posicionPasos = 0;
    motorMunecaGiro.posicionPasos = 0;
    motorMuneca.posicionPasos = 0;
    Serial.println("OK ZERO POS M1 0 M2 0 M3 0 M4 0 M5 0");
    return;
  }

  if (cmd == "POS") {
    informarPosicion();
    return;
  }

  if (cmd.startsWith("GOTO ")) {
    procesarPosicionObjetivo(motorBase, cmd, 0);
    return;
  }

  if (cmd.startsWith("GOTO2 ")) {
    procesarPosicionObjetivo(motorHombro, cmd, 5);
    return;
  }

  if (cmd.startsWith("GOTO3 ")) {
    procesarPosicionObjetivo(motorCodo, cmd, 5);
    return;
  }

  if (cmd.startsWith("GOTO4 ")) {
    procesarPosicionObjetivo(motorMunecaGiro, cmd, 5);
    return;
  }

  if (cmd.startsWith("GOTO5 ")) {
    procesarPosicionObjetivo(motorMuneca, cmd, 5);
    return;
  }

  if (cmd == "TEST") {
    detenerTodos();
    Serial.println("TEST INICIO");
    moverPasos(motorBase, true, 50, 1500);
    delay(500);
    moverPasos(motorBase, false, 50, 1500);
    detenerMotor(motorBase);
    Serial.println("OK TEST");
    return;
  }

  if (cmd.startsWith("M1+")) {
    iniciarMotor(motorBase, true, obtenerVelocidad(cmd));
    return;
  }

  if (cmd.startsWith("M1-")) {
    iniciarMotor(motorBase, false, obtenerVelocidad(cmd));
    return;
  }

  if (cmd.startsWith("M2+")) {
    iniciarMotor(motorHombro, true, obtenerVelocidad(cmd));
    return;
  }

  if (cmd.startsWith("M2-")) {
    iniciarMotor(motorHombro, false, obtenerVelocidad(cmd));
    return;
  }

  if (cmd.startsWith("M3+")) {
    iniciarMotor(motorCodo, true, obtenerVelocidad(cmd));
    return;
  }

  if (cmd.startsWith("M3-")) {
    iniciarMotor(motorCodo, false, obtenerVelocidad(cmd));
    return;
  }

  if (cmd.startsWith("M4+")) {
    iniciarMotor(motorMunecaGiro, true, obtenerVelocidad(cmd));
    return;
  }

  if (cmd.startsWith("M4-")) {
    iniciarMotor(motorMunecaGiro, false, obtenerVelocidad(cmd));
    return;
  }

  if (cmd.startsWith("M5+")) {
    iniciarMotor(motorMuneca, true, obtenerVelocidad(cmd));
    return;
  }

  if (cmd.startsWith("M5-")) {
    iniciarMotor(motorMuneca, false, obtenerVelocidad(cmd));
    return;
  }

  Serial.print("ERROR COMANDO: ");
  Serial.println(cmd);
}

bool homeActivo() {
  return estadoHome != HOME_INACTIVO;
}

bool switchHomeActivo(int pin) {
  int lecturasActivas = 0;

  for (int i = 0; i < 5; i++) {
    int lectura = digitalRead(pin);
    bool activo = HOME_SWITCH_ACTIVO_ALTO ? lectura == HIGH : lectura == LOW;

    if (activo) {
      lecturasActivas++;
    }

    delayMicroseconds(120);
  }

  return lecturasActivas >= 3;
}

void informarEstadoHomeSwitches() {
  Serial.print("HOME STATUS M5 ");
  Serial.print(switchHomeActivo(PIN_HOME_MUNECA) ? 1 : 0);
  Serial.print(" RAW ");
  Serial.print(digitalRead(PIN_HOME_MUNECA));
  Serial.print(" M3 ");
  Serial.print(switchHomeActivo(PIN_HOME_CODO) ? 1 : 0);
  Serial.print(" RAW ");
  Serial.print(digitalRead(PIN_HOME_CODO));
  Serial.print(" M2 ");
  Serial.print(switchHomeActivo(PIN_HOME_HOMBRO) ? 1 : 0);
  Serial.print(" RAW ");
  Serial.println(digitalRead(PIN_HOME_HOMBRO));
}

unsigned long medioPulsoBusquedaHome(MotorControl &motor) {
  if (motor.pinStep == PIN_STEP_MUNECA) {
    return HOME_MUNECA_MEDIO_PULSO_BUSQUEDA_US;
  }

  if (motor.pinStep == PIN_STEP_CODO) {
    return HOME_CODO_MEDIO_PULSO_BUSQUEDA_US;
  }

  if (motor.pinStep == PIN_STEP_HOMBRO) {
    return HOME_HOMBRO_MEDIO_PULSO_BUSQUEDA_US;
  }

  return 2500;
}

void iniciarHomeAutomatico() {
  detenerTodos();

  if (
    switchHomeActivo(PIN_HOME_MUNECA) &&
    switchHomeActivo(PIN_HOME_CODO) &&
    switchHomeActivo(PIN_HOME_HOMBRO)
  ) {
    estadoHome = HOME_INACTIVO;
    motorHomeBusqueda = nullptr;
    Serial.println("ERROR HOME SWITCHES ALL ACTIVE");
    informarEstadoHomeSwitches();
    return;
  }

  estadoHome = HOME_ESPERANDO_INICIO;
  inicioHomeMs = millis();
  motorHomeBusqueda = nullptr;
  pasosHomeBusqueda = 0;
  estadoStepHomeBusqueda = false;
  Serial.println("HOME WAIT 3000");
}

void cancelarHome() {
  if (!homeActivo()) {
    return;
  }

  detenerTodos();
  if (motorHomeBusqueda != nullptr) {
    digitalWrite(motorHomeBusqueda->pinStep, LOW);
  }
  estadoHome = HOME_INACTIVO;
  motorHomeBusqueda = nullptr;
  Serial.println("HOME CANCEL");
}

void iniciarBusquedaHome(
  EstadoHome nuevoEstado,
  MotorControl &motor,
  int pinSwitch,
  int sentido,
  const char *nombre
) {
  detenerTodos();
  estadoHome = nuevoEstado;
  motorHomeBusqueda = &motor;
  pinHomeBusqueda = pinSwitch;
  sentidoHomeBusqueda = sentido;
  pasosHomeBusqueda = 0;
  estadoStepHomeBusqueda = false;
  ultimoStepHomeBusqueda = micros();
  medioPulsoHomeBusquedaUs = medioPulsoBusquedaHome(motor);
  homeSwitchActivoDesdeMs = 0;
  digitalWrite(motor.pinStep, LOW);
  digitalWrite(motor.pinDir, sentido > 0 ? HIGH : LOW);
  delayMicroseconds(10);
  Serial.print("HOME BUSCAR ");
  Serial.println(nombre);
}

void iniciarPosicionObjetivo(MotorControl &motor, long objetivo, int velocidad) {
  objetivo = constrain(objetivo, limiteNegativoMotor(motor), limitePositivoMotor(motor));
  velocidad = limitarVelocidadMotor(motor, velocidad);
  motor.ultimoComandoMovimientoMs = millis();

  if (abs(objetivo - motor.posicionPasos) <= TOLERANCIA_POSICION_PASOS) {
    detenerMotor(motor);
    return;
  }

  motor.posicionObjetivo = objetivo;
  int nuevoSentido = motor.posicionObjetivo > motor.posicionPasos ? 1 : -1;
  motor.intervaloObjetivoMedioPulsoUs = intervaloObjetivoMotor(motor, velocidad);
  motor.estadoStep = false;
  digitalWrite(motor.pinStep, LOW);
  motor.sentidoActual = nuevoSentido;
  digitalWrite(motor.pinDir, motor.sentidoActual > 0 ? HIGH : LOW);
  delayMicroseconds(10);
  motor.intervaloMedioPulsoUs = intervaloArranqueMotor(motor);
  motor.ultimoCambioStep = micros();
  motor.modoPosicion = true;
  motor.activo = true;
}

void iniciarRetiroHome(
  EstadoHome nuevoEstado,
  MotorControl &motor,
  long objetivo,
  const char *nombre
) {
  estadoHome = nuevoEstado;
  motorHomeBusqueda = &motor;
  iniciarPosicionObjetivo(motor, objetivo, velocidadRetiroHome(motor));
  Serial.print("HOME RETIRAR ");
  Serial.println(nombre);
}

int velocidadRetiroHome(MotorControl &motor) {
  if (esMuneca(motor)) {
    return 160;
  }

  if (esCodo(motor) || esHombro(motor)) {
    return esCodo(motor) ? 220 : 130;
  }

  return 255;
}

void redefinirCeroHome(MotorControl &motor, const char *nombre) {
  detenerMotor(motor);
  motor.posicionPasos = 0;
  motor.posicionObjetivo = 0;
  Serial.print("OK POS ");
  Serial.print(motor.nombre);
  Serial.println(" 0");
  Serial.print("OK HOME ");
  Serial.println(nombre);
}

void errorHome(const char *mensaje) {
  detenerTodos();
  estadoHome = HOME_INACTIVO;
  motorHomeBusqueda = nullptr;
  Serial.print("ERROR HOME ");
  Serial.println(mensaje);
}

void actualizarBusquedaHome(long objetivoRetiro, EstadoHome estadoRetiro, const char *nombre) {
  if (motorHomeBusqueda == nullptr) {
    errorHome("MOTOR NO DEFINIDO");
    return;
  }

  if (switchHomeActivo(pinHomeBusqueda)) {
    if (homeSwitchActivoDesdeMs == 0) {
      homeSwitchActivoDesdeMs = millis();
      return;
    }

    if (millis() - homeSwitchActivoDesdeMs < HOME_SWITCH_ESTABLE_MS) {
      return;
    }

    digitalWrite(motorHomeBusqueda->pinStep, LOW);
    estadoStepHomeBusqueda = false;
    motorHomeBusqueda->activo = false;
    motorHomeBusqueda->modoPosicion = false;
    motorHomeBusqueda->estadoStep = false;
    motorHomeBusqueda->posicionPasos = 0;
    motorHomeBusqueda->posicionObjetivo = 0;
    Serial.print("HOME SWITCH ");
    Serial.println(nombre);
    iniciarRetiroHome(estadoRetiro, *motorHomeBusqueda, objetivoRetiro, nombre);
    return;
  }

  homeSwitchActivoDesdeMs = 0;

  if (pasosHomeBusqueda >= HOME_MAX_PASOS_BUSQUEDA) {
    errorHome(nombre);
    return;
  }

  unsigned long ahora = micros();
  if (ahora - ultimoStepHomeBusqueda < medioPulsoHomeBusquedaUs) {
    return;
  }

  ultimoStepHomeBusqueda = ahora;
  estadoStepHomeBusqueda = !estadoStepHomeBusqueda;
  digitalWrite(motorHomeBusqueda->pinStep, estadoStepHomeBusqueda ? HIGH : LOW);

  if (estadoStepHomeBusqueda) {
    pasosHomeBusqueda++;
  }
}

void actualizarRetiroHome(MotorControl &motor, const char *nombre) {
  if (motor.activo) {
    return;
  }

  redefinirCeroHome(motor, nombre);

  if (estadoHome == HOME_RETIRAR_MUNECA) {
    iniciarBusquedaHome(HOME_BUSCAR_CODO, motorCodo, PIN_HOME_CODO, 1, "M3 CODO");
    return;
  }

  if (estadoHome == HOME_RETIRAR_CODO) {
    iniciarBusquedaHome(HOME_BUSCAR_HOMBRO, motorHombro, PIN_HOME_HOMBRO, 1, "M2 HOMBRO");
    return;
  }

  if (estadoHome == HOME_RETIRAR_HOMBRO) {
    estadoHome = HOME_INACTIVO;
    motorHomeBusqueda = nullptr;
    Serial.println("OK HOME DONE");
    informarPosicion();
  }
}

void actualizarHome() {
  switch (estadoHome) {
    case HOME_INACTIVO:
      return;

    case HOME_ESPERANDO_INICIO:
      if (millis() - inicioHomeMs >= HOME_ESPERA_INICIO_MS) {
        iniciarBusquedaHome(HOME_BUSCAR_MUNECA, motorMuneca, PIN_HOME_MUNECA, 1, "M5 MUNECA");
      }
      return;

    case HOME_BUSCAR_MUNECA:
      actualizarBusquedaHome(HOME_MUNECA_OFFSET_CERO, HOME_RETIRAR_MUNECA, "M5 MUNECA");
      return;

    case HOME_RETIRAR_MUNECA:
      actualizarRetiroHome(motorMuneca, "M5 MUNECA");
      return;

    case HOME_BUSCAR_CODO:
      actualizarBusquedaHome(HOME_CODO_OFFSET_CERO, HOME_RETIRAR_CODO, "M3 CODO");
      return;

    case HOME_RETIRAR_CODO:
      actualizarRetiroHome(motorCodo, "M3 CODO");
      return;

    case HOME_BUSCAR_HOMBRO:
      actualizarBusquedaHome(HOME_HOMBRO_OFFSET_CERO, HOME_RETIRAR_HOMBRO, "M2 HOMBRO");
      return;

    case HOME_RETIRAR_HOMBRO:
      actualizarRetiroHome(motorHombro, "M2 HOMBRO");
      return;
  }
}

int obtenerVelocidad(const String &cmd) {
  int espacio = cmd.indexOf(' ');

  if (espacio < 0) {
    return 100;
  }

  return constrain(cmd.substring(espacio + 1).toInt(), 1, 255);
}

bool esHombro(MotorControl &motor) {
  return motor.pinStep == PIN_STEP_HOMBRO;
}

bool esBase(MotorControl &motor) {
  return motor.pinStep == PIN_STEP_BASE;
}

bool esCodo(MotorControl &motor) {
  return motor.pinStep == PIN_STEP_CODO;
}

bool esMuneca(MotorControl &motor) {
  return motor.pinStep == PIN_STEP_MUNECA || motor.pinStep == PIN_STEP_MUNECA_GIRO;
}

bool esGiroMuneca(MotorControl &motor) {
  return motor.pinStep == PIN_STEP_MUNECA_GIRO;
}

int limitarVelocidadMotor(MotorControl &motor, int velocidad) {
  if (esGiroMuneca(motor)) {
    return constrain(velocidad, 1, 255);
  }

  if (esMuneca(motor)) {
    return constrain(velocidad, 1, 160);
  }

  if (esHombro(motor)) {
    return constrain(velocidad, 1, 160);
  }

  if (esBase(motor)) {
    return constrain(velocidad, 1, 255);
  }

  if (esCodo(motor)) {
    return constrain(velocidad, 1, 255);
  }

  return constrain(velocidad, 1, 255);
}

unsigned long intervaloArranqueMotor(MotorControl &motor) {
  if (esCodo(motor)) {
    return 6500;
  }

  if (esHombro(motor)) {
    return 28000;
  }

  if (esBase(motor)) {
    return 2200;
  }

  return esMuneca(motor) ? 5000 : 4000;
}

unsigned long intervaloObjetivoMotor(MotorControl &motor, int velocidad) {
  velocidad = limitarVelocidadMotor(motor, velocidad);

  if (esGiroMuneca(motor)) {
    return map(velocidad, 1, 255, 7000, 520);
  }

  if (esMuneca(motor)) {
    return map(velocidad, 1, 160, 7000, 520);
  }

  if (esHombro(motor)) {
    return map(velocidad, 1, 160, 14000, 1700);
  }

  if (esCodo(motor)) {
    return map(velocidad, 1, 255, 7000, 420);
  }

  if (esBase(motor)) {
    return map(velocidad, 1, 255, 3500, 150);
  }

  return map(velocidad, 1, 255, 4000, 500);
}

void iniciarMotor(MotorControl &motor, bool sentidoPositivo, int velocidad) {
  motor.modoPosicion = false;
  motor.sentidoActual = sentidoPositivo ? 1 : -1;

  if (limiteAlcanzado(motor, motor.sentidoActual)) {
    detenerMotor(motor);
    informarLimite(motor);
    return;
  }

  bool direccionFisicaPositiva = sentidoPositivo;
  if (esGiroMuneca(motor)) {
    direccionFisicaPositiva = !direccionFisicaPositiva;
  }
  digitalWrite(motor.pinDir, direccionFisicaPositiva ? HIGH : LOW);
  delayMicroseconds(10);

  velocidad = limitarVelocidadMotor(motor, velocidad);
  motor.intervaloObjetivoMedioPulsoUs = intervaloObjetivoMotor(motor, velocidad);
  motor.intervaloMedioPulsoUs = intervaloArranqueMotor(motor);
  motor.ultimoCambioStep = micros();
  motor.ultimoComandoMovimientoMs = millis();
  motor.activo = true;

  Serial.print("OK ");
  Serial.print(motor.nombre);
  Serial.print(sentidoPositivo ? "+ " : "- ");
  Serial.println(velocidad);
}

void generarPasos(MotorControl &motor) {
  if (!motor.activo) {
    return;
  }

  unsigned long ahora = micros();

  if (ahora - motor.ultimoCambioStep >= motor.intervaloMedioPulsoUs) {
    motor.ultimoCambioStep = ahora;

    if (!motor.estadoStep) {
      if (
        motor.modoPosicion &&
        abs(motor.posicionPasos - motor.posicionObjetivo) <= TOLERANCIA_POSICION_PASOS
      ) {
        detenerMotor(motor);
        Serial.print("OK POS ");
        Serial.print(motor.nombre);
        Serial.print(" ");
        Serial.println(motor.posicionPasos);
        return;
      }

      if (limiteAlcanzado(motor, motor.sentidoActual)) {
        detenerMotor(motor);
        informarLimite(motor);
        return;
      }

      motor.posicionPasos += motor.sentidoActual;
    }

    motor.estadoStep = !motor.estadoStep;
    digitalWrite(motor.pinStep, motor.estadoStep ? HIGH : LOW);
    ajustarRampaVelocidad(motor);
  }
}

void detenerMotor(MotorControl &motor) {
  motor.activo = false;
  motor.modoPosicion = false;
  motor.estadoStep = false;
  digitalWrite(motor.pinStep, LOW);
}

void detenerTodos() {
  detenerMotor(motorBase);
  detenerMotor(motorCodo);
  detenerMotor(motorHombro);
  detenerMotor(motorMunecaGiro);
  detenerMotor(motorMuneca);
}

void moverPasos(
  MotorControl &motor,
  bool sentidoPositivo,
  int cantidadPasos,
  unsigned long medioPulsoUs
) {
  int sentido = sentidoPositivo ? 1 : -1;
  bool direccionFisicaPositiva = sentidoPositivo;
  if (esGiroMuneca(motor)) {
    direccionFisicaPositiva = !direccionFisicaPositiva;
  }
  digitalWrite(motor.pinDir, direccionFisicaPositiva ? HIGH : LOW);
  delayMicroseconds(10);

  for (int paso = 0; paso < cantidadPasos; paso++) {
    if (limiteAlcanzado(motor, sentido)) {
      informarLimite(motor);
      break;
    }

    digitalWrite(motor.pinStep, HIGH);
    motor.posicionPasos += sentido;
    delayMicroseconds(medioPulsoUs);
    digitalWrite(motor.pinStep, LOW);
    delayMicroseconds(medioPulsoUs);
  }
}

bool limiteAlcanzado(MotorControl &motor, int sentido) {
  if (limiteHomeFisicoAlcanzado(motor, sentido)) {
    return true;
  }

  return (sentido > 0 && motor.posicionPasos >= limitePositivoMotor(motor)) ||
         (sentido < 0 && motor.posicionPasos <= limiteNegativoMotor(motor));
}

bool limiteHomeFisicoAlcanzado(MotorControl &motor, int sentido) {
  if (motor.pinStep == PIN_STEP_MUNECA && sentido > 0) {
    return switchHomeActivo(PIN_HOME_MUNECA);
  }

  if (motor.pinStep == PIN_STEP_CODO && sentido > 0) {
    return switchHomeActivo(PIN_HOME_CODO);
  }

  if (motor.pinStep == PIN_STEP_HOMBRO && sentido > 0) {
    return switchHomeActivo(PIN_HOME_HOMBRO);
  }

  return false;
}

long limiteNegativoMotor(MotorControl &motor) {
  if (motor.pinStep == PIN_STEP_CODO) {
    return -LIMITE_CODO_NEGATIVO_PASOS;
  }

  if (motor.pinStep == PIN_STEP_MUNECA_GIRO) {
    return -LIMITE_MUNECA_GIRO_HORARIO_PASOS;
  }

  return -motor.limitePasos;
}

long limitePositivoMotor(MotorControl &motor) {
  if (motor.pinStep == PIN_STEP_MUNECA_GIRO) {
    return LIMITE_MUNECA_GIRO_ANTIHORARIO_PASOS;
  }

  return motor.limitePasos;
}

void informarLimite(MotorControl &motor) {
  Serial.print("LIMIT ");
  Serial.print(motor.nombre);
  Serial.print(" ");
  Serial.println(motor.posicionPasos);
}

void informarPosicion() {
  Serial.print("POS M1 ");
  Serial.print(motorBase.posicionPasos);
  Serial.print(" LIMIT ");
  Serial.print(limiteNegativoMotor(motorBase));
  Serial.print(" ");
  Serial.print(limitePositivoMotor(motorBase));
  Serial.print(" | M2 ");
  Serial.print(motorHombro.posicionPasos);
  Serial.print(" LIMIT ");
  Serial.print(limiteNegativoMotor(motorHombro));
  Serial.print(" ");
  Serial.print(limitePositivoMotor(motorHombro));
  Serial.print(" | M3 ");
  Serial.print(motorCodo.posicionPasos);
  Serial.print(" LIMIT ");
  Serial.print(limiteNegativoMotor(motorCodo));
  Serial.print(" ");
  Serial.print(limitePositivoMotor(motorCodo));
  Serial.print(" | M4 ");
  Serial.print(motorMunecaGiro.posicionPasos);
  Serial.print(" LIMIT ");
  Serial.print(limiteNegativoMotor(motorMunecaGiro));
  Serial.print(" ");
  Serial.print(limitePositivoMotor(motorMunecaGiro));
  Serial.print(" | M5 ");
  Serial.print(motorMuneca.posicionPasos);
  Serial.print(" LIMIT ");
  Serial.print(limiteNegativoMotor(motorMuneca));
  Serial.print(" ");
  Serial.println(limitePositivoMotor(motorMuneca));
}

void procesarPosicionObjetivo(MotorControl &motor, const String &cmd, int inicioDatos) {
  int primerEspacio = cmd.indexOf(' ', inicioDatos);
  int segundoEspacio = cmd.indexOf(' ', primerEspacio + 1);
  long objetivo;
  int velocidad = 70;

  if (segundoEspacio < 0) {
    objetivo = cmd.substring(primerEspacio + 1).toInt();
  } else {
    objetivo = cmd.substring(primerEspacio + 1, segundoEspacio).toInt();
    velocidad = cmd.substring(segundoEspacio + 1).toInt();
  }

  objetivo = constrain(objetivo, limiteNegativoMotor(motor), limitePositivoMotor(motor));
  velocidad = limitarVelocidadMotor(motor, velocidad);
  motor.ultimoComandoMovimientoMs = millis();

  if (abs(objetivo - motor.posicionPasos) <= TOLERANCIA_POSICION_PASOS) {
    detenerMotor(motor);
    return;
  }

  motor.posicionObjetivo = objetivo;
  int nuevoSentido = motor.posicionObjetivo > motor.posicionPasos ? 1 : -1;
  motor.intervaloObjetivoMedioPulsoUs = intervaloObjetivoMotor(motor, velocidad);

  if (motor.activo && motor.modoPosicion && nuevoSentido == motor.sentidoActual) {
    return;
  }

  motor.estadoStep = false;
  digitalWrite(motor.pinStep, LOW);
  motor.sentidoActual = nuevoSentido;
  bool direccionFisicaPositiva = motor.sentidoActual > 0;
  if (esGiroMuneca(motor)) {
    direccionFisicaPositiva = !direccionFisicaPositiva;
  }
  digitalWrite(motor.pinDir, direccionFisicaPositiva ? HIGH : LOW);
  delayMicroseconds(10);

  motor.intervaloMedioPulsoUs = intervaloArranqueMotor(motor);
  motor.ultimoCambioStep = micros();
  motor.modoPosicion = true;
  motor.activo = true;
}

void ajustarRampaVelocidad(MotorControl &motor) {
  unsigned long objetivoDinamico = intervaloObjetivoDinamico(motor);
  unsigned long cambioAceleracionUs = 10;
  unsigned long cambioFrenadoUs = 10;

  if (esCodo(motor)) {
    // Igualar la respuesta de rampa del codo B1: cada ajuste modifica
    // el intervalo del medio pulso en 280 microsegundos.
    cambioAceleracionUs = 280;
    cambioFrenadoUs = 280;
  } else if (esBase(motor)) {
    cambioAceleracionUs = 50;
    cambioFrenadoUs = 50;
  } else if (esHombro(motor)) {
    cambioAceleracionUs = 95;
    cambioFrenadoUs = 65;
  } else if (esGiroMuneca(motor)) {
    // Rampa leve exclusiva para M4: cambios suaves de aceleración y frenado.
    cambioAceleracionUs = 90;
    cambioFrenadoUs = 90;
  } else if (esMuneca(motor)) {
    cambioAceleracionUs = 130;
    cambioFrenadoUs = 130;
  }

  if (motor.intervaloMedioPulsoUs > objetivoDinamico) {
    unsigned long diferencia = motor.intervaloMedioPulsoUs - objetivoDinamico;

    motor.intervaloMedioPulsoUs -= min(cambioAceleracionUs, diferencia);
  } else if (motor.intervaloMedioPulsoUs < objetivoDinamico) {
    unsigned long diferencia = objetivoDinamico - motor.intervaloMedioPulsoUs;
    motor.intervaloMedioPulsoUs += min(cambioFrenadoUs, diferencia);
  }
}

unsigned long intervaloObjetivoDinamico(MotorControl &motor) {
  unsigned long objetivo = motor.intervaloObjetivoMedioPulsoUs;

  if (
    !motor.modoPosicion ||
    (!esBase(motor) && !esCodo(motor) && !esHombro(motor) && !esMuneca(motor))
  ) {
    return objetivo;
  }

  long pasosRestantes = abs(motor.posicionObjetivo - motor.posicionPasos);

  if (esHombro(motor)) {
    if (pasosRestantes < 55) {
      return max(objetivo, 13000UL);
    }

    if (pasosRestantes < 130) {
      return max(objetivo, 9000UL);
    }

    if (pasosRestantes < 220) {
      return max(objetivo, 5600UL);
    }

    return objetivo;
  }

  if (esBase(motor)) {
    if (pasosRestantes < 45) {
      return max(objetivo, 2200UL);
    }

    if (pasosRestantes < 100) {
      return max(objetivo, 1500UL);
    }

    if (pasosRestantes < 200) {
      return max(objetivo, 800UL);
    }

    return objetivo;
  }

  if (esMuneca(motor)) {
    if (pasosRestantes < 25) {
      return max(objetivo, 3500UL);
    }

    if (pasosRestantes < 55) {
      return max(objetivo, 2200UL);
    }

    return objetivo;
  }

  if (esCodo(motor)) {
    const long rangoFrenadoCodo = 450;

    if (pasosRestantes >= rangoFrenadoCodo) {
      return objetivo;
    }

    unsigned long arranque = max(intervaloArranqueMotor(motor), objetivo);
    unsigned long extraFreno = (
      (arranque - objetivo) * (rangoFrenadoCodo - pasosRestantes)
    ) / rangoFrenadoCodo;

    return objetivo + extraFreno;
  }

  if (pasosRestantes < 55) {
    return max(objetivo, 11000UL);
  }

  if (pasosRestantes < 130) {
    return max(objetivo, 7500UL);
  }

  if (pasosRestantes < 250) {
    return max(objetivo, 4800UL);
  }

  return objetivo;
}

void revisarWatchdog(MotorControl &motor) {
  if (
    motor.activo &&
    !motor.modoPosicion &&
    millis() - motor.ultimoComandoMovimientoMs > timeoutMovimientoManualMotor(motor)
  ) {
    detenerMotor(motor);
    Serial.print("STOP WATCHDOG ");
    Serial.println(motor.nombre);
  }
}

unsigned long timeoutMovimientoManualMotor(MotorControl &motor) {
  if (esCodo(motor)) {
    return 5000;
  }

  if (motor.pinStep == PIN_STEP_MUNECA_GIRO) {
    return 2500;
  }

  return TIMEOUT_MOVIMIENTO_MS;
}
