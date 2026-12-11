#include "utils.h"
// Versiones con las que se compila, sobre ESP32 Arduino core 3.3.11.
// Actualizarlas al subir una librería: si el comentario miente, un cambio de
// librería se confunde con una falla de hardware. El servo frontal se retiró
// porque su PWM se llevaba el reloj del LEDC y dejaba a los motores sin PWM; si
// vuelve un servo, leer antes Controller/Readme.md.
#include <Adafruit_APDS9960.h> // v1.3.1
#include <ArduinoOTA.h>
#include <FastLED.h>    // v3.10.5
#include <ICM_20948.h>  // v1.3.2 — con ICM_20948_USE_DMP activo en ICM_20948_C.h
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

// ============================================================================
// CONFIGURACIÓN DE DEBUG
// ============================================================================

// Descomentar solo para debug
#define DebugSerial
#ifdef DebugSerial
#define DebugSerialPrint(x) Serial.print(x)
#define DebugSerialPrintln(x) Serial.println(x)
#define DebugSerialPrintf(x, ...) Serial.printf(x, ##__VA_ARGS__)
// Mientras se atiende un comando llegado por la consola serie, SendMessage
// repite la respuesta por serie ademas de mandarla a la Base.
bool serialReply = false;
#else
#define DebugSerialPrint(x)
#define DebugSerialPrintln(x)
#define DebugSerialPrintf(x, ...)
#endif

// ============================================================================
// DEFINICIÓN DE PINES
// ============================================================================

#define leftMotorForward 12
#define leftMotorBackward 14
#define rightMotorForward 13
#define rightMotorBackward 15

#define leftEncoderC1 32
#define leftEncoderC2 35
#define rightEncoderC1 23
#define rightEncoderC2 25

#define enableLeftInfraredSensor 5
#define leftInfraredSensor 33
// GPIO 26 libre: era el servo frontal, retirado el 2026-07-29.
#define enableRightInfraredSensor 18
#define rightInfraredSensor 27

#define batteryStatus 19
#define ledPin 2
#define AD0_VAL 1
#define NUM_LEDS 1

// Los motores van a 20 kHz, fuera del rango audible: a 1 kHz zumbaban. A esa
// frecuencia el LEDC da como mucho 11 bits (frecuencia x 2^bits <= 80 MHz), pero
// el PID, sus ganancias guardadas en NVS, el piso de minPWMValue y el SELFTEST
// estan todos en cuentas de 14 bits. Por eso el firmware sigue pensando en 14
// bits (pwm_resolution) y solo ConfigureHBridge baja el valor a los 11 del pin.
#define pwm_freq 20000
#define pwm_resolution 14
#define pwm_out_resolution 11

// ============================================================================
// CONSTANTES DEL SISTEMA
// ============================================================================

// WiFi
const char *ssid = "Atta-Bot";
const char *password = "attabot1234";
// Reconexion: cuanto se espera a que un intento conecte, cuantos intentos
// fallidos disparan un reinicio completo de la radio, y las pausas que necesita.
const unsigned long wifiConnectTimeoutMs = 10000;
const int wifiMaxRetriesBeforeReset = 3;
const unsigned long wifiRadioOffDelayMs = 500;
const unsigned long wifiDisconnectDelayMs = 100;
// WiFi.status() nunca devuelve wifiStatusUnknown; los codigos conocidos van de 0
// a wifiStatusLastKnown.
const uint8_t wifiStatusUnknown = 255;
const uint8_t wifiStatusLastKnown = 6;
const unsigned int localPort = 6060;
char receivedPacket[255];
// WAIT y RANDOMW llegan en segundos.
const int millisecondsPerSecond = 1000;
// Al arrancar una conducta de enjambre cada robot espera esto por su id antes
// de pedir la pose, para no pedirla todos en el mismo instante.
const int startStaggerMsPerId = 200;
// El lider difunde su pose a lo sumo cada leaderCastIntervalMs y la manda dos
// veces, separadas por leaderCastRepeatDelayUs, porque UDP puede perder una.
const unsigned long leaderCastIntervalMs = 250;
const unsigned int leaderCastRepeatDelayUs = 500;
// Pausa antes de responder OBSTACLE_DETECTED, que tambien se manda dos veces.
const unsigned int obstacleReplyDelayUs = 800;
// Rango valido de pulsos por revolucion para SETPPR.
const float pprMin = 100;
const float pprMax = 5000;

// Constantes del robot
float pulsesPerRev = 574;
const double wheelDiameterMm = 44.5;
const float wheelCircumference = PI * wheelDiameterMm;
float millimetersPerPulse = wheelCircumference / pulsesPerRev;
// Los dos se ajustan en vivo desde la Base y se persisten: la media distancia
// entre ruedas con NAV_CONFIG|WHEEL_DIST y la escala del gyro con
// NAV_CONFIG|YAW_SCALE|x|SAVE. yawScale es la razon entre el giro fisico y el
// que reporta la IMU, calibrada contra ArUco; se midio hasta ±2.4% por robot,
// pero con el DMP de 9 ejes: desde el paso a 6 ejes hay que recalibrarla.
float centerToWheelDistance = 41.5;
float yawScale = 1.0f;

//******************************************************************************
// Convierte grados a radianes.
//
// NO usar radians() en este sketch: FastLED la reemplaza por una plantilla que
// castea la constante al TIPO del argumento, asi que con un entero devuelve 0 y
// los giros quedan en nada sin ningun aviso (detalle en Controller/Readme.md).
// Esta funcion toma float a proposito para forzar la promocion en la llamada.
//
// @param degrees Angulo en grados.
//
// @return El angulo en radianes.
//******************************************************************************
inline float DegToRad(float degrees) {
	return degrees * 0.017453292519943295f;
}

//******************************************************************************
// Convierte un giro en el lugar al arco que recorre cada rueda.
//
// Es la unica via permitida para esta conversion.
//
// @param degrees Giro en grados; positivo es antihorario.
//
// @return Arco de cada rueda, en mm.
//******************************************************************************
inline float DegToArc(float degrees) {
	return DegToRad(degrees) * centerToWheelDistance;
}

// Muestreo y velocidad
const unsigned int samplingTime = 10;
const float samplingTimeS = samplingTime * 0.001;
const unsigned int steadyStateTime = 800;
const float distanceOffset = 1 * millimetersPerPulse;
const float baseSpeed = millimetersPerPulse / samplingTimeS;
// La velocidad maxima es este multiplo de un pulso por periodo de muestreo.
const int maxSpeedFactor = 5;
const float maxSpeed = baseSpeed * maxSpeedFactor;
const float minSpeed = 12;
// Rampas de la velocidad objetivo, en mm/s². Con el escalon de antes la
// referencia saltaba a maxSpeed de golpe: el PI acumulaba integral mientras la
// rueda vencia la zona muerta y despues se pasaba (en un TURN|360 Atta_1 y
// Atta_3 llegaban a ~145 mm/s con 116 de referencia). Con estos valores el
// arranque dura ~0.2 s y el frenado empieza a ~17 mm del final.
const float speedAccel = 500;
const float speedDecel = 400;

// Control PID
const int maxPWMValue = (1 << pwm_resolution) - 1;
// Bits que se descartan al pasar del PWM logico al del pin.
const int pwmOutShift = pwm_resolution - pwm_out_resolution;
// Fraccion del PWM maximo por debajo de la cual los motores no arrancan.
const double minPwmFraction = 0.20;
const int minPWMValue = maxPWMValue * minPwmFraction;
PidConstants pidSpeed(110, 375, 2);
KalmanFilter kfPID(6.0, 1.0, 1.0);

// Sensores de obstáculos
const int observationPeriod = 28800;
const int observationTime = 1600;
const int numberOfCycles = observationPeriod / observationTime;
const int lateralCycle = random(numberOfCycles);
const int centralCycle =
    (lateralCycle + random(1, numberOfCycles)) % numberOfCycles;
const unsigned minObstacleTime = 1350;
// El central es graduado y filtra menos: le basta la mitad del tiempo.
const unsigned minCentralObstacleTime = minObstacleTime / 2;
// Los sensores se muestrean dentro del periodo de control, dejando este margen
// antes del proximo paso del PID.
const unsigned int sensorSamplingMarginMs = 2;

// Detección de robots
const float robotDistanceMargin = 260;
const float maxRobotAngleMargin = 80;
// Patrones de ocupacion (izquierda-centro-derecha) con un solo lateral activo.
const int obstaclePatternLeft = 0b100;
const int obstaclePatternRight = 0b001;
const int obstaclePatternCenter = 0b010;
const int obstaclePatternLeftCenter = 0b110;
const int obstaclePatternCenterRight = 0b011;
const int obstaclePatternAll = 0b111;

// Tabla de evasion segun el patron de ocupacion: angulo del rodeo y avance.
// Con un lateral se dobla al lado contrario; con el frente, a un lado al azar;
// con frente y un lateral, un giro recto; con los tres, casi media vuelta.
const int evadeSideAngleDeg = 45;
const int evadeSideAdvanceMm = 120;
const int evadeFrontAngleDeg = 60;
const int evadeFrontAdvanceMm = 150;
const int evadeCornerAngleDeg = 90;
const int evadeCornerAdvanceMm = 150;
const int evadeBlockedAngleDeg = 135;
const int evadeBlockedAdvanceMm = 100;
// Retroceso antes de rodear un obstaculo de frente, y el retroceso mas largo
// del escape de deadlock, como multiplos de reverseDistance.
const double evadeFrontRetreatFactor = 1.5;
const int forcedRetreatFactor = 3;
// Datos de obstaculo mas viejos que esto ya no describen lo que hay adelante.
const unsigned long evasionDataMaxAgeMs = 1500;
// Al retomar tras una evasion, restos menores que estos no valen un tramo.
const float resumeMinMoveMm = 20;
const float resumeMinTurnDeg = 5;
const int obstacleWaitTime = 600;
const int reverseDistance = -40;

// Escape de deadlock (ACTIVE_EVASION tras N evasiones): giro de rodeo de 95°
// hacia el interior de la arena, en vez del giro 180° ciego, con un tramo de
// 300mm. Espeja escape_turn() de la réplica de sim (attabot_firmware.py). El
// lado se elige proyectando el tramo por cada lado y tomando el que queda más
// adentro, con DISP_ARENA como límites.
const float escapeTurnDeg = 95.0f;
const float escapeMoveMm  = 300.0f;

// Arena del escenario en curso (marco cámara). NO es constante: la base la
// envía con NAV_CONFIG|ARENA|w|h al registrar cada robot, porque cambia por
// escenario (4 robots = 2400×1750, 10 robots = 3800×2800).
float arenaWidthMm  = 2400.0f;
float arenaHeightMm = 1750.0f;

// Cerca virtual: lo que ve la camara, que la Base manda con NAV_CONFIG|FENCE al
// registrar cada robot. En un RANDOM_WALK el MOVE que lleva al robot a menos de
// fenceMarginMm del borde, mirando hacia afuera, se corta, y el tramo siguiente
// lo devuelve hacia el centro. Fuera del RANDOM_WALK no corre: los destinos de
// GT, los slots y el estacionamiento pueden caer afuera. Sin cerca los robots
// salian de la vista de la camara y perdian la pose (lab 30-10).
bool fenceActive = false;
float fenceX0 = 0, fenceY0 = 0, fenceX1 = 0, fenceY1 = 0;
const float fenceMarginMm = 120.0f;

// Límites de los saltos de dispersión: la arena en curso menos un inset, para
// que ningún salto apunte a la pared. Antes eran cuatro #define fijos al montaje
// de 2400×1550 del lab, así que en cualquier otro escenario los robots se
// dispersaban contra un borde imaginario.
#define DISP_INSET 350.0f
#define DISP_ARENA_XMIN DISP_INSET
#define DISP_ARENA_XMAX (arenaWidthMm - DISP_INSET)
#define DISP_ARENA_YMIN DISP_INSET
#define DISP_ARENA_YMAX (arenaHeightMm - DISP_INSET)

// Navegacion reactiva: pausa tras cada giro o tramo para que la pose de la
// camara se asiente antes del proximo REQUEST_POSITION; el tramo es esta
// fraccion de lo que falta, y por debajo del minimo no se encola.
const int navSettleWaitMs = 300;
const float navSegmentFraction = 0.9f;
const float navMinSegmentMm = 10.0f;
// Rango del tramo de navegacion que aceptan GT y NAV_CONFIG|SEGMENT_DIST.
const float navSegmentMinMm = 50;
const float navSegmentMaxMm = 400;
// Rango del radio del anillo de congregacion (NAV_CONFIG|PARKING_DIST y el
// radio forzado de MEET).
const float parkingDistMinMm = 150.0f;
const float parkingDistMaxMm = 600.0f;

// Dispersion: histeresis de ~2 sigma del jitter ArUco para que el ruido no
// des-satisfaga a un robot ya ubicado; margen dentro del cual un vecino de menor
// id bloquea el turno, y rondas bloqueadas tras las que se salta igual para no
// quedar en deadlock; largo del salto y minimo que vale la pena; peso y tope de
// la holgura a la pared en el puntaje de cada candidato.
const float disperseHysteresisMm = 80.0f;
const float disperseBlockMarginMm = 100.0f;
const int disperseMaxBlockedRounds = 10;
const float disperseHopMm = 450.0f;
const float disperseMinHopMm = 100.0f;
const float disperseWallWeight = 0.5f;
const float disperseWallClearCapMm = 300.0f;
// Separacion objetivo de DISPERSE cuando no se indica.
const float disperseDefaultTargetMm = 600.0f;

// Valor de arranque para buscar un minimo de distancias: mayor que cualquiera.
const float largeDistanceMm = 1.0e12f;

// Debug
int debugUdp = 0;
int debugCounter = 0;
char direction = '+';
const char *debugMessage =
    "DEBUG: %d, ID: %s, Direccion: %c, val: Izq|Der, Encoder: %d|%d, Vel: "
    "%.2f|%.2f, Pwm: %d|%d, ErrorP: %.2f|%.2f, ErrorI: %.2f|%.2f, Dis: "
    "%.2f|%.2f, Tiempo: %d";

// Random Walk
const std::array<int, 7> possibleAngles = {30, 45, 60, 75, 90, 135, 180};
const std::array<int, 4> possibleAdvances = {200, 250, 300, 350};
// Probabilidad relativa de cada tramo del random walk: girar a un lado, avanzar
// o girar al otro. El indice de las tablas se sortea sobre un rango rwIndexSpread
// veces mas grande que la tabla.
const int rwTurnProbability = 15;
const int rwMoveProbability = 70;
const int rwIndexSpread = 10;
enum possibleDirections { TURN_POS = 0, MOVE_FORWARD, TURN_NEG };

// Filtro de plausibilidad fisica de la pose que manda la camara: se rechaza lo
// que exigiria moverse mas rapido de lo que el robot puede, con el tiempo real
// entre lecturas. El tope es la velocidad maxima (unos 122 mm/s) mas 30% y el
// giro en el sitio (unos 140 grados/s) mas 40%, para cubrir la dispersion de
// calibracion entre robots. El margen fijo cubre el temblor del ArUco, que entre
// dos cuadros seguidos es lo que decide. Los valores se ajustaron repitiendo las
// poses grabadas (ver Base/herramientas/analyze_logs.py --ekf).
const float plausibleSpeedMms = 160.0;
const float plausibleTurnDps  = 200.0;
const float poseJitterMm      = 60.0;
const float poseJitterDeg     = 30.0;
// Si lo imposible persiste mas de esto, el que esta mal es el modelo interno
// (robot movido a mano, cambio de origen) y hay que re-sincronizar. Va por
// tiempo y no por cantidad de rechazos, para darle a la camara tiempo de
// recuperarse.
const unsigned long maxPoseRejectMs = 1000;
unsigned long poseRejectSinceMs = 0;
unsigned long lastPoseAcceptMs = 0;

// IMU
const float conversionFactor = 8192.0;
const float secondsPerMillisecond = 0.001f;
// Intentos de conexion con la IMU al arrancar, y la espera entre uno y otro.
const int imuMaxConnectionAttempts = 3;
const unsigned long imuRetryDelayMs = 500;
// Tope de paquetes que LeerYaw vacia del FIFO del DMP en una sola llamada.
const int imuMaxFifoPacketsPerRead = 20;
// El DMP entrega los cuaterniones en formato Q30: el entero dividido por 2^30.
const double dmpQuaternionScale = 1073741824.0;
// Rota el yaw del DMP al marco del robot (+90) y lo deja positivo (+360).
const double yawFrameOffsetDeg = 450.0;
// Cuanto queda encendido el LED verde que avisa que la IMU arranco bien.
const unsigned long imuReadyLedMs = 1000;
float yaw;
float imuGravity;
// Solo pasa a true si SetupIMU() completo sin errores.
bool imuAvailable = false;

// LEDs
int maxBrightness = 140;
// La bateria baja se avisa con el LED a pleno, por encima de maxBrightness.
const uint8_t ledFullBrightness = 255;
// Periodo de refresco del LED en color fijo.
const unsigned long ledSolidRefreshMs = 50;
// Parpadeos que avisan en que paso fallo el arranque de la IMU.
const unsigned long ledImuMissingBlinkMs = 500;
const unsigned long ledDmpErrorBlinkMs = 300;

// Batería
volatile unsigned long lowBatteryTime = 0;
int minLowBatteryTime = 200;

// Contador de mensajes
int countMessages = 0;

// Sensor frontal (APDS9960). Si no arranca al principio se reintenta cada 5s,
// porque el bus I2C a veces no esta listo en el primer intento.
bool frontSensorInitialized = false;
unsigned long lastFrontSensorAttempt = 0;
const unsigned long frontSensorRetryInterval = 5000;
// Parpadeos del LED mientras falla el APDS9960 o se busca la red WiFi.
const unsigned long ledFrontSensorBlinkMs = 500;
const unsigned long ledWifiBlinkMs = 250;
volatile bool lateralSensorsEnabled = false;

// ============================================================================
// VARIABLES GLOBALES REFACTORIZADAS (usando estructuras de utils.h)
// ============================================================================

InterruptionContext intContext;
EvasionTracker evasionTracker;
CongregationState congregation;
// Throttle del broadcast LEADER_POSITION que emite el lider.
unsigned long lastLeaderCast = 0;

// Ventana móvil sobre la pose que difunde el líder, para no propagar el ruido
// de la cámara al goal de los seguidores. La usa SmoothLeaderPose().
const int   leaderSmoothN     = 4;
const float leaderSmoothResetMm = 100.0f;
float leaderSmX[leaderSmoothN], leaderSmY[leaderSmoothN];
float leaderSmS[leaderSmoothN], leaderSmC[leaderSmoothN];
int   leaderSmCount = 0, leaderSmIdx = 0;

// Estado de los tres subsistemas de enjambre. Mientras la cámara conteste, la
// navegación corre sobre robotPose; el EKF es el respaldo que la mantiene viva
// cuando deja de contestar, y pasa a ser la fuente primaria con EKF_NAV.
DisperseState disperse;
EKFState ekf;
SearchState search;

// SEARCH_OBJECT: velocidad de aproximación lenta, umbral de readProximity() a
// partir del cual el objeto está al alcance, y tope de la fase de acercamiento.
// La aproximación va con el PI de velocidad y no con un PWM fijo: el 27 % que
// había quedaba debajo de la zona muerta medida (~48 % en julio, a 1 kHz) y la
// zona muerta cambia por robot y con la frecuencia del PWM.
const float searchApproachSpeed = 30.0f;
const uint8_t searchProxNear = 180;
const unsigned long searchApproachTimeoutMs = 6000;
// Maniobra con la que la busqueda se aleja de un candidato descartado: giro a un
// lado al azar, avance corto, y una patrulla RANDOM_WALK de este largo.
const int searchEvadeTurnDeg = 60;
const int searchEvadeAdvanceMm = 150;
// Al encontrar el color, el objeto queda a esta distancia frente al robot.
const float searchObjectAheadMm = 100.0f;
// Candidatos de los laterales: los HW-488 ven el objeto antes que el APDS, que
// alcanza unos pocos cm, y antes solo el central disparaba la aproximacion (lab
// 30-10: el robot esquivaba el bloque sin leerlo nunca). Con un lateral el robot
// gira searchAimTurnDeg hacia ese lado y se acerca. El punto visto se proyecta a
// searchCandidateReachMm del centro del robot en la direccion del sensor; si cae
// a menos de searchWallMarginMm del borde de la arena es la pared y se evade.
const int searchAimTurnDeg = 30;
const float searchCandidateReachMm = 150.0f;
const float searchWallMarginMm = 80.0f;
// Tramo maximo con el que el robot vuelve hacia la zona de busqueda si salio, o
// hacia el centro de la cerca virtual si llego al borde.
const float searchReturnMoveMm = 300.0f;
const unsigned long searchPatrolDurationMs = 600000;
// SAMPLE: duracion del muestreo en dos urnas, en segundos. El tope es lo que
// aguanta la bateria con margen.
const long sampleDefaultS = 600;
const long sampleMinS = 10;
const long sampleMaxS = 3600;

// DECIDE: perillas del experimento de decision colectiva. Viven en RAM y las
// fija la Base con CP_CONFIG antes de cada corrida; al reiniciar vuelven a
// estos valores.
// - cpRangeMm: alcance de la comunicacion; un OPINION de un robot mas lejos se
//   descarta. 0 = sin limite. La distancia sale de las poses de la camara, asi
//   que el rango es exacto, cosa que un enlace IR real no permite.
// - cpLossPct: probabilidad de perder cada OPINION recibido, en %.
// - cpDissMeanS: media de la difusion con calidad 1 (la de Valentini es g).
// - cpExplSamples: muestras clasificadas que cierran una exploracion.
// - cpExplMaxS: tope de una exploracion que no junta esas muestras.
// - cpListenAlways: 0 = escucha solo mientras difunde (Valentini); 1 = escucha
//   todo el ciclo. Con pocos robots y muestras caras las difusiones casi no se
//   cruzan y con 0 la regla puede quedarse sin vecinos.
const float cpRangeMmDefault = 0.0f;
const int cpLossPctDefault = 0;
const float cpDissMeanSDefault = 30.0f;
const int cpExplSamplesDefault = 2;
const float cpExplMaxSDefault = 180.0f;
float cpRangeMm = cpRangeMmDefault;
int cpLossPct = cpLossPctDefault;
float cpDissMeanS = cpDissMeanSDefault;
int cpExplSamples = cpExplSamplesDefault;
float cpExplMaxS = cpExplMaxSDefault;
const int cpListenAlwaysDefault = 0;
int cpListenAlways = cpListenAlwaysDefault;
// Cada cuanto repite su OPINION un robot que difunde.
const unsigned long cpBroadcastMs = 1000;
// Brillo del LED de opinion: tenue explorando, pleno difundiendo.
const int cpLedExploreDiv = 4;
DecisionState decision;

// Exposicion del canal de color del APDS9960: ganancia (1/4/16/64x) y tiempo de
// integracion. Con el 4x/10 ms que deja begin() la arena da tan pocas cuentas
// que las razones entre canales son ruido; 64x/100 ms da precision de ~1% y aun
// deja margen antes de saturar. Se barre en vivo con COLOR_READ|ganancia|ms y no
// afecta la proximidad, que usa otro registro.
const uint8_t colorGainDefault = 64;
const uint16_t colorIntegrationMsDefault = 100;
// El tope de integracion no es el del chip (~709ms) sino el que HandleColorRead
// puede esperar sin dejar de atender la red.
const uint16_t colorIntegrationMsMax = 200;
const uint16_t colorIntegrationMsMin = 3;
// ReadColorRaw consulta cada colorReadPollMs y se rinde tras dos integraciones
// mas un margen.
const unsigned long colorReadPollMs = 5;
const unsigned long colorReadTimeoutFactor = 2UL;
const unsigned long colorReadTimeoutMarginMs = 100UL;
uint8_t colorGain = colorGainDefault;
uint16_t colorIntegrationMs = colorIntegrationMsDefault;

// Balance de blancos del canal de color, por robot (COLOR_WB, en NVS): cada
// canal se divide por lo que ese sensor lee sobre un patron neutro. Sirve para
// corregir el sesgo de fabrica de cada pieza, pero a la distancia de lectura
// (1-3 cm) el patron no se repite: depende de la luz que se cuela entre robot y
// objeto, que cambia con hacia donde mira. Sin una luz propia junto al sensor
// mete mas error del que corrige, asi que los robots van sin el. (0,0,0) = sin
// calibrar: MatchColor compara los canales crudos.
uint16_t colorWbR = 0, colorWbG = 0, colorWbB = 0;
// Cuanto tiene que destacar un canal sobre los otros dos para dar el color por
// bueno. Se ajusta en vivo con COLOR_K (en NVS). Medido en crudo a distancia de
// lectura, 1.5 separa rojo y verde en toda la flota; el azul de prueba no llega.
const float colorMatchKDefault = 1.5f;
// Por debajo de esta luz total (canal C) la proporcion entre canales es ruido.
const uint16_t colorMinClear = 10;
float colorMatchK = colorMatchKDefault;

ObstacleState obstacles;
MovementMetrics movement;
LedController ledCtrl;

// Lectura del IMU a 50Hz, por debajo del ODR del DMP (~112Hz).
unsigned long lastImuRead = 0;
const unsigned long imuReadInterval = 20;

// Reporte pasivo del EKF a la Base (EKF_POSE), para medir cuanto deriva contra
// el ArUco durante las corridas normales sin que controle nada: la Base lo
// escribe en la misma fila del PositionLog que la pose de camara.
unsigned long lastEkfReport = 0;
const unsigned long ekfReportInterval = 500;

// Navegación a ciegas: cuando la cámara no contesta el REQUEST_POSITION, el
// robot sigue con la pose del EKF en vez de abandonar la navegación. Se limita
// por dos lados porque la odometría sola se degrada rápido: un tope de pasos
// seguidos sin ver la cámara, y un tope de incertidumbre del propio filtro. Al
// pasarse cualquiera de los dos el robot se detiene y avisa.
int blindNavSteps = 0;
const int blindNavMaxSteps = 8;
const float blindNavMaxSigma = 250.0f;

// Variables de control de movimiento
unsigned long currentMillis = millis();
// Fin del random walk en curso. Lo fija cada RANDOM_WALK nuevo y las
// continuaciones que el estado se re-encola lo reusan: si algo vacia la cola a
// mitad de camino, la continuacion se va con ella y el proximo RANDOMW arranca
// con su duracion entera en vez de heredar un reloj viejo.
unsigned long rwDeadlineMs = 0;
int millisDifference;
int pastLeftEncoder = 0;
int pastRightEncoder = 0;

// Variables de sensores
unsigned long currentMicros = micros();
unsigned long previousMicros = micros();
bool isLateralCycleActive = false;
bool isCentralCycleActive = false;
// Máscaras de sensores IR — true = ignorar ese sensor (SENSOR_MASK|L/R/C|1)
bool maskLeftIR = false;
bool maskRightIR = false;
bool maskCentralIR = false;
// Umbral de proximidad del APDS9960 central (0..255, mayor = más cerca).
// Configurable en vivo con SENSOR_THRESHOLD|C|<n>[|SAVE] y persistido en NVS.
const int centralIRThresholdDefault = 2;
int centralIRThreshold = centralIRThresholdDefault;
int cycleCounter = 0;
volatile unsigned long leftObsStartTime = 0;
volatile unsigned long rightObsStartTime = 0;
unsigned long centralObsStartTime = 0;
int centralDistance;

// Estado del robot
String robotID = "-1";
std::map<String, IPAddress> robots;
RobotState state = WAIT;
float instructionValue = 100;
bool movementReady = true;

// Navegación reactiva unificada (GT + congregación). EKF_NAV|1 pasa la nav a la
// pose del EKF en vez del ArUco crudo; arranca apagado para poder A/B-testearlo
// contra el comportamiento conocido.
ReactiveNav nav;
bool ekfNavEnabled = false;

// Giro cerrado en yaw: el arco restante se re-apunta con el IMU en cada ciclo y
// al final se corrige el residuo. imuTurnPrevYaw sirve para el unwrap
// incremental y imuTurnAccumDeg guarda el giro medido sin wrap, de modo que
// soporta arcos de más de 180°. imuTurnTargetDeg lleva signo (+ = CCW).
bool  imuTurnActive = false;
bool  imuTurnIsCorrection = false;
int   imuTurnCorrCount = 0;
float imuTurnStartYaw = 0.0f;
float imuTurnPrevYaw = 0.0f;
float imuTurnAccumDeg = 0.0f;
float imuTurnTargetDeg = 0.0f;
unsigned long imuTurnSettleUntil = 0;

// Constantes del giro asistido, todas medidas contra el ArUco:
//   BrakeLead      cortar motores antes y que la inercia complete el giro; el
//                  coast medido en 66 giros reales (Atta 1,2,3,4,7, ago-oct
//                  2026) tiene mediana 0.5° y p90 1.3-2.2°. Con el 3° de
//                  antes todos los giros quedaban ~2.5° cortos, bajo la
//                  tolerancia, y nunca se corregian;
//   SettleMs       ventana para que ese coast termine antes de verificar;
//   Tolerance      residuo bajo el cual el giro se da por bueno;
//   MaxCorrections tope de correcciones por giro, para no perseguir el ruido
//                  del gyro indefinidamente.
// La corrección del residuo se hace SIN brake-lead (imuTurnIsCorrection): en
// arcos chicos el coast reservado se comería la corrección entera.
const float imuTurnBrakeLead = 0.5f;
const unsigned long imuTurnSettleMs = 400;
const float imuTurnTolerance = 3.0f;
const int imuTurnMaxCorrections = 4;
// Si una rueda anduvo mas que esto sin que el yaw llegara (IMU congelada), el
// giro se cierra por encoders: factor sobre el arco pedido mas un margen.
const float imuTurnFailsafeFactor = 1.5f;
const float imuTurnFailsafeMarginMm = 20.0f;

const int instructionCompletedDelay = 400;
// Si lo que bloquea es otro robot, alcanza con esperar a que se aparte.
const int robotObstacleWaitMs = instructionCompletedDelay / 2;
// Pausa antes de reintentar cuando la navegacion se aborta sin pose ni Base.
const int navAbortWaitMs = 500;
// Valor de MESSAGE_BASE que pide avisar READY a la Base.
const int messageBaseReady = 1;
// Valor de la RANDOM_WALK que el estado se re-encola: sigue hasta rwDeadlineMs.
// Negativo para no confundirse con una duracion, que siempre es >= 0.
const float rwContinuation = -1.0f;
std::array<float, 2> fsmInstruction;
std::deque<std::array<float, 2>> instructionList;

Pose robotPose(0, 0, 0);

// Evasión
bool isEvading = false;
unsigned long evasionStartTime = 0;
const unsigned long evasionCooldown = 2000;
bool resumeScheduled = false;
bool obstacleDetected = false;

// Controladores PID
PidController leftControl(kfPID, pidSpeed, samplingTimeS, minPWMValue,
                          maxPWMValue);
PidController rightControl(kfPID, pidSpeed, samplingTimeS, minPWMValue,
                           maxPWMValue);

// Hardware
Adafruit_APDS9960 frontSensor;
CRGB leds[NUM_LEDS];
WiFiUDP udp;
ICM_20948_I2C imu;
Preferences preferences;

// Arranque: puerto serie, retardo al azar para no pedir IP todos a la vez,
// reloj del bus I2C, refresco maximo del LED, espera tras arrancar el APDS9960 y
// el duty minimo con el que se verifica la frecuencia real del PWM.
const unsigned long serialBaudRate = 115200;
const unsigned long serialStartupDelayMs = 500;
const long startupDelayMinMs = 100;
const long startupDelayMaxMs = 2000;
const uint32_t i2cClockHz = 400000;
const uint16_t ledMaxRefreshHz = 120;
const unsigned long frontSensorSettleMs = 200;
const uint32_t pwmProbeDuty = 1;
// Direcciones I2C conocidas (la IMU cambia segun el pin AD0) y el rango de
// direcciones de 7 bits que barre I2CScan.
const byte imuAddressAd0Low = 0x68;
const byte imuAddressAd0High = 0x69;
const byte apdsAddress = 0x39;
const byte i2cFirstAddress = 1;
const byte i2cAddressLimit = 127;

// ============================================================================
// DECLARACIONES FORWARD DE FUNCIONES
// ============================================================================

// Setup y configuración
void SetupFrontSensor();
void WiFiStatus();
void UpdateMillimetersPerPulse();
void InitializePPR();
void SavePPR(float newPPR);
void InitializePID();
void SavePID(float kp, float ki, float kd);

// Comunicación
void ReadUdpPackets();
void DispatchCommand(String command);
void SendMessage(IPAddress host, const char *message);
void SendPose();
void MessageDebugf(const char *format, ...);

// Sensores y control
void ReadSensors();
void SetColorExposure(uint8_t gain, uint16_t ms);
void ReadColorRaw(uint16_t &r, uint16_t &g, uint16_t &b, uint16_t &c);
void SaveColorWhiteBalance(uint16_t r, uint16_t g, uint16_t b);
void ResetPID();
void ConfigureHBridge(int leftWheelPWM, int rightWheelPWM);

// Movimiento
bool UpdateWheelSpeeds();
bool MoveDistanceByWheel(float leftDistance, float rightDistance);
void CreepForward(float speed);
float DesiredSpeed(float distance, float wheelDistance, float previousSpeed);
bool IsStationary(float currentLeftSpeed, float currentRightSpeed,
                  float leftWheelDistance, float rightWheelDistance);
void SelectMovementRW();
void QueueReturnToZone(float x0, float y0, float x1, float y1, const char *zoneName);
bool NearFence(bool outwardOnly);
void FencePose(float &x, float &y, float &angleDeg);

// Navegación y congregación
float SafeRingSlotAngle(float lx, float ly, int idx, int n, float nominalR,
                        float bearing, bool useBearing, float *outR);
void SmoothLeaderPose(float xIn, float yIn, float angIn,
                      float *xOut, float *yOut, float *angOut);
void UpdateCongregationGoal(float leaderX, float leaderY, float leaderAngle);
void ReactiveNavStep();
bool RequestPositionQueued();

// Auxiliares
std::array<String, 6> SeparateCommand(const String &command, char delimiter);
void MaybeDisperseHop();
int  MeetSlotIndex(float tx, float ty, float ring, int n);
bool IsRobotObstacle(float x2, float y2, float angle, int sensors, String id);
void ReadSerialCommands();
// CalculateDistance y NormalizeAngle estan definidas inline en utils.h.
inline float CalculateDistance(float x1, float y1, float x2, float y2);
inline float NormalizeAngle(float angle);

// IMU
void SetupIMU();
void SaveIMUBias(BiasStore* store);
void LeerYaw();
void EkfTick();
bool AcceptCameraPose(float newX, float newY, float newAngle);
bool MatchColor(const char *target, uint16_t r, uint16_t g, uint16_t b,
                uint16_t c);
void SearchEvadeAndResume();
void FinishSampling(const char *reason);
bool StartSampling(const String &a, const String &b, long seconds,
                   const char *who);
void DecisionStartExploration();
void DecisionOnSample(uint8_t urn);
void DecisionTick();
void DecisionFinish();
void ReportSample(const char *clase, uint16_t r, uint16_t g, uint16_t b,
                  uint16_t c);

// ============================================================================
// DIAGNÓSTICO E INTERRUPCIONES (ISR)
// ============================================================================

//******************************************************************************
// Barre el bus I2C y lista por serie los dispositivos que responden.
//
// Diagnostico de banco: si la IMU o el APDS9960 no arrancan, dice si el problema
// es el cable o la libreria, y marca las direcciones conocidas.
//******************************************************************************
void I2CScan() {
	Serial.println("\n=== I2C SCAN ===");
	int found = 0;
	for (byte addr = i2cFirstAddress; addr < i2cAddressLimit; addr++) {
		Wire.beginTransmission(addr);
		byte error = Wire.endTransmission();
		if (error == 0) {
			Serial.printf("  Dispositivo en 0x%02X", addr);
			if (addr == imuAddressAd0Low) {
				Serial.print("  ← IMU (AD0=GND)");
			}
			if (addr == imuAddressAd0High) {
				Serial.print("  ← IMU (AD0=VCC)");
			}
			if (addr == apdsAddress) {
				Serial.print("  ← APDS9960");
			}
			Serial.println();
			found++;
		}
	}
	Serial.printf("  Total: %d dispositivo(s)\n", found);
	Serial.println("================\n");
}

//******************************************************************************
// Cuenta los pulsos del encoder en cuadratura de la rueda izquierda.
//
// Junta la lectura anterior de los dos canales con la nueva y, segun la
// transicion, suma o resta un pulso: los cuatro codigos de cada lista son los
// pasos validos hacia adelante y hacia atras. Asi el conteo lleva signo y los
// rebotes (transiciones invalidas) no cuentan. Actualiza el contador del lazo
// de control y el acumulado crudo que usa el EKF.
//******************************************************************************
void IRAM_ATTR LeftWheelPulses() {
	int MSB = digitalRead(leftEncoderC2);
	int LSB = digitalRead(leftEncoderC1);
	int encoder = (MSB << 1) | LSB;
	int sum = (pastLeftEncoder << 2) | encoder;
	if (sum == 0b1101 || sum == 0b0100 || sum == 0b0010 || sum == 0b1011) {
		movement.leftPulseCount++;
		movement.odoLeft++;
	} else if (sum == 0b1110 || sum == 0b0111 || sum == 0b0001 || sum == 0b1000) {
		movement.leftPulseCount--;
		movement.odoLeft--;
	}
	pastLeftEncoder = encoder;
}

//******************************************************************************
// Cuenta los pulsos del encoder en cuadratura de la rueda derecha.
//
// Espejo de LeftWheelPulses, con los canales en el orden que corresponde al
// montaje de ese lado.
//******************************************************************************
void IRAM_ATTR RightWheelPulses() {
	int MSB = digitalRead(rightEncoderC1);
	int LSB = digitalRead(rightEncoderC2);
	int encoder = (MSB << 1) | LSB;
	int sum = (pastRightEncoder << 2) | encoder;
	if (sum == 0b1101 || sum == 0b0100 || sum == 0b0010 || sum == 0b1011) {
		movement.rightPulseCount++;
		movement.odoRight++;
	} else if (sum == 0b1110 || sum == 0b0111 || sum == 0b0001 || sum == 0b1000) {
		movement.rightPulseCount--;
		movement.odoRight--;
	}
	pastRightEncoder = encoder;
}

//******************************************************************************
// Anota el instante en que el infrarrojo izquierdo ve un obstaculo.
//
// Solo registra el tiempo: el filtro por duracion minima corre en ReadSensors,
// fuera de la interrupcion.
//******************************************************************************
void IRAM_ATTR DetectLeftObstacle() {
	if (lateralSensorsEnabled && digitalRead(leftInfraredSensor) == LOW) {
		leftObsStartTime = micros();
	}
}

//******************************************************************************
// Anota el instante en que el infrarrojo derecho ve un obstaculo.
//
// Espejo de DetectLeftObstacle.
//******************************************************************************
void IRAM_ATTR DetectRightObstacle() {
	if (lateralSensorsEnabled && digitalRead(rightInfraredSensor) == LOW) {
		rightObsStartTime = micros();
	}
}

//******************************************************************************
// Anota el instante del aviso de bateria baja.
//
// ReadSensors solo lo da por bueno si dura minLowBatteryTime, para descartar los
// bajones momentaneos del arranque de los motores.
//******************************************************************************
void LowBattery() {
	if (digitalRead(batteryStatus) == LOW) {
		lowBatteryTime = millis();
	}
}

// ============================================================================
// FUNCIONES DE SETUP Y CONFIGURACIÓN
// ============================================================================

//******************************************************************************
// Carga de la NVS la calibracion propia del robot.
//
// Trae los pulsos por revolucion (o guarda el valor por defecto la primera vez),
// la escala del gyro, el umbral del IR central, el balance de blancos y el
// umbral de color. Cada robot tiene los suyos, calibrados contra el ArUco.
// Tambien informa por serie el id de chip.
//******************************************************************************
void InitializePPR() {
	preferences.begin("attabot-config", false);

	float storedPPR = preferences.getFloat("ppr", 0);

	if (storedPPR == 0) {
		preferences.putFloat("ppr", pulsesPerRev);
		DebugSerialPrintf("PPR inicial guardado: %.2f\n", pulsesPerRev);
	} else {
		pulsesPerRev = storedPPR;
		DebugSerialPrintf("PPR cargado desde memoria: %.2f\n", pulsesPerRev);
	}

	UpdateMillimetersPerPulse();

	yawScale = preferences.getFloat("yaw_scale", 1.0f);
	DebugSerialPrintf("Yaw scale: %.4f\n", yawScale);

	centralIRThreshold = preferences.getInt("ir_cen_thr", centralIRThresholdDefault);
	DebugSerialPrintf("Umbral IR central: %d\n", centralIRThreshold);

	colorWbR = preferences.getUShort("cwb_r", 0);
	colorWbG = preferences.getUShort("cwb_g", 0);
	colorWbB = preferences.getUShort("cwb_b", 0);
	colorMatchK = preferences.getFloat("color_k", colorMatchKDefault);
	DebugSerialPrintf("Umbral de color k: %.2f\n", colorMatchK);
	DebugSerialPrintf("Balance de blancos del color: %u/%u/%u%s\n", colorWbR,
	                  colorWbG, colorWbB,
	                  (colorWbR && colorWbG && colorWbB) ? "" : " (SIN CALIBRAR)");

	preferences.end();

	uint64_t chipid = ESP.getEfuseMac();
	DebugSerialPrintf("Robot Chip ID: %04X%08X\n", (uint16_t)(chipid >> 32),
	                  (uint32_t)chipid);
}

//******************************************************************************
// Fija y guarda en NVS el balance de blancos del sensor de color.
//
// @param r Lectura del canal rojo sobre el patron neutro; 0 desactiva.
// @param g Lectura del canal verde sobre el patron neutro; 0 desactiva.
// @param b Lectura del canal azul sobre el patron neutro; 0 desactiva.
//******************************************************************************
void SaveColorWhiteBalance(uint16_t r, uint16_t g, uint16_t b) {
	colorWbR = r;
	colorWbG = g;
	colorWbB = b;
	preferences.begin("attabot-config", false);
	preferences.putUShort("cwb_r", r);
	preferences.putUShort("cwb_g", g);
	preferences.putUShort("cwb_b", b);
	preferences.end();
	DebugSerialPrintf("Balance de blancos guardado: %u/%u/%u\n", r, g, b);
}

//******************************************************************************
// Guarda en NVS un valor de pulsos por revolucion.
//
// Solo lo persiste: quien lo llama tiene que actualizar pulsesPerRev y llamar a
// UpdateMillimetersPerPulse para que rija en esta sesion.
//
// @param newPPR Pulsos por revolucion de rueda.
//******************************************************************************
void SavePPR(float newPPR) {
	preferences.begin("attabot-config", false);
	preferences.putFloat("ppr", newPPR);
	preferences.end();
	DebugSerialPrintf("PPR guardado permanentemente: %.2f\n", newPPR);
}

//******************************************************************************
// Carga de la NVS las constantes del PID, si existen y son validas.
//
// Se descartan las guardadas con otra resolucion de PWM, porque las ganancias
// dependen de la escala de la salida; en ese caso, o si no hay nada guardado,
// quedan las de fabrica.
//******************************************************************************
void InitializePID() {
	const int nvsMissingInt = -1;
	const float nvsMissingFloat = -1.0f;
	preferences.begin("attabot-config", false);
	int   savedRes = preferences.getInt  ("pid_res", nvsMissingInt);
	float kp       = preferences.getFloat("pid_kp",  nvsMissingFloat);
	float ki       = preferences.getFloat("pid_ki",  nvsMissingFloat);
	float kd       = preferences.getFloat("pid_kd",  nvsMissingFloat);
	preferences.end();

	if (kp > 0.0f && savedRes == pwm_resolution) {
		leftControl.pidConst.kp  = kp;
		leftControl.pidConst.ki  = ki;
		leftControl.pidConst.kd  = kd;
		rightControl.pidConst.kp = kp;
		rightControl.pidConst.ki = ki;
		rightControl.pidConst.kd = kd;
		DebugSerialPrintf("PID cargado desde flash: Kp=%.2f Ki=%.2f Kd=%.3f\n", kp, ki, kd);
	} else {
		if (kp > 0.0f && savedRes != pwm_resolution) {
			DebugSerialPrintf("PID en flash descartado: guardado con %d-bit, actual %d-bit\n",
			                  savedRes, pwm_resolution);
		}
		DebugSerialPrintf("PID usando defaults: Kp=%.2f Ki=%.2f Kd=%.3f\n",
		                  leftControl.pidConst.kp, leftControl.pidConst.ki, leftControl.pidConst.kd);
	}
}

//******************************************************************************
// Guarda en NVS las constantes del PID, junto con la resolucion de PWM vigente.
//
// @param kp Ganancia proporcional.
// @param ki Ganancia integral.
// @param kd Ganancia derivativa.
//******************************************************************************
void SavePID(float kp, float ki, float kd) {
	preferences.begin("attabot-config", false);
	preferences.putInt  ("pid_res", pwm_resolution);
	preferences.putFloat("pid_kp",  kp);
	preferences.putFloat("pid_ki",  ki);
	preferences.putFloat("pid_kd",  kd);
	preferences.end();
	DebugSerialPrintf("PID guardado (%d-bit): Kp=%.2f Ki=%.2f Kd=%.3f\n",
	                  pwm_resolution, kp, ki, kd);
}

//******************************************************************************
// Guarda en NVS los sesgos de giroscopo, acelerometro y magnetometro.
//
// Son los que deja la calibracion del DMP; SetupIMU los restaura en cada
// arranque para no tener que repetirla.
//
// @param store Sesgos a guardar.
//******************************************************************************
void SaveIMUBias(BiasStore* store) {
	preferences.begin("attabot-config", false);
	preferences.putInt("bias_gx", store->biasGyroX);
	preferences.putInt("bias_gy", store->biasGyroY);
	preferences.putInt("bias_gz", store->biasGyroZ);
	preferences.putInt("bias_ax", store->biasAccelX);
	preferences.putInt("bias_ay", store->biasAccelY);
	preferences.putInt("bias_az", store->biasAccelZ);
	preferences.putInt("bias_cx", store->biasCPassX);
	preferences.putInt("bias_cy", store->biasCPassY);
	preferences.putInt("bias_cz", store->biasCPassZ);
	preferences.end();
	DebugSerialPrintln("Bias IMU guardados en Preferences");
}

//******************************************************************************
// Recalcula la conversion de pulsos de encoder a milimetros.
//
// Hay que llamarla despues de cambiar pulsesPerRev.
//******************************************************************************
void UpdateMillimetersPerPulse() {
	millimetersPerPulse = wheelCircumference / pulsesPerRev;
}

//******************************************************************************
// Arranca el robot: configuracion guardada, motores, I2C, WiFi, LED, OTA, UDP,
// encoders, infrarrojos, IMU y sensor frontal, en ese orden.
//
// Detalles de orden que importan:
//   - Arranca tras un retardo al azar sembrado con la MAC: con varios robots
//     encendiendo a la vez, todos pedian IP en el mismo instante y el AP dejaba
//     afuera a alguno.
//   - El reloj del LEDC se fija en APB antes de tomar cualquier canal (despues
//     la llamada falla). Los motores a 20 kHz y 11 bits necesitan esa fuente, y
//     el reloj lo comparten los cuatro timers: heredarlo de otro periferico
//     dejaba a los motores sin PWM. Para verificar la frecuencia real hay que
//     darle al canal un duty minimo (pwmProbeDuty), porque ledcReadFreq devuelve
//     0 con duty 0; ese pulso es demasiado corto para mover el motor.
//   - El nombre de host va antes de WiFi.begin().
//   - La IMU va antes que el APDS9960: al reves, la IMU falla sin avisar.
//   - GPIO 35 (encoder izquierdo) es solo entrada y no tiene pull-up interno.
//******************************************************************************
void setup() {
#ifdef DebugSerial
	Serial.begin(serialBaudRate);
	delay(serialStartupDelayMs);
	Serial.println("\n\n=== INICIO DE SETUP ===");
#endif

	randomSeed(ESP.getEfuseMac());
	unsigned long startupDelay = random(startupDelayMinMs, startupDelayMaxMs);
	DebugSerialPrintf("Esperando %lu ms antes de iniciar WiFi...\n",
	                  startupDelay);
	delay(startupDelay);

	DebugSerialPrintln("[1] Inicializando PPR desde flash...");
	InitializePPR();
	DebugSerialPrintln("[1] PPR OK");

	DebugSerialPrintln("[1b] Inicializando PID desde flash...");
	InitializePID();
	DebugSerialPrintln("[1b] PID OK");

	DebugSerialPrintln("[2] Fijando reloj del LEDC en APB...");
	if (!ledcSetClockSource(LEDC_USE_APB_CLK)) {
		DebugSerialPrintln("[2] AVISO: no se pudo fijar el reloj del LEDC en APB");
	}

	DebugSerialPrintln("[3] Inicializando motores PWM...");
	bool pwmOk = ledcAttach(leftMotorForward,  pwm_freq, pwm_out_resolution)
	           & ledcAttach(leftMotorBackward,  pwm_freq, pwm_out_resolution)
	           & ledcAttach(rightMotorForward,  pwm_freq, pwm_out_resolution)
	           & ledcAttach(rightMotorBackward, pwm_freq, pwm_out_resolution);
	if (!pwmOk) {
		DebugSerialPrintf("[3] ERROR: ledcAttach falló — freq=%d res=%d "
		                  "incompatibles, o algo más se quedó con el "
		                  "reloj del LEDC (ver nota en [2])\n",
		                  pwm_freq, pwm_out_resolution);
	}
	ledcWrite(leftMotorForward, pwmProbeDuty);
	uint32_t realPwmFreq = ledcReadFreq(leftMotorForward);
	ledcWrite(leftMotorForward, 0);
	DebugSerialPrintf("[3] Motores PWM: %dHz %d-bit en el pin, %d-bit logico "
	                  "(max=%d) %s — real=%uHz\n",
	                  pwm_freq, pwm_out_resolution, pwm_resolution, maxPWMValue,
	                  pwmOk ? "OK" : "FALLO", realPwmFreq);

	DebugSerialPrintln("[4] Inicializando I2C...");
	Wire.begin();
	Wire.setClock(i2cClockHz);
	I2CScan();
	DebugSerialPrintln("[4] I2C OK");

	DebugSerialPrintln("[5] Inicializando WiFi...");
	WiFi.mode(WIFI_STA);
	String hostname = "AttaBot-" + String((uint32_t)ESP.getEfuseMac(), HEX);
	WiFi.setHostname(hostname.c_str());

	DebugSerialPrintf("Iniciando WiFi con hostname: %s\n", hostname.c_str());
	WiFi.begin(ssid, password);
	DebugSerialPrintln("[5] WiFi iniciado");

	DebugSerialPrintln("[6] Inicializando LEDs...");
	FastLED.addLeds<WS2812, ledPin, GRB>(leds, NUM_LEDS);
	FastLED.setBrightness(maxBrightness);
	FastLED.setMaxRefreshRate(ledMaxRefreshHz);
	ledCtrl.SetOff();
	DebugSerialPrintln("[6] LEDs OK");

	DebugSerialPrintln("[7] Inicializando OTA y UDP...");
	ArduinoOTA.setHostname(hostname.c_str());
	ArduinoOTA.begin();

	udp.begin(localPort);
	DebugSerialPrintf("El servidor UDP se inició en el puerto: %u\n", localPort);
	DebugSerialPrintln("[7] OTA y UDP OK");

	DebugSerialPrintln("[8] Configurando encoders...");
	pinMode(leftEncoderC1, INPUT_PULLUP);
	pinMode(leftEncoderC2, INPUT);
	pinMode(rightEncoderC1, INPUT_PULLUP);
	pinMode(rightEncoderC2, INPUT_PULLUP);

	attachInterrupt(digitalPinToInterrupt(leftEncoderC1), LeftWheelPulses,
	                CHANGE);
	attachInterrupt(digitalPinToInterrupt(leftEncoderC2), LeftWheelPulses,
	                CHANGE);
	attachInterrupt(digitalPinToInterrupt(rightEncoderC1), RightWheelPulses,
	                CHANGE);
	attachInterrupt(digitalPinToInterrupt(rightEncoderC2), RightWheelPulses,
	                CHANGE);
	DebugSerialPrintln("[8] Encoders OK");

	DebugSerialPrintln("[9] Configurando sensores infrarrojos...");
	pinMode(enableLeftInfraredSensor, OUTPUT);
	pinMode(enableRightInfraredSensor, OUTPUT);

	digitalWrite(enableLeftInfraredSensor, LOW);
	digitalWrite(enableRightInfraredSensor, LOW);

	pinMode(batteryStatus, INPUT);
	attachInterrupt(digitalPinToInterrupt(batteryStatus), LowBattery, FALLING);
	pinMode(leftInfraredSensor, INPUT);
	pinMode(rightInfraredSensor, INPUT);
	attachInterrupt(digitalPinToInterrupt(leftInfraredSensor), DetectLeftObstacle,
	                FALLING);
	attachInterrupt(digitalPinToInterrupt(rightInfraredSensor),
	                DetectRightObstacle, FALLING);
	DebugSerialPrintln("[9] Sensores OK");

	DebugSerialPrintln("[10] Inicializando IMU ICM-20948...");
	SetupIMU();
	if (imuAvailable) {
		DebugSerialPrintln("[10] IMU OK");
	} else {
		DebugSerialPrintln("[10] IMU no disponible — continuando sin IMU");
	}

	DebugSerialPrintln("[11] Inicializando sensor frontal APDS9960...");
	SetupFrontSensor();
	delay(frontSensorSettleMs);

	DebugSerialPrintln("\n=== SETUP COMPLETO ===\n");
}
