// Control de motores: PID de velocidad por rueda, puente H y el movimiento
// por distancia que consume la FSM.
//
// Arduino concatena todos los .ino de la carpeta en una sola unidad de
// traduccion — primero AttaBot.ino, despues el resto en orden alfabetico — asi
// que las constantes, las variables globales y las declaraciones forward viven
// en AttaBot.ino y desde aca se ven directo, sin extern ni cabeceras.

// ============================================================================
// FUNCIONES DE CONTROL DE MOTORES
// ============================================================================

// Reinicia los dos controladores y los contadores de pulsos. Hay que llamarla
// entre instrucciones, o el error acumulado de la anterior se arrastra.
void ResetPID() {
  leftControl.Reset();
  rightControl.Reset();
  debugCounter = 0;
  movement.Reset();
}

// EKF pasivo: propaga con gyro (Δθ) y encoders (Δd) en cada lectura de IMU.
// No afecta la navegación todavía — es el observador a validar contra ArUco.
void EkfTick() {
  static bool yawInit = false;
  static float prevYaw = 0;
  static long prevOdoLeft = 0;
  static long prevOdoRight = 0;
  static unsigned long prevTickMs = 0;

  unsigned long nowMs = millis();
  if (!yawInit) {
    prevYaw = yaw;
    prevTickMs = nowMs;
    prevOdoLeft = movement.odoLeft;
    prevOdoRight = movement.odoRight;
    yawInit = true;
    return;
  }

  // El intervalo real, no el nominal: el lazo no siempre llega a tiempo y el
  // termino de tiempo de Q tiene que medir segundos, no llamadas.
  float dtS = (nowMs - prevTickMs) * 0.001f;
  prevTickMs = nowMs;

  float dYaw = yaw - prevYaw;
  if (dYaw >  180.0f) dYaw -= 360.0f;
  if (dYaw < -180.0f) dYaw += 360.0f;
  prevYaw = yaw;

  // Los encoders son de cuadratura CON SIGNO (la ISR suma o resta segun la
  // transicion), asi que el delta de pulsos ya trae la direccion: retroceder da
  // un delta negativo y hay que respetarlo tal cual. Inferirlo del signo hacia
  // que cada tick de un REVERSE re-sumara el acumulado entero — y con el factor
  // -1 encima, el retroceso entraba como avance: ~400mm fantasma por evasion.
  //
  // Se leen los acumuladores CRUDOS (odoLeft/odoRight), no los del lazo de
  // control. Antes esto tomaba movement.past*, que solo actualiza
  // MoveDistanceByWheel y que ResetPID pone en cero entre instrucciones, y
  // ademas descartaba el delta salvo en MOVE o REVERSE. Tres agujeros por los
  // que se iba movimiento real:
  //   - la cola de cada instruccion: lo andado entre el ultimo tick con
  //     state==MOVE y el reset se descartaba, incluido lo que el robot avanza
  //     por inercia despues de cortar los motores;
  //   - SEARCH_APPROACH, que se acerca al objeto con ConfigureHBridge crudo y
  //     nunca pasa por MoveDistanceByWheel: hasta 6s de avance invisibles;
  //   - cualquier empujon o arrastre fuera de esos dos estados.
  // Medido sobre los huecos de camara del 13-08, el filtro integraba una
  // fraccion minima de lo que el robot recorrio (ver analyze_logs.py --ekf).
  //
  // Ya no hace falta el gate por estado: en un giro las ruedas van en sentidos
  // opuestos, asi que el promedio de los dos deltas da ~0 por construccion, y lo
  // que sobre es traslacion real del giro. Tampoco hace falta el epoch: estos
  // contadores no los resetea nadie.
  long odoL = movement.odoLeft, odoR = movement.odoRight;
  float d = ((odoL - prevOdoLeft) + (odoR - prevOdoRight)) * 0.5f
            * millimetersPerPulse;
  prevOdoLeft = odoL;
  prevOdoRight = odoR;

  ekf.Predict(d, dYaw * yawScale, dtS);
}

// Clasifica una lectura RGBC del APDS9960 contra un color objetivo. Un canal
// claro por debajo de 10 se descarta: está muy oscuro para que la proporción
// entre canales signifique algo.
//
// Los canales van normalizados por el balance de blancos del propio robot
// (COLOR_WB) antes de compararse. Sin eso el umbral tendría que absorber la
// diferencia ENTRE SENSORES, y no puede: medido en lab, dos APDS9960 del mismo
// modelo y distinto lote difieren 37% en la fracción de azul mirando el MISMO
// objeto con la MISMA luz, y el más rojo de la flota clasificaba el obstáculo
// beige como "rojo" de forma repetible. Sin calibrar se comparan los canales
// crudos, que es el comportamiento de siempre.
bool MatchColor(const char *target, uint16_t r, uint16_t g, uint16_t b,
                uint16_t c) {
  if (c < 10) return false;
  float rn = r, gn = g, bn = b;
  if (colorWbR && colorWbG && colorWbB) {
    rn /= colorWbR;
    gn /= colorWbG;
    bn /= colorWbB;
  }
  const float k = COLOR_MATCH_K;
  if (strcmp(target, "rojo") == 0)  return rn > gn * k && rn > bn * k;
  if (strcmp(target, "verde") == 0) return gn > rn * k && gn > bn * k;
  if (strcmp(target, "azul") == 0)  return bn > rn * k && bn > gn * k;
  return false;
}

// Candidato descartado (o inalcanzable): evadir con el patrón estándar de
// retroceso y re-armar la patrulla RANDOM_WALK de la búsqueda.
void SearchEvadeAndResume() {
  instructionList.clear();
  fsmInstruction[0] = REVERSE;
  fsmInstruction[1] = reverseDistance * 2;
  instructionList.push_back(fsmInstruction);
  fsmInstruction[0] = TURN;
  fsmInstruction[1] = DegToArc(random(2) ? 60 : -60);
  instructionList.push_back(fsmInstruction);
  fsmInstruction[0] = MOVE;
  fsmInstruction[1] = 150;
  instructionList.push_back(fsmInstruction);
  fsmInstruction[0] = RANDOM_WALK;
  fsmInstruction[1] = 600000;
  instructionList.push_back(fsmInstruction);
  obstacles.Clear();
  obstacleDetected = false;
  isEvading = false;
  state = READ_INSTRUCTION;
}

// Aplica el PWM con signo a cada rueda, eligiendo el par de pines segun el
// sentido. Con cero en ambos, frena.
void ConfigureHBridge(int leftWheelPWM, int rightWheelPWM) {
  if (leftWheelPWM >= 0) {
    ledcWrite(leftMotorBackward, 0);
    ledcWrite(leftMotorForward, leftWheelPWM);
  } else {
    ledcWrite(leftMotorForward, 0);
    ledcWrite(leftMotorBackward, abs(leftWheelPWM));
  }

  if (rightWheelPWM >= 0) {
    ledcWrite(rightMotorBackward, 0);
    ledcWrite(rightMotorForward, rightWheelPWM);
  } else {
    ledcWrite(rightMotorForward, 0);
    ledcWrite(rightMotorBackward, abs(rightWheelPWM));
  }
}

// Velocidad objetivo para lo que falta del tramo. Va a maxSpeed casi todo el
// camino y baja en rampa hasta minSpeed en los ultimos speedReductionThreshold
// mm, para no pasarse de largo. El signo indica el sentido.
float DesiredSpeed(float distance, float wheelDistance) {
  float remainingDistance = distance - wheelDistance;
  float desiredSpeed = maxSpeed;
  if (abs(remainingDistance) < speedReductionThreshold) {
    desiredSpeed = map(abs(remainingDistance), 0, speedReductionThreshold,
                       minSpeed, maxSpeed);
  }

  return (remainingDistance < 0) ? -desiredSpeed : desiredSpeed;
}

bool IsStationary(float currentLeftSpeed, float currentRightSpeed,
                  float leftWheelDistance, float rightWheelDistance) {
  bool speedsAtZero =
      (static_cast<int>(abs(currentLeftSpeed) + abs(currentRightSpeed)) == 0);
  bool wheelsHaveMoved =
      (static_cast<int>(abs(leftWheelDistance) + abs(rightWheelDistance)) != 0);
  if (!speedsAtZero) {
    movement.steadyStatePreviousMillis = millis();
  } else if ((millis() - movement.steadyStatePreviousMillis >=
              SteadyStateTime) &&
             wheelsHaveMoved) {
    return true;
  }

  return false;
}

// Un paso del control de movimiento: mide lo recorrido por cada rueda, corre el
// PID contra la velocidad objetivo y aplica el PWM. Devuelve true cuando ambas
// ruedas llegaron o cuando el robot lleva SteadyStateTime sin moverse, que es
// la salida por atasco.
bool MoveDistanceByWheel(float leftDistance, float rightDistance) {
  currentMillis = millis();
  millisDifference = currentMillis - movement.previousMillis;
  if (millisDifference < samplingTime) {
    return false;
  }

  movement.previousMillis = currentMillis;

  movement.currentLeftSpeed =
      ((movement.leftPulseCount - movement.pastLeftPulseCount) *
       millimetersPerPulse) /
      samplingTimeS;
  movement.pastLeftPulseCount = movement.leftPulseCount;
  movement.currentRightSpeed =
      ((movement.rightPulseCount - movement.pastRightPulseCount) *
       millimetersPerPulse) /
      samplingTimeS;
  movement.pastRightPulseCount = movement.rightPulseCount;

  float leftWheelDistance = movement.pastLeftPulseCount * millimetersPerPulse;
  float desiredLeftSpeed = DesiredSpeed(leftDistance, leftWheelDistance);
  int leftWheelPWM =
      leftControl.Calculate(desiredLeftSpeed, movement.currentLeftSpeed);

  float rightWheelDistance = movement.pastRightPulseCount * millimetersPerPulse;
  float desiredRightSpeed = DesiredSpeed(rightDistance, rightWheelDistance);
  int rightWheelPWM =
      rightControl.Calculate(desiredRightSpeed, movement.currentRightSpeed);

  ConfigureHBridge(leftWheelPWM, rightWheelPWM);
  bool IsMoveFinished =
      ((abs(leftWheelDistance) + distanceOffset) >= abs(leftDistance)) &&
      ((abs(rightWheelDistance) + distanceOffset) >= abs(rightDistance));
  IsMoveFinished =
      IsMoveFinished ||
      IsStationary(movement.currentLeftSpeed, movement.currentRightSpeed,
                   leftWheelDistance, rightWheelDistance);

  if (debugUdp >= 2) {
    MessageDebugf(debugMessage, debugCounter, robotID.c_str(), direction,
                  movement.leftPulseCount, movement.rightPulseCount,
                  movement.currentLeftSpeed, movement.currentRightSpeed,
                  leftWheelPWM, rightWheelPWM, leftControl.error,
                  rightControl.error, leftControl.sumError,
                  rightControl.sumError, leftWheelDistance, rightWheelDistance,
                  millisDifference);
  }

  return IsMoveFinished;
}
