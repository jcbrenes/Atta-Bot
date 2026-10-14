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

//******************************************************************************
// Reinicia los dos controladores PID y los contadores de pulsos del lazo.
//
// Hay que llamarla entre instrucciones, o el error acumulado de la anterior se
// arrastra a la siguiente. No toca los acumuladores crudos odoLeft/odoRight que
// usa el EKF.
//******************************************************************************
void ResetPID() {
	leftControl.Reset();
	rightControl.Reset();
	debugCounter = 0;
	movement.Reset();
}

//******************************************************************************
// Propaga el EKF un paso con el giro de la IMU y lo recorrido por los encoders.
//
// Se llama en cada lectura de la IMU. El paso de tiempo es el real medido con
// millis(), no el nominal, porque el termino de tiempo de Q tiene que medir
// segundos y no llamadas. El avance sale de los acumuladores CRUDOS de la ISR
// (odoLeft/odoRight), que nadie resetea: los del lazo de control se ponen en
// cero entre instrucciones y no ven el avance por inercia ni el de
// SEARCH_APPROACH. Los encoders son de cuadratura con signo, asi que un
// retroceso da un delta negativo y se respeta tal cual; en un giro las ruedas
// van en sentidos opuestos y el promedio da ~0, por eso no hace falta filtrar
// por estado. La historia de estas decisiones esta en el commit adf3895.
//******************************************************************************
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

	float dtS = (nowMs - prevTickMs) * secondsPerMillisecond;
	prevTickMs = nowMs;

	float dYaw = yaw - prevYaw;
	if (dYaw > 180.0f) {
		dYaw -= 360.0f;
	}
	if (dYaw < -180.0f) {
		dYaw += 360.0f;
	}
	prevYaw = yaw;

	long currentOdoLeft = movement.odoLeft;
	long currentOdoRight = movement.odoRight;
	float travelledMm = ((currentOdoLeft - prevOdoLeft) + (currentOdoRight - prevOdoRight)) * 0.5f
	                    * millimetersPerPulse;
	prevOdoLeft = currentOdoLeft;
	prevOdoRight = currentOdoRight;

	ekf.Predict(travelledMm, dYaw * yawScale, dtS);
}

//******************************************************************************
// Dice si una lectura RGBC del APDS9960 corresponde al color objetivo.
//
// Un canal tiene que superar a los otros dos por un factor colorMatchK
// (COLOR_K). Si el robot tiene balance de blancos (COLOR_WB), cada canal se
// divide antes por lo que ese sensor lee sobre el patron neutro; sin balance se
// comparan los canales crudos. Con menos de colorMinClear de luz total la
// lectura se descarta.
//
// @param target Color buscado: "rojo", "verde" o "azul".
// @param r Canal rojo crudo.
// @param g Canal verde crudo.
// @param b Canal azul crudo.
// @param c Canal claro (luz total).
//
// @return true si la lectura es del color buscado.
//******************************************************************************
bool MatchColor(const char *target, uint16_t r, uint16_t g, uint16_t b,
                uint16_t c) {
	if (c < colorMinClear) {
		return false;
	}
	float rn = r, gn = g, bn = b;
	if (colorWbR && colorWbG && colorWbB) {
		rn /= colorWbR;
		gn /= colorWbG;
		bn /= colorWbB;
	}
	const float k = colorMatchK;
	if (strcmp(target, "rojo") == 0) {
		return rn > gn * k && rn > bn * k;
	}
	if (strcmp(target, "verde") == 0) {
		return gn > rn * k && gn > bn * k;
	}
	if (strcmp(target, "azul") == 0) {
		return bn > rn * k && bn > gn * k;
	}
	return false;
}

//******************************************************************************
// Aleja al robot de un candidato descartado y rearma la patrulla de busqueda.
//
// Reemplaza la cola de instrucciones por el patron estandar de evasion
// (retroceso, giro de searchEvadeTurnDeg a un lado al azar y avance corto) y una
// patrulla RANDOM_WALK de searchPatrolDurationMs.
//******************************************************************************
void SearchEvadeAndResume() {
	instructionList.clear();
	fsmInstruction[0] = REVERSE;
	fsmInstruction[1] = reverseDistance * 2;
	instructionList.push_back(fsmInstruction);
	fsmInstruction[0] = TURN;
	fsmInstruction[1] = DegToArc(random(2) ? searchEvadeTurnDeg : -searchEvadeTurnDeg);
	instructionList.push_back(fsmInstruction);
	fsmInstruction[0] = MOVE;
	fsmInstruction[1] = searchEvadeAdvanceMm;
	instructionList.push_back(fsmInstruction);
	fsmInstruction[0] = RANDOM_WALK;
	fsmInstruction[1] = searchPatrolDurationMs;
	instructionList.push_back(fsmInstruction);
	obstacles.Clear();
	obstacleDetected = false;
	isEvading = false;
	state = READ_INSTRUCTION;
}

//******************************************************************************
// Aplica un PWM con signo a cada rueda a traves del puente H.
//
// El signo elige el par de pines (adelante o atras); con cero en las dos ruedas
// el robot frena. Los valores llegan en la escala logica (pwm_resolution) y aca
// se bajan a la del pin (pwm_out_resolution).
//
// @param leftWheelPWM PWM de la rueda izquierda; negativo es hacia atras.
// @param rightWheelPWM PWM de la rueda derecha; negativo es hacia atras.
//******************************************************************************
void ConfigureHBridge(int leftWheelPWM, int rightWheelPWM) {
	leftWheelPWM  = (leftWheelPWM >= 0) ? (leftWheelPWM >> pwmOutShift)
	                                    : -(-leftWheelPWM >> pwmOutShift);
	rightWheelPWM = (rightWheelPWM >= 0) ? (rightWheelPWM >> pwmOutShift)
	                                     : -(-rightWheelPWM >> pwmOutShift);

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

//******************************************************************************
// Calcula la velocidad objetivo de una rueda para lo que le falta del tramo.
//
// Va a maxSpeed casi todo el camino y baja en rampa hasta minSpeed en los
// ultimos speedReductionThreshold mm, para no pasarse de largo.
//
// @param distance Distancia total que tiene que recorrer la rueda, en mm.
// @param wheelDistance Distancia que ya recorrio, en mm.
//
// @return Velocidad objetivo en mm/s; el signo indica el sentido.
//******************************************************************************
float DesiredSpeed(float distance, float wheelDistance) {
	float remainingDistance = distance - wheelDistance;
	float desiredSpeed = maxSpeed;
	if (abs(remainingDistance) < speedReductionThreshold) {
		desiredSpeed = map(abs(remainingDistance), 0, speedReductionThreshold,
		                   minSpeed, maxSpeed);
	}

	return (remainingDistance < 0) ? -desiredSpeed : desiredSpeed;
}

//******************************************************************************
// Detecta si el robot quedo trabado: ruedas quietas despues de haberse movido.
//
// Mientras alguna rueda gire reinicia el reloj de quietud; si las dos llevan
// steadyStateTime detenidas y el tramo ya habia avanzado algo, el movimiento se
// da por terminado.
//
// @param currentLeftSpeed Velocidad medida de la rueda izquierda, en mm/s.
// @param currentRightSpeed Velocidad medida de la rueda derecha, en mm/s.
// @param leftWheelDistance Distancia recorrida por la rueda izquierda, en mm.
// @param rightWheelDistance Distancia recorrida por la rueda derecha, en mm.
//
// @return true si el robot esta detenido tras haberse movido.
//******************************************************************************
bool IsStationary(float currentLeftSpeed, float currentRightSpeed,
                  float leftWheelDistance, float rightWheelDistance) {
	bool speedsAtZero =
	    (static_cast<int>(abs(currentLeftSpeed) + abs(currentRightSpeed)) == 0);
	bool wheelsHaveMoved =
	    (static_cast<int>(abs(leftWheelDistance) + abs(rightWheelDistance)) != 0);
	if (!speedsAtZero) {
		movement.steadyStatePreviousMillis = millis();
	} else if ((millis() - movement.steadyStatePreviousMillis >=
	            steadyStateTime) &&
	           wheelsHaveMoved) {
		return true;
	}

	return false;
}

//******************************************************************************
// Ejecuta un paso del control de movimiento por distancia.
//
// Cada samplingTime mide lo recorrido por cada rueda, corre el PID contra la
// velocidad objetivo y aplica el PWM. Con debugUdp >= 2 manda a la Base el
// detalle del paso.
//
// @param leftDistance Distancia que tiene que recorrer la rueda izquierda, en mm.
// @param rightDistance Distancia que tiene que recorrer la rueda derecha, en mm.
//
// @return true cuando las dos ruedas llegaron o cuando el robot lleva
//         steadyStateTime sin moverse (salida por atasco).
//******************************************************************************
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
	bool isMoveFinished =
	    ((abs(leftWheelDistance) + distanceOffset) >= abs(leftDistance)) &&
	    ((abs(rightWheelDistance) + distanceOffset) >= abs(rightDistance));
	isMoveFinished =
	    isMoveFinished ||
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

	return isMoveFinished;
}
