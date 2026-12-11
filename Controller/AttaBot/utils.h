// Estructuras de datos y clases auxiliares del firmware que no dependen
// directamente del hardware: pose, PID con filtro de Kalman, estado de la
// maquina de estados, de la evasion, de la congregacion y la dispersion, de la
// navegacion reactiva, el LED de estado y el EKF.
//
// Es la unica cabecera del sketch: la incluye AttaBot.ino antes que todo lo
// demas, asi que estos tipos se ven desde todos los .ino.

#ifndef UTILS_H
#define UTILS_H

#include <Arduino.h>
#include <deque>
#include <map>
#include <array>

// ============================================================================
// ESTRUCTURAS DE DATOS BÁSICAS
// ============================================================================

//******************************************************************************
// Pose de un robot en el plano de la arena: posicion en mm y rumbo en grados.
//******************************************************************************
struct Pose {
	float x, y, angle;

	Pose(float x, float y, float angle) : x(x), y(y), angle(angle) {}
};


//******************************************************************************
// Ganancias de un controlador PID.
//******************************************************************************
struct PidConstants {
	float kp, ki, kd;

	PidConstants(float p, float i, float d) : kp(p), ki(i), kd(d) {}
};


//******************************************************************************
// Filtro de Kalman escalar que suaviza la salida del PID.
//
// R es la varianza de la medicion, H la ganancia de observacion y Q la
// varianza del proceso; P y K son la covarianza y la ganancia de Kalman, que el
// filtro actualiza en cada paso.
//******************************************************************************
struct KalmanFilter {
	float R;
	float H;
	float Q;
	float P;
	float K;
	float predictedValue;

	KalmanFilter(float r, float h, float q)
	    : R(r), H(h), Q(q), P(0), K(0), predictedValue(0) {}

	//**************************************************************************
	// Olvida el estado del filtro.
	//**************************************************************************
	void Reset() {
		P = 0;
		K = 0;
		predictedValue = 0;
	}

	//**************************************************************************
	// Filtra una muestra.
	//
	// @param val Valor sin filtrar.
	//
	// @return Valor filtrado.
	//**************************************************************************
	float Calculate(float val) {
		K = (P * H) / (H * P * H + R);
		predictedValue = predictedValue + K * (val - H * predictedValue);
		P = (1 - K * H) * P + Q;
		return predictedValue;
	}
};


//******************************************************************************
// Controlador PID de velocidad de una rueda, con la salida suavizada por un
// filtro de Kalman.
//
// El derivativo solo actua cuando la salida esta por debajo del ciclo util
// minimo (minWorkCycleLimit), que es donde ayuda a arrancar. La integral se
// recorta para que ki·sumError no pase del ciclo util maximo (antes se recortaba
// sumError, en mm, contra el PWM maximo, y el tope no actuaba nunca) y, si la
// salida ya esta saturada y el error empujaria mas alla, la integracion de ese
// paso se deshace (anti-windup).
//******************************************************************************
struct PidController {
	KalmanFilter kf;
	PidConstants pidConst;
	const float samplingTime;
	const float minWorkCycleLimit;
	const float maxWorkCycleLimit;
	float sumError;
	float previousError;
	float error;
	float differentialError;

	PidController(KalmanFilter k, PidConstants p, float tiempo, float limiteMin, float limiteMax)
	    : kf(k), pidConst(p), sumError(0), previousError(0), error(0),
	      samplingTime(tiempo), minWorkCycleLimit(limiteMin), maxWorkCycleLimit(limiteMax) {}

	//**************************************************************************
	// Olvida la integral, el error anterior y el estado del filtro.
	//**************************************************************************
	void Reset() {
		sumError = 0;
		previousError = 0;
		kf.Reset();
	}

	//**************************************************************************
	// Calcula el PWM de un paso de control.
	//
	// @param reference Velocidad objetivo, en mm/s.
	// @param currentValue Velocidad medida, en mm/s.
	//
	// @return PWM con signo, recortado a +-maxWorkCycleLimit.
	//**************************************************************************
	int Calculate(const float reference, const float currentValue) {
		error = reference - currentValue;
		sumError += error * samplingTime;
		float integralLimit = (pidConst.ki > 0) ? maxWorkCycleLimit / pidConst.ki : 0;
		sumError = constrain(sumError, -integralLimit, integralLimit);
		float pidPwm = (pidConst.kp * error) + (pidConst.ki * sumError);
		differentialError = (abs(pidPwm) < minWorkCycleLimit) ? (error - previousError) / samplingTime : 0;
		pidPwm += pidConst.kd * differentialError;
		pidPwm = kf.Calculate(pidPwm);

		float constrainedPwm = constrain(pidPwm, -maxWorkCycleLimit, maxWorkCycleLimit);
		if (abs(constrainedPwm) >= maxWorkCycleLimit && abs(pidPwm) > abs(constrainedPwm)) {
			sumError -= error * samplingTime;
		}

		previousError = error;
		return static_cast<int>(constrainedPwm);
	}
};


//******************************************************************************
// Sesgos de giroscopo, acelerometro y magnetometro de la IMU.
//
// Se guardan en la NVS (namespace attabot-config) con SaveIMUBias y SetupIMU los
// restaura en cada arranque.
//******************************************************************************
struct BiasStore {
	int32_t biasGyroX  = 0;
	int32_t biasGyroY  = 0;
	int32_t biasGyroZ  = 0;
	int32_t biasAccelX = 0;
	int32_t biasAccelY = 0;
	int32_t biasAccelZ = 0;
	int32_t biasCPassX = 0;
	int32_t biasCPassY = 0;
	int32_t biasCPassZ = 0;

	//**************************************************************************
	// Dice si hay una calibracion guardada: alguno de los sesgos del giroscopo
	// es distinto de cero.
	//
	// @return true si la calibracion es utilizable.
	//**************************************************************************
	bool IsValid() const {
		return biasGyroX != 0 || biasGyroY != 0 || biasGyroZ != 0;
	}

	//**************************************************************************
	// Pone todos los sesgos en cero.
	//**************************************************************************
	void Clear() {
		biasGyroX  = 0;
		biasGyroY  = 0;
		biasGyroZ  = 0;
		biasAccelX = 0;
		biasAccelY = 0;
		biasAccelZ = 0;
		biasCPassX = 0;
		biasCPassY = 0;
		biasCPassZ = 0;
	}
};


// ============================================================================
// ENUMERACIONES
// ============================================================================

//******************************************************************************
// Estados de la maquina de estados del robot.
//******************************************************************************
enum RobotState {
	WAIT = 0,
	READ_INSTRUCTION,
	MOVE,
	TURN,
	STOP,
	REVERSE,
	RANDOM_WALK,
	MESSAGE_BASE,
	IDENTIFY_OBSTACLE,
	ACTIVE_EVASION,
	REQUEST_POSITION,
	RESUME_AFTER_EVASION,
	SEARCH_APPROACH
};


//******************************************************************************
// Estado de la busqueda de un objeto por color (SEARCH_OBJECT|color).
//
// El robot patrulla con RANDOM_WALK; al ver un obstaculo se acerca despacio,
// lee el color y, si coincide, avisa OBJECT_FOUND y se detiene; si no, evade y
// sigue patrullando. Con zona (x0,y0)-(x1,y1) solo son candidatos los
// obstaculos dentro de ella, y si el robot sale vuelve hacia su centro.
//******************************************************************************
struct SearchState {
	bool active = false;
	char targetColor[12] = "";
	unsigned long approachStart = 0;
	bool hasZone = false;
	float zoneX0 = 0, zoneY0 = 0, zoneX1 = 0, zoneY1 = 0;

	// Muestreo en dos urnas (SAMPLE): targetColor es la urna A y colorB la B.
	// Cada candidato leido se clasifica en A, B o ninguno, la busqueda no se
	// detiene al acertar, y las aproximaciones agotadas tambien se cuentan,
	// porque una muestra fallida es dato del costo de muestrear.
	bool sampling = false;
	char colorB[12] = "";
	uint16_t countA = 0, countB = 0, countNone = 0, countTimeout = 0;
	unsigned long sampleEndMs = 0;

	//**************************************************************************
	// @return true si el punto (x, y) cae dentro de la zona de busqueda.
	//**************************************************************************
	bool InZone(float x, float y) const {
		return x >= zoneX0 && x <= zoneX1 && y >= zoneY0 && y <= zoneY1;
	}

	//**************************************************************************
	// Termina la busqueda.
	//**************************************************************************
	void Reset() {
		active = false;
		targetColor[0] = '\0';
		approachStart = 0;
		hasZone = false;
		sampling = false;
		colorB[0] = '\0';
		countA = countB = countNone = countTimeout = 0;
		sampleEndMs = 0;
	}
};


//******************************************************************************
// Capa de decision colectiva sobre el muestreo en dos urnas (DECIDE).
//
// El robot alterna dos fases, como en el benchmark de Valentini et al. 2016:
// EXPLORAR (muestrea y estima la calidad q de su opinion = fraccion de sus
// muestras que dieron su color) y DIFUNDIR (anuncia su opinion por broadcast
// durante un tiempo exponencial de media proporcional a q, y escucha a los
// vecinos que tambien difunden). Al terminar de difundir aplica la regla:
// DMVD copia a un vecino al azar, DMMD toma la mayoria (con la suya; empate =
// se queda) y DC copia a un vecino al azar solo si ese anuncio mejor calidad.
// La opinion es 0 = urna A (search.targetColor) o 1 = urna B (search.colorB).
//******************************************************************************
enum DecisionRule : uint8_t { RULE_DMVD = 0, RULE_DMMD = 1, RULE_DC = 2 };

struct NeighborOpinion {
	int id = -1;
	uint8_t opinion = 0;
	float quality = 0;
};

struct DecisionState {
	static const int maxNeighbors = 12;

	bool active = false;
	DecisionRule rule = RULE_DMVD;
	uint8_t opinion = 0;
	bool disseminating = false;
	// Fin de la difusion, o tope de la exploracion si no junta las muestras.
	unsigned long phaseEndMs = 0;
	unsigned long lastBroadcastMs = 0;
	// Muestras de la exploracion en curso, por urna.
	uint16_t explA = 0, explB = 0;
	float quality = 0;
	uint16_t rounds = 0, switches = 0;
	NeighborOpinion heard[maxNeighbors];
	int heardCount = 0;

	//**************************************************************************
	// Guarda la ultima opinion oida de un vecino; una por vecino.
	//**************************************************************************
	void Hear(int id, uint8_t op, float q) {
		for (int i = 0; i < heardCount; i++) {
			if (heard[i].id == id) {
				heard[i].opinion = op;
				heard[i].quality = q;
				return;
			}
		}
		if (heardCount < maxNeighbors) {
			heard[heardCount].id = id;
			heard[heardCount].opinion = op;
			heard[heardCount].quality = q;
			heardCount++;
		}
	}

	//**************************************************************************
	// Termina la decision.
	//**************************************************************************
	void Reset() {
		active = false;
		rule = RULE_DMVD;
		opinion = 0;
		disseminating = false;
		phaseEndMs = lastBroadcastMs = 0;
		explA = explB = 0;
		quality = 0;
		rounds = switches = 0;
		heardCount = 0;
	}
};


// ============================================================================
// ESTRUCTURAS DE CONTROL Y NAVEGACIÓN
// ============================================================================

//******************************************************************************
// Calcula la distancia euclidiana entre dos puntos.
//
// @param x1 Coordenada x del primer punto.
// @param y1 Coordenada y del primer punto.
// @param x2 Coordenada x del segundo punto.
// @param y2 Coordenada y del segundo punto.
//
// @return La distancia, en las mismas unidades.
//******************************************************************************
inline float CalculateDistance(float x1, float y1, float x2, float y2) {
	float dx = x2 - x1;
	float dy = y2 - y1;
	return sqrt(dx * dx + dy * dy);
}

//******************************************************************************
// Lo que faltaba de una instruccion que un obstaculo interrumpio, para
// retomarla despues de la evasion.
//******************************************************************************
struct InterruptionContext {
	bool wasInterrupted = false;
	RobotState previousState = WAIT;
	float remainingValue = 0;
	int leftPulsesBeforeStop = 0;
	int rightPulsesBeforeStop = 0;

	//**************************************************************************
	// Olvida la instruccion interrumpida.
	//**************************************************************************
	void Clear() {
		wasInterrupted = false;
		previousState = WAIT;
		remainingValue = 0;
		leftPulsesBeforeStop = 0;
		rightPulsesBeforeStop = 0;
	}
};


//******************************************************************************
// Cuenta las evasiones seguidas para detectar que el robot quedo trabado.
//
// Si ocurren maxConsecutiveEvasions evasiones sin que pasen evasionResetTime
// entre una y otra, pide el escape de deadlock (ShouldRetreat).
//******************************************************************************
struct EvasionTracker {
	int consecutiveEvasions = 0;
	unsigned long lastEvasionTime = 0;
	const int maxConsecutiveEvasions = 3;
	const unsigned long evasionResetTime = 5000;
	bool forceRetreat = false;

	//**************************************************************************
	// Anota una evasion; si la anterior fue hace mucho, empieza a contar de
	// nuevo.
	//**************************************************************************
	void RecordEvasion() {
		unsigned long now = millis();

		if (now - lastEvasionTime > evasionResetTime) {
			consecutiveEvasions = 0;
		}

		consecutiveEvasions++;
		lastEvasionTime = now;

		if (consecutiveEvasions >= maxConsecutiveEvasions) {
			forceRetreat = true;
		}
	}

	//**************************************************************************
	// Vuelve a cero la cuenta y el pedido de escape.
	//**************************************************************************
	void Reset() {
		consecutiveEvasions = 0;
		forceRetreat = false;
		lastEvasionTime = millis();
	}

	//**************************************************************************
	// @return true si hay que hacer el escape de deadlock.
	//**************************************************************************
	bool ShouldRetreat() {
		return forceRetreat;
	}
};


//******************************************************************************
// Estado de la congregacion, la formacion y MEET.
//
// El pedido de pose a la Base se da por perdido tras requestTimeout: la
// respuesta llega en unos 30 ms o no llega, y esperar mas solo deja al robot
// quieto. El slot (slotX, slotY) es la etapa final; antes se pasa por un
// waypoint de aproximacion (stagingDone indica que ya se llego a el). El angulo
// del slot se fija una sola vez (slotAngleSet) para que no salte de lado en
// camino, y con un solo seguidor solo cuando hay una pose propia posterior al
// comando (poseFresh), porque sale del rumbo lider→robot. formationShape vacia
// o "circulo" es la congregacion en anillo; "linea" y "cuna" son formaciones, y
// formationAxis gira la fila.
//******************************************************************************
struct CongregationState {
	String leaderID = "-1";
	bool isLeader = false;
	bool positionReceived = false;
	bool hasGlobalTarget = false;
	float globalTargetX = 0;
	float globalTargetY = 0;
	unsigned long lastRequestTime = 0;
	bool waitingForResponse = false;
	const unsigned long requestTimeout = 1500;
	int followerIndex = 0;
	int totalFollowers = 1;
	float parkingDist = 300;
	float slotX = 0, slotY = 0;
	bool stagingDone = false;
	float slotAngle = 0;
	float slotRadius = 300;
	bool slotAngleSet = false;
	bool poseFresh = false;
	String formationShape = "";
	float  formationAxis  = 0;

	//**************************************************************************
	// Termina la congregacion y vuelve todo a su valor inicial.
	//**************************************************************************
	void Reset() {
		leaderID = "-1";
		isLeader = false;
		positionReceived = false;
		hasGlobalTarget = false;
		globalTargetX = 0;
		globalTargetY = 0;
		lastRequestTime = 0;
		waitingForResponse = false;
		followerIndex = 0;
		totalFollowers = 1;
		slotX = 0;
		slotY = 0;
		stagingDone = false;
		slotAngle = 0;
		slotRadius = 300;
		slotAngleSet = false;
		poseFresh = false;
		formationShape = "";
		formationAxis  = 0;
	}

	//**************************************************************************
	// @return true si hay una congregacion en curso.
	//**************************************************************************
	bool IsActive() {
		return leaderID != "-1";
	}

	//**************************************************************************
	// @return true si se espera una pose y ya paso requestTimeout.
	//**************************************************************************
	bool HasTimedOut() {
		return waitingForResponse && (millis() - lastRequestTime > requestTimeout);
	}

	//**************************************************************************
	// Anota que se pidio una pose a la Base.
	//**************************************************************************
	void StartRequest() {
		lastRequestTime = millis();
		waitingForResponse = true;
	}

	//**************************************************************************
	// Da por cerrado el pedido de pose en curso.
	//**************************************************************************
	void CompleteRequest() {
		waitingForResponse = false;
		lastRequestTime = 0;
	}
};


//******************************************************************************
// Estado de la dispersion del enjambre (DISPERSE|mm) y lista de vecinos.
//
// Cada robot se aleja de sus vecinos hasta tener al mas cercano a target mm
// (target 0 = inactivo); ver MaybeDisperseHop. La distancia al vecino mas
// cercano se filtra con la mediana de las ultimas dminWindow lecturas, para que
// el temblor de la camara no confirme ni cancele la llegada. La lista de vecinos
// del ultimo NEIGHBOR_POSITIONS la usa tambien MEET; la pose propia de ese mismo
// mensaje se guarda aparte (selfX, selfY) porque el reparto de slots tiene que
// correrse sobre el MISMO barrido en todos los robots.
//
// maxNeighbors = 11 admite enjambres de hasta 12 robots. Si el enjambre es mas
// grande, cada robot conserva vecinos distintos y el reparto de MEET deja de
// coincidir entre ellos, sin ningun aviso.
//******************************************************************************
struct DisperseState {
	static const int maxNeighbors = 11;
	static const int dminWindow = 3;
	float target  = 0;
	bool  settled = false;
	int   blocked = 0;
	float dminHist[dminWindow] = {0, 0, 0};
	int   dminIdx = 0;
	int   dminCount = 0;
	String nId[maxNeighbors];
	float  nX[maxNeighbors];
	float  nY[maxNeighbors];
	int    nCount = 0;
	float  selfX = 0, selfY = 0;
	bool   selfSeen = false;

	//**************************************************************************
	// @return true si hay una dispersion en curso.
	//**************************************************************************
	bool IsActive() {
		return target > 0;
	}

	//**************************************************************************
	// Termina la dispersion y olvida vecinos y lecturas.
	//**************************************************************************
	void Reset() {
		target = 0;
		settled = false;
		blocked = 0;
		dminIdx = 0;
		dminCount = 0;
		nCount = 0;
		selfSeen = false;
	}

	//**************************************************************************
	// Agrega una lectura de distancia al vecino mas cercano y devuelve la
	// mediana de las ultimas dminWindow.
	//
	// Con menos lecturas devuelve la unica o, con dos, la mayor, igual que la
	// replica de la simulacion.
	//
	// @param dmin Distancia al vecino mas cercano, en mm.
	//
	// @return La distancia filtrada, en mm.
	//**************************************************************************
	float SmoothDmin(float dmin) {
		dminHist[dminIdx] = dmin;
		dminIdx = (dminIdx + 1) % dminWindow;
		if (dminCount < dminWindow) {
			dminCount++;
		}
		float v[dminWindow] = { dminHist[0], dminHist[1], dminHist[2] };
		for (int i = 1; i < dminCount; i++) {
			float key = v[i];
			int j = i - 1;
			while (j >= 0 && v[j] > key) {
				v[j + 1] = v[j];
				j--;
			}
			v[j + 1] = key;
		}
		return v[dminCount / 2];
	}
};


//******************************************************************************
// Estado de los tres sensores de obstaculo.
//
// obstacleSensors es el patron de ocupacion izquierda-centro-derecha en tres
// bits. robotDetected y fromRobotID dicen si un companero contesto que el
// obstaculo es el.
//******************************************************************************
struct ObstacleState {
	bool leftObstacle = false;
	bool centralObstacle = false;
	bool rightObstacle = false;
	bool robotDetected = false;
	String fromRobotID = "";
	int obstacleSensors = 0;

	//**************************************************************************
	// Da todos los sensores por libres.
	//**************************************************************************
	void Clear() {
		leftObstacle = false;
		centralObstacle = false;
		rightObstacle = false;
		robotDetected = false;
		fromRobotID = "";
		obstacleSensors = 0;
	}

	//**************************************************************************
	// @return true si algun sensor ve un obstaculo.
	//**************************************************************************
	bool HasAnyObstacle() {
		return leftObstacle || centralObstacle || rightObstacle;
	}

	//**************************************************************************
	// Arma obstacleSensors a partir de los tres sensores.
	//**************************************************************************
	void UpdateBitmap() {
		obstacleSensors = (leftObstacle << 2) | (centralObstacle << 1) | rightObstacle;
	}

	//**************************************************************************
	// @return true si el obstaculo esta al frente: el sensor central o los dos
	//         laterales a la vez.
	//**************************************************************************
	bool IsFrontalObstacle() {
		return centralObstacle || (leftObstacle && rightObstacle);
	}

	//**************************************************************************
	// @return El patron de ocupacion en texto, para los mensajes de depuracion.
	//**************************************************************************
	String GetObstaclePattern() {
		if (obstacleSensors == 0b100) {
			return "LEFT";
		}
		if (obstacleSensors == 0b010) {
			return "CENTER";
		}
		if (obstacleSensors == 0b001) {
			return "RIGHT";
		}
		if (obstacleSensors == 0b110) {
			return "LEFT+CENTER";
		}
		if (obstacleSensors == 0b011) {
			return "CENTER+RIGHT";
		}
		if (obstacleSensors == 0b111) {
			return "ALL";
		}
		return "NONE";
	}
};


//******************************************************************************
// Contadores de encoder y velocidades de las ruedas.
//
// leftPulseCount y rightPulseCount son del lazo de control y se ponen en cero
// entre instrucciones. odoLeft y odoRight son los MISMOS pulsos acumulados desde
// el arranque, que nadie resetea: los usa el EKF, que no puede perder lo que se
// movio entre un reset y otro ni lo que se mueve con PWM crudo fuera del lazo.
// Con 32 bits alcanzan para unos 500 km.
//******************************************************************************
struct MovementMetrics {
	volatile int leftPulseCount = 0;
	volatile int rightPulseCount = 0;
	volatile long odoLeft = 0;
	volatile long odoRight = 0;
	int pastLeftPulseCount = 0;
	int pastRightPulseCount = 0;
	float currentLeftSpeed = 0.0;
	float currentRightSpeed = 0.0;
	float leftSpeedRef = 0.0;
	float rightSpeedRef = 0.0;
	unsigned long previousMillis = 0;
	unsigned long steadyStatePreviousMillis = 0;

	//**************************************************************************
	// Pone en cero los contadores y velocidades del lazo de control (no los de
	// odometria).
	//**************************************************************************
	void Reset() {
		leftPulseCount = 0;
		rightPulseCount = 0;
		pastLeftPulseCount = 0;
		pastRightPulseCount = 0;
		currentLeftSpeed = 0.0;
		currentRightSpeed = 0.0;
		leftSpeedRef = 0.0;
		rightSpeedRef = 0.0;
	}
};


//******************************************************************************
// Control no bloqueante del LED WS2812 de estado: apagado, color fijo o
// parpadeo.
//
// Los metodos solo cambian el modo; Update(), que se llama en cada vuelta de
// loop(), es la que escribe en el LED.
//******************************************************************************
struct LedController {
	enum State { OFF, SOLID, BLINKING };
	State currentState = OFF;
	uint8_t red = 0, green = 0, blue = 0, brightness = 0;
	unsigned long lastUpdate = 0, interval = 500;
	bool blinkState = false;

	//**************************************************************************
	// Pone el LED en un color fijo.
	//
	// @param r Rojo, 0-255.
	// @param g Verde, 0-255.
	// @param b Azul, 0-255.
	// @param bright Brillo, 0-255.
	//**************************************************************************
	void SetSolid(uint8_t r, uint8_t g, uint8_t b, uint8_t bright = 255) {
		red = r;
		green = g;
		blue = b;
		brightness = bright;
		currentState = SOLID;
	}

	//**************************************************************************
	// Pone el LED a parpadear en un color.
	//
	// @param r Rojo, 0-255.
	// @param g Verde, 0-255.
	// @param b Azul, 0-255.
	// @param bright Brillo, 0-255.
	// @param intervalMs Medio periodo del parpadeo, en ms.
	//**************************************************************************
	void SetBlink(uint8_t r, uint8_t g, uint8_t b, uint8_t bright = 255, unsigned long intervalMs = 250) {
		red = r;
		green = g;
		blue = b;
		brightness = bright;
		interval = intervalMs;
		currentState = BLINKING;
		lastUpdate = 0;
	}

	//**************************************************************************
	// Apaga el LED.
	//**************************************************************************
	void SetOff() {
		currentState = OFF;
	}


	void Update();
};


// ============================================================================
// FUNCIONES AUXILIARES INLINE
// ============================================================================

//******************************************************************************
// Lleva un angulo al rango [-180, 180].
//
// @param angle Angulo en grados.
//
// @return El mismo angulo, dentro del rango.
//******************************************************************************
inline float NormalizeAngle(float angle) {
	while (angle > 180) {
		angle -= 360;
	}
	while (angle < -180) {
		angle += 360;
	}
	return angle;
}


//******************************************************************************
// Estado del navegador reactivo, que sirve a GT, a la congregacion y a las
// formaciones.
//
// En cada paso (ReactiveNavStep) apunta al objetivo, lo sesga si los IR ven un
// obstaculo, encola TURN+WAIT+MOVE+WAIT+REQUEST_POSITION y espera la pose nueva
// para repetir. El objetivo puede ser fijo (GT) o moverse (el slot de una
// congregacion con el lider en movimiento). pendingInit marca el tiempo entre el
// comando y la primera pose. Los parametros se ajustan con NAV_CONFIG:
// realignThreshold tiene que quedar por encima del ruido angular del ArUco
// (sigma de unos 4 grados), o el robot gira por ruido; goalDeadband evita
// re-apuntar cada vez que el ruido de la pose del lider corre el goal unos mm.
// Pasado maxNavTime la navegacion se abandona.
//******************************************************************************
struct ReactiveNav {
	bool  isActive    = false;
	bool  pendingInit = false;
	float goalX = 0, goalY = 0;

	float arrivalThreshold  = 50;
	float segmentDistance   = 250;
	float avoidSegment      = 120;
	float avoidFrontAngle   = 90.0f;
	float avoidSideAngle    = 35.0f;
	float realignThreshold  = 12.0f;
	float goalDeadband      = 40.0f;

	unsigned long startTime = 0;
	const unsigned long maxNavTime = 180000;

	//**************************************************************************
	// Arranca la navegacion hacia un objetivo.
	//
	// @param gx Coordenada x del objetivo, en mm.
	// @param gy Coordenada y del objetivo, en mm.
	//**************************************************************************
	void Start(float gx, float gy) {
		goalX = gx;
		goalY = gy;
		isActive    = true;
		pendingInit = false;
		startTime   = millis();
	}

	//**************************************************************************
	// Termina la navegacion.
	//**************************************************************************
	void Reset() {
		isActive    = false;
		pendingInit = false;
		goalX = 0;
		goalY = 0;
	}

	//**************************************************************************
	// @param x Posicion x actual, en mm.
	// @param y Posicion y actual, en mm.
	//
	// @return true si el robot esta a menos de arrivalThreshold del objetivo.
	//**************************************************************************
	bool HasReached(float x, float y) const {
		return CalculateDistance(x, y, goalX, goalY) < arrivalThreshold;
	}

	//**************************************************************************
	// @return true si la navegacion lleva mas de maxNavTime.
	//**************************************************************************
	bool HasTimedOut() const {
		return (millis() - startTime) > maxNavTime;
	}
};


// ============================================================================
// EKF
// ============================================================================

//******************************************************************************
// Multiplica dos matrices de 3x3.
//
// @param A Primer factor.
// @param B Segundo factor.
// @param R Devuelve A·B.
//******************************************************************************
static inline void Mat3Mult(const float A[3][3], const float B[3][3], float R[3][3]) {
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			R[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
		}
	}
}

//******************************************************************************
// Invierte una matriz de 3x3 por cofactores.
//
// Si la matriz es singular o el resultado no es finito devuelve false en vez de
// dividir por cero: un determinante degenerado metia NaN en la covarianza y el
// filtro quedaba muerto para siempre.
//
// @param A Matriz a invertir.
// @param R Devuelve la inversa.
//
// @return true si la inversa es valida.
//******************************************************************************
static inline bool Mat3Inverse(const float A[3][3], float R[3][3]) {
	const float singularDeterminant = 1e-9f;
	float a = A[0][0], b = A[0][1], c = A[0][2];
	float d = A[1][0], e = A[1][1], f = A[1][2];
	float g = A[2][0], h = A[2][1], i = A[2][2];
	float det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
	if (!isfinite(det) || fabsf(det) < singularDeterminant) {
		return false;
	}
	R[0][0] = (e * i - f * h) / det;
	R[0][1] = (c * h - b * i) / det;
	R[0][2] = (b * f - c * e) / det;
	R[1][0] = (f * g - d * i) / det;
	R[1][1] = (a * i - c * g) / det;
	R[1][2] = (c * d - a * f) / det;
	R[2][0] = (d * h - e * g) / det;
	R[2][1] = (b * g - a * h) / det;
	R[2][2] = (a * e - b * d) / det;
	for (int r = 0; r < 3; r++) {
		for (int cc = 0; cc < 3; cc++) {
			if (!isfinite(R[r][cc])) {
				return false;
			}
		}
	}
	return true;
}

//******************************************************************************
// EKF del robot: estado [x, y, θ] en el marco de la camara.
//
// Es la pose de respaldo: mientras la camara conteste manda el ArUco, y cuando
// deja de contestar la navegacion sigue con esta estimacion (BLIND_NAV) en vez
// de quedarse quieta. Predict propaga con la odometria en cada lectura de la
// IMU; UpdateAruco corrige con cada pose de la camara. θ se guarda en
// radianes; los grados son solo para entrar y salir.
//
// R es el temblor del ArUco medido con el robot quieto. Los valores atipicos no
// se cubren inflando R sino con el gate de Mahalanobis de UpdateAruco.
//
// Q crece con lo que el robot HIZO desde la ultima correccion (distancia, giro
// y tiempo), no con la cantidad de llamadas: si se sumara un termino fijo por
// paso, el filtro seria mas confiado cuanto mas rapido corriera el lazo. El
// termino por grado no es el error del gyro sino la traslacion que el filtro no
// ve al girar (en un giro el promedio de encoders da ~0). Los coeficientes se
// calibraron para que el error real quede dentro de 2 sigma en el 95% de los
// huecos de camara; hay que re-medirlos con analyze_logs.py --ekf despues de
// tocar la odometria, la calibracion de PPR o yawScale, o el lazo de motores.
//
// Una correccion cuya innovacion no cabe en la incertidumbre (distancia de
// Mahalanobis mayor que gateChi2, 3 grados de libertad) se descarta como error
// de lectura; pero tras maxGateRejects seguidas el que esta mal es el filtro y
// se re-ancla a la camara.
//******************************************************************************
struct EKFState {
	bool initialized = false;
	float x = 0, y = 0;
	float th = 0;
	float P[3][3] = {{0}};

	static constexpr float rPosSigmaMm = 8.0f;
	static constexpr float rAngSigmaDeg = 4.0f;

	static constexpr float qPosPerMm = 0.7f;
	static constexpr float qPosPerDeg = 1.5f;
	static constexpr float qPosPerSqrtS = 15.0f;
	static constexpr float qAngPerDeg = 0.15f;
	static constexpr float qAngPerMm = 0.08f;
	static constexpr float qAngPerSqrtS = 6.0f;

	float accDist = 0, accTurn = 0, accTime = 0;

	static constexpr float gateChi2 = 25.0f;
	static constexpr int   maxGateRejects = 3;
	int gateRejects = 0;

	//**************************************************************************
	// Lleva un angulo en radianes al rango [-π, π].
	//
	// @param a Angulo en radianes.
	//
	// @return El mismo angulo, dentro del rango.
	//**************************************************************************
	static float WrapRad(float a) {
		while (a >  PI) {
			a -= 2.0f * PI;
		}
		while (a < -PI) {
			a += 2.0f * PI;
		}
		return a;
	}

	//**************************************************************************
	// Des-ancla el filtro: la proxima correccion lo re-inicializa.
	//
	// Hace falta porque Predict sigue integrando odometria sin correcciones
	// (entre comandos, en evasiones, con la navegacion parada) y esa deriva se
	// acumulaba de una sesion a otra.
	//**************************************************************************
	void Reset() {
		initialized = false;
		gateRejects = 0;
		ClearAccum();
	}

	//**************************************************************************
	// Varianza de posicion acumulada por un recorrido.
	//
	// Predict la evalua antes y despues de cada paso y suma la diferencia, asi
	// el resultado depende del recorrido y no de en cuantos pasos se lo partio.
	//
	// @param dist Distancia recorrida, en mm.
	// @param turn Giro, en grados.
	// @param secs Tiempo, en segundos.
	//
	// @return Varianza de posicion, en mm².
	//**************************************************************************
	static float VarPos(float dist, float turn, float secs) {
		float a = qPosPerMm * dist, b = qPosPerDeg * turn;
		return a * a + b * b + qPosPerSqrtS * qPosPerSqrtS * secs;
	}

	//**************************************************************************
	// Varianza de rumbo acumulada por un recorrido (ver VarPos).
	//
	// @param dist Distancia recorrida, en mm.
	// @param turn Giro, en grados.
	// @param secs Tiempo, en segundos.
	//
	// @return Varianza de rumbo, en rad².
	//**************************************************************************
	static float VarAng(float dist, float turn, float secs) {
		float a = (qAngPerDeg * turn) * DEG_TO_RAD;
		float b = (qAngPerMm * dist) * DEG_TO_RAD;
		float c = qAngPerSqrtS * DEG_TO_RAD;
		return a * a + b * b + c * c * secs;
	}

	//**************************************************************************
	// Vuelve a cero lo recorrido desde la ultima correccion.
	//**************************************************************************
	void ClearAccum() {
		accDist = accTurn = accTime = 0.0f;
	}

	//**************************************************************************
	// Inicializa el filtro en una pose, con la incertidumbre de una lectura de
	// la camara.
	//
	// La varianza de posicion se reparte entre los dos ejes porque PosSigma los
	// suma: asi, recien corregido, informa rPosSigmaMm.
	//
	// @param px Posicion x, en mm.
	// @param py Posicion y, en mm.
	// @param angleDeg Rumbo, en grados.
	//**************************************************************************
	void Init(float px, float py, float angleDeg) {
		x = px;
		y = py;
		th = WrapRad(angleDeg * DEG_TO_RAD);
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				P[i][j] = 0;
			}
		}
		P[0][0] = P[1][1] = rPosSigmaMm * rPosSigmaMm * 0.5f;
		P[2][2] = (rAngSigmaDeg * DEG_TO_RAD) * (rAngSigmaDeg * DEG_TO_RAD);
		initialized = true;
		gateRejects = 0;
		ClearAccum();
	}

	//**************************************************************************
	// Propaga el filtro un paso con la odometria.
	//
	// El aumento de Q se reparte mitad a cada eje, porque PosSigma es la sigma
	// radial, la que se compara contra un error medido con hypot.
	//
	// @param d Avance, en mm; negativo al retroceder.
	// @param dthDeg Giro medido por el gyro (ya escalado con yawScale), en grados.
	// @param dtS Tiempo desde la llamada anterior, en segundos.
	//**************************************************************************
	void Predict(float d, float dthDeg, float dtS) {
		if (!initialized) {
			return;
		}
		float dth = dthDeg * DEG_TO_RAD;
		float c = cosf(th), s = sinf(th);
		x += d * c;
		y += d * s;
		th = WrapRad(th + dth);

		float F[3][3] = {{1, 0, -d * s}, {0, 1, d * c}, {0, 0, 1}};
		float Ft[3][3] = {{1, 0, 0}, {0, 1, 0}, {-d * s, d * c, 1}};
		float FP[3][3], FPFt[3][3];
		Mat3Mult(F, P, FP);
		Mat3Mult(FP, Ft, FPFt);
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				P[i][j] = FPFt[i][j];
			}
		}

		float pos0 = VarPos(accDist, accTurn, accTime);
		float ang0 = VarAng(accDist, accTurn, accTime);
		accDist += fabsf(d);
		accTurn += fabsf(dthDeg);
		accTime += (dtS > 0.0f ? dtS : 0.0f);
		float dPos = VarPos(accDist, accTurn, accTime) - pos0;
		float dAng = VarAng(accDist, accTurn, accTime) - ang0;

		P[0][0] += 0.5f * dPos;
		P[1][1] += 0.5f * dPos;
		P[2][2] += dAng;
	}

	//**************************************************************************
	// Corrige el filtro con una pose de la camara.
	//
	// Sin inicializar, o si el filtro no esta sano, se inicializa en esa pose.
	// Pasa por el gate de Mahalanobis y, si se acepta, aplica la ganancia de
	// Kalman (H es la identidad, asi que K = P·S⁻¹). La covarianza nueva se
	// simetriza, porque (I-K)·P en float acumula asimetria y es la que termina en
	// determinantes degenerados. Una correccion aceptada pone en cero lo
	// recorrido a ciegas.
	//
	// @param zx Posicion x medida, en mm.
	// @param zy Posicion y medida, en mm.
	// @param zthDeg Rumbo medido, en grados.
	//
	// @return La innovacion de posicion, en mm: cuanto se habia alejado la
	//         prediccion de la medicion.
	//**************************************************************************
	float UpdateAruco(float zx, float zy, float zthDeg) {
		if (!initialized || !IsHealthy()) {
			Init(zx, zy, zthDeg);
			return 0.0f;
		}
		float nu[3] = {zx - x, zy - y, WrapRad(zthDeg * DEG_TO_RAD - th)};
		float innov = sqrtf(nu[0] * nu[0] + nu[1] * nu[1]);
		float S[3][3];
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				S[i][j] = P[i][j];
			}
		}
		S[0][0] += rPosSigmaMm * rPosSigmaMm;
		S[1][1] += rPosSigmaMm * rPosSigmaMm;
		S[2][2] += (rAngSigmaDeg * DEG_TO_RAD) * (rAngSigmaDeg * DEG_TO_RAD);

		float Sinv[3][3], K[3][3];
		if (!Mat3Inverse(S, Sinv)) {
			Init(zx, zy, zthDeg);
			return innov;
		}

		float md2 = 0.0f;
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				md2 += nu[i] * Sinv[i][j] * nu[j];
			}
		}
		if (md2 > gateChi2) {
			gateRejects++;
			if (gateRejects < maxGateRejects) {
				return innov;
			}
			Init(zx, zy, zthDeg);
			return innov;
		}
		gateRejects = 0;

		Mat3Mult(P, Sinv, K);

		x  += K[0][0] * nu[0] + K[0][1] * nu[1] + K[0][2] * nu[2];
		y  += K[1][0] * nu[0] + K[1][1] * nu[1] + K[1][2] * nu[2];
		th  = WrapRad(th + K[2][0] * nu[0] + K[2][1] * nu[1] + K[2][2] * nu[2]);

		float IK[3][3], newP[3][3];
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				IK[i][j] = (i == j ? 1.0f : 0.0f) - K[i][j];
			}
		}
		Mat3Mult(IK, P, newP);
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				P[i][j] = 0.5f * (newP[i][j] + newP[j][i]);
			}
		}

		ClearAccum();

		if (!IsHealthy()) {
			Init(zx, zy, zthDeg);
		}
		return innov;
	}

	//**************************************************************************
	// Dice si el estado sirve para navegar: sin NaN ni infinitos y con una
	// covarianza que no se disparo.
	//
	// Hay que preguntarlo antes de usar la pose a ciegas: un EKF enfermo manda al
	// robot a cualquier lado con toda confianza.
	//
	// @return true si el filtro esta sano.
	//**************************************************************************
	bool IsHealthy() const {
		if (!isfinite(x) || !isfinite(y) || !isfinite(th)) {
			return false;
		}
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				if (!isfinite(P[i][j])) {
					return false;
				}
			}
		}
		return P[0][0] >= 0.0f && P[1][1] >= 0.0f && P[2][2] >= 0.0f;
	}

	//**************************************************************************
	// @return La desviacion estandar de la posicion estimada, en mm: cuanto se
	//         le puede confiar la navegacion mientras la camara no contesta.
	//**************************************************************************
	float PosSigma() const {
		float v = P[0][0] + P[1][1];
		return (v > 0.0f && isfinite(v)) ? sqrtf(v) : 0.0f;
	}

	//**************************************************************************
	// @return El rumbo estimado, en grados de 0 a 360.
	//**************************************************************************
	float AngleDeg() const {
		float deg = th * RAD_TO_DEG;
		while (deg < 0) {
			deg += 360.0f;
		}
		return deg;
	}
};

#endif // UTILS_H
