// Protocolo con la Base: envio de mensajes y despacho de los comandos UDP.
//
// ReadUdpPackets() es el punto de entrada: parsea el datagrama, separa el
// comando de sus argumentos y ejecuta. Todo lo que la Base puede pedirle al
// robot entra por aca. Cada handler recibe el comando ya partido: arguments[0]
// es el nombre y arguments[1..5] los argumentos, vacios si no vinieron.
//
// Arduino concatena todos los .ino de la carpeta en una sola unidad de
// traduccion — primero AttaBot.ino, despues el resto en orden alfabetico — asi
// que las constantes, las variables globales y las declaraciones forward viven
// en AttaBot.ino y desde aca se ven directo, sin extern ni cabeceras.

// ============================================================================
// FUNCIONES DE COMUNICACIÓN
// ============================================================================

//******************************************************************************
// Manda un datagrama UDP al host indicado, en el puerto del protocolo.
//
// Si el comando que se esta atendiendo llego por la consola serie, repite el
// mensaje por serie.
//
// @param host Direccion IP de destino.
// @param message Texto a mandar.
//******************************************************************************
void SendMessage(IPAddress host, const char *message) {
#ifdef DebugSerial
	if (serialReply) {
		Serial.println(message);
	}
#endif
	udp.beginPacket(host, localPort);
	udp.write(reinterpret_cast<const uint8_t *>(message), strlen(message));
	udp.endPacket();
}

//******************************************************************************
// printf de depuracion: siempre por serie y, con el modo debug activo, tambien
// a la Base.
//
// El modo se prende con CONFIG|DEBUG|n, asi que las trazas se activan sin
// reflashear.
//
// @param format Formato estilo printf, seguido de sus argumentos.
//******************************************************************************
void MessageDebugf(const char *format, ...) {
	char buffer[200];
	va_list args;
	va_start(args, format);
	vsnprintf(buffer, sizeof(buffer), format, args);
	va_end(args);

	DebugSerialPrintln(buffer);
	if (debugUdp != 0) {
		SendMessage(robots["Base"], buffer);
	}

	debugCounter++;
}

//******************************************************************************
// Difunde CHECK_OBSTACLE con la pose propia y los sensores que dispararon.
//
// Los companeros comparan esa pose con la suya para saber si el obstaculo es
// otro robot (IsRobotObstacle) y, si lo es, contestan OBSTACLE_DETECTED.
//******************************************************************************
void SendPose() {
	obstacles.robotDetected = false;
	const char *message = "CHECK_OBSTACLE|%d|%.1f|%.1f|%.1f";
	char buffer[40];
	snprintf(buffer, sizeof(buffer), message, obstacles.obstacleSensors,
	         robotPose.x, robotPose.y, robotPose.angle);
	SendMessage(robots["Broadcast"], buffer);
	movement.previousMillis = millis();
}

//******************************************************************************
// Parte un mensaje del protocolo por su delimitador.
//
// Devuelve siempre seis campos, con vacios al final si vinieron menos, para que
// los handlers lean argumentos opcionales sin chequear la cantidad.
//
// @param command Mensaje completo.
// @param delimiter Caracter separador ('|' en el protocolo).
//
// @return Los seis campos.
//******************************************************************************
std::array<String, 6> SeparateCommand(const String &command, char delimiter) {
	std::array<String, 6> results;
	int startIndex = 0;
	int endIndex;
	int count = 0;

	while (count < results.size()) {
		endIndex = command.indexOf(delimiter, startIndex);
		if (endIndex == -1) {
			results[count] = command.substring(startIndex);
			break;
		} else {
			results[count] = command.substring(startIndex, endIndex);
			startIndex = endIndex + 1;
		}
		count++;
	}

	return results;
}

// ============================================================================
// HANDLERS DE COMANDOS
// ============================================================================

//******************************************************************************
// CONFIG: registro del robot en la sesion.
//
//   CONFIG|START|<broadcast>  toma como Base a quien lo manda y reinicia todo el
//                             estado de navegacion y enjambre de sesiones
//                             anteriores (un robot que quedo de lider seguiria
//                             difundiendo su pose en la sesion nueva).
//   CONFIG|SAVE|<nombre>      anota la IP de otro robot.
//   CONFIG|ROBOTS             lista por serie los robots conocidos.
//   CONFIG|DEBUG|<n>          prende (n != 0) o apaga las trazas a la Base.
//   CONFIG|<id>               fija el id propio y lo anuncia a los demas.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleConfig(const std::array<String, 6> &arguments) {
	if (arguments[1] == "START") {
		robots["Base"] = udp.remoteIP();
		IPAddress ipAddress;
		ipAddress.fromString(arguments[2]);
		robots["Broadcast"] = ipAddress;
		instructionList.clear();
		isEvading = false;
		obstacles.Clear();
		congregation.Reset();
		disperse.Reset();
		nav.Reset();
		// Una busqueda de la sesion anterior seguia viva y se comia los
		// comandos de la nueva (lab 30-10).
		if (search.active && frontSensorInitialized) {
			frontSensor.enableColor(false);
		}
		search.Reset();
		decision.Reset();
		ekf.Reset();
		blindNavSteps = 0;
		state = STOP;
		SendMessage(robots["Base"], "CONFIG|RECEIVED");
		debugUdp = 0;
		countMessages = 0;

	} else if (arguments[1] == "SAVE") {
		robots[arguments[2]] = udp.remoteIP();

	} else if (arguments[1] == "ROBOTS") {
		for (const auto &pair : robots) {
			DebugSerialPrintf("Nombre: %s, IP: %s\n", pair.first.c_str(),
			                  pair.second.toString().c_str());
		}

	} else if (arguments[1] == "DEBUG") {
		debugUdp = arguments[2].toInt();
		SendMessage(robots["Base"], debugUdp != 0 ? "Modo debug activado"
		                                          : "Modo debug desactivado");

	} else {
		robotID = arguments[1];
		char buffer[50];
		snprintf(buffer, sizeof(buffer), "CONFIG|SAVE|%s", robotID.c_str());
		SendMessage(robots["Broadcast"], buffer);
	}
}

//******************************************************************************
// Encola una instruccion de movimiento: MOVE|mm, TURN|grados, WAIT|s,
// RANDOMW|s o MESSAGE_BASE|n.
//
// @param arguments Comando partido.
// @param command Nombre del comando.
//******************************************************************************
void HandleMovementCommand(const std::array<String, 6> &arguments, const String &command) {
	short value = arguments[1].toInt();

	if (command == "MOVE") {
		fsmInstruction[0] = MOVE;
		fsmInstruction[1] = value;
	} else if (command == "TURN") {
		fsmInstruction[0] = TURN;
		fsmInstruction[1] = DegToArc(value);
	} else if (command == "WAIT") {
		fsmInstruction[0] = WAIT;
		fsmInstruction[1] = value * millisecondsPerSecond;
	} else if (command == "RANDOMW") {
		fsmInstruction[0] = RANDOM_WALK;
		fsmInstruction[1] = value * millisecondsPerSecond;
	} else if (command == "MESSAGE_BASE") {
		fsmInstruction[0] = MESSAGE_BASE;
		fsmInstruction[1] = arguments[1].toInt();
	}
	instructionList.push_back(fsmInstruction);
}

//******************************************************************************
// RESET: reinicia el ESP32.
//
// @param arguments Comando partido (sin argumentos).
//******************************************************************************
void HandleReset(const std::array<String, 6> &arguments) {
	ESP.restart();
}

//******************************************************************************
// PID|kp|ki|kd[|SAVE]: cambia las ganancias del PID de las dos ruedas.
//
// Sin SAVE rige hasta reiniciar; con SAVE queda en NVS.
//
// @param arguments Comando partido.
//******************************************************************************
void HandlePID(const std::array<String, 6> &arguments) {
	float kp = arguments[1].toFloat();
	float ki = arguments[2].toFloat();
	float kd = arguments[3].toFloat();

	leftControl.pidConst.kp  = kp;
	leftControl.pidConst.ki  = ki;
	leftControl.pidConst.kd  = kd;
	rightControl.pidConst.kp = kp;
	rightControl.pidConst.ki = ki;
	rightControl.pidConst.kd = kd;

	char pidBuf[100];
	if (arguments[4] == "SAVE") {
		SavePID(kp, ki, kd);
		snprintf(pidBuf, sizeof(pidBuf),
		         "PID modificado y GUARDADO: Kp=%.2f Ki=%.2f Kd=%.3f", kp, ki, kd);
	} else {
		snprintf(pidBuf, sizeof(pidBuf),
		         "PID modificado temporalmente: Kp=%.2f Ki=%.2f Kd=%.3f", kp, ki, kd);
	}
	SendMessage(robots["Base"], pidBuf);
}

//******************************************************************************
// KFPID|R|H|Q: cambia los parametros del filtro de Kalman del PID, en ese orden.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleKalmanPID(const std::array<String, 6> &arguments) {
	float R = arguments[1].toFloat();
	float H = arguments[2].toFloat();
	float Q = arguments[3].toFloat();

	leftControl.kf.R = R;
	leftControl.kf.H = H;
	leftControl.kf.Q = Q;
	rightControl.kf.R = R;
	rightControl.kf.H = H;
	rightControl.kf.Q = Q;
	SendMessage(robots["Base"], "Filtro de kalman modificado");
}

//******************************************************************************
// Decide si el robot pudo llegar a la pose que manda la camara desde la ultima
// pose aceptada.
//
// Lo decide la fisica y no un umbral fijo: el desplazamiento admisible crece
// con el tiempo transcurrido, con los topes plausibleSpeedMms y
// plausibleTurnDps mas el margen de temblor. Una pose imposible es un error de
// lectura del marcador y se ignora; pero si lo imposible dura mas de
// maxPoseRejectMs, la pose interna quedo obsoleta (el robot se movio a mano o
// cambio el origen) y se re-sincroniza con la camara. Lo usan los dos caminos
// de pose, POSE y POSITION_RESPONSE.
//
// @param newX Posicion x recibida, en mm.
// @param newY Posicion y recibida, en mm.
// @param newAngle Rumbo recibido, en grados.
//
// @return true si la pose se acepta.
//******************************************************************************
bool AcceptCameraPose(float newX, float newY, float newAngle) {
	unsigned long nowMs = millis();

	if (lastPoseAcceptMs != 0 && (robotPose.x != 0 || robotPose.y != 0)) {
		float dtS = (nowMs - lastPoseAcceptMs) * secondsPerMillisecond;
		float maxDist = plausibleSpeedMms * dtS + poseJitterMm;
		float maxTurn = plausibleTurnDps * dtS + poseJitterDeg;

		float deltaX = newX - robotPose.x;
		float deltaY = newY - robotPose.y;
		float distanceJump = sqrt(deltaX * deltaX + deltaY * deltaY);
		float angleDiff = NormalizeAngle(newAngle - robotPose.angle);

		if (distanceJump > maxDist || fabs(angleDiff) > maxTurn) {
			if (poseRejectSinceMs == 0) {
				poseRejectSinceMs = nowMs;
			}

			if (nowMs - poseRejectSinceMs < maxPoseRejectMs) {
				char buffer[170];
				snprintf(buffer, sizeof(buffer),
				         "WARNING: pose imposible. %.0fmm y %.0f° en %.2fs (tope "
				         "%.0fmm/%.0f°, = %.0fmm/s). Ignorada.",
				         distanceJump, angleDiff, dtS, maxDist, maxTurn,
				         dtS > 0 ? distanceJump / dtS : 0.0f);
				SendMessage(robots["Base"], buffer);
				MessageDebugf("DEBUG: -1, ID: %s, %s", robotID.c_str(), buffer);
				return false;
			}

			char buffer[140];
			snprintf(buffer, sizeof(buffer),
			         "WARNING: pose imposible sostenida %.1fs — re-sincronizando con "
			         "la cámara.", (nowMs - poseRejectSinceMs) * secondsPerMillisecond);
			SendMessage(robots["Base"], buffer);
			MessageDebugf("DEBUG: -1, ID: %s, %s", robotID.c_str(), buffer);
		}
	}

	poseRejectSinceMs = 0;
	lastPoseAcceptMs = nowMs;
	return true;
}

//******************************************************************************
// POSE|x|y|angulo: la pose que la Base manda con cada cuadro de la camara.
//
// Si pasa el filtro de plausibilidad, actualiza robotPose y corrige el EKF con
// ella; el EKF trae ademas su propio rechazo de lecturas incoherentes. Si este
// robot es lider de una congregacion, difunde su pose suavizada como
// LEADER_POSITION, a lo sumo cada leaderCastIntervalMs: la Base solo localiza,
// y sin esto los seguidores de un lider quieto se quedaban sin referencia.
//
// @param arguments Comando partido.
//******************************************************************************
void HandlePose(const std::array<String, 6> &arguments) {
	float newX = arguments[1].toFloat();
	float newY = arguments[2].toFloat();
	float newAngle = arguments[3].toFloat();

	if (!AcceptCameraPose(newX, newY, newAngle)) {
		return;
	}

	robotPose.x = newX;
	robotPose.y = newY;
	robotPose.angle = newAngle;

	ekf.UpdateAruco(robotPose.x, robotPose.y, robotPose.angle);

	if (congregation.isLeader && congregation.leaderID != "-1" &&
	    (millis() - lastLeaderCast) >= leaderCastIntervalMs) {
		lastLeaderCast = millis();
		float lx, ly, lang;
		SmoothLeaderPose(robotPose.x, robotPose.y, robotPose.angle, &lx, &ly, &lang);
		char buffer[64];
		snprintf(buffer, sizeof(buffer), "LEADER_POSITION|%s|%.1f|%.1f|%.1f",
		         robotID.c_str(), lx, ly, lang);
		if (robots.find("Broadcast") != robots.end()) {
			SendMessage(robots["Broadcast"], buffer);
			delayMicroseconds(leaderCastRepeatDelayUs);
			SendMessage(robots["Broadcast"], buffer);
		}
	}
}

//******************************************************************************
// SETPPR|ppr[|SAVE]: cambia los pulsos por revolucion de rueda.
//
// Acepta valores entre pprMin y pprMax. Sin SAVE rige hasta reiniciar; con SAVE
// queda en NVS.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleSetPPR(const std::array<String, 6> &arguments) {
	float newPPR = arguments[1].toFloat();
	bool permanent = (arguments[2] == "SAVE");

	if (newPPR > pprMin && newPPR < pprMax) {
		pulsesPerRev = newPPR;
		UpdateMillimetersPerPulse();

		char buffer[100];
		if (permanent) {
			SavePPR(newPPR);
			snprintf(buffer, sizeof(buffer),
			         "PPR modificado y GUARDADO: %.2f (Robot ID: %s)", newPPR,
			         robotID.c_str());
		} else {
			snprintf(buffer, sizeof(buffer),
			         "PPR modificado temporalmente: %.2f (Robot ID: %s)", newPPR,
			         robotID.c_str());
		}
		SendMessage(robots["Base"], buffer);

	} else {
		SendMessage(robots["Base"], "Error: PPR debe estar entre 100-5000");
	}
}

//******************************************************************************
// GETPPR: informa los pulsos por revolucion vigentes y el id de chip.
//
// @param arguments Comando partido (sin argumentos).
//******************************************************************************
void HandleGetPPR(const std::array<String, 6> &arguments) {
	char buffer[100];
	snprintf(buffer, sizeof(buffer),
	         "Robot %s - PPR actual: %.2f, Chip ID: %04X%08X", robotID.c_str(),
	         pulsesPerRev, (uint16_t)(ESP.getEfuseMac() >> 32),
	         (uint32_t)ESP.getEfuseMac());
	SendMessage(robots["Base"], buffer);
}

//******************************************************************************
// CHECK_OBSTACLE|sensores|x|y|angulo: un companero pregunta si el obstaculo
// que ve es este robot.
//
// Si IsRobotObstacle dice que si, le contesta OBSTACLE_DETECTED dos veces, por
// si UDP pierde una.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleCheckObstacle(const std::array<String, 6> &arguments) {
	int sensors = arguments[1].toInt();
	float x = arguments[2].toFloat();
	float y = arguments[3].toFloat();
	float angle = arguments[4].toFloat();

	String id = "-1";
	for (const auto &pair : robots) {
		if (pair.second.toString() == udp.remoteIP().toString()) {
			id = pair.first;
			break;
		}
	}

	if (IsRobotObstacle(x, y, angle, sensors, id)) {
		char buffer[50];
		snprintf(buffer, sizeof(buffer), "OBSTACLE_DETECTED|%s", robotID.c_str());
		delayMicroseconds(obstacleReplyDelayUs);
		SendMessage(robots[id], buffer);
		SendMessage(robots[id], buffer);
	}
}

//******************************************************************************
// OBSTACLE_DETECTED|id: el obstaculo que bloquea a este robot es el robot id.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleObstacleDetected(const std::array<String, 6> &arguments) {
	obstacles.fromRobotID = arguments[1];
	obstacles.robotDetected = true;
}

//******************************************************************************
// COUNT_MESSAGE: suma uno al contador de mensajes (prueba de perdida de UDP).
//
// @param arguments Comando partido (sin argumentos).
//******************************************************************************
void HandleCountMessage(const std::array<String, 6> &arguments) {
	countMessages++;
}

//******************************************************************************
// SEND_COUNT_MESSAGE: informa a la Base cuantos COUNT_MESSAGE llegaron.
//
// @param arguments Comando partido (sin argumentos).
//******************************************************************************
void HandleSendCountMessage(const std::array<String, 6> &arguments) {
	char buffer[50];
	snprintf(buffer, sizeof(buffer), "Robot ID: %s, Total messages: %d",
	         robotID.c_str(), countMessages);
	SendMessage(robots["Base"], buffer);
}

//******************************************************************************
// MEET|x|y[|radio]: congregacion alrededor de un punto, sin robot lider.
//
// No es un GT a todos: cada robot toma su propio slot de un anillo alrededor
// del punto, asi llegan repartidos en vez de amontonarse. Se manda por
// broadcast: el tamano del grupo y el slot de cada uno salen de la lista de
// vecinos de NEIGHBOR_POSITIONS, que es la misma para todos, asi que el reparto
// coincide sin negociar (MeetSlotIndex). El radio es el que deja
// meetSlotSpacingMm entre slots vecinos (la cuerda del anillo), con un piso de
// meetMinRadiusMm; el tercer argumento lo fuerza, dentro del rango de
// parkingDistMinMm a parkingDistMaxMm.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleMeet(const std::array<String, 6> &arguments) {
	const float meetSlotSpacingMm = 250.0f;
	const float meetMinRadiusMm = 200.0f;
	congregation.leaderID = "VIRTUAL";
	congregation.isLeader = false;
	congregation.hasGlobalTarget = true;
	congregation.globalTargetX = arguments[1].toFloat();
	congregation.globalTargetY = arguments[2].toFloat();

	int n = disperse.nCount + 1;
	if (n > DisperseState::maxNeighbors + 1) {
		n = DisperseState::maxNeighbors + 1;
	}
	float ring = (n >= 2) ? meetSlotSpacingMm / (2.0f * sinf(PI / n)) : meetMinRadiusMm;
	if (ring < meetMinRadiusMm) {
		ring = meetMinRadiusMm;
	}
	if (arguments[3] != "") {
		float forced = arguments[3].toFloat();
		if (forced >= parkingDistMinMm && forced <= parkingDistMaxMm) {
			ring = forced;
		}
	}
	congregation.parkingDist    = ring;
	congregation.totalFollowers = n;
	congregation.followerIndex  = MeetSlotIndex(congregation.globalTargetX,
	                                            congregation.globalTargetY,
	                                            ring, n);
	congregation.positionReceived = false;
	congregation.stagingDone = false;
	congregation.slotAngleSet = false;
	congregation.poseFresh = false;
	nav.Reset();
	ekf.Reset();
	blindNavSteps = 0;
	instructionList.clear();

	MessageDebugf("DEBUG: -1, ID: %s, MEET en (%.0f,%.0f), slot %d/%d, anillo %.0fmm",
	              robotID.c_str(), congregation.globalTargetX,
	              congregation.globalTargetY, congregation.followerIndex,
	              congregation.totalFollowers, ring);

	fsmInstruction[0] = WAIT;
	fsmInstruction[1] = robotID.toInt() * startStaggerMsPerId;
	instructionList.push_back(fsmInstruction);
	fsmInstruction[0] = REQUEST_POSITION;
	fsmInstruction[1] = 0;
	instructionList.push_back(fsmInstruction);
}

//******************************************************************************
// CONGREGATION|lider|indice|total: congregacion sobre el anillo de un robot
// lider.
//
// Con VIRTUAL en vez de un id, el punto de reunion es fijo y nadie difunde pose.
// Cada robot espera startStaggerMsPerId por su id y pide su pose.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleCongregation(const std::array<String, 6> &arguments) {
	congregation.leaderID = arguments[1];
	congregation.isLeader = (congregation.leaderID == robotID);
	congregation.positionReceived = false;
	congregation.hasGlobalTarget = false;
	congregation.stagingDone = false;
	congregation.slotAngleSet = false;
	congregation.poseFresh = false;
	congregation.followerIndex  = arguments[2].toInt();
	congregation.totalFollowers = (arguments[3] != "") ? arguments[3].toInt() : 1;

	nav.Reset();
	instructionList.clear();

	MessageDebugf("DEBUG: -1, ID: %s, Congregación iniciada. Líder: %s, slot: %d/%d",
	              robotID.c_str(), congregation.leaderID.c_str(),
	              congregation.followerIndex, congregation.totalFollowers);

	int delay = robotID.toInt() * startStaggerMsPerId;
	fsmInstruction[0] = WAIT;
	fsmInstruction[1] = delay;
	instructionList.push_back(fsmInstruction);

	fsmInstruction[0] = REQUEST_POSITION;
	fsmInstruction[1] = 0;
	instructionList.push_back(fsmInstruction);
}

//******************************************************************************
// FORMATION|forma|lider|indice|total[|eje]: congregacion con forma de linea,
// cuna o circulo.
//
// Mismo flujo que CONGREGATION; solo cambia como se calcula el slot (ver
// UpdateCongregationGoal). El eje opcional, en grados, gira la linea.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleFormation(const std::array<String, 6> &arguments) {
	congregation.formationShape = arguments[1];
	congregation.leaderID = arguments[2];
	congregation.isLeader = (congregation.leaderID == robotID);
	congregation.positionReceived = false;
	congregation.hasGlobalTarget = false;
	congregation.stagingDone = false;
	congregation.slotAngleSet = false;
	congregation.followerIndex  = arguments[3].toInt();
	congregation.totalFollowers = (arguments[4] != "") ? arguments[4].toInt() : 1;
	congregation.formationAxis  = (arguments[5] != "") ? arguments[5].toFloat() : 0.0f;
	disperse.Reset();

	nav.Reset();
	instructionList.clear();

	MessageDebugf("DEBUG: -1, ID: %s, Formación %s. Líder: %s, slot: %d/%d, axis %.0f",
	              robotID.c_str(), congregation.formationShape.c_str(),
	              congregation.leaderID.c_str(), congregation.followerIndex,
	              congregation.totalFollowers, congregation.formationAxis);

	int delay = robotID.toInt() * startStaggerMsPerId;
	fsmInstruction[0] = WAIT;
	fsmInstruction[1] = delay;
	instructionList.push_back(fsmInstruction);

	fsmInstruction[0] = REQUEST_POSITION;
	fsmInstruction[1] = 0;
	instructionList.push_back(fsmInstruction);
}

//******************************************************************************
// GT|x|y[|tramo]: navegacion reactiva hasta un punto.
//
// El destino tiene que caer dentro de la arena en curso (NAV_CONFIG|ARENA). El
// tercer argumento opcional fija el largo del tramo, entre navSegmentMinMm y
// navSegmentMaxMm. Re-ancla el EKF al empezar, porque entre comandos integra
// odometria a ciegas y puede arrastrar deriva.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleNavigationTarget(const std::array<String, 6> &arguments) {
	float targetX = arguments[1].toFloat();
	float targetY = arguments[2].toFloat();

	if (targetX < 0 || targetX > arenaWidthMm ||
	    targetY < 0 || targetY > arenaHeightMm) {
		char buffer[100];
		snprintf(buffer, sizeof(buffer),
		         "ERROR: GT objetivo fuera de la arena. X=%.1f (0..%.0f), "
		         "Y=%.1f (0..%.0f)",
		         targetX, arenaWidthMm, targetY, arenaHeightMm);
		SendMessage(robots["Base"], buffer);
		return;
	}

	if (arguments[3] != "") {
		float arg3 = arguments[3].toFloat();
		if (arg3 >= navSegmentMinMm && arg3 <= navSegmentMaxMm) {
			nav.segmentDistance = arg3;
		}
	}

	nav.goalX       = targetX;
	nav.goalY       = targetY;
	nav.pendingInit = true;
	nav.isActive    = false;
	ekf.Reset();
	blindNavSteps = 0;
	instructionList.clear();

	fsmInstruction[0] = REQUEST_POSITION;
	fsmInstruction[1] = 0;
	instructionList.push_back(fsmInstruction);

	MessageDebugf("DEBUG: -1, ID: %s, GT: goal=(%.1f,%.1f) seg=%.0fmm",
	              robotID.c_str(), targetX, targetY, nav.segmentDistance);
	char ack[60];
	snprintf(ack, sizeof(ack), "GT iniciado: goal=(%.0f,%.0f)", targetX, targetY);
	SendMessage(robots["Base"], ack);
}

//******************************************************************************
// POSITION_RESPONSE|x|y|angulo: la pose que este robot pidio con
// REQUEST_POSITION.
//
// Las respuestas que nadie pidio (restos de sesiones anteriores) se ignoran. Si
// la pose no pasa el filtro de plausibilidad se descarta SIN cerrar el pedido:
// que venza el timeout lleva al camino ya previsto para "no hay pose usable"
// (BLIND_NAV o detenerse), mientras que cerrarlo aca haria que se pida de nuevo
// en el acto y, con un error persistente, inundaria a la Base de pedidos. Con
// una pose valida: la adopta, recalcula el slot de una congregacion VIRTUAL,
// corrige el EKF, difunde la pose si es lider y da el paso de navegacion.
//
// @param arguments Comando partido.
//******************************************************************************
void HandlePositionResponse(const std::array<String, 6> &arguments) {
	if (!congregation.waitingForResponse && !nav.pendingInit) {
		MessageDebugf("DEBUG: -1, ID: %s, POSITION_RESPONSE ignorado (no esperado)",
		              robotID.c_str());
		return;
	}
	float newX = arguments[1].toFloat();
	float newY = arguments[2].toFloat();
	float newAngle = arguments[3].toFloat();

	if (!AcceptCameraPose(newX, newY, newAngle)) {
		return;
	}

	robotPose.x = newX;
	robotPose.y = newY;
	robotPose.angle = newAngle;
	congregation.poseFresh = true;

	if (congregation.hasGlobalTarget && !congregation.isLeader) {
		UpdateCongregationGoal(congregation.globalTargetX,
		                       congregation.globalTargetY, 0.0f);
	}

	MessageDebugf(
	    "DEBUG: -1, ID: %s, Posición recibida: x=%.1f, y=%.1f, ángulo=%.1f",
	    robotID.c_str(), robotPose.x, robotPose.y, robotPose.angle);

	bool ekfWasInit = ekf.initialized;
	float ekfInnov = ekf.UpdateAruco(robotPose.x, robotPose.y, robotPose.angle);
	if (ekfWasInit) {
		MessageDebugf("DEBUG: -1, ID: %s, EKF innov=%.0fmm est=(%.0f,%.0f,%.0f°)",
		              robotID.c_str(), ekfInnov, ekf.x, ekf.y, ekf.AngleDeg());
	}

	if (congregation.isLeader && congregation.leaderID != "-1") {
		float lx, ly, lang;
		SmoothLeaderPose(robotPose.x, robotPose.y, robotPose.angle, &lx, &ly, &lang);
		char buffer[64];
		snprintf(buffer, sizeof(buffer), "LEADER_POSITION|%s|%.1f|%.1f|%.1f",
		         robotID.c_str(), lx, ly, lang);

		if (robots.find("Broadcast") != robots.end()) {
			SendMessage(robots["Broadcast"], buffer);
			delayMicroseconds(leaderCastRepeatDelayUs);
			SendMessage(robots["Broadcast"], buffer);
		}
	}

	if (nav.isActive) {
		ReactiveNavStep();
	} else if (nav.pendingInit) {
		nav.pendingInit = false;
		nav.Start(nav.goalX, nav.goalY);
		ReactiveNavStep();
	}

	congregation.positionReceived = true;
}

//******************************************************************************
// LEADER_POSITION|id|x|y|angulo: la pose que difunde el lider de la
// congregacion.
//
// Los seguidores de ese lider recalculan su slot con ella.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleLeaderPosition(const std::array<String, 6> &arguments) {
	String receivedLeaderID = arguments[1];

	if (!congregation.isLeader && receivedLeaderID == congregation.leaderID) {
		UpdateCongregationGoal(arguments[2].toFloat(), arguments[3].toFloat(),
		                       arguments[4].toFloat());
	}
}

//******************************************************************************
// CANCEL_CONGREGATION: termina la congregacion o la dispersion en curso y
// detiene al robot.
//
// @param arguments Comando partido (sin argumentos).
//******************************************************************************
void HandleCancelCongregation(const std::array<String, 6> &arguments) {
	congregation.Reset();
	disperse.Reset();
	nav.Reset();
	instructionList.clear();
	state = STOP;
	MessageDebugf("DEBUG: -1, ID: %s, Congregación cancelada", robotID.c_str());
}

//******************************************************************************
// DISPERSE[|mm]: dispersion del enjambre hasta que el vecino mas cercano quede
// a esa distancia (disperseDefaultTargetMm si no se indica).
//
// Los vecinos llegan por NEIGHBOR_POSITIONS. Antes del primero se pide la pose
// propia, para decidir sobre una pose fresca y no sobre la de la conducta
// anterior.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleDisperse(const std::array<String, 6> &arguments) {
	congregation.Reset();
	disperse.Reset();
	disperse.target = (arguments[1] != "") ? arguments[1].toFloat() : disperseDefaultTargetMm;
	nav.Reset();
	instructionList.clear();
	MessageDebugf("DEBUG: -1, ID: %s, dispersión: separación objetivo %.0fmm",
	              robotID.c_str(), disperse.target);
	fsmInstruction[0] = REQUEST_POSITION;
	fsmInstruction[1] = 0;
	instructionList.push_back(fsmInstruction);
}

//******************************************************************************
// NEIGHBOR_POSITIONS|id,x,y;id,x,y;...: las posiciones de todos los robots que
// ve la camara, a 1 Hz.
//
// Guarda las de los demas y, si viene la propia, tambien la anota. Despues
// evalua un salto de dispersion.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleNeighborPositions(const std::array<String, 6> &arguments) {
	disperse.nCount = 0;
	String list = arguments[1];
	int start = 0;
	while (start < (int)list.length() && disperse.nCount < DisperseState::maxNeighbors) {
		int semi = list.indexOf(';', start);
		String item = (semi == -1) ? list.substring(start) : list.substring(start, semi);
		int c1 = item.indexOf(',');
		int c2 = item.indexOf(',', c1 + 1);
		if (c1 > 0 && c2 > c1) {
			String nid = item.substring(0, c1);
			float  nx  = item.substring(c1 + 1, c2).toFloat();
			float  ny  = item.substring(c2 + 1).toFloat();
			if (nid != robotID) {
				int i = disperse.nCount++;
				disperse.nId[i] = nid;
				disperse.nX[i]  = nx;
				disperse.nY[i]  = ny;
			} else {
				disperse.selfX    = nx;
				disperse.selfY    = ny;
				disperse.selfSeen = true;
			}
		}
		if (semi == -1) {
			break;
		}
		start = semi + 1;
	}
	MaybeDisperseHop();
}

//******************************************************************************
// CLEAR_EVASION: borra el estado de evasion, vacia la cola y detiene al robot.
//
// @param arguments Comando partido (sin argumentos).
//******************************************************************************
void HandleClearEvasion(const std::array<String, 6> &arguments) {
	intContext.Clear();
	isEvading = false;
	resumeScheduled = false;
	obstacles.Clear();
	instructionList.clear();
	state = STOP;
	MessageDebugf("DEBUG: -1, ID: %s, Sistema de evasión reseteado",
	              robotID.c_str());
}

//******************************************************************************
// NAV_CONFIG|parametro|valor: ajusta en vivo un parametro de navegacion.
//
//   SEGMENT_DIST       largo del tramo, en mm
//   ARRIVAL_THRESHOLD  distancia a la que se da por llegado, en mm
//   PARKING_DIST       radio del anillo de congregacion, en mm
//   WHEEL_DIST         media distancia entre ruedas, en mm
//   REALIGN            error de rumbo a partir del cual se gira, en grados
//   GOAL_DEADBAND      cuanto tiene que correrse el goal para reubicarlo, en mm
//   ARENA|ancho|alto   limites del escenario (los manda la Base al registrar)
//   FENCE|x0|y0|x1|y1  cerca virtual del RANDOM_WALK (la manda la Base al
//                      registrar); FENCE|0 la apaga
//   YAW_SCALE|x[|SAVE] escala del gyro; con SAVE queda en NVS
//
// Los valores fuera de rango se ignoran sin responder.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleNavConfig(const std::array<String, 6> &arguments) {
	const int arrivalMinMm = 5;
	const int arrivalMaxMm = 200;
	const double wheelDistMinMm = 20.0;
	const double wheelDistMaxMm = 100.0;
	const int realignMinDeg = 1;
	const int realignMaxDeg = 90;
	const int goalDeadbandMaxMm = 300;
	const int arenaMinMm = 100;
	const double yawScaleMin = 0.9;
	const double yawScaleMax = 1.1;
	if (arguments[1] == "SEGMENT_DIST") {
		float newDist = arguments[2].toFloat();
		if (newDist >= navSegmentMinMm && newDist <= navSegmentMaxMm) {
			nav.segmentDistance = newDist;
			char buf[60];
			snprintf(buf, sizeof(buf), "NAV_CONFIG: segmento=%.0fmm", newDist);
			SendMessage(robots["Base"], buf);
		}
	} else if (arguments[1] == "ARRIVAL_THRESHOLD") {
		float newThr = arguments[2].toFloat();
		if (newThr >= arrivalMinMm && newThr <= arrivalMaxMm) {
			nav.arrivalThreshold = newThr;
			char buf[60];
			snprintf(buf, sizeof(buf), "NAV_CONFIG: llegada=%.0fmm", newThr);
			SendMessage(robots["Base"], buf);
		}
	} else if (arguments[1] == "PARKING_DIST") {
		float newDist = arguments[2].toFloat();
		if (newDist >= parkingDistMinMm && newDist <= parkingDistMaxMm) {
			congregation.parkingDist = newDist;
			char buf[60];
			snprintf(buf, sizeof(buf), "NAV_CONFIG: parking=%.0fmm", newDist);
			SendMessage(robots["Base"], buf);
		}
	} else if (arguments[1] == "WHEEL_DIST") {
		float newDist = arguments[2].toFloat();
		if (newDist >= wheelDistMinMm && newDist <= wheelDistMaxMm) {
			centerToWheelDistance = newDist;
			char buf[60];
			snprintf(buf, sizeof(buf), "NAV_CONFIG: wheel_dist=%.1fmm", newDist);
			SendMessage(robots["Base"], buf);
		}
	} else if (arguments[1] == "REALIGN") {
		float newThr = arguments[2].toFloat();
		if (newThr >= realignMinDeg && newThr <= realignMaxDeg) {
			nav.realignThreshold = newThr;
			char buf[60];
			snprintf(buf, sizeof(buf), "NAV_CONFIG: realign=%.1f°", nav.realignThreshold);
			SendMessage(robots["Base"], buf);
		}
	} else if (arguments[1] == "GOAL_DEADBAND") {
		float newBand = arguments[2].toFloat();
		if (newBand >= 0 && newBand <= goalDeadbandMaxMm) {
			nav.goalDeadband = newBand;
			char buf[60];
			snprintf(buf, sizeof(buf), "NAV_CONFIG: goal_deadband=%.0fmm", nav.goalDeadband);
			SendMessage(robots["Base"], buf);
		}
	} else if (arguments[1] == "ARENA") {
		float w = arguments[2].toFloat();
		float h = arguments[3].toFloat();
		if (w > arenaMinMm && h > arenaMinMm) {
			arenaWidthMm  = w;
			arenaHeightMm = h;
			char buf[70];
			snprintf(buf, sizeof(buf), "NAV_CONFIG: arena=%.0fx%.0fmm", arenaWidthMm,
			         arenaHeightMm);
			SendMessage(robots["Base"], buf);
		}
	} else if (arguments[1] == "FENCE") {
		float x0 = arguments[2].toFloat();
		float y0 = arguments[3].toFloat();
		float x1 = arguments[4].toFloat();
		float y1 = arguments[5].toFloat();
		fenceActive = x1 - x0 > 2 * fenceMarginMm && y1 - y0 > 2 * fenceMarginMm;
		char buf[70];
		if (fenceActive) {
			fenceX0 = x0;
			fenceY0 = y0;
			fenceX1 = x1;
			fenceY1 = y1;
			snprintf(buf, sizeof(buf), "NAV_CONFIG: cerca=(%.0f,%.0f)-(%.0f,%.0f)",
			         x0, y0, x1, y1);
		} else {
			snprintf(buf, sizeof(buf), "NAV_CONFIG: cerca apagada");
		}
		SendMessage(robots["Base"], buf);
	} else if (arguments[1] == "YAW_SCALE") {
		float newScale = arguments[2].toFloat();
		if (newScale >= yawScaleMin && newScale <= yawScaleMax) {
			yawScale = newScale;
			bool save = (arguments[3] == "SAVE");
			if (save) {
				preferences.begin("attabot-config", false);
				preferences.putFloat("yaw_scale", yawScale);
				preferences.end();
			}
			char buf[70];
			snprintf(buf, sizeof(buf), "NAV_CONFIG: yaw_scale=%.4f%s", yawScale,
			         save ? " (guardado)" : "");
			SendMessage(robots["Base"], buf);
		}
	}
}

//******************************************************************************
// SENSOR_MASK|L,C o R|1 o 0: ignora (1) o reactiva (0) un sensor de obstaculo.
//
// Es como se convive con un sensor defectuoso o con falsos positivos sin
// desarmar el robot. Responde con el estado de las tres mascaras.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleSensorMask(const std::array<String, 6> &arguments) {
	bool masked = (arguments[2].toInt() != 0);
	if (arguments[1] == "L") {
		maskLeftIR = masked;
	} else if (arguments[1] == "R") {
		maskRightIR = masked;
	} else if (arguments[1] == "C") {
		maskCentralIR = masked;
	}
	char buf[80];
	snprintf(buf, sizeof(buf), "SENSOR_MASK: L=%d R=%d C=%d (1=ignorado)",
	         (int)maskLeftIR, (int)maskRightIR, (int)maskCentralIR);
	SendMessage(robots["Base"], buf);
}

//******************************************************************************
// SENSOR_THRESHOLD|C|umbral[|SAVE]: umbral de proximidad del APDS9960 central,
// de 0 a 255 (mayor es mas cerca).
//
// Sin SAVE rige hasta reiniciar, para tantear; con SAVE queda en NVS.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleSensorThreshold(const std::array<String, 6> &arguments) {
	const int proximityMax = 255;
	if (arguments[1] == "C") {
		int newThr = arguments[2].toInt();
		if (newThr >= 0 && newThr <= proximityMax) {
			centralIRThreshold = newThr;
			bool save = (arguments[3] == "SAVE");
			if (save) {
				preferences.begin("attabot-config", false);
				preferences.putInt("ir_cen_thr", centralIRThreshold);
				preferences.end();
			}
			char buf[80];
			snprintf(buf, sizeof(buf), "SENSOR_THRESHOLD: C=%d%s", centralIRThreshold,
			         save ? " (guardado)" : "");
			SendMessage(robots["Base"], buf);
		}
	}
}

//******************************************************************************
// SELFTEST[|porcentaje]: diagnostico de motores y encoders rueda por rueda.
//
// Mueve primero solo la rueda izquierda, despues solo la derecha y despues las
// dos, cada vez selftestStepMs, y reporta los pulsos de AMBOS encoders y el
// giro que midio la IMU. Eso separa tres fallas que a simple vista se parecen:
//   motor muerto   → sus pulsos ≈0 y la IMU no gira
//   encoder muerto → sus pulsos ≈0 pero la IMU si gira (el motor empuja)
//   motor flojo    → pulsos muy por debajo del otro lado
// El PWM es un porcentaje del maximo (selftestDefaultPct si no se indica,
// recortado al rango util); subirlo si el robot no arranca. El robot gira sobre
// su eje: necesita unos 30 cm libres alrededor.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleSelftest(const std::array<String, 6> &arguments) {
	const int selftestDefaultPct = 40;
	const int selftestMinPct = 15;
	const int selftestMaxPct = 90;
	const unsigned long selftestStepMs = 900;
	const unsigned long selftestPollMs = 10;
	const unsigned long selftestSettleMs = 400;
	const unsigned long selftestPauseMs = 500;
	const int selftestPhases = 3;
	int pct = (arguments[1] != "") ? arguments[1].toInt() : selftestDefaultPct;
	pct = constrain(pct, selftestMinPct, selftestMaxPct);
	int pwm = (int)(maxPWMValue * pct / 100.0f);

	instructionList.clear();
	nav.Reset();
	state = STOP;
	ConfigureHBridge(0, 0);

	char buf[190];
	snprintf(buf, sizeof(buf), "SELFTEST: inicio (PWM %d%%) — bateria=%s IMU=%d",
	         pct, digitalRead(batteryStatus) == LOW ? "BAJA" : "ok",
	         (int)imuAvailable);
	SendMessage(robots["Base"], buf);

	for (int fase = 0; fase < selftestPhases; fase++) {
		noInterrupts();
		movement.leftPulseCount = 0;
		movement.rightPulseCount = 0;
		interrupts();
		float yaw0 = yaw;

		int lp = (fase == 1) ? 0 : pwm;
		int rp = (fase == 0) ? 0 : pwm;
		ConfigureHBridge(lp, rp);
		unsigned long t0 = millis();
		while (millis() - t0 < selftestStepMs) {
			LeerYaw();
			delay(selftestPollMs);
		}
		ConfigureHBridge(0, 0);
		delay(selftestSettleMs);
		LeerYaw();

		noInterrupts();
		int lc = movement.leftPulseCount;
		int rc = movement.rightPulseCount;
		interrupts();
		float dyaw = yaw - yaw0;
		if (dyaw > 180.0f) {
			dyaw -= 360.0f;
		}
		if (dyaw < -180.0f) {
			dyaw += 360.0f;
		}

		const char *nombre = (fase == 0) ? "IZQ sola"
		                   : (fase == 1) ? "DER sola" : "AMBAS";
		snprintf(buf, sizeof(buf),
		         "SELFTEST %s: pulsos_izq=%d pulsos_der=%d dyaw=%.1f",
		         nombre, lc, rc, dyaw);
		SendMessage(robots["Base"], buf);
		delay(selftestPauseMs);
	}
	SendMessage(robots["Base"], "SELFTEST: fin");
}

//******************************************************************************
// EKF_NAV|0 o 1: elige la pose con la que navega el robot, el ArUco crudo (0)
// o el EKF (1).
//
// @param arguments Comando partido.
//******************************************************************************
void HandleEKFNav(const std::array<String, 6> &arguments) {
	ekfNavEnabled = (arguments[1].toInt() != 0);
	char buf[80];
	snprintf(buf, sizeof(buf), "EKF_NAV: nav con pose %s%s",
	         ekfNavEnabled ? "EKF" : "ArUco",
	         (ekfNavEnabled && !ekf.initialized) ? " (EKF aún sin inicializar)" : "");
	SendMessage(robots["Base"], buf);
}

//******************************************************************************
// GET_STATUS: informa el estado completo del robot en una linea STATUS|...
//
// Incluye estado de la FSM, navegacion, sensores con su proximidad cruda, umbral
// y mascaras, pose, objetivo, IMU, EKF y calibracion. ir_check.py y la Base la
// parsean por campo.
//
// @param arguments Comando partido (sin argumentos).
//******************************************************************************
void HandleGetStatus(const std::array<String, 6> &arguments) {
	char buffer[300];
	snprintf(
	    buffer, sizeof(buffer),
	    "STATUS|ID:%s|State:%d|NAV:%d|Evading:%d|Obs:%d|"
	    "Sensors:L%d-C%d-R%d|Prox:%d|Thr:%d|Mask:L%d-C%d-R%d|"
	    "Pos:(%.1f,%.1f,%.1f)|"
	    "Goal:(%.1f,%.1f)|Yaw:%.1f|IMU:%d|EKF:(%.0f,%.0f,%.0f)|"
	    "Cal:(ppr=%.2f,yaw_s=%.4f)|EkfNav:%d",
	    robotID.c_str(), state, (int)nav.isActive, (int)isEvading,
	    (int)obstacles.HasAnyObstacle(), (int)obstacles.leftObstacle,
	    (int)obstacles.centralObstacle, (int)obstacles.rightObstacle,
	    centralDistance, centralIRThreshold,
	    (int)maskLeftIR, (int)maskCentralIR, (int)maskRightIR,
	    robotPose.x, robotPose.y, robotPose.angle,
	    nav.goalX, nav.goalY,
	    yaw, (int)imuAvailable,
	    ekf.x, ekf.y, ekf.AngleDeg(),
	    pulsesPerRev, yawScale, (int)ekfNavEnabled);
	SendMessage(robots["Base"], buffer);
}

//******************************************************************************
// RESET_EVASION: borra a mano todo el rastro de evasion.
//
// Escotilla de emergencia para cuando un robot queda trabado creyendo que sigue
// evadiendo.
//
// @param arguments Comando partido (sin argumentos).
//******************************************************************************
void HandleResetEvasion(const std::array<String, 6> &arguments) {
	evasionTracker.Reset();
	intContext.Clear();
	isEvading = false;
	resumeScheduled = false;
	obstacles.Clear();
	MessageDebugf(
	    "DEBUG: -1, ID: %s, Sistema de evasión reseteado manualmente",
	    robotID.c_str());
}

//******************************************************************************
// SEARCH_OBJECT|color: busca un objeto rojo, verde o azul.
//
// SEARCH_OBJECT|color|x0|y0|x1|y1 limita la busqueda a ese rectangulo, en mm.
//
// Patrulla en RANDOM_WALK durante searchPatrolDurationMs; cada obstaculo que ve
// es un candidato al que se acerca a leerle el color (StateSearchApproach).
// ABORT_NAV la cancela.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleSearchObject(const std::array<String, 6> &arguments) {
	if (!frontSensorInitialized) {
		SendMessage(robots["Base"], "SEARCH: APDS9960 no disponible");
		return;
	}
	// Un SAMPLE o DECIDE en curso no debe sobrevivir con la urna B de antes.
	search.Reset();
	decision.Reset();
	strncpy(search.targetColor, arguments[1].c_str(),
	        sizeof(search.targetColor) - 1);
	search.targetColor[sizeof(search.targetColor) - 1] = '\0';
	search.hasZone = false;
	if (arguments[5] != "") {
		float x0 = arguments[2].toFloat(), y0 = arguments[3].toFloat();
		float x1 = arguments[4].toFloat(), y1 = arguments[5].toFloat();
		if (x1 <= x0 || y1 <= y0) {
			SendMessage(robots["Base"], "SEARCH: RECHAZADO, zona vacia (x1<=x0 o y1<=y0)");
			return;
		}
		search.zoneX0 = x0;
		search.zoneY0 = y0;
		search.zoneX1 = x1;
		search.zoneY1 = y1;
		search.hasZone = true;
	}
	search.active = true;
	frontSensor.enableColor(true);
	instructionList.clear();
	fsmInstruction[0] = RANDOM_WALK;
	fsmInstruction[1] = searchPatrolDurationMs;
	instructionList.push_back(fsmInstruction);
	state = READ_INSTRUCTION;
	MessageDebugf("DEBUG: -1, ID: %s, SEARCH: buscando objeto %s en "
	              "(%.0f,%.0f)-(%.0f,%.0f)",
	              robotID.c_str(), search.targetColor,
	              search.hasZone ? search.zoneX0 : 0.0f,
	              search.hasZone ? search.zoneY0 : 0.0f,
	              search.hasZone ? search.zoneX1 : arenaWidthMm,
	              search.hasZone ? search.zoneY1 : arenaHeightMm);
}

//******************************************************************************
// Arranca el muestreo en dos urnas: valida los colores y la duracion, y deja
// al robot patrullando en RANDOM_WALK con el canal de color prendido.
//
// Si algo no vale contesta a la Base con el prefijo del comando que lo pidio.
//
// @param a Color de la urna A.
// @param b Color de la urna B.
// @param seconds Duracion del muestreo.
// @param who Comando que lo pidio, para los mensajes ("SAMPLE", "DECIDE").
//
// @return true si arranco.
//******************************************************************************
bool StartSampling(const String &a, const String &b, long seconds,
                   const char *who) {
	char buf[96];
	if (!frontSensorInitialized) {
		snprintf(buf, sizeof(buf), "%s: APDS9960 no disponible", who);
		SendMessage(robots["Base"], buf);
		return false;
	}
	auto isColor = [](const String &s) {
		return s == "rojo" || s == "verde" || s == "azul";
	};
	if (!isColor(a) || !isColor(b) || a == b) {
		snprintf(buf, sizeof(buf),
		         "%s: RECHAZADO, van dos colores distintos de rojo/verde/azul", who);
		SendMessage(robots["Base"], buf);
		return false;
	}
	if (seconds < sampleMinS || seconds > sampleMaxS) {
		snprintf(buf, sizeof(buf), "%s: RECHAZADO, duracion fuera de %ld..%ld s",
		         who, sampleMinS, sampleMaxS);
		SendMessage(robots["Base"], buf);
		return false;
	}

	search.Reset();
	decision.Reset();
	strncpy(search.targetColor, a.c_str(), sizeof(search.targetColor) - 1);
	strncpy(search.colorB, b.c_str(), sizeof(search.colorB) - 1);
	search.sampling = true;
	search.sampleEndMs = millis() + (unsigned long)seconds * 1000UL;
	search.active = true;
	frontSensor.enableColor(true);
	instructionList.clear();
	fsmInstruction[0] = RANDOM_WALK;
	fsmInstruction[1] = (unsigned long)seconds * 1000UL;
	instructionList.push_back(fsmInstruction);
	state = READ_INSTRUCTION;
	MessageDebugf("DEBUG: -1, ID: %s, %s: %s contra %s durante %ld s",
	              robotID.c_str(), who, search.targetColor, search.colorB, seconds);
	return true;
}

//******************************************************************************
// SAMPLE|colorA|colorB[|segundos]: muestreo en dos urnas para percepcion
// colectiva.
//
// Patrulla como SEARCH_OBJECT, pero cada candidato que alcanza a leer lo
// clasifica en A, B o ninguno, lo cuenta, lo informa con SAMPLE y sigue
// patrullando; las aproximaciones agotadas tambien se cuentan. Termina a los
// segundos pedidos (sampleDefaultS si no vienen) o con ABORT_NAV, y en los dos
// casos manda SAMPLE_END con los totales. La zona es la cerca virtual
// (NAV_CONFIG|FENCE): no caben otros cuatro argumentos.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleSample(const std::array<String, 6> &arguments) {
	long seconds = arguments[3] == "" ? sampleDefaultS : arguments[3].toInt();
	StartSampling(arguments[1], arguments[2], seconds, "SAMPLE");
}

//******************************************************************************
// DECIDE|regla|colorA|colorB[|inicial[|segundos]]: decision colectiva sobre el
// muestreo en dos urnas.
//
// regla es dmvd, dmmd o dc (ver DecisionState). inicial es colorA, colorB o
// azar (por defecto azar); la Base reparte las opiniones iniciales cuando el
// experimento pide una proporcion fija. Muestrea como SAMPLE y ademas alterna
// explorar y difundir; manda DECISION a la Base en cada cambio de fase y al
// terminar. Las perillas (alcance, perdida, tiempos) van por CP_CONFIG.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleDecide(const std::array<String, 6> &arguments) {
	DecisionRule rule;
	if (arguments[1] == "dmvd") {
		rule = RULE_DMVD;
	} else if (arguments[1] == "dmmd") {
		rule = RULE_DMMD;
	} else if (arguments[1] == "dc") {
		rule = RULE_DC;
	} else {
		SendMessage(robots["Base"], "DECIDE: RECHAZADO, la regla es dmvd, dmmd o dc");
		return;
	}
	const String &a = arguments[2];
	const String &b = arguments[3];
	const String inicial = arguments[4] == "" ? String("azar") : arguments[4];
	if (inicial != a && inicial != b && inicial != "azar") {
		SendMessage(robots["Base"],
		            "DECIDE: RECHAZADO, la opinion inicial es colorA, colorB o azar");
		return;
	}
	long seconds = arguments[5] == "" ? sampleDefaultS : arguments[5].toInt();
	if (!StartSampling(a, b, seconds, "DECIDE")) {
		return;
	}
	decision.active = true;
	decision.rule = rule;
	if (inicial == "azar") {
		decision.opinion = random(2);
	} else {
		decision.opinion = (inicial == a) ? 0 : 1;
	}
	DecisionStartExploration();
}

//******************************************************************************
// CP_CONFIG[|clave|valor]: perillas de DECIDE (RAM, no NVS). Claves: RANGE (mm,
// 0 = sin limite), LOSS (% de OPINION perdidos), DISS_MEAN (s), EXPL_SAMPLES,
// EXPL_MAX (s) y LISTEN (0/1). Sin argumentos solo informa. Contesta siempre
// con todas.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleCpConfig(const std::array<String, 6> &arguments) {
	const String &key = arguments[1];
	const String &val = arguments[2];
	bool ok = true;
	if (key == "") {
		// solo informar
	} else if (val == "") {
		ok = false;
	} else if (key == "RANGE" && val.toFloat() >= 0) {
		cpRangeMm = val.toFloat();
	} else if (key == "LOSS" && val.toInt() >= 0 && val.toInt() <= 100) {
		cpLossPct = val.toInt();
	} else if (key == "DISS_MEAN" && val.toFloat() > 0) {
		cpDissMeanS = val.toFloat();
	} else if (key == "EXPL_SAMPLES" && val.toInt() >= 1) {
		cpExplSamples = val.toInt();
	} else if (key == "EXPL_MAX" && val.toFloat() > 0) {
		cpExplMaxS = val.toFloat();
	} else if (key == "LISTEN" && (val == "0" || val == "1")) {
		cpListenAlways = val.toInt();
	} else {
		ok = false;
	}
	char buf[128];
	snprintf(buf, sizeof(buf),
	         "CP_CONFIG%s: RANGE=%.0f LOSS=%d DISS_MEAN=%.1f EXPL_SAMPLES=%d "
	         "EXPL_MAX=%.0f LISTEN=%d",
	         ok ? "" : " RECHAZADO", cpRangeMm, cpLossPct, cpDissMeanS,
	         cpExplSamples, cpExplMaxS, cpListenAlways);
	SendMessage(robots["Base"], buf);
}

//******************************************************************************
// OPINION|id|x|y|color|calidad: lo difunde un robot que esta en fase de
// difusion. Lo escucha quien tambien difunde (o cualquiera con LISTEN=1), y lo
// descarta si es propio,
// si el emisor esta mas lejos que cpRangeMm, si el color no es de sus urnas o
// por la perdida simulada cpLossPct.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleOpinion(const std::array<String, 6> &arguments) {
	if (!decision.active || (!decision.disseminating && !cpListenAlways)) {
		return;
	}
	if (arguments[1] == robotID) {
		return;
	}
	if (cpLossPct > 0 && random(100) < cpLossPct) {
		return;
	}
	if (cpRangeMm > 0) {
		float d = CalculateDistance(robotPose.x, robotPose.y,
		                            arguments[2].toFloat(), arguments[3].toFloat());
		if (d > cpRangeMm) {
			return;
		}
	}
	uint8_t op;
	if (arguments[4] == search.targetColor) {
		op = 0;
	} else if (arguments[4] == search.colorB) {
		op = 1;
	} else {
		return;
	}
	decision.Hear(arguments[1].toInt(), op, arguments[5].toFloat());
}

//******************************************************************************
// COLOR_READ[|ganancia[|ms]]: una lectura RGBC del sensor de color, para
// calibrar.
//
// Con argumentos fija antes la exposicion, que queda hasta el proximo cambio o
// hasta reiniciar; asi se barre desde la consola sin recompilar. La respuesta
// repite la exposicion y la proximidad a la que se midio (que convierte
// mientras integra el color, y sin WiFi GET_STATUS no la actualiza), y si hay
// balance de blancos, los canales normalizados que mira MatchColor.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleColorRead(const std::array<String, 6> &arguments) {
	if (!frontSensorInitialized) {
		SendMessage(robots["Base"], "COLOR_READ: APDS9960 no disponible");
		return;
	}
	if (arguments[1] != "") {
		SetColorExposure(arguments[1].toInt(), arguments[2] != ""
		                                           ? arguments[2].toInt()
		                                           : colorIntegrationMs);
	}
	uint16_t r, g, b, c;
	frontSensor.enableProximity(true);
	ReadColorRaw(r, g, b, c);
	uint8_t prox = frontSensor.readProximity();
	frontSensor.enableProximity(isCentralCycleActive);
	char norm[40] = "";
	if (colorWbR && colorWbG && colorWbB) {
		snprintf(norm, sizeof(norm), " norm=%.2f/%.2f/%.2f", (float)r / colorWbR,
		         (float)g / colorWbG, (float)b / colorWbB);
	}
	char buf[150];
	snprintf(buf, sizeof(buf),
	         "COLOR: R=%u G=%u B=%u C=%u gain=%ux t=%ums prox=%u%s", r, g, b, c,
	         colorGain, colorIntegrationMs, prox, norm);
	SendMessage(robots["Base"], buf);
}

//******************************************************************************
// COLOR_WB[|R|G|B | RESET]: balance de blancos del sensor de color, propio de
// cada robot.
//
// Sin argumentos toma como patron neutro lo que el sensor tiene enfrente;
// con R|G|B lo fija a mano; RESET vuelve a comparar canales crudos. Lo que se
// guarda es la respuesta conjunta de sensor y luz, asi que solo vale medido a
// la distancia de lectura (proximidad >= searchProxNear) y con la luz de la
// arena; aun asi, a esa distancia no se repite bien (ver AttaBot.ino). Un patron
// mal medido es peor que no calibrar, porque deforma todas las clasificaciones
// sin avisar: se rechaza con algun canal en cero, con menos de colorWbMinClear
// de luz o con algun canal saturado.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleColorWhiteBalance(const std::array<String, 6> &arguments) {
	const uint16_t colorWbMinClear = 500;
	const uint16_t colorChannelMax = 65535;
	if (arguments[1] == "RESET") {
		SaveColorWhiteBalance(0, 0, 0);
		SendMessage(robots["Base"], "COLOR_WB: sin calibrar (canales crudos)");
		return;
	}

	uint16_t r, g, b, c = 0;
	if (arguments[3] != "") {
		r = arguments[1].toInt();
		g = arguments[2].toInt();
		b = arguments[3].toInt();
	} else {
		if (!frontSensorInitialized) {
			SendMessage(robots["Base"], "COLOR_WB: APDS9960 no disponible");
			return;
		}
		ReadColorRaw(r, g, b, c);
	}

	char buf[120];
	if (r == 0 || g == 0 || b == 0) {
		snprintf(buf, sizeof(buf),
		         "COLOR_WB: RECHAZADO — canal en cero (R=%u G=%u B=%u C=%u). "
		         "Acerca el patron o subi la exposicion.",
		         r, g, b, c);
		SendMessage(robots["Base"], buf);
		return;
	}
	if (c != 0 && c < colorWbMinClear) {
		snprintf(buf, sizeof(buf),
		         "COLOR_WB: RECHAZADO — muy oscuro (C=%u, hace falta >=500). "
		         "Subi la exposicion con COLOR_READ|64|100.",
		         c);
		SendMessage(robots["Base"], buf);
		return;
	}
	if (r >= colorChannelMax || g >= colorChannelMax || b >= colorChannelMax || c >= colorChannelMax) {
		snprintf(buf, sizeof(buf),
		         "COLOR_WB: RECHAZADO — canal SATURADO (R=%u G=%u B=%u C=%u). "
		         "Baja la exposicion.",
		         r, g, b, c);
		SendMessage(robots["Base"], buf);
		return;
	}

	SaveColorWhiteBalance(r, g, b);
	snprintf(buf, sizeof(buf),
	         "COLOR_WB: patron R=%u G=%u B=%u (gain=%ux t=%ums) GUARDADO", r, g, b,
	         colorGain, colorIntegrationMs);
	SendMessage(robots["Base"], buf);
}

//******************************************************************************
// COLOR_K[|k[|SAVE]]: cuanto tiene que destacar un canal sobre los otros dos
// para que MatchColor de el color por bueno.
//
// Sin argumentos informa el vigente; con k lo fija hasta reiniciar; con SAVE
// ademas lo guarda en NVS. Se aceptan valores de colorKMin a colorKMax: por
// debajo de 1 un canal "gana" sin destacar y dos colores coincidirian a la vez.
//
// @param arguments Comando partido.
//******************************************************************************
void HandleColorK(const std::array<String, 6> &arguments) {
	const float colorKMin = 1.0f;
	const float colorKMax = 5.0f;
	char buf[80];
	if (arguments[1] != "") {
		float k = arguments[1].toFloat();
		if (k < colorKMin || k > colorKMax) {
			snprintf(buf, sizeof(buf), "COLOR_K: RECHAZADO %.2f (rango 1.0-5.0)", k);
			SendMessage(robots["Base"], buf);
			return;
		}
		colorMatchK = k;
		if (arguments[2] == "SAVE") {
			preferences.begin("attabot-config", false);
			preferences.putFloat("color_k", colorMatchK);
			preferences.end();
		}
	}
	snprintf(buf, sizeof(buf), "COLOR_K: %.2f%s", colorMatchK,
	         arguments[2] == "SAVE" ? " (guardado)" : "");
	SendMessage(robots["Base"], buf);
}

//******************************************************************************
// ABORT_NAV: corta cualquier navegacion o busqueda en curso y deja el robot
// quieto.
//
// Tambien apaga el seguimiento del giro por IMU, para que el proximo TURN
// arranque de cero si se aborto a mitad de uno.
//
// @param arguments Comando partido (sin argumentos).
//******************************************************************************
void HandleAbortNav(const std::array<String, 6> &arguments) {
	nav.Reset();
	if (search.sampling) {
		FinishSampling("abortado");
	}
	if (search.active && frontSensorInitialized) {
		frontSensor.enableColor(false);
	}
	search.Reset();
	instructionList.clear();
	imuTurnActive       = false;
	imuTurnIsCorrection = false;
	imuTurnCorrCount    = 0;
	state = STOP;
	SendMessage(robots["Base"], "GT abortado");
	MessageDebugf("DEBUG: -1, ID: %s, Navegación abortada manualmente",
	              robotID.c_str());
}

//******************************************************************************
// GET_YAW: informa el yaw de la IMU, si esta disponible, y el modulo de la
// gravedad medida, con la forma YAW|valor|disponible|gravedad.
//
// @param arguments Comando partido (sin argumentos).
//******************************************************************************
void HandleGetYaw(const std::array<String, 6> &arguments) {
	char buffer[60];
	snprintf(buffer, sizeof(buffer), "YAW|%.2f|%d|%.3f",
	         yaw, (int)imuAvailable, imuGravity);
	SendMessage(robots["Base"], buffer);
}

// ============================================================================
// ENTRADA DEL PROTOCOLO
// ============================================================================

//******************************************************************************
// Lee un datagrama UDP, si hay, y lo despacha.
//******************************************************************************
void ReadUdpPackets() {
	int packetBytes = udp.parsePacket();
	if (!packetBytes) {
		return;
	}

	int len = udp.read(receivedPacket, sizeof(receivedPacket) - 1);
	if (len > 0) {
		receivedPacket[len] = 0;
	}
	DebugSerialPrintf("Recibidos %d bytes de %s: %s\n", packetBytes,
	                  udp.remoteIP().toString().c_str(), receivedPacket);

	DispatchCommand(String(receivedPacket));
}

//******************************************************************************
// Parte un comando en nombre y argumentos y lo manda al handler que corresponda.
//
// Lo usan el UDP y la consola serie. Un comando desconocido se ignora.
//
// @param command Mensaje completo.
//******************************************************************************
void DispatchCommand(String command) {
	std::array<String, 6> arguments = SeparateCommand(command, '|');
	command = arguments[0];

	if (command == "CONFIG") {
		HandleConfig(arguments);
	} else if (command == "MOVE" || command == "TURN" || command == "WAIT" ||
	           command == "RANDOMW" || command == "MESSAGE_BASE") {
		HandleMovementCommand(arguments, command);
	} else if (command == "RESET") {
		HandleReset(arguments);
	} else if (command == "PID") {
		HandlePID(arguments);
	} else if (command == "KFPID") {
		HandleKalmanPID(arguments);
	} else if (command == "POSE") {
		HandlePose(arguments);
	} else if (command == "SETPPR") {
		HandleSetPPR(arguments);
	} else if (command == "GETPPR") {
		HandleGetPPR(arguments);
	} else if (command == "CHECK_OBSTACLE") {
		HandleCheckObstacle(arguments);
	} else if (command == "OBSTACLE_DETECTED") {
		HandleObstacleDetected(arguments);
	} else if (command == "COUNT_MESSAGE") {
		HandleCountMessage(arguments);
	} else if (command == "SEND_COUNT_MESSAGE") {
		HandleSendCountMessage(arguments);
	} else if (command == "MEET") {
		HandleMeet(arguments);
	} else if (command == "CONGREGATION") {
		HandleCongregation(arguments);
	} else if (command == "FORMATION") {
		HandleFormation(arguments);
	} else if (command == "GT") {
		HandleNavigationTarget(arguments);
	} else if (command == "POSITION_RESPONSE") {
		HandlePositionResponse(arguments);
	} else if (command == "LEADER_POSITION") {
		HandleLeaderPosition(arguments);
	} else if (command == "CANCEL_CONGREGATION") {
		HandleCancelCongregation(arguments);
	} else if (command == "DISPERSE") {
		HandleDisperse(arguments);
	} else if (command == "NEIGHBOR_POSITIONS") {
		HandleNeighborPositions(arguments);
	} else if (command == "CLEAR_EVASION") {
		HandleClearEvasion(arguments);
	} else if (command == "NAV_CONFIG") {
		HandleNavConfig(arguments);
	} else if (command == "SENSOR_MASK") {
		HandleSensorMask(arguments);
	} else if (command == "SENSOR_THRESHOLD") {
		HandleSensorThreshold(arguments);
	} else if (command == "SELFTEST") {
		HandleSelftest(arguments);
	} else if (command == "EKF_NAV") {
		HandleEKFNav(arguments);
	} else if (command == "GET_STATUS") {
		HandleGetStatus(arguments);
	} else if (command == "RESET_EVASION") {
		HandleResetEvasion(arguments);
	} else if (command == "SEARCH_OBJECT") {
		HandleSearchObject(arguments);
	} else if (command == "SAMPLE") {
		HandleSample(arguments);
	} else if (command == "DECIDE") {
		HandleDecide(arguments);
	} else if (command == "CP_CONFIG") {
		HandleCpConfig(arguments);
	} else if (command == "OPINION") {
		HandleOpinion(arguments);
	} else if (command == "COLOR_READ") {
		HandleColorRead(arguments);
	} else if (command == "COLOR_WB") {
		HandleColorWhiteBalance(arguments);
	} else if (command == "COLOR_K") {
		HandleColorK(arguments);
	} else if (command == "ABORT_NAV") {
		HandleAbortNav(arguments);
	} else if (command == "GET_YAW") {
		HandleGetYaw(arguments);
	}
}
