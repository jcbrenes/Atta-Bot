// La maquina de estados: loop() y los estados que despacha.
//
// Cada ciclo lee sensores, atiende la radio y avanza el estado en curso. Los
// estados se encolan en instructionList y READ_INSTRUCTION los va sacando.
//
// Arduino concatena todos los .ino de la carpeta en una sola unidad de
// traduccion — primero AttaBot.ino, despues el resto en orden alfabetico — asi
// que las constantes, las variables globales y las declaraciones forward viven
// en AttaBot.ino y desde aca se ven directo, sin extern ni cabeceras.

// ============================================================================
// ESTADOS DE LA FSM
// ============================================================================

//******************************************************************************
// Espera pasiva de instructionValue ms.
//
// Es el unico estado que atiende el OTA, asi que el robot solo acepta una
// actualizacion cuando esta quieto. Al vencer el plazo pasa a leer la proxima
// instruccion, salvo que el movimiento anterior no haya terminado: ahi
// retrocede primero.
//******************************************************************************
void StateWait() {
	ArduinoOTA.handle();

	if ((millis() - movement.previousMillis) >= instructionValue) {
		movement.previousMillis = millis();
		ResetPID();
		if (movementReady) {
			state = READ_INSTRUCTION;
		} else {
			direction = '-';
			state = REVERSE;
		}
	}
}

//******************************************************************************
// Avanza instructionValue mm en linea recta.
//
// Si un sensor ve un obstaculo a mitad de camino, guarda en intContext cuanto
// faltaba y corta: RESUME_AFTER_EVASION retoma justo ese resto en vez de
// repetir el tramo entero.
//******************************************************************************
void StateMove() {
	movementReady = MoveDistanceByWheel(instructionValue, instructionValue);

	if (movementReady) {
		MessageDebugf("DEBUG: -1, ID: %s, Movimiento completado",
		              robotID.c_str());
		intContext.Clear();
		isEvading = false;
		state = STOP;

	} else if (obstacles.HasAnyObstacle() && !isEvading) {
		obstacles.UpdateBitmap();

		intContext.wasInterrupted = true;
		intContext.previousState = MOVE;
		intContext.leftPulsesBeforeStop = movement.pastLeftPulseCount;
		intContext.rightPulsesBeforeStop = movement.pastRightPulseCount;

		float avgTraveled =
		    (movement.pastLeftPulseCount + movement.pastRightPulseCount) / 2.0 *
		    millimetersPerPulse;
		intContext.remainingValue = instructionValue - avgTraveled;

		isEvading = true;
		evasionStartTime = millis();

		MessageDebugf("DEBUG: -1, ID: %s, MOVE interrumpido: restante=%.1fmm",
		              robotID.c_str(), intContext.remainingValue);

		state = STOP;
	}
}

//******************************************************************************
// Gira en el lugar el arco instructionValue.
//
// Con IMU es lazo cerrado en yaw: acumula el giro real (desenrollando el salto
// de 360 a 0), re-apunta el arco restante en cada ciclo y frena
// imuTurnBrakeLead antes para que la inercia complete el giro. Despues de
// cortar los motores sigue midiendo imuTurnSettleMs, asi la verificacion
// incluye esa inercia, y si el residuo supera imuTurnTolerance encola una
// correccion, hasta imuTurnMaxCorrections. Las correcciones van sin brake-lead:
// el arco es chico y con lead se cancelarian solas. El objetivo lo define la IMU
// y no la geometria supuesta, asi que la rueda loca o un centerToWheelDistance
// mal calibrado no dejan deficit.
//
// Si el yaw deja de avanzar (IMU muda o congelada) y una rueda ya anduvo mas de
// imuTurnFailsafeFactor veces el arco, cierra por encoders para no girar
// infinito. Sin IMU gira a ciegas por distancia de rueda. Si un obstaculo lo
// interrumpe, guarda el resto como StateMove.
//******************************************************************************
void StateTurn() {
	if (imuAvailable && !imuTurnActive) {
		imuTurnActive      = true;
		imuTurnStartYaw    = yaw;
		imuTurnPrevYaw     = yaw;
		imuTurnAccumDeg    = 0.0f;
		imuTurnSettleUntil = 0;
		imuTurnTargetDeg = (instructionValue / centerToWheelDistance) * RAD_TO_DEG;
	}

	if (imuAvailable && imuTurnActive) {
		float dYaw = yaw - imuTurnPrevYaw;
		if (dYaw > 180.0f) {
			dYaw -= 360.0f;
		}
		if (dYaw < -180.0f) {
			dYaw += 360.0f;
		}
		imuTurnAccumDeg += dYaw * yawScale;
		imuTurnPrevYaw   = yaw;

		if (imuTurnSettleUntil != 0) {
			if (millis() < imuTurnSettleUntil) {
				return;
			}
			imuTurnSettleUntil = 0;

			float delta = imuTurnAccumDeg;
			float error = imuTurnTargetDeg - delta;
			MessageDebugf("DEBUG: -1, ID: %s, TURN IMU: objetivo=%.1f° real=%.1f° error=%.1f° corr#%d (yaw %.1f→%.1f)",
			              robotID.c_str(), imuTurnTargetDeg, delta, error,
			              imuTurnCorrCount, imuTurnStartYaw, yaw);

			if (abs(error) > imuTurnTolerance &&
			    imuTurnCorrCount < imuTurnMaxCorrections) {
				float corrArc = DegToArc(error);
				fsmInstruction[0] = TURN;
				fsmInstruction[1] = corrArc;
				instructionList.push_front(fsmInstruction);
				imuTurnIsCorrection = true;
				imuTurnCorrCount++;
				MessageDebugf("DEBUG: -1, ID: %s, TURN corrección #%d: %.1f° (arc=%.1fmm)",
				              robotID.c_str(), imuTurnCorrCount, error, corrArc);
			} else {
				imuTurnIsCorrection = false;
				imuTurnCorrCount    = 0;
			}
			imuTurnActive = false;
			movementReady = true;
		} else {
			float leftTraveled  = movement.leftPulseCount * millimetersPerPulse;
			float rightTraveled = movement.rightPulseCount * millimetersPerPulse;

			if (fabs(leftTraveled) > fabs(instructionValue) * imuTurnFailsafeFactor + imuTurnFailsafeMarginMm) {
				MessageDebugf("DEBUG: -1, ID: %s, TURN failsafe: yaw estancado "
				              "(%.1f° de %.1f°), cierro por encoders",
				              robotID.c_str(), imuTurnAccumDeg, imuTurnTargetDeg);
				imuTurnActive       = false;
				imuTurnIsCorrection = false;
				imuTurnCorrCount    = 0;
				movementReady       = true;
			} else {
				float lead = imuTurnIsCorrection
				                 ? 0.0f
				                 : ((imuTurnTargetDeg >= 0) ? imuTurnBrakeLead
				                                            : -imuTurnBrakeLead);
				float remainingArc =
				    DegToArc(imuTurnTargetDeg - lead - imuTurnAccumDeg);
				bool reached = MoveDistanceByWheel(leftTraveled + remainingArc,
				                                   rightTraveled - remainingArc);
				if (reached) {
					ConfigureHBridge(0, 0);
					imuTurnSettleUntil = millis() + imuTurnSettleMs;
				}
				movementReady = false;
			}
		}
	} else {
		movementReady = MoveDistanceByWheel(instructionValue, -instructionValue);
	}

	if (movementReady) {
		MessageDebugf("DEBUG: -1, ID: %s, Giro completado", robotID.c_str());
		intContext.Clear();
		isEvading = false;
		state = STOP;

	} else if (obstacles.HasAnyObstacle() && !isEvading) {
		obstacles.UpdateBitmap();

		intContext.wasInterrupted = true;
		intContext.previousState = TURN;
		intContext.leftPulsesBeforeStop = movement.pastLeftPulseCount;

		float traveled = movement.pastLeftPulseCount * millimetersPerPulse;
		intContext.remainingValue = instructionValue - traveled;

		isEvading = true;
		evasionStartTime = millis();

		float angleRemaining =
		    (intContext.remainingValue / centerToWheelDistance) * RAD_TO_DEG;
		MessageDebugf("DEBUG: -1, ID: %s, TURN interrumpido: restante=%.1f°",
		              robotID.c_str(), angleRemaining);

		if (obstacles.centralObstacle) {
			movementReady = false;
		}

		imuTurnActive = false;
		imuTurnIsCorrection = false;
		imuTurnCorrCount = 0;
		state = STOP;
	}
}

//******************************************************************************
// Camina al azar durante instructionValue ms.
//
// Mientras quede tiempo se re-encola a si mismo con el resto y agrega delante
// un tramo que sortea SelectMovementRW. Al vencerse vuelve a leer la cola.
//******************************************************************************
void StateRandomWalk() {
	if (previousMillisRW == 0) {
		previousMillisRW = millis();
	}

	currentMillis = millis();
	millisDifference = currentMillis - previousMillisRW;
	if (millisDifference < instructionValue) {
		previousMillisRW = currentMillis;
		fsmInstruction[0] = RANDOM_WALK;
		fsmInstruction[1] = instructionValue - millisDifference;
		instructionList.push_front(fsmInstruction);
		SelectMovementRW();
	} else {
		previousMillisRW = 0;
		MessageDebugf("DEBUG: -1, ID: %s, Random Walk terminado",
		              robotID.c_str());
	}

	state = READ_INSTRUCTION;
}

//******************************************************************************
// Retrocede reverseDistance para despegarse de lo que bloquee antes de
// reintentar.
//******************************************************************************
void StateReverse() {
	movementReady = MoveDistanceByWheel(reverseDistance, reverseDistance);

	if (movementReady) {
		obstacleDetected = true;
		MessageDebugf("DEBUG: -1, ID: %s, Retroceso completado", robotID.c_str());
		state = STOP;
	} else if (obstacles.HasAnyObstacle() && !isEvading) {
		MessageDebugf("DEBUG: -1, ID: %s, Obstáculo durante retroceso!",
		              robotID.c_str());
		state = STOP;
	}
}

//******************************************************************************
// Corta los motores y decide que sigue.
//
// Si el movimiento habia terminado bien, vuelve a WAIT; si se corto por un
// obstaculo, le manda la pose a la Base y va a identificar que lo bloquea.
//******************************************************************************
void StateStop() {
	ConfigureHBridge(0, 0);

	if (movementReady == true) {
		if (!intContext.wasInterrupted) {
			isEvading = false;
			resumeScheduled = false;
		}

		state = WAIT;
		instructionValue = instructionCompletedDelay;

	} else {
		SendPose();
		state = IDENTIFY_OBSTACLE;
	}
}

//******************************************************************************
// Saca la proxima instruccion de la cola y salta a su estado.
//
// Con la cola vacia vuelve a WAIT. El bitmap de obstaculos se limpia solo si no
// se viene de una evasion ni de una instruccion interrumpida, porque en esos
// casos todavia hace falta saber que sensor disparo. Con debug activo informa
// cada MOVE y TURN que sale de la cola, con su valor.
//******************************************************************************
void StateReadInstruction() {
	if (!isEvading && !intContext.wasInterrupted) {
		obstacles.Clear();
	}

	if (!instructionList.empty()) {
		fsmInstruction = instructionList.front();
		instructionList.pop_front();
		instructionValue = fsmInstruction[1];
		state = static_cast<RobotState>(fsmInstruction[0]);
		direction = instructionValue > 0 ? '+' : '-';
		if (state == TURN || state == MOVE) {
			MessageDebugf("DEBUG: -1, ID: %s, READ: estado=%d valor=%.2f (quedan %d)",
			              robotID.c_str(), (int)state, instructionValue,
			              (int)instructionList.size());
		}

	} else {
		state = WAIT;
		instructionValue = instructionCompletedDelay;
	}
}

//******************************************************************************
// Le avisa a la Base que termino la secuencia de instrucciones.
//
// Con instructionValue igual a messageBaseReady manda READY; con otro valor,
// un mensaje vacio.
//******************************************************************************
void StateMessageBase() {
	const char *message = "";
	if (instructionValue == messageBaseReady) {
		message = "READY";
	}

	SendMessage(robots["Base"], message);
	state = WAIT;
	instructionValue = instructionCompletedDelay;
}

//******************************************************************************
// Decide si lo que bloquea es otro robot o un obstaculo del escenario.
//
// Espera obstacleWaitTime a que llegue un OBSTACLE_DETECTED de algun companero:
// si llega, espera robotObstacleWaitMs a que se aparte; si no, el obstaculo es
// fijo y hay que evadirlo.
//******************************************************************************
void StateIdentifyObstacle() {
	currentMillis = millis();
	if (obstacles.robotDetected) {
		state = WAIT;
		instructionValue = robotObstacleWaitMs;
		MessageDebugf("DEBUG: -1, ID: %s, Obstáculo encontrado es robot id: %s",
		              robotID.c_str(), obstacles.fromRobotID.c_str());
	} else if ((currentMillis - movement.previousMillis) >= obstacleWaitTime) {
		movement.previousMillis = currentMillis;
		state = ACTIVE_EVASION;
		instructionValue = 0;
		MessageDebugf("DEBUG: -1, ID: %s, Obstáculo encontrado no es un robot",
		              robotID.c_str());
	}
}

//******************************************************************************
// Le pide la pose a la Base y espera el POSITION_RESPONSE para dar el siguiente
// paso de navegacion.
//
// Sin IP de Base aborta. Si la respuesta no llega a tiempo sigue con la pose del
// EKF (BLIND_NAV) mientras el filtro este sano, no se hayan agotado
// BLIND_NAV_MAX_STEPS pasos a ciegas y su incertidumbre este bajo
// BLIND_NAV_MAX_SIGMA: perder de vista el marcador un rato no puede dejar al
// robot plantado el resto de la prueba. En ese caso encadena lo mismo que
// HandlePositionResponse cuando si llega la pose: recalcula el slot, da el paso
// de navegacion y pasa a consumir la cola. Agotado el respaldo, se detiene y le
// dice a la Base por que.
//******************************************************************************
void StateRequestPosition() {
	if (robots.find("Base") == robots.end() ||
	    robots["Base"] == IPAddress(0, 0, 0, 0)) {
		MessageDebugf("DEBUG: -1, ID: %s, No hay IP de base — abortando nav",
		              robotID.c_str());
		congregation.CompleteRequest();
		state = WAIT;
		instructionValue = navAbortWaitMs;
		return;
	}

	if (!congregation.waitingForResponse) {
		SendMessage(robots["Base"], "REQUEST_POSITION");
		MessageDebugf("DEBUG: -1, ID: %s, Solicitud enviada: REQUEST_POSITION",
		              robotID.c_str());
		congregation.StartRequest();
	}

	if (congregation.HasTimedOut()) {
		congregation.CompleteRequest();

		if (ekf.initialized && ekf.IsHealthy() &&
		    blindNavSteps < BLIND_NAV_MAX_STEPS &&
		    ekf.PosSigma() < BLIND_NAV_MAX_SIGMA) {
			blindNavSteps++;
			robotPose.x = ekf.x;
			robotPose.y = ekf.y;
			robotPose.angle = ekf.AngleDeg();
			congregation.poseFresh = true;

			char buffer[110];
			snprintf(buffer, sizeof(buffer),
			         "BLIND_NAV|%d|%d|%.0f|%.0f|%.0f|%.0f", blindNavSteps,
			         BLIND_NAV_MAX_STEPS, robotPose.x, robotPose.y, robotPose.angle,
			         ekf.PosSigma());
			SendMessage(robots["Base"], buffer);
			MessageDebugf("DEBUG: -1, ID: %s, Timeout de cámara — navegando con EKF "
			              "(%d/%d, σ=%.0fmm)",
			              robotID.c_str(), blindNavSteps, BLIND_NAV_MAX_STEPS,
			              ekf.PosSigma());

			if (congregation.hasGlobalTarget && !congregation.isLeader) {
				UpdateCongregationGoal(congregation.globalTargetX,
				                       congregation.globalTargetY, 0.0f);
			}
			if (nav.isActive) {
				ReactiveNavStep();
			} else if (nav.pendingInit) {
				nav.pendingInit = false;
				nav.Start(nav.goalX, nav.goalY);
				ReactiveNavStep();
			}
			state = READ_INSTRUCTION;
			instructionValue = 0;
			return;
		}

		char buffer[120];
		snprintf(buffer, sizeof(buffer),
		         "WARNING: nav detenida sin pose. EKF %s, pasos a ciegas %d/%d, "
		         "σ=%.0fmm",
		         (ekf.initialized && ekf.IsHealthy()) ? "sano" : "no disponible",
		         blindNavSteps, BLIND_NAV_MAX_STEPS,
		         ekf.initialized ? ekf.PosSigma() : 0.0f);
		SendMessage(robots["Base"], buffer);
		MessageDebugf("DEBUG: -1, ID: %s, %s", robotID.c_str(), buffer);
		state = WAIT;
		instructionValue = navAbortWaitMs;
		return;
	}

	if (congregation.positionReceived) {
		MessageDebugf("DEBUG: -1, ID: %s, Posición recibida",
		              robotID.c_str());
		congregation.CompleteRequest();
		congregation.positionReceived = false;
		blindNavSteps = 0;

		state = READ_INSTRUCTION;
		instructionValue = 0;
	}
}

//******************************************************************************
// Evade el obstaculo que bloquea al robot.
//
// Si solo disparo el sensor central, el patron se normaliza a
// obstaclePatternCenter. Con una busqueda activa, un obstaculo central es un
// CANDIDATO: en vez de evadir, se acerca despacio a leerle el color
// (SEARCH_APPROACH). Datos de obstaculo mas viejos que evasionDataMaxAgeMs se
// descartan y se vuelve a mirar.
//
// La maniobra sale de la tabla evade* segun el patron (retroceso si el
// obstaculo esta al frente, giro y avance). Tras varias evasiones seguidas en el
// mismo punto, evasionTracker asume deadlock y hace un escape comprometido:
// retroceso largo, giro de escapeTurnDeg hacia el lado cuyo tramo de
// escapeMoveMm queda mas lejos de las paredes, y avance. Antes era un giro de
// 180 grados a ciegas que dejaba al robot rebotando en la misma esquina. Si la
// evasion interrumpio una instruccion, encola RESUME_AFTER_EVASION para retomarla.
//******************************************************************************
void StateActiveEvasion() {
	const float noScore = -1.0e9f;
	if (!obstacles.HasAnyObstacle()) {
		MessageDebugf(
		    "DEBUG: -1, ID: %s, ACTIVE_EVASION sin obstáculo. Abortando.",
		    robotID.c_str());
		obstacles.Clear();
		state = READ_INSTRUCTION;
		return;
	}

	if (obstacles.obstacleSensors == 0 && obstacles.centralObstacle) {
		obstacles.obstacleSensors = obstaclePatternCenter;
	}

	if (search.active && obstacles.centralObstacle) {
		instructionList.clear();
		obstacleDetected = false;
		isEvading = false;
		resumeScheduled = false;
		intContext.Clear();
		obstacles.Clear();
		search.approachStart = millis();
		ConfigureHBridge(SEARCH_CREEP_PWM, SEARCH_CREEP_PWM);
		MessageDebugf("DEBUG: -1, ID: %s, SEARCH: candidato central — aproximando",
		              robotID.c_str());
		state = SEARCH_APPROACH;
		return;
	}

	unsigned long timeSinceDetection = millis() - evasionStartTime;
	if (timeSinceDetection > evasionDataMaxAgeMs) {
		MessageDebugf("DEBUG: -1, ID: %s, Datos de obstáculo obsoletos (%lums). "
		              "Re-escaneando.",
		              robotID.c_str(), timeSinceDetection);
		state = STOP;
		return;
	}

	evasionTracker.RecordEvasion();

	int avoidanceDistance = 0;
	int avoidanceAngle = 0;
	bool needsRetreat = evasionTracker.ShouldRetreat();

	if (needsRetreat) {
		MessageDebugf(
		    "DEBUG: -1, ID: %s, Ejecutando retroceso forzado (evasiones: %d)",
		    robotID.c_str(), evasionTracker.consecutiveEvasions);

		std::deque<std::array<float, 2>> retreatSequence;

		fsmInstruction[0] = REVERSE;
		fsmInstruction[1] = reverseDistance * forcedRetreatFactor;
		retreatSequence.push_back(fsmInstruction);

		float escAng   = escapeTurnDeg;
		float bestScore = noScore;
		for (int s = -1; s <= 1; s += 2) {
			float th = DegToRad(robotPose.angle + s * escapeTurnDeg);
			float ex = robotPose.x + escapeMoveMm * cos(th);
			float ey = robotPose.y + escapeMoveMm * sin(th);
			float score = min(min(ex, arenaWidthMm - ex),
			                  min(ey, arenaHeightMm - ey));
			if (score > bestScore) {
				bestScore = score;
				escAng    = s * escapeTurnDeg;
			}
		}

		MessageDebugf("DEBUG: -1, ID: %s, Escape de deadlock: rodeo %.0f° hacia interior",
		              robotID.c_str(), escAng);

		fsmInstruction[0] = TURN;
		fsmInstruction[1] = DegToArc(escAng);
		retreatSequence.push_back(fsmInstruction);

		fsmInstruction[0] = MOVE;
		fsmInstruction[1] = escapeMoveMm;
		retreatSequence.push_back(fsmInstruction);

		for (auto it = retreatSequence.rbegin(); it != retreatSequence.rend();
		     ++it) {
			instructionList.push_front(*it);
		}

		evasionTracker.Reset();

	} else {
		if (obstacles.obstacleSensors == obstaclePatternLeft) {
			avoidanceAngle = evadeSideAngleDeg;
			avoidanceDistance = evadeSideAdvanceMm;
		} else if (obstacles.obstacleSensors == obstaclePatternRight) {
			avoidanceAngle = -evadeSideAngleDeg;
			avoidanceDistance = evadeSideAdvanceMm;
		} else if (obstacles.obstacleSensors == obstaclePatternCenter) {
			avoidanceAngle = (random(2) == 0) ? evadeFrontAngleDeg : -evadeFrontAngleDeg;
			avoidanceDistance = evadeFrontAdvanceMm;
		} else if (obstacles.obstacleSensors == obstaclePatternLeftCenter) {
			avoidanceAngle = evadeCornerAngleDeg;
			avoidanceDistance = evadeCornerAdvanceMm;
		} else if (obstacles.obstacleSensors == obstaclePatternCenterRight) {
			avoidanceAngle = -evadeCornerAngleDeg;
			avoidanceDistance = evadeCornerAdvanceMm;
		} else if (obstacles.obstacleSensors == obstaclePatternAll) {
			avoidanceAngle = (random(2) == 0) ? evadeBlockedAngleDeg : -evadeBlockedAngleDeg;
			avoidanceDistance = evadeBlockedAdvanceMm;
		}

		if (!obstacles.HasAnyObstacle()) {
			MessageDebugf("DEBUG: -1, ID: %s, Obstáculo desapareció durante "
			              "cálculo de evasión",
			              robotID.c_str());
			obstacles.Clear();
			state = READ_INSTRUCTION;
			return;
		}

		std::deque<std::array<float, 2>> evasionSequence;

		if (obstacles.obstacleSensors & obstaclePatternCenter ||
		    obstacles.obstacleSensors == obstaclePatternAll) {
			fsmInstruction[0] = REVERSE;
			fsmInstruction[1] = reverseDistance * evadeFrontRetreatFactor;
			evasionSequence.push_back(fsmInstruction);
		}

		if (avoidanceAngle != 0) {
			fsmInstruction[0] = TURN;
			fsmInstruction[1] = DegToArc(avoidanceAngle);
			evasionSequence.push_back(fsmInstruction);
		}

		if (avoidanceDistance > 0) {
			fsmInstruction[0] = MOVE;
			fsmInstruction[1] = avoidanceDistance;
			evasionSequence.push_back(fsmInstruction);
		}

		for (auto it = evasionSequence.rbegin(); it != evasionSequence.rend();
		     ++it) {
			instructionList.push_front(*it);
		}
	}

	if (intContext.wasInterrupted && !resumeScheduled) {
		fsmInstruction[0] = RESUME_AFTER_EVASION;
		fsmInstruction[1] = 0;
		instructionList.push_back(fsmInstruction);
		resumeScheduled = true;
	}

	obstacleDetected = false;

	state = READ_INSTRUCTION;

	MessageDebugf("DEBUG: -1, ID: %s, Evasión: patrón=%s, giro=%d°, "
	              "avance=%dmm, forzado=%d",
	              robotID.c_str(), obstacles.GetObstaclePattern().c_str(),
	              avoidanceAngle, avoidanceDistance, needsRetreat);
}

//******************************************************************************
// Retoma la instruccion que la evasion interrumpio y limpia su rastro.
//
// Con una navegacion activa no termina a ciegas el tramo cortado: pide la pose
// para recalcular la ruta. Si no, re-encola el resto guardado en intContext,
// salvo que sea menor que resumeMinMoveMm o resumeMinTurnDeg.
//******************************************************************************
void StateResumeAfterEvasion() {
	if (!intContext.wasInterrupted) {
		resumeScheduled = false;
		obstacles.Clear();
		state = READ_INSTRUCTION;
		return;
	}

	MessageDebugf(
	    "DEBUG: -1, ID: %s, Resumiendo: estado=%d, valor=%.1f",
	    robotID.c_str(), intContext.previousState, intContext.remainingValue);

	if (nav.isActive) {
		MessageDebugf(
		    "DEBUG: -1, ID: %s, GT activo: solicitando posición post-evasión",
		    robotID.c_str());
		fsmInstruction[0] = REQUEST_POSITION;
		fsmInstruction[1] = 0;
		instructionList.push_front(fsmInstruction);

	} else {
		switch (intContext.previousState) {
		case MOVE: {
			if (intContext.remainingValue > resumeMinMoveMm) {
				fsmInstruction[0] = MOVE;
				fsmInstruction[1] = intContext.remainingValue;
				instructionList.push_front(fsmInstruction);

				MessageDebugf("DEBUG: -1, ID: %s, Reanudando MOVE: %.1fmm restantes",
				              robotID.c_str(), intContext.remainingValue);
			}
			break;
		}

		case TURN: {
			float angleRemaining = abs(
			    (intContext.remainingValue / centerToWheelDistance) * RAD_TO_DEG);
			if (angleRemaining > resumeMinTurnDeg) {
				fsmInstruction[0] = TURN;
				fsmInstruction[1] = intContext.remainingValue;
				instructionList.push_front(fsmInstruction);

				MessageDebugf("DEBUG: -1, ID: %s, Reanudando TURN: %.1f° restantes",
				              robotID.c_str(), angleRemaining);
			}
			break;
		}
		}
	}

	intContext.Clear();
	resumeScheduled = false;
	isEvading = false;
	obstacles.Clear();

	evasionTracker.Reset();

	state = READ_INSTRUCTION;
}

//******************************************************************************
// Se acerca despacio al candidato de la busqueda y le lee el color.
//
// Avanza con SEARCH_CREEP_PWM (ya puesto al entrar al estado) hasta que la
// proximidad llega a SEARCH_PROX_NEAR, unos pocos cm, que es donde la lectura de
// color es confiable. Ahi se detiene, espera una lectura valida y clasifica con
// MatchColor. Si es el color buscado avisa OBJECT_FOUND a la Base, con el objeto
// a searchObjectAheadMm frente al robot; si no lo es, o si no llega antes de
// SEARCH_APPROACH_TIMEOUT, evade y vuelve a patrullar.
//******************************************************************************
void StateSearchApproach() {
	if (!search.active || !frontSensorInitialized) {
		ConfigureHBridge(0, 0);
		state = READ_INSTRUCTION;
		return;
	}

	if (millis() - search.approachStart > SEARCH_APPROACH_TIMEOUT) {
		ConfigureHBridge(0, 0);
		MessageDebugf("DEBUG: -1, ID: %s, SEARCH: aproximación agotada — evadiendo",
		              robotID.c_str());
		SearchEvadeAndResume();
		return;
	}

	if (frontSensor.readProximity() < SEARCH_PROX_NEAR) {
		return;
	}

	ConfigureHBridge(0, 0);
	if (!frontSensor.colorDataReady()) {
		return;
	}
	uint16_t r, g, b, c;
	frontSensor.getColorData(&r, &g, &b, &c);
	bool match = MatchColor(search.targetColor, r, g, b, c);
	MessageDebugf("DEBUG: -1, ID: %s, SEARCH: RGBC=%u,%u,%u,%u → %s",
	              robotID.c_str(), r, g, b, c,
	              match ? search.targetColor : "no coincide");

	if (match) {
		float ox = robotPose.x + searchObjectAheadMm * cos(DegToRad(robotPose.angle));
		float oy = robotPose.y + searchObjectAheadMm * sin(DegToRad(robotPose.angle));
		char buf[80];
		snprintf(buf, sizeof(buf), "OBJECT_FOUND|%s|%.0f|%.0f|%s",
		         robotID.c_str(), ox, oy, search.targetColor);
		SendMessage(robots["Base"], buf);
		MessageDebugf("DEBUG: -1, ID: %s, OBJETO %s ENCONTRADO en (%.0f,%.0f)",
		              robotID.c_str(), search.targetColor, ox, oy);
		search.Reset();
		frontSensor.enableColor(false);
		instructionList.clear();
		ledCtrl.setSolid(0, 255, 0, maxBrightness);
		state = STOP;
	} else {
		SearchEvadeAndResume();
	}
}

// ============================================================================
// LOOP PRINCIPAL
// ============================================================================

//******************************************************************************
// Ciclo principal: mantenimiento de cada vuelta y despacho del estado en curso.
//
// El sensor de color y la consola serie se atienden antes del corte por WiFi,
// asi se puede calibrar el color por USB con el robot fuera de la red. Sin WiFi
// no se hace nada mas. Con red lee la radio y los sensores, la IMU cada
// imuReadInterval (y con ella avanza el EKF), y manda a la Base la telemetria
// EKF_POSE cada ekfReportInterval: pose, sigma y distancia integrada desde la
// ultima correccion, para medir cuanto deriva el filtro durante las corridas.
// Es solo salida y no toca el control. Los campos nuevos van al final, asi los
// lectores viejos que solo toman los tres primeros siguen funcionando.
//******************************************************************************
void loop() {
	ledCtrl.update();
	WiFiStatus();
	SetupFrontSensor();
#ifdef DebugSerial
	ReadSerialCommands();
#endif
	if (WiFi.status() != WL_CONNECTED) {
		return;
	}
	ReadUdpPackets();
	ReadSensors();

	if (imuAvailable && (millis() - lastImuRead >= imuReadInterval)) {
		lastImuRead = millis();
		LeerYaw();
		EkfTick();
	}

	if (ekf.initialized && millis() - lastEkfReport >= ekfReportInterval &&
	    robots.find("Base") != robots.end() &&
	    robots["Base"] != IPAddress(0, 0, 0, 0)) {
		lastEkfReport = millis();
		char ekfBuf[96];
		snprintf(ekfBuf, sizeof(ekfBuf), "EKF_POSE|%.1f|%.1f|%.1f|%.0f|%.0f",
		         ekf.x, ekf.y, ekf.AngleDeg(), ekf.PosSigma(), ekf.accDist);
		SendMessage(robots["Base"], ekfBuf);
	}

	switch (state) {
	case WAIT:
		StateWait();
		break;
	case MOVE:
		StateMove();
		break;
	case TURN:
		StateTurn();
		break;
	case RANDOM_WALK:
		StateRandomWalk();
		break;
	case REVERSE:
		StateReverse();
		break;
	case STOP:
		StateStop();
		break;
	case READ_INSTRUCTION:
		StateReadInstruction();
		break;
	case MESSAGE_BASE:
		StateMessageBase();
		break;
	case IDENTIFY_OBSTACLE:
		StateIdentifyObstacle();
		break;
	case REQUEST_POSITION:
		StateRequestPosition();
		break;
	case ACTIVE_EVASION:
		StateActiveEvasion();
		break;
	case RESUME_AFTER_EVASION:
		StateResumeAfterEvasion();
		break;
	case SEARCH_APPROACH:
		StateSearchApproach();
		break;
	}
}

// ============================================================================
// FUNCIONES AUXILIARES
// ============================================================================

//******************************************************************************
// Sortea el proximo tramo del random walk y lo pone al frente de la cola.
//
// Elige entre girar a un lado, avanzar o girar al otro con las probabilidades
// rwTurnProbability y rwMoveProbability, y el angulo o la distancia de las
// tablas possibleAngles y possibleAdvances. Si el tramo anterior termino en un
// obstaculo, avanzar queda descartado.
//******************************************************************************
void SelectMovementRW() {
	int probabilityTurnPos = rwTurnProbability;
	int probabilityMove = rwMoveProbability * (obstacleDetected ? 0 : 1);
	int probabilityTurnNeg = rwTurnProbability;
	int totalProbabilities =
	    probabilityTurnPos + probabilityMove + probabilityTurnNeg;
	std::array<int, 3> cumulativeProbabilities = {
	    probabilityTurnPos, probabilityTurnPos + probabilityMove,
	    totalProbabilities};
	obstacleDetected = false;

	int randomSelection = random(totalProbabilities);
	int directionRW;
	if (randomSelection < cumulativeProbabilities[0]) {
		directionRW = TURN_POS;
	} else if (randomSelection < cumulativeProbabilities[1]) {
		directionRW = MOVE_FORWARD;
	} else {
		directionRW = TURN_NEG;
	}

	int angle = possibleAngles[random(possibleAngles.size() * rwIndexSpread) %
	                           possibleAngles.size()];
	int distance = possibleAdvances[random(possibleAdvances.size() * rwIndexSpread) %
	                                possibleAdvances.size()];
	switch (directionRW) {
	case TURN_POS: {
		fsmInstruction[0] = TURN;
		fsmInstruction[1] = DegToArc(angle);
		break;
	}

	case MOVE_FORWARD: {
		fsmInstruction[0] = MOVE;
		fsmInstruction[1] = distance;
		break;
	}

	case TURN_NEG: {
		fsmInstruction[0] = TURN;
		fsmInstruction[1] = DegToArc(-angle);
		break;
	}
	}

	instructionList.push_front(fsmInstruction);
}

#ifdef DebugSerial
//******************************************************************************
// Atiende la consola serie de diagnostico (solo con DebugSerial activo).
//
// MOVE|mm, TURN|grados y STOP actuan directo sobre la cola. Cualquier otro
// comando va al mismo despachador que el UDP, con la respuesta repetida por
// serie; asi se calibra el color por USB (COLOR_READ, COLOR_WB, GET_STATUS...).
//******************************************************************************
void ReadSerialCommands() {
	if (Serial.available()) {
		String command = Serial.readStringUntil('\n');
		command.trim();

		int separatorIndex = command.indexOf('|');
		String cmd = command.substring(0, separatorIndex);
		String valueStr = command.substring(separatorIndex + 1);
		int value = valueStr.toInt();

		if (cmd == "MOVE") {
			fsmInstruction[0] = MOVE;
			fsmInstruction[1] = value;
			instructionList.push_back(fsmInstruction);
			Serial.printf("Comando MOVE %d mm agregado\n", value);

		} else if (cmd == "TURN") {
			fsmInstruction[0] = TURN;
			fsmInstruction[1] = DegToArc(value);
			instructionList.push_back(fsmInstruction);
			Serial.printf("Comando TURN %d grados agregado — arco=%.2fmm\n", value,
			              fsmInstruction[1]);

		} else if (cmd == "STOP") {
			instructionList.clear();
			ConfigureHBridge(0, 0);
			state = STOP;
			Serial.println("Robot detenido");

		} else {
			serialReply = true;
			DispatchCommand(command);
			serialReply = false;
		}
	}
}
#endif
