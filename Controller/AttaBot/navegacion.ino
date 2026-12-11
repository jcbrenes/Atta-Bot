// Navegacion reactiva y congregacion.
//
// Un solo navegador sirve a GT, a la congregacion y a las formaciones: apunta
// al objetivo, lo sesga si los IR ven un obstaculo y encola el paso. El slot
// de cada robot se calcula LOCALMENTE a partir de datos que todos comparten,
// de modo que el reparto es identico en los N robots sin negociar nada.
//
// Arduino concatena todos los .ino de la carpeta en una sola unidad de
// traduccion — primero AttaBot.ino, despues el resto en orden alfabetico — asi
// que las constantes, las variables globales y las declaraciones forward viven
// en AttaBot.ino y desde aca se ven directo, sin extern ni cabeceras.

// ============================================================================
// NAVEGACIÓN REACTIVA UNIFICADA — GT y Congregación
// ============================================================================

//******************************************************************************
// Calcula el angulo del slot de un robot en el anillo de congregacion, lejos de
// las paredes y sin encimarse con los otros slots.
//
// Es determinista con datos que todos los seguidores comparten (pose del lider,
// n y la arena de NAV_CONFIG|ARENA): cada uno arma el MISMO anillo y toma el
// angulo de su indice, sin negociar. Muestrea el anillo en ringSamples puntos,
// busca el arco seguro mas largo (a wallMarginMm de las paredes) y reparte los n
// slots parejos sobre el; si el arco no alcanza para n cuerpos de
// minArcPerRobotMm, agranda el radio por los factores de radiusGrowth. Corregir
// cada slot por separado, como hacia la version anterior, los encimaba.
//
// @param lx Posicion x del lider, en mm.
// @param ly Posicion y del lider, en mm.
// @param idx Indice del seguidor, de 0 a n-1.
// @param n Cantidad de seguidores.
// @param nominalR Radio pedido para el anillo, en mm.
// @param bearing Rumbo lider→robot, en radianes; solo se usa con useBearing.
// @param useBearing Con n == 1: respetar el rumbo si cae dentro del arco seguro,
//        que es el recorrido minimo; si no, ir al extremo mas cercano.
// @param outR Devuelve el radio efectivo, que puede ser mayor que el nominal.
//
// @return Angulo del slot, en radianes.
//******************************************************************************
float SafeRingSlotAngle(float lx, float ly, int idx, int n, float nominalR,
                        float bearing, bool useBearing, float *outR) {
	const float wallMarginMm = 200.0f;
	const float minArcPerRobotMm = 250.0f;
	const int growthSteps = 6;
	const float radiusGrowth[growthSteps] = {1.0f, 1.2f, 1.4f, 1.7f, 2.0f, 2.5f};
	const int ringSamples = 72;
	const float angleStep = 2.0f * PI / ringSamples;
	float fallback = useBearing ? bearing : (2.0f * PI * idx) / max(1, n);
	*outR = nominalR;

	for (int gi = 0; gi < growthSteps; gi++) {
		float R = nominalR * radiusGrowth[gi];
		bool safe[ringSamples];
		int nSafe = 0;
		for (int k = 0; k < ringSamples; k++) {
			float sx = lx + R * cosf(k * angleStep);
			float sy = ly + R * sinf(k * angleStep);
			safe[k] = (sx >= wallMarginMm && sy >= wallMarginMm &&
			           sx <= arenaWidthMm - wallMarginMm && sy <= arenaHeightMm - wallMarginMm);
			if (safe[k]) {
				nSafe++;
			}
		}
		if (nSafe == ringSamples) {
			*outR = R;
			return fallback;
		}
		if (nSafe == 0) {
			continue;
		}

		int bestStart = 0, bestLen = 0, curStart = -1, curLen = 0;
		for (int k = 0; k < 2 * ringSamples; k++) {
			if (safe[k % ringSamples]) {
				if (curLen == 0) {
					curStart = k % ringSamples;
				}
				curLen++;
				if (curLen > bestLen && curLen <= ringSamples) {
					bestLen = curLen;
					bestStart = curStart;
				}
			} else {
				curLen = 0;
			}
		}
		float arcLen = bestLen * angleStep;
		if (R * arcLen >= n * minArcPerRobotMm || gi == growthSteps - 1) {
			*outR = R;
			float a0 = bestStart * angleStep;
			if (useBearing) {
				float rel = fmodf(bearing - a0 + 4.0f * PI, 2.0f * PI);
				if (rel <= arcLen) {
					return bearing;
				}
				return ((2.0f * PI - rel) < (rel - arcLen)) ? a0 : a0 + arcLen;
			}
			return a0 + (idx + 0.5f) * arcLen / max(1, n);
		}
	}
	return fallback;
}

//******************************************************************************
// Suaviza la pose del lider con una ventana movil de leaderSmoothN lecturas.
//
// La camara le mete ruido a la pose del lider (sigma de unos 10 mm y 4 grados
// con el robot quieto), y sin suavizar se propagaba tal cual al goal de cada
// seguidor. El angulo se promedia por seno y coseno para no romperse en el
// salto de 360 a 0. Si el lider se movio de verdad, con un salto mayor a
// leaderSmoothResetMm, la ventana se reinicia: el suavizado no agrega retardo
// justo cuando hay que seguirlo.
//
// @param xIn Posicion x recibida del lider, en mm.
// @param yIn Posicion y recibida del lider, en mm.
// @param angIn Rumbo recibido del lider, en grados.
// @param xOut Devuelve la x promediada.
// @param yOut Devuelve la y promediada.
// @param angOut Devuelve el rumbo promediado, en grados.
//******************************************************************************
void SmoothLeaderPose(float xIn, float yIn, float angIn,
                      float *xOut, float *yOut, float *angOut) {
	if (leaderSmCount > 0) {
		float ax = 0, ay = 0;
		for (int i = 0; i < leaderSmCount; i++) {
			ax += leaderSmX[i];
			ay += leaderSmY[i];
		}
		ax /= leaderSmCount;
		ay /= leaderSmCount;
		if (CalculateDistance(xIn, yIn, ax, ay) > leaderSmoothResetMm) {
			leaderSmCount = 0;
			leaderSmIdx = 0;
		}
	}
	float rad = angIn * DEG_TO_RAD;
	leaderSmX[leaderSmIdx] = xIn;
	leaderSmY[leaderSmIdx] = yIn;
	leaderSmS[leaderSmIdx] = sin(rad);
	leaderSmC[leaderSmIdx] = cos(rad);
	leaderSmIdx = (leaderSmIdx + 1) % leaderSmoothN;
	if (leaderSmCount < leaderSmoothN) {
		leaderSmCount++;
	}

	float sx = 0, sy = 0, ss = 0, sc = 0;
	for (int i = 0; i < leaderSmCount; i++) {
		sx += leaderSmX[i];
		sy += leaderSmY[i];
		ss += leaderSmS[i];
		sc += leaderSmC[i];
	}
	*xOut   = sx / leaderSmCount;
	*yOut   = sy / leaderSmCount;
	*angOut = atan2(ss, sc) * RAD_TO_DEG;
}

//******************************************************************************
// Dice si ya hay un REQUEST_POSITION esperando en la cola de instrucciones.
//
// congregation.waitingForResponse solo se levanta cuando la FSM EJECUTA el
// pedido, no cuando se encola, y entre las dos cosas pueden pasar cientos de
// ms. Sin este chequeo se encolaban dos pedidos, llegaban dos respuestas y el
// robot quedaba ejecutando giros calculados para una pose vieja.
//
// @return true si hay un REQUEST_POSITION en la cola.
//******************************************************************************
bool RequestPositionQueued() {
	for (const auto &ins : instructionList) {
		if ((int)ins[0] == REQUEST_POSITION) {
			return true;
		}
	}
	return false;
}

//******************************************************************************
// Recalcula el slot de congregacion y el waypoint de aproximacion a partir de
// la pose del lider.
//
// La usan los dos caminos de congregacion: LEADER_POSITION (un robot lider
// difunde su pose) y CONGREGATION|VIRTUAL (un punto fijo); vive aparte para que
// no se desincronicen. El robot va primero a un waypoint de STAGING y despues
// al slot, para que la recta al objetivo nunca cruce el circulo de parking ni
// al lider. Segun la forma pedida:
//
//   linea, cuna  Slots sobre dos brazos que salen del lider, el k-esimo a k·s,
//                con s la distancia al primer slot y la separacion entre slots
//                del mismo brazo. En la linea el brazo es perpendicular al
//                rumbo (mas el eje opcional formationAxis de la Base); en la
//                cuna va a 135 grados, atras y al costado, y su direccion se
//                normaliza porque suma dos unitarios perpendiculares. El
//                staging queda por detras de la fila, para que cada robot entre
//                por su carril sin cruzar los slots vecinos.
//
//   circulo      Slot sobre el anillo de SafeRingSlotAngle, con aproximacion
//                radial: el waypoint queda stagingMarginMm mas lejos sobre el
//                mismo rayo. Se saltea el staging solo si el slot quedo sobre
//                el rayo lider→robot con el radio nominal.
//
// Con n == 1 el slot del circulo sale del rumbo lider→ROBOT y exige una pose
// propia fresca: LEADER_POSITION suele llegar antes del primer
// POSITION_RESPONSE, y fijarlo con una pose vieja mandaba al robot al lado
// contrario. Sin pose fresca se pide una y se espera al proximo mensaje. Una vez
// en marcha, el goal solo se reubica si se corre mas de nav.goalDeadband, para
// no re-apuntar contra el ruido de la pose cruda del lider.
//
// @param leaderX Posicion x del lider, en mm.
// @param leaderY Posicion y del lider, en mm.
// @param leaderAngle Rumbo del lider, en grados.
//******************************************************************************
void UpdateCongregationGoal(float leaderX, float leaderY, float leaderAngle) {
	const float stagingMarginMm = 150.0f;
	const float invSqrt2 = 0.70710678f;
	const float bearingToleranceRad = 0.01f;
	const float radiusToleranceMm = 1.0f;
	int    n     = max(1, congregation.totalFollowers);
	String shape = congregation.formationShape;
	float  parkX, parkY;

	if (shape == "linea" || shape == "cuna") {
		float s   = congregation.parkingDist;
		float rad = leaderAngle * PI / 180.0f;
		float hx  = cos(rad), hy = sin(rad);
		float pa  = rad + PI / 2.0f + congregation.formationAxis * PI / 180.0f;
		float px  = cos(pa), py = sin(pa);
		int   k    = congregation.followerIndex / 2 + 1;
		int   side = (congregation.followerIndex % 2 == 0) ? 1 : -1;

		float ax = side * px, ay = side * py;
		if (shape == "cuna") {
			ax = (ax - hx) * invSqrt2;
			ay = (ay - hy) * invSqrt2;
		}
		float ox = k * s * ax;
		float oy = k * s * ay;
		congregation.slotX = leaderX + ox;
		congregation.slotY = leaderY + oy;
		if (congregation.stagingDone) {
			parkX = congregation.slotX;
			parkY = congregation.slotY;
		} else {
			parkX = congregation.slotX - stagingMarginMm * hx;
			parkY = congregation.slotY - stagingMarginMm * hy;
		}
	} else {
		if (!congregation.slotAngleSet && n == 1 && !congregation.poseFresh) {
			if (!congregation.waitingForResponse && !nav.pendingInit &&
			    !RequestPositionQueued()) {
				fsmInstruction[0] = REQUEST_POSITION;
				fsmInstruction[1] = 0;
				instructionList.push_back(fsmInstruction);
			}
			return;
		}

		if (!congregation.slotAngleSet) {
			float bearing = atan2(robotPose.y - leaderY, robotPose.x - leaderX);
			float effR;
			congregation.slotAngle = SafeRingSlotAngle(
			    leaderX, leaderY, congregation.followerIndex, n,
			    congregation.parkingDist, bearing, n == 1, &effR);
			congregation.slotRadius = effR;
			congregation.slotAngleSet = true;

			if (n == 1 && fabs(congregation.slotAngle - bearing) < bearingToleranceRad &&
			    effR <= congregation.parkingDist + radiusToleranceMm) {
				congregation.stagingDone = true;
			}
		}
		float angle = congregation.slotAngle;
		congregation.slotX = leaderX + congregation.slotRadius * cos(angle);
		congregation.slotY = leaderY + congregation.slotRadius * sin(angle);
		float goalDist = congregation.stagingDone
		                     ? congregation.slotRadius
		                     : congregation.slotRadius + stagingMarginMm;
		parkX = leaderX + goalDist * cos(angle);
		parkY = leaderY + goalDist * sin(angle);
	}

	if (nav.isActive) {
		if (CalculateDistance(nav.goalX, nav.goalY, parkX, parkY) >
		    nav.goalDeadband) {
			nav.goalX = parkX;
			nav.goalY = parkY;
		}
	} else if (!nav.pendingInit) {
		nav.goalX       = parkX;
		nav.goalY       = parkY;
		nav.pendingInit = true;
		if (!congregation.waitingForResponse && !RequestPositionQueued()) {
			fsmInstruction[0] = REQUEST_POSITION;
			fsmInstruction[1] = 0;
			instructionList.push_back(fsmInstruction);
		}
		MessageDebugf("DEBUG: -1, ID: %s, %s: slot %d/%d → %s (%.1f,%.1f)",
		              robotID.c_str(),
		              shape.length() ? shape.c_str() : "CONGREGATION",
		              congregation.followerIndex, n,
		              congregation.stagingDone ? "parking" : "staging",
		              parkX, parkY);
	}
}

//******************************************************************************
// Ejecuta un paso de navegacion hacia (nav.goalX, nav.goalY).
//
// Calcula el angulo al objetivo, lo sesga si los IR ven un obstaculo (al frente
// dobla hacia el lado del objetivo; a un costado, hacia el otro) y encola
// TURN+WAIT+MOVE+WAIT+REQUEST_POSITION; el giro se omite si el error de rumbo
// es menor que nav.realignThreshold. Si el robot llego al waypoint de staging de
// una congregacion, pasa a apuntar al slot; si llego al objetivo final o se
// agoto el tiempo, termina la navegacion. Se llama al recibir POSITION_RESPONSE
// y desde StateRequestPosition cuando la camara no contesto. Con EKF_NAV|1 usa
// la pose del EKF en vez del ArUco crudo, cuyo rumbo trae mas ruido.
//******************************************************************************
void ReactiveNavStep() {
	bool  useEkf  = ekfNavEnabled && ekf.initialized;
	float x       = useEkf ? ekf.x : robotPose.x;
	float y       = useEkf ? ekf.y : robotPose.y;
	float heading = useEkf ? ekf.AngleDeg() : robotPose.angle;

	if (nav.HasReached(x, y)) {
		if (congregation.IsActive() && !congregation.isLeader &&
		    !congregation.stagingDone) {
			congregation.stagingDone = true;
			nav.goalX = congregation.slotX;
			nav.goalY = congregation.slotY;
			MessageDebugf("DEBUG: -1, ID: %s, NAV: staging listo, entrando al slot "
			              "(%.1f,%.1f)",
			              robotID.c_str(), nav.goalX, nav.goalY);
		} else {
			MessageDebugf("DEBUG: -1, ID: %s, NAV: llegó a (%.1f,%.1f)",
			              robotID.c_str(), x, y);
			nav.Reset();
			instructionList.clear();
			return;
		}
	}

	if (nav.HasTimedOut()) {
		MessageDebugf("DEBUG: -1, ID: %s, NAV: timeout", robotID.c_str());
		nav.Reset();
		return;
	}

	float dx   = nav.goalX - x;
	float dy   = nav.goalY - y;
	float dist = sqrt(dx * dx + dy * dy);

	float goalAngle = atan2(dy, dx) * RAD_TO_DEG;

	bool frontBlocked = obstacles.centralObstacle || obstacles.IsFrontalObstacle();
	bool rightBlocked = obstacles.rightObstacle;
	bool leftBlocked  = obstacles.leftObstacle;
	obstacles.Clear();
	isEvading = false;

	float bias    = 0.0f;
	float seg     = constrain(dist * navSegmentFraction, navMinSegmentMm, nav.segmentDistance);
	bool avoiding = false;

	if (frontBlocked) {
		float relGoal = NormalizeAngle(goalAngle - heading);
		bias    = (relGoal >= 0.0f) ? -nav.avoidFrontAngle : nav.avoidFrontAngle;
		seg     = nav.avoidSegment;
		avoiding = true;
	} else if (rightBlocked) {
		bias    = nav.avoidSideAngle;
		seg     = nav.avoidSegment;
		avoiding = true;
	} else if (leftBlocked) {
		bias    = -nav.avoidSideAngle;
		seg     = nav.avoidSegment;
		avoiding = true;
	}

	float finalAngle = NormalizeAngle(goalAngle + bias);
	float angleDiff  = NormalizeAngle(finalAngle - heading);

	MessageDebugf("DEBUG: -1, ID: %s, NAV: dist=%.1f goal=%.1f° head=%.1f°(%s) "
	              "diff=%.1f° bias=%.1f° seg=%.1f%s",
	              robotID.c_str(), dist, goalAngle, heading, useEkf ? "EKF" : "cam",
	              angleDiff, bias, seg, avoiding ? " [AVOID]" : "");

	if (abs(angleDiff) > nav.realignThreshold) {
		fsmInstruction[0] = TURN;
		fsmInstruction[1] = DegToArc(angleDiff);
		instructionList.push_back(fsmInstruction);
		fsmInstruction[0] = WAIT;
		fsmInstruction[1] = navSettleWaitMs;
		instructionList.push_back(fsmInstruction);
	}

	if (seg > navMinSegmentMm) {
		fsmInstruction[0] = MOVE;
		fsmInstruction[1] = seg;
		instructionList.push_back(fsmInstruction);
		fsmInstruction[0] = WAIT;
		fsmInstruction[1] = navSettleWaitMs;
		instructionList.push_back(fsmInstruction);
	}

	fsmInstruction[0] = REQUEST_POSITION;
	fsmInstruction[1] = 0;
	instructionList.push_back(fsmInstruction);
}

// ============================================================================
// MEET Y DISPERSIÓN
// ============================================================================

//******************************************************************************
// Decide que slot del anillo de MEET le toca a este robot, por cercania.
//
// Es el mismo reparto que hacia la Base, corrido en cada robot: primero un
// greedy (el par robot-slot mas corto gana y el que llega se queda) y despues
// 2-opt, que intercambia slots mientras eso acorte la suma de recorridos; eso
// garantiza que no queden caminos cruzados, porque cruzarlos siempre es mas
// largo. Da lo mismo en todos los robots porque las poses salen del ultimo
// NEIGHBOR_POSITIONS, un mensaje identico para todos, y el orden por id fija el
// desempate. Por eso la pose propia tambien se toma de ese barrido, salvo que la
// camara no haya visto al robot.
//
// @param tx Posicion x del punto de encuentro, en mm.
// @param ty Posicion y del punto de encuentro, en mm.
// @param ring Radio del anillo, en mm.
// @param n Cantidad de robots en el encuentro.
//
// @return Indice del slot asignado a este robot.
//******************************************************************************
int MeetSlotIndex(float tx, float ty, float ring, int n) {
	const int maxRobots = DisperseState::maxNeighbors + 1;
	const float swapEpsilonMm = 0.01f;
	int   id[maxRobots];
	float px[maxRobots], py[maxRobots];
	int   count = 0;

	for (int i = 0; i < disperse.nCount && count < maxRobots; i++) {
		id[count] = disperse.nId[i].toInt();
		px[count] = disperse.nX[i];
		py[count] = disperse.nY[i];
		count++;
	}
	int myId = robotID.toInt();
	if (count < maxRobots) {
		id[count] = myId;
		px[count] = disperse.selfSeen ? disperse.selfX : robotPose.x;
		py[count] = disperse.selfSeen ? disperse.selfY : robotPose.y;
		count++;
	}
	if (count > n) {
		count = n;
	}
	if (count <= 1) {
		return 0;
	}

	for (int a = 0; a < count - 1; a++) {
		for (int b = a + 1; b < count; b++) {
			if (id[b] < id[a]) {
				int ti = id[a];
				id[a] = id[b];
				id[b] = ti;
				float t = px[a];
				px[a] = px[b];
				px[b] = t;
				t = py[a];
				py[a] = py[b];
				py[b] = t;
			}
		}
	}

	float sx[maxRobots], sy[maxRobots];
	for (int s = 0; s < count; s++) {
		float ang = 2.0f * PI * s / count;
		sx[s] = tx + ring * cosf(ang);
		sy[s] = ty + ring * sinf(ang);
	}

	bool robotDone[maxRobots] = {false};
	bool slotDone[maxRobots]  = {false};
	int  asg[maxRobots];
	for (int k = 0; k < count; k++) {
		asg[k] = k;
	}
	for (int k = 0; k < count; k++) {
		float best = largeDistanceMm;
		int   br = -1, bs = -1;
		for (int r = 0; r < count; r++) {
			if (robotDone[r]) {
				continue;
			}
			for (int s = 0; s < count; s++) {
				if (slotDone[s]) {
					continue;
				}
				float d = CalculateDistance(px[r], py[r], sx[s], sy[s]);
				if (d < best) {
					best = d;
					br = r;
					bs = s;
				}
			}
		}
		if (br < 0) {
			break;
		}
		robotDone[br] = true;
		slotDone[bs]  = true;
		asg[br] = bs;
	}

	bool improved = true;
	for (int pass = 0; pass < 2 * maxRobots && improved; pass++) {
		improved = false;
		for (int a = 0; a < count - 1 && !improved; a++) {
			for (int b = a + 1; b < count && !improved; b++) {
				float now = CalculateDistance(px[a], py[a], sx[asg[a]], sy[asg[a]]) +
				            CalculateDistance(px[b], py[b], sx[asg[b]], sy[asg[b]]);
				float swp = CalculateDistance(px[a], py[a], sx[asg[b]], sy[asg[b]]) +
				            CalculateDistance(px[b], py[b], sx[asg[a]], sy[asg[a]]);
				if (swp < now - swapEpsilonMm) {
					int t = asg[a];
					asg[a] = asg[b];
					asg[b] = t;
					improved = true;
				}
			}
		}
	}

	for (int r = 0; r < count; r++) {
		if (id[r] == myId) {
			return asg[r];
		}
	}
	return 0;
}

//******************************************************************************
// Da, si corresponde, un salto de dispersion alejandose de los vecinos.
//
// Es el port de maybe_disperse_hop() del controller validado en Webots y se
// llama al recibir NEIGHBOR_POSITIONS, a 1 Hz. Solo actua con la dispersion
// activa, el robot ocioso y vecinos conocidos. Se da por ubicado cuando el
// vecino mas cercano (suavizado) esta a disperse.target, con histeresis. Salta
// por turnos: solo el de menor id entre los que estan demasiado cerca, para
// evitar una tormenta de evasiones IR mutuas, salvo que lleve
// disperseMaxBlockedRounds esperando. La direccion es la suma de repulsiones
// 1/d² de los vecinos (al azar si se anulan); entre esa y sus dos rotaciones de
// ±90 grados elige la que mas separa del vecino mas cercano, con un bono por
// holgura a la pared, porque la esquina maximiza la separacion pero deja al
// robot raspando dos muros. Los saltos se acotan a DISP_ARENA.
//******************************************************************************
void MaybeDisperseHop() {
	const float minNeighborDistanceMm = 1.0f;
	const float zeroNormEpsilon = 1e-9f;
	const long randomAngleSteps = 62832;
	const float randomAngleResolution = 10000.0f;
	if (!disperse.IsActive() || nav.isActive || nav.pendingInit ||
	    !instructionList.empty() || disperse.nCount == 0) {
		return;
	}
	float x = robotPose.x, y = robotPose.y;

	float dmin = largeDistanceMm;
	for (int i = 0; i < disperse.nCount; i++) {
		float d = CalculateDistance(x, y, disperse.nX[i], disperse.nY[i]);
		if (d < dmin) {
			dmin = d;
		}
	}
	float dminS = disperse.SmoothDmin(dmin);

	float settleAt = disperse.target - (disperse.settled ? disperseHysteresisMm : 0.0f);
	if (dminS >= settleAt) {
		if (!disperse.settled) {
			disperse.settled = true;
			MessageDebugf("DEBUG: -1, ID: %s, dispersión lograda — vecino más cercano a %.0fmm",
			              robotID.c_str(), dminS);
		}
		return;
	}
	disperse.settled = false;

	int  myId = robotID.toInt();
	bool blockedByLower = false;
	for (int i = 0; i < disperse.nCount; i++) {
		float d = CalculateDistance(x, y, disperse.nX[i], disperse.nY[i]);
		if (d < disperse.target - disperseBlockMarginMm && disperse.nId[i].toInt() < myId) {
			blockedByLower = true;
		}
	}
	if (blockedByLower) {
		disperse.blocked++;
		if (disperse.blocked < disperseMaxBlockedRounds) {
			return;
		}
	}
	disperse.blocked = 0;

	float vx = 0, vy = 0;
	for (int i = 0; i < disperse.nCount; i++) {
		float d = CalculateDistance(x, y, disperse.nX[i], disperse.nY[i]);
		if (d < minNeighborDistanceMm) {
			d = minNeighborDistanceMm;
		}
		vx += (x - disperse.nX[i]) / (d * d);
		vy += (y - disperse.nY[i]) / (d * d);
	}
	float norm = sqrt(vx * vx + vy * vy);
	if (norm < zeroNormEpsilon) {
		float ang = random(0, randomAngleSteps) / randomAngleResolution;
		vx = cos(ang);
		vy = sin(ang);
		norm = 1.0f;
	}

	float cand[3][2] = { { vx, vy }, { -vy, vx }, { vy, -vx } };
	float bestX = 0, bestY = 0, bestScore = -largeDistanceMm;
	bool  haveBest = false;
	for (int c = 0; c < 3; c++) {
		float gx = constrain(x + cand[c][0] / norm * disperseHopMm,
		                     DISP_ARENA_XMIN, DISP_ARENA_XMAX);
		float gy = constrain(y + cand[c][1] / norm * disperseHopMm,
		                     DISP_ARENA_YMIN, DISP_ARENA_YMAX);
		if (CalculateDistance(x, y, gx, gy) < disperseMinHopMm) {
			continue;
		}
		float nd = largeDistanceMm;
		for (int i = 0; i < disperse.nCount; i++) {
			float d = CalculateDistance(gx, gy, disperse.nX[i], disperse.nY[i]);
			if (d < nd) {
				nd = d;
			}
		}
		float wcx = min(gx - DISP_ARENA_XMIN, DISP_ARENA_XMAX - gx);
		float wcy = min(gy - DISP_ARENA_YMIN, DISP_ARENA_YMAX - gy);
		float wallClear = min(wcx, wcy);
		float score = nd + disperseWallWeight * min(wallClear, disperseWallClearCapMm);
		if (score > bestScore) {
			bestScore = score;
			bestX = gx;
			bestY = gy;
			haveBest = true;
		}
	}
	if (!haveBest) {
		return;
	}

	nav.goalX       = bestX;
	nav.goalY       = bestY;
	nav.pendingInit = true;
	fsmInstruction[0] = REQUEST_POSITION;
	fsmInstruction[1] = 0;
	instructionList.push_back(fsmInstruction);
	MessageDebugf("DEBUG: -1, ID: %s, dispersión: hop → (%.0f,%.0f) (vecino a %.0fmm)",
	              robotID.c_str(), bestX, bestY, dmin);
}

//******************************************************************************
// Decide si el obstaculo que ven los sensores es el companero que acaba de
// reportar su pose.
//
// Compara la distancia y el angulo relativo contra robotDistanceMargin y
// maxRobotAngleMargin. Si disparo un solo lateral, exige ademas que el otro
// robot este de ese lado.
//
// @param x2 Posicion x del otro robot, en mm.
// @param y2 Posicion y del otro robot, en mm.
// @param angle Rumbo del otro robot, en grados.
// @param sensors Patron de ocupacion izquierda-centro-derecha que disparo.
// @param id Id del otro robot, para el mensaje de depuracion.
//
// @return true si el obstaculo es ese robot.
//******************************************************************************
bool IsRobotObstacle(float x2, float y2, float angle, int sensors, String id) {
	float deltaX = x2 - robotPose.x;
	float deltaY = y2 - robotPose.y;

	float distanceBetweenRobots = sqrt(deltaX * deltaX + deltaY * deltaY);
	if (distanceBetweenRobots > robotDistanceMargin) {
		return false;
	}

	float angleBetweenRobots = atan2f(deltaY, deltaX) * RAD_TO_DEG + 180;
	float angleDifference = angleBetweenRobots - angle;
	if (angleDifference > 180) {
		angleDifference -= 360;
	} else if (angleDifference < -180) {
		angleDifference += 360;
	}

	MessageDebugf("DEBUG: -1, ID: %s, From ID: %s, Distancia: %.1f, Angulo: "
	              "%.1f, DifAngulo: %.1f, sensors: %d",
	              robotID.c_str(), id.c_str(), distanceBetweenRobots,
	              angleBetweenRobots, angleDifference, sensors);

	if (abs(angleDifference) <= maxRobotAngleMargin) {
		if (sensors == obstaclePatternLeft && angleDifference <= 0) {
			return true;
		} else if (sensors == obstaclePatternRight && angleDifference >= 0) {
			return true;
		} else if (sensors != obstaclePatternLeft && sensors != obstaclePatternRight) {
			return true;
		}
	}

	return false;
}

// ============================================================================
// DECISION COLECTIVA (DECIDE)
// ============================================================================

//******************************************************************************
// Color de una urna, 0 = A y 1 = B.
//******************************************************************************
static const char *DecisionColor(uint8_t op) {
	return op == 0 ? search.targetColor : search.colorB;
}

//******************************************************************************
// Pinta el LED con el color de la opinion: tenue explorando, pleno difundiendo.
// Asi la opinion de cada robot queda en el video de la camara.
//******************************************************************************
static void DecisionLed() {
	const char *c = DecisionColor(decision.opinion);
	int r = 0, g = 0, b = 0;
	if (strcmp(c, "rojo") == 0) {
		r = 255;
	} else if (strcmp(c, "verde") == 0) {
		g = 255;
	} else {
		b = 255;
	}
	int bright = decision.disseminating ? maxBrightness
	                                    : maxBrightness / cpLedExploreDiv;
	ledCtrl.SetSolid(r, g, b, bright);
}

//******************************************************************************
// Informa a la Base un cambio de fase:
// DECISION|id|fase|opinion|calidad|vecinos|ronda|cambios.
//
// @param phase explora, difunde, sin_muestras, decide o fin.
//******************************************************************************
static void DecisionReport(const char *phase) {
	char buf[128];
	snprintf(buf, sizeof(buf), "DECISION|%s|%s|%s|%.2f|%d|%u|%u",
	         robotID.c_str(), phase, DecisionColor(decision.opinion),
	         decision.quality, decision.heardCount, decision.rounds,
	         decision.switches);
	SendMessage(robots["Base"], buf);
}

//******************************************************************************
// Empieza una exploracion: cuenta de cero y fija su tope.
//******************************************************************************
void DecisionStartExploration() {
	decision.disseminating = false;
	decision.explA = decision.explB = 0;
	decision.heardCount = 0;
	decision.phaseEndMs = millis() + (unsigned long)(cpExplMaxS * 1000.0f);
	DecisionLed();
	DecisionReport("explora");
}

//******************************************************************************
// Cierra la exploracion y empieza a difundir.
//
// La calidad es la fraccion de las muestras de esta exploracion que dieron el
// color de la opinion. La difusion dura un tiempo exponencial de media
// cpDissMeanS * calidad: una opinion mejor sostenida se oye mas tiempo, que es
// lo que hace converger a DMVD y DMMD hacia la urna mayoritaria. Sin muestras
// no hay calidad que anunciar y se vuelve a explorar.
//******************************************************************************
static void DecisionStartDissemination() {
	int total = decision.explA + decision.explB;
	if (total == 0) {
		DecisionReport("sin_muestras");
		DecisionStartExploration();
		return;
	}
	int own = decision.opinion == 0 ? decision.explA : decision.explB;
	decision.quality = (float)own / total;
	// random() entrega [0, 2^31-1); u en (0, 1] para que el log no explote.
	float u = (random(1, 1000001)) / 1000000.0f;
	float durS = -cpDissMeanS * decision.quality * logf(u);
	decision.disseminating = true;
	// Con LISTEN=1 lo oido explorando cuenta para la regla de esta ronda.
	if (!cpListenAlways) {
		decision.heardCount = 0;
	}
	decision.phaseEndMs = millis() + (unsigned long)(durS * 1000.0f);
	decision.lastBroadcastMs = 0;
	DecisionLed();
	DecisionReport("difunde");
}

//******************************************************************************
// Al terminar de difundir, aplica la regla con lo que oyo.
//******************************************************************************
static void DecisionApplyRule() {
	uint8_t before = decision.opinion;
	int n = decision.heardCount;
	if (n > 0) {
		if (decision.rule == RULE_DMVD) {
			decision.opinion = decision.heard[random(n)].opinion;
		} else if (decision.rule == RULE_DC) {
			const NeighborOpinion &v = decision.heard[random(n)];
			if (v.quality > decision.quality) {
				decision.opinion = v.opinion;
			}
		} else {
			int votesB = decision.opinion;
			int votesA = 1 - decision.opinion;
			for (int i = 0; i < n; i++) {
				if (decision.heard[i].opinion == 0) {
					votesA++;
				} else {
					votesB++;
				}
			}
			if (votesA > votesB) {
				decision.opinion = 0;
			} else if (votesB > votesA) {
				decision.opinion = 1;
			}
		}
	}
	decision.rounds++;
	if (decision.opinion != before) {
		decision.switches++;
	}
	DecisionReport("decide");
}

//******************************************************************************
// Cuenta una muestra clasificada (0 = A, 1 = B) en la exploracion en curso.
// Las que llegan difundiendo (una aproximacion que ya estaba en marcha) no
// cuentan: la calidad es de la exploracion.
//******************************************************************************
void DecisionOnSample(uint8_t urn) {
	if (!decision.active || decision.disseminating) {
		return;
	}
	if (urn == 0) {
		decision.explA++;
	} else {
		decision.explB++;
	}
	if (decision.explA + decision.explB >= cpExplSamples) {
		DecisionStartDissemination();
	}
}

//******************************************************************************
// Reloj de la decision, una vez por vuelta del loop: repite el OPINION mientras
// difunde y cambia de fase al vencer los plazos.
//******************************************************************************
void DecisionTick() {
	if (!decision.active) {
		return;
	}
	unsigned long now = millis();
	if (decision.disseminating) {
		if (decision.lastBroadcastMs == 0 ||
		    now - decision.lastBroadcastMs >= cpBroadcastMs) {
			decision.lastBroadcastMs = now;
			char buf[80];
			snprintf(buf, sizeof(buf), "OPINION|%s|%.0f|%.0f|%s|%.2f",
			         robotID.c_str(), robotPose.x, robotPose.y,
			         DecisionColor(decision.opinion), decision.quality);
			SendMessage(robots["Broadcast"], buf);
		}
		if ((long)(now - decision.phaseEndMs) >= 0) {
			DecisionApplyRule();
			DecisionStartExploration();
		}
	} else if ((long)(now - decision.phaseEndMs) >= 0) {
		DecisionStartDissemination();
	}
}

//******************************************************************************
// Cierra la decision con la opinion final (lo llama FinishSampling).
//******************************************************************************
void DecisionFinish() {
	if (!decision.active) {
		return;
	}
	DecisionReport("fin");
	decision.Reset();
	ledCtrl.SetOff();
}
