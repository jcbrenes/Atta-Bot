// Sensores de obstaculo y su ciclo de muestreo, mas el arranque del APDS9960
// y la conexion WiFi.
//
// Son dos infrarrojos laterales de umbral fijo (HW-488, el alcance se ajusta
// por potenciometro) y un sensor de proximidad central graduado (APDS9960,
// 0-255 por I2C). Los tres se leen como un patron de tres bits de ocupacion.
//
// Arduino concatena todos los .ino de la carpeta en una sola unidad de
// traduccion — primero AttaBot.ino, despues el resto en orden alfabetico — asi
// que las constantes, las variables globales y las declaraciones forward viven
// en AttaBot.ino y desde aca se ven directo, sin extern ni cabeceras.

// ============================================================================
// FUNCIONES DE SENSORES Y HARDWARE
// ============================================================================

//******************************************************************************
// Intenta arrancar el APDS9960 y le fija la exposicion de color.
//
// Se llama desde loop() porque el bus I2C a veces no esta listo en el arranque:
// el primer intento es inmediato y los siguientes, cada
// frontSensorRetryInterval, con el LED parpadeando en naranja mientras falle.
// begin() deja el color en 4x y 10 ms, que lo sub-expone en la arena, asi que
// despues se aplica la exposicion vigente.
//******************************************************************************
void SetupFrontSensor() {
	if (frontSensorInitialized) {
		return;
	}

	unsigned long now = millis();

	if (lastFrontSensorAttempt != 0 &&
	    (now - lastFrontSensorAttempt < frontSensorRetryInterval)) {
		return;
	}

	lastFrontSensorAttempt = now;

	DebugSerialPrintln("Intentando inicializar APDS9960...");

	if (frontSensor.begin()) {
		frontSensorInitialized = true;
		SetColorExposure(colorGain, colorIntegrationMs);
		ledCtrl.setOff();
		DebugSerialPrintln(" Sensor APDS-9960 inicializado correctamente");
	} else {
		DebugSerialPrintln(
		    " Falló la inicialización del sensor APDS-9960. Reintentando...");
		ledCtrl.setBlink(255, 128, 0, maxBrightness, ledFrontSensorBlinkMs);
	}
}

//******************************************************************************
// Fija la exposicion del canal de color (ALS) del APDS9960.
//
// Una ganancia que no sea 1, 4, 16 o 64 se ignora y queda en 16x. El tiempo se
// recorta a lo que el chip resuelve (pasos de 2.78 ms) y a lo que la lectura
// puede esperar. La proximidad del IR central no cambia: usa otro registro
// (PGAIN), asi que el umbral de SENSOR_THRESHOLD sigue valiendo.
//
// @param gain Ganancia pedida: 1, 4, 16 o 64.
// @param ms Tiempo de integracion pedido, en milisegundos.
//******************************************************************************
void SetColorExposure(uint8_t gain, uint16_t ms) {
	apds9960AGain_t g;
	switch (gain) {
	case 1:
		g = APDS9960_AGAIN_1X;
		break;
	case 4:
		g = APDS9960_AGAIN_4X;
		break;
	case 64:
		g = APDS9960_AGAIN_64X;
		break;
	default:
		g = APDS9960_AGAIN_16X;
		gain = 16;
		break;
	}
	colorGain = gain;
	colorIntegrationMs = constrain(ms, colorIntegrationMsMin, COLOR_INTEGRATION_MS_MAX);
	frontSensor.setADCGain(g);
	frontSensor.setADCIntegrationTime(colorIntegrationMs);
}

//******************************************************************************
// Toma una lectura RGBC del canal de color esperando una conversion entera.
//
// La conversion que estaba en curso se descarta a proposito: puede venir de la
// exposicion anterior, y un barrido de ganancia mentiria. Leer los registros
// limpia AVALID, asi que colorDataReady() solo se enciende con una medicion
// nueva. Si una busqueda esta activa el canal queda prendido, porque
// SEARCH_APPROACH lo lee en cada ciclo.
//
// @param r Devuelve el canal rojo.
// @param g Devuelve el canal verde.
// @param b Devuelve el canal azul.
// @param c Devuelve el canal claro (luz total).
//******************************************************************************
void ReadColorRaw(uint16_t &r, uint16_t &g, uint16_t &b, uint16_t &c) {
	frontSensor.enableColor(true);
	frontSensor.getColorData(&r, &g, &b, &c);
	unsigned long t0 = millis();
	unsigned long limite = colorIntegrationMs * colorReadTimeoutFactor + colorReadTimeoutMarginMs;
	while (!frontSensor.colorDataReady() && millis() - t0 < limite) {
		delay(colorReadPollMs);
	}
	frontSensor.getColorData(&r, &g, &b, &c);
	if (!search.active) {
		frontSensor.enableColor(false);
	}
}

//******************************************************************************
// Vigila el enlace WiFi y reconecta cuando se cae.
//
// Reporta por serie solo los CAMBIOS de estado; lastStatus arranca en
// wifiStatusUnknown para que el primer sondeo cuente como cambio. Al perder la
// red frena los motores y parpadea en cian. Cada wifiConnectTimeoutMs sin
// conexion reintenta, y tras wifiMaxRetriesBeforeReset intentos fallidos apaga y
// reinicia la radio completa. Al conectar por primera vez imprime los datos de
// la red.
//******************************************************************************
void WiFiStatus() {
	static uint8_t lastStatus = wifiStatusUnknown;
	uint8_t currentStatus = WiFi.status();

	if (currentStatus != lastStatus) {
		const char *statusStr[] = {
		    "WL_IDLE_STATUS",
		    "WL_NO_SSID_AVAIL",
		    "WL_SCAN_COMPLETED",
		    "WL_CONNECTED",
		    "WL_CONNECT_FAILED",
		    "WL_CONNECTION_LOST",
		    "WL_DISCONNECTED"
		};
		if (currentStatus <= wifiStatusLastKnown) {
			DebugSerialPrintf("WiFi Status cambió: %s (%d)\n",
			                  statusStr[currentStatus], currentStatus);
		}
		lastStatus = currentStatus;
	}

	if (WiFi.status() != WL_CONNECTED) {
		static bool wifiConnecting = false;
		static unsigned long lastWifiAttempt = 0;
		static int retryCount = 0;

		if (!wifiConnecting) {
			ConfigureHBridge(0, 0);
			DebugSerialPrintln("=== Iniciando conexión WiFi ===");
			DebugSerialPrintf("SSID: %s\n", ssid);
			DebugSerialPrintf("MAC: %s\n", WiFi.macAddress().c_str());
			DebugSerialPrintf("Hostname: %s\n", WiFi.getHostname());
			ledCtrl.setBlink(0, 255, 255, maxBrightness, ledWifiBlinkMs);
			wifiConnecting = true;
			lastWifiAttempt = millis();
			retryCount = 0;
		}

		if (millis() - lastWifiAttempt > wifiConnectTimeoutMs) {
			retryCount++;
			DebugSerialPrintf("⚠ Timeout WiFi (intento #%d). Estado: %d\n",
			                  retryCount, WiFi.status());

			if (retryCount >= wifiMaxRetriesBeforeReset) {
				DebugSerialPrintln(
				    "🔴 Múltiples fallos. Reiniciando WiFi completamente...");
				WiFi.mode(WIFI_OFF);
				delay(wifiRadioOffDelayMs);
				WiFi.mode(WIFI_STA);
				String hostname = "AttaBot-" + String((uint32_t)ESP.getEfuseMac(), HEX);
				WiFi.setHostname(hostname.c_str());
				retryCount = 0;
			}

			WiFi.disconnect();
			delay(wifiDisconnectDelayMs);
			WiFi.begin(ssid, password);
			lastWifiAttempt = millis();
		}

		return;
	} else {
		static bool firstConnect = true;
		if (firstConnect) {
			DebugSerialPrintln("=== ✓ WiFi CONECTADO ===");
			DebugSerialPrintf("IP: %s\n", WiFi.localIP().toString().c_str());
			DebugSerialPrintf("Gateway: %s\n", WiFi.gatewayIP().toString().c_str());
			DebugSerialPrintf("Subnet: %s\n", WiFi.subnetMask().toString().c_str());
			DebugSerialPrintf("DNS: %s\n", WiFi.dnsIP().toString().c_str());
			DebugSerialPrintf("MAC: %s\n", WiFi.macAddress().c_str());
			DebugSerialPrintf("Hostname: %s\n", WiFi.getHostname());
			DebugSerialPrintf("RSSI: %d dBm\n", WiFi.RSSI());
			DebugSerialPrintln("=======================");
			firstConnect = false;
		}
		ledCtrl.setOff();
	}
}

//******************************************************************************
// Muestrea los tres sensores de obstaculo y arma el patron de ocupacion.
//
// Los sensores se turnan en ciclos de observationTime para no interferirse: en
// el ciclo lateral se encienden los dos HW-488 y en el central, la proximidad
// del APDS9960. Los laterales son de umbral fijo y se leen por interrupcion, asi
// que aca solo se filtra por duracion: un flanco mas corto que minObstacleTime
// es ruido. El central es graduado, se compara contra centralIRThreshold y le
// basta minCentralObstacleTime; si el APDS9960 no arranco se lo da por libre.
// Cualquiera de los tres se puede enmascarar en vivo con SENSOR_MASK, que es
// como se convive con un sensor defectuoso sin desarmar el robot.
//
// Tambien maneja el LED de diagnostico (naranja con obstaculo en debugUdp 3,
// amarillo a pleno con bateria baja) y cierra el enfriamiento de la evasion.
//******************************************************************************
void ReadSensors() {
	if (((millis() - movement.previousMillis) <= samplingTime - sensorSamplingMarginMs) ||
	    isLateralCycleActive || isCentralCycleActive || (debugUdp == 3)) {
		currentMicros = micros();
		if (currentMicros - previousMicros >= observationTime) {
			previousMicros = currentMicros;
			cycleCounter = (cycleCounter + 1) % numberOfCycles;

			isLateralCycleActive = (lateralCycle == cycleCounter);

			if (isLateralCycleActive != lateralSensorsEnabled) {
				lateralSensorsEnabled = isLateralCycleActive;
				digitalWrite(enableLeftInfraredSensor, lateralSensorsEnabled);
				digitalWrite(enableRightInfraredSensor, lateralSensorsEnabled);

				if (lateralSensorsEnabled) {
					noInterrupts();
					leftObsStartTime = micros();
					rightObsStartTime = micros();
					interrupts();
				}
			}

			isCentralCycleActive = (centralCycle == cycleCounter);

			if (frontSensorInitialized) {
				frontSensor.enableProximity(isCentralCycleActive);
			}
		}

		if (isLateralCycleActive) {
			noInterrupts();
			unsigned long leftTime = leftObsStartTime;
			unsigned long rightTime = rightObsStartTime;
			interrupts();

			unsigned long now = micros();
			obstacles.leftObstacle = !maskLeftIR &&
			                         (digitalRead(leftInfraredSensor) == LOW) &&
			                         ((now - leftTime) >= minObstacleTime);
			obstacles.rightObstacle = !maskRightIR &&
			                          (digitalRead(rightInfraredSensor) == LOW) &&
			                          ((now - rightTime) >= minObstacleTime);
		}

		if (isCentralCycleActive) {
			if (frontSensorInitialized) {
				centralDistance = frontSensor.readProximity();
				if (centralDistance > centralIRThreshold && !maskCentralIR) {
					obstacles.centralObstacle =
					    (micros() - centralObsStartTime) >= minCentralObstacleTime;
				} else {
					centralObsStartTime = micros();
					obstacles.centralObstacle = false;
				}
			} else {
				obstacles.centralObstacle = false;
			}
		}
	}

	if (debugUdp == 3) {
		if (obstacles.HasAnyObstacle()) {
			ledCtrl.setSolid(255, 128, 0, maxBrightness);
		} else {
			ledCtrl.setOff();
		}
	} else {
		if ((digitalRead(batteryStatus) == LOW) &&
		    ((millis() - lowBatteryTime) >= minLowBatteryTime)) {
			ledCtrl.setSolid(255, 255, 0, ledFullBrightness);
		}
	}

	if (isEvading && (millis() - evasionStartTime > evasionCooldown)) {
		isEvading = false;
		MessageDebugf("DEBUG: -1, ID: %s, Cooldown de evasión completado",
		              robotID.c_str());
	}
}
