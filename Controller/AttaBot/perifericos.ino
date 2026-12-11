// Perifericos de a bordo: LED RGB de estado, IMU ICM-20948 y el EKF que
// fusiona sus lecturas con los encoders.
//
// El EKF reporta su pose a la Base para poder medir cuanto deriva contra el
// ArUco. Con la camara contestando no controla la navegacion, salvo que se
// encienda EKF_NAV; cuando deja de contestar es la pose de respaldo con la que
// el robot sigue navegando (StateRequestPosition).
//
// Arduino concatena todos los .ino de la carpeta en una sola unidad de
// traduccion — primero AttaBot.ino, despues el resto en orden alfabetico — asi
// que las constantes, las variables globales y las declaraciones forward viven
// en AttaBot.ino y desde aca se ven directo, sin extern ni cabeceras.

// ============================================================================
// FUNCIONES DE LED
// ============================================================================

//******************************************************************************
// Refresca el LED segun el modo vigente: apagado, color fijo o parpadeo.
//
// El parpadeo se mide con millis() y no con delay(), para no bloquear el ciclo
// principal. En color fijo se reescribe cada ledSolidRefreshMs.
//******************************************************************************
void LedController::Update() {
	unsigned long now = millis();
	switch (currentState) {
	case OFF:
		if (brightness != 0) {
			brightness = 0;
			FastLED.setBrightness(0);
			FastLED.show();
		}
		break;

	case SOLID:
		if (now - lastUpdate > ledSolidRefreshMs) {
			leds[0] = CRGB(red, green, blue);
			FastLED.setBrightness(brightness);
			FastLED.show();
			lastUpdate = now;
		}
		break;

	case BLINKING:
		if (now - lastUpdate >= interval) {
			blinkState = !blinkState;
			if (blinkState) {
				leds[0] = CRGB(red, green, blue);
				FastLED.setBrightness(brightness);
			} else {
				FastLED.setBrightness(0);
			}
			FastLED.show();
			lastUpdate = now;
		}
		break;
	}
}

// ============================================================================
// FUNCIONES IMU
// ============================================================================

//******************************************************************************
// Arranca la ICM-20948 y su DMP, y restaura los sesgos guardados en NVS.
//
// imuAvailable queda en true solo si todo el camino salio bien. Si algo falla,
// el LED parpadea con un color que dice en que paso (rojo: no se detecto la
// IMU; naranja: fallo el DMP; verde: fallo el FIFO) y el robot sigue
// funcionando, con los giros a ciegas por encoders. Los sesgos se leen del
// namespace attabot-config en solo lectura; si no hay una calibracion valida
// la IMU arranca con los valores de fabrica.
//******************************************************************************
void SetupIMU() {
	DebugSerialPrintln("Inicializando IMU ICM-20948...");

	bool imuDetected = false;
	int attempts = 0;

	while (!imuDetected && attempts < imuMaxConnectionAttempts) {
		attempts++;
		DebugSerialPrintf("Intento %d/%d de conexión con IMU...\n", attempts,
		                  imuMaxConnectionAttempts);

		imu.begin(Wire, AD0_VAL);

		if (imu.status == ICM_20948_Stat_Ok) {
			imuDetected = true;
			DebugSerialPrintln("IMU detectada correctamente");
		} else {
			DebugSerialPrintf("Error al conectar con IMU. Status: %d\n", imu.status);
			delay(imuRetryDelayMs);
		}
	}

	if (!imuDetected) {
		DebugSerialPrintln("ERROR CRÍTICO: No se pudo detectar la IMU");
		DebugSerialPrintln("Verifica:");
		DebugSerialPrintln("  1. Conexión física del cable Qwiic");
		DebugSerialPrintln("  2. AD0_VAL debe ser 1 (0x69) o 0 (0x68)");
		DebugSerialPrintln("  3. Que no haya conflictos con otros dispositivos I2C");
		ledCtrl.SetBlink(255, 0, 0, maxBrightness, ledImuMissingBlinkMs);
		return;
	}

	DebugSerialPrintln("Inicializando DMP...");
	bool success = true;

	success &= (imu.initializeDMP() == ICM_20948_Stat_Ok);
	if (!success) {
		DebugSerialPrintln("ERROR: Falló initializeDMP()");
		DebugSerialPrintln("Verifica que ICM_20948_USE_DMP esté definido en ICM_20948_C.h");
		ledCtrl.SetBlink(255, 128, 0, maxBrightness, ledDmpErrorBlinkMs);
		return;
	}

	// Cuaternion de 6 ejes (gyro + acelerometro), sin magnetometro. Con el de 9
	// ejes la brujula arrastraba el yaw segun el rumbo: en la arena hay hierro y
	// motores, y el 13-10 la camara midio giros de 180 que la IMU daba por
	// buenos con 55-80° de error en Atta_3, siempre arrancando hacia ~258°.
	// Todo el firmware usa el yaw en diferencias, asi que no hace falta norte.
	success &= (imu.enableDMPSensor(INV_ICM20948_SENSOR_GAME_ROTATION_VECTOR) == ICM_20948_Stat_Ok);
	success &= (imu.enableDMPSensor(INV_ICM20948_SENSOR_ACCELEROMETER)        == ICM_20948_Stat_Ok);

	if (!success) {
		DebugSerialPrintln("ERROR: Falló habilitando sensores DMP");
		return;
	}

	success &= (imu.setDMPODRrate(DMP_ODR_Reg_Quat6, 1) == ICM_20948_Stat_Ok);
	success &= (imu.setDMPODRrate(DMP_ODR_Reg_Accel, 1) == ICM_20948_Stat_Ok);
	success &= (imu.enableFIFO()  == ICM_20948_Stat_Ok);
	success &= (imu.enableDMP()   == ICM_20948_Stat_Ok);
	success &= (imu.resetDMP()    == ICM_20948_Stat_Ok);
	success &= (imu.resetFIFO()   == ICM_20948_Stat_Ok);

	if (!success) {
		DebugSerialPrintln("ERROR: Falló configurando FIFO/DMP");
		ledCtrl.SetBlink(0, 255, 0, maxBrightness, ledDmpErrorBlinkMs);
		return;
	}

	BiasStore store;
	preferences.begin("attabot-config", true);
	store.biasGyroX  = preferences.getInt("bias_gx", 0);
	store.biasGyroY  = preferences.getInt("bias_gy", 0);
	store.biasGyroZ  = preferences.getInt("bias_gz", 0);
	store.biasAccelX = preferences.getInt("bias_ax", 0);
	store.biasAccelY = preferences.getInt("bias_ay", 0);
	store.biasAccelZ = preferences.getInt("bias_az", 0);
	store.biasCPassX = preferences.getInt("bias_cx", 0);
	store.biasCPassY = preferences.getInt("bias_cy", 0);
	store.biasCPassZ = preferences.getInt("bias_cz", 0);
	preferences.end();

	if (store.IsValid()) {
		DebugSerialPrintln("Calibración válida encontrada en Preferences");
		bool calOk = true;
		calOk &= (imu.setBiasGyroX(store.biasGyroX)   == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasGyroY(store.biasGyroY)   == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasGyroZ(store.biasGyroZ)   == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasAccelX(store.biasAccelX) == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasAccelY(store.biasAccelY) == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasAccelZ(store.biasAccelZ) == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasCPassX(store.biasCPassX) == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasCPassY(store.biasCPassY) == ICM_20948_Stat_Ok);
		calOk &= (imu.setBiasCPassZ(store.biasCPassZ) == ICM_20948_Stat_Ok);

		if (calOk) {
			DebugSerialPrintln("Calibración restaurada correctamente");
		} else {
			DebugSerialPrintln("ADVERTENCIA: Falló al aplicar calibración");
		}
	} else {
		DebugSerialPrintln("ADVERTENCIA: No hay calibración válida en Preferences");
		DebugSerialPrintln("La IMU funcionará con valores por defecto");
	}

	imuAvailable = true;
	DebugSerialPrintln("IMU inicializada exitosamente");
	ledCtrl.SetSolid(0, 255, 0, maxBrightness);
	delay(imuReadyLedMs);
	ledCtrl.SetOff();
}

//******************************************************************************
// Lee el yaw del DMP y actualiza las globales yaw e imuGravity.
//
// Es la unica fuente de orientacion inercial del firmware. El DMP produce a
// ~112 Hz y el ciclo lee a 50 Hz o menos, asi que cada llamada vacia todos los
// paquetes pendientes (hasta imuMaxFifoPacketsPerRead) y se queda con el mas
// reciente. No se usa resetFIFO() con el DMP activo: deja paquetes partidos que
// corrompen las lecturas siguientes y congelan el yaw durante los giros.
//******************************************************************************
void LeerYaw() {
	if (!imuAvailable) {
		return;
	}

	icm_20948_DMP_data_t data;
	bool gotQuaternion = false;
	double q1 = 0, q2 = 0, q3 = 0;

	for (int packet = 0; packet < imuMaxFifoPacketsPerRead; packet++) {
		imu.readDMPdataFromFIFO(&data);

		if ((imu.status != ICM_20948_Stat_Ok) &&
		    (imu.status != ICM_20948_Stat_FIFOMoreDataAvail)) {
			if (imu.status != ICM_20948_Stat_FIFONoDataAvail) {
				DebugSerialPrintf("Error leyendo FIFO: %d\n", imu.status);
			}
			break;
		}

		if ((data.header & DMP_header_bitmap_Quat6) > 0) {
			q1 = ((double)data.Quat6.Data.Q1) / dmpQuaternionScale;
			q2 = ((double)data.Quat6.Data.Q2) / dmpQuaternionScale;
			q3 = ((double)data.Quat6.Data.Q3) / dmpQuaternionScale;
			gotQuaternion = true;
		}

		if ((data.header & DMP_header_bitmap_Accel) > 0) {
			float accX = (float)data.Raw_Accel.Data.X / conversionFactor;
			float accY = (float)data.Raw_Accel.Data.Y / conversionFactor;
			float accZ = (float)data.Raw_Accel.Data.Z / conversionFactor;
			imuGravity = sqrt(accX * accX + accY * accY + accZ * accZ);
		}

		if (imu.status != ICM_20948_Stat_FIFOMoreDataAvail) {
			break;
		}
	}

	if (gotQuaternion) {
		// El redondeo de Q30 puede dejar la suma apenas sobre 1: sin el max,
		// sqrt devuelve NaN y el yaw queda envenenado hasta el reinicio.
		double q0 = sqrt(max(0.0, 1.0 - ((q1 * q1) + (q2 * q2) + (q3 * q3))));
		double sinYawTerm = +2.0 * (q0 * q3 + q1 * q2);
		double cosYawTerm = +1.0 - 2.0 * (q2 * q2 + q3 * q3);
		yaw = fmod(-atan2(sinYawTerm, cosYawTerm) * RAD_TO_DEG + yawFrameOffsetDeg,
		           360.0);
		DebugSerialPrintf("Yaw actual: %.2f°\n", yaw);
	}
}
