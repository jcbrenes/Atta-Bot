"""Base del enjambre AttaBot: cámara cenital, ArUco, protocolo UDP y logging.

Localiza a los robots con los marcadores ArUco que ve la cámara del techo, les
manda su pose y las órdenes del operador por UDP (puerto 6060), orquesta las
conductas de enjambre que necesitan una vista global y registra todo: video,
posiciones y consola. Con --sim reemplaza la cámara por el feed del supervisor
de Webots. La GUI (AttaBot_GUI.py) y el agente (agente.py) la usan como
biblioteca.
"""
import os
os.environ['QT_QPA_PLATFORM'] = 'xcb'
import cv2, json, math, re, sys, time, socket, threading, csv, queue, platform
import numpy as np
import readline
from datetime import datetime

# GUI opcional: se usa cuando la Base arranca desde AttaBot_GUI.launch(). La
# variable de entorno de arriba fuerza xcb porque cv2 no trae plugin de Wayland.
_gui_instance = None

# Un desplazamiento menor que esto (en mm o en grados) no cuenta como movimiento.
MIN_DISPLACEMENT = 4
# El feed de la simulación se da por muerto (Webots pausado o cerrado) si no
# llega un paquete en este tiempo.
SIM_FEED_TIMEOUT_S = 1.0
# Dibujo del cuadro sintético de la simulación: pausa mínima entre cuadros,
# gris del fondo, radio del cuerpo del robot y largo de la línea de rumbo como
# múltiplo del radio.
SIM_FRAME_PACE_S = 0.02
SIM_BACKGROUND_GRAY = 235
ROBOT_RADIUS_MM = 75
HEADING_LINE_FACTOR = 1.6
# Diferencia entre los fps declarados del video y los reales a partir de la
# cual se avisa que el reproductor va a ir a otra velocidad.
VIDEO_FPS_TOLERANCE = 0.05
# Mediana de pose por marcador: cuántas lecturas y en qué ventana (_medianGate).
MEDIAN_READINGS = 3
MEDIAN_WINDOW_S = 0.5
# Promedio exponencial del lado aparente de los marcadores (suman 1): cuánto
# pesa lo acumulado y cuánto la lectura nueva (ver detectArucoMarkers).
MARKER_SIDE_MEMORY = 0.98
MARKER_SIDE_GAIN = 0.02
# Identificación por giro: giro mínimo que cuenta, espera del READY, lectura de
# la red, pausa al terminar y cada cuánto se informa lo que se ve.
IDENT_TURN_DEG = 45
IDENT_TIMEOUT_S = 8.0
SETUP_RECV_TIMEOUT_S = 0.5
SETUP_PAUSE_S = 0.5
SETUP_DEBUG_INTERVAL_S = 1.0
# Cámara (ver Base.setCamera): índices que se prueban, buffer, fps pedidos,
# cuadros de arranque que se descartan antes y después de re-fijar la
# exposición, y el control de subexposición.
MAX_CAMERA_INDEX = 5
CAMERA_BUFFER_FRAMES = 2
CAMERA_FPS = 20
CAMERA_WARMUP_FRAMES = 30
CAMERA_REWARM_FRAMES = 10
WHITE_PERCENTILE = 95
UNDEREXPOSED_WHITE = 150
# Resolución a la que se calibró la matriz de la cámara.
CALIBRATION_RESOLUTION = (1920, 1080)


def runOnThread(func):
    """Decorador que corre la función en un hilo daemon.

    El hilo termina solo al salir el programa principal.

    Parámetros:
    - func (callable): la función a correr en segundo plano.

    Retorna:
    - callable: la función decorada; al llamarla arranca el hilo y lo devuelve.
    """
    def wrapper(*args, **kwargs):
        def executeFunc():
            func(*args, **kwargs)

        thread = threading.Thread(target=executeFunc, daemon=True)
        thread.start()

        return thread

    return wrapper


# Colores BGR por ID de robot para el mapa de cobertura
_ROBOT_COLORS_BGR = [
    (220,  70,  30),  # 0: azul
    ( 30, 180,  30),  # 1: verde
    ( 30,  30, 210),  # 2: rojo
    (190,  40, 190),  # 3: magenta
    ( 20, 190, 190),  # 4: amarillo
    ( 20, 130, 220),  # 5: naranja
]


# Telemetría de alta frecuencia: no son comandos del operador y taparían el
# ConsoleLog. POSE sale por robot y por cuadro (hasta 20Hz), POSITION_RESPONSE
# por cada pedido del robot, y LEADER_POSITION la retransmite la Base a 4Hz en
# simulación. Ver Base.logCommand.
_NO_LOG_CMD = frozenset(('POSE', 'POSITION_RESPONSE', 'LEADER_POSITION',
                         'NEIGHBOR_POSITIONS'))


# =============================================================================
# VOCABULARIO DE COMANDOS
# =============================================================================
# Fuente ÚNICA para el despachador, el autocompletado y la ayuda: agregar un
# comando acá lo hace aparecer en los tres lugares a la vez.
#
# Gramática:  DESTINO.VERBO|arg|arg
#   BASE.<verbo>       la Base ejecuta algo (orquesta, consulta, calibra)
#   <id>.<verbo>       se envía tal cual por UDP a ese robot
#   BROADCAST.<verbo>  se envía tal cual a todos
#
# La separación por destino evita la ambigüedad: CONGREGATION y FORMATION
# existen también como comandos del firmware, y con BASE. queda claro quién los
# ejecuta.

# Comandos que viajan al robot. No están los de telemetría ni los que van del
# robot a la Base (POSE, CHECK_OBSTACLE, MESSAGE_BASE...): no los escribe un
# operador.
#
# El texto es la AYUDA para el humano, no una gramática: '0|1' y 'L|C|R' son
# enumeraciones, no varios argumentos. Las firmas exactas, verificadas contra
# los Handle*() del firmware, están en comandos_schema.py, y
# `python Base/comandos_schema.py` avisa si las dos tablas se separan. Hay que
# correrlo al tocar un handler: el firmware descarta EN SILENCIO lo que no
# entiende, así que una ayuda equivocada deja al robot quieto sin ningún error.
_ROBOT_CMDS = {
    'MOVE':             'mm',
    'TURN':             'grados',
    'GT':               'x|y[|segmento_mm]',
    'RANDOMW':          '[segmento_mm]',
    'MEET':             'x|y[|radio]',
    'CONGREGATION':     'liderID|indiceSeguidor[|total]',
    'FORMATION':        'figura|liderID|idx|n|eje',
    'DISPERSE':         '[separacion_mm]',
    'CANCEL_CONGREGATION': '',
    'ABORT_NAV':        '',
    'SEARCH_OBJECT':    'rojo|verde|azul',
    'COLOR_READ':       '[ganancia|integracion_ms]',
    'COLOR_WB':         '[R|G|B]  o  RESET',
    'COLOR_K':          '[k[|SAVE]]',
    'RESET':            '',
    'WAIT':             'ms',
    'GET_STATUS':       '',
    'GET_YAW':          '',
    'GETPPR':           '',
    'SETPPR':           'valor|TEMP|SAVE',
    'PID':              'kp|ki|kd[|SAVE]',
    'KFPID':            'R|H|Q',
    'NAV_CONFIG':       'clave|valor[|SAVE]',
    'SENSOR_MASK':      'L|C|R|0o1',
    'SENSOR_THRESHOLD': 'C|valor[|SAVE]',
    'SELFTEST':         '[pwm]',
    'EKF_NAV':          '0|1',
    'CLEAR_EVASION':    '',
    'RESET_EVASION':    '',
    'CONFIG':           'SAVE|id',
    'SEND_COUNT_MESSAGE': '',
}

# Comandos que ejecuta la Base. El id del robot es un ARGUMENTO, no el destino.
# AI propone un comando a partir de una frase en lenguaje natural (agente.py) y
# no se envía hasta BASE.AI_OK: el modelo acierta mucho pero no siempre, y sus
# errores suelen ser comandos válidos que hacen otra cosa.
_BASE_CMDS = {
    'STATUS':       '',
    'CALIBRATE':    'robotID',
    'CONGREGATION': 'liderID[|espaciado_mm]',
    'FORMATION':    'linea|cuna|circulo|liderID[|espaciado_mm]',
    'OCCLUDE':      'segundos   (solo --sim)',
    'AI':           'frase en lenguaje natural',
    'AI_OK':        '',
    'HELP':         '[verbo]',
}

# Formas viejas verbo-primero, para no romper la memoria muscular ni la GUI.
# Mapean a la forma canónica y avisan una vez por comando.
_LEGACY_VERBS = frozenset(('STATUS', 'CALIBRATE', 'CONGREGATION', 'FORMATION',
                           'OCCLUDE'))

# Agrupación de _ROBOT_CMDS en las pestañas de la GUI. Es metadata de
# presentación, no otra lista de comandos: la GUI recorre _ROBOT_CMDS y consulta
# acá la pestaña de cada uno, y lo que no figure cae en 'Otros'. Así un comando
# nuevo nunca desaparece de la interfaz; a lo sumo queda mal agrupado.
_CMD_GROUP = {
    'Movimiento':  ('MOVE', 'TURN', 'WAIT', 'RESET'),
    'Navegación':  ('GT', 'RANDOMW', 'ABORT_NAV'),
    'Enjambre':    ('MEET', 'DISPERSE', 'CONGREGATION', 'FORMATION',
                    'CANCEL_CONGREGATION', 'SEARCH_OBJECT', 'COLOR_READ',
                    'COLOR_WB', 'COLOR_K'),
    'Sensores':    ('SENSOR_MASK', 'SENSOR_THRESHOLD', 'CLEAR_EVASION',
                    'RESET_EVASION'),
    'Calibración': ('GETPPR', 'SETPPR', 'PID', 'KFPID', 'NAV_CONFIG',
                    'SELFTEST', 'EKF_NAV'),
    'Diagnóstico': ('GET_STATUS', 'GET_YAW', 'CONFIG', 'SEND_COUNT_MESSAGE'),
}


def videoWriter(frameResolution, numRobots, pathVideo, processInterval, frameQueue,
                captureFps=None):
    """Graba en disco el video de la corrida con los cuadros que llegan por una cola.

    Cada elemento de la cola es un par [cuadro de la cámara, cuadro de
    resultados]; se apilan uno sobre otro y se guardan en un AVI cuyo nombre
    lleva la cantidad de robots y la fecha y hora. None en la cola termina.

    Corre en un hilo y no en un proceso: la codificación XVID libera el GIL, así
    que un hilo rinde igual y se ahorra copiar dos cuadros por cola en cada
    vuelta. A cambio, quien encola no puede modificar los cuadros después (ver
    addFrame). El video se declara al ritmo de la cámara, que es el ritmo real
    de procesamiento; como los cuadros que la cámara pierde tampoco quedan en el
    video, al final se informa el ritmo medido y se avisa si el reproductor va a
    ir más rápido o más lento que la corrida. Para ubicar un instante vale el
    reloj impreso en el cuadro, no el del reproductor.

    Parámetros:
    - frameResolution (tuple): resolución de cada cuadro de entrada (alto, ancho).
    - numRobots (int): cantidad de robots, para el nombre del archivo.
    - pathVideo (str): carpeta donde se guarda el video.
    - processInterval (float): intervalo de procesamiento en segundos; da los
      fps si no se conoce el ritmo de la cámara.
    - frameQueue (queue.Queue): cola de pares [cuadro, resultados].
    - captureFps (float): ritmo real de la cámara, si se conoce.
    """
    currentTime = datetime.now().strftime(r'%d-%m_%H-%M')
    videoName = f'Video_{currentTime}_Robots_{numRobots}.avi'
    pathVideo = os.path.join(pathVideo, videoName)
    resolution = (frameResolution[1], frameResolution[0] * 2)

    fps = float(captureFps) if captureFps else 1.0 / processInterval
    fourcc = cv2.VideoWriter_fourcc(*'XVID')
    video = cv2.VideoWriter(pathVideo, fourcc, fps, resolution)

    escritos = 0
    primero = None
    while True:
        frames = frameQueue.get()

        if frames is None:
            break

        frame, resultsFrame = frames

        results = cv2.vconcat([frame, resultsFrame])
        video.write(results)
        if primero is None:
            primero = time.time()
        escritos += 1

    video.release()

    if escritos >= 2 and primero is not None:
        transcurrido = time.time() - primero
        real = escritos / transcurrido if transcurrido > 0 else fps
        print(f'✓ Video: {escritos} cuadros, {real:.2f} fps reales '
              f'(declarado {fps:.2f})')
        if abs(real - fps) > VIDEO_FPS_TOLERANCE * fps:
            print(f'  ⚠ se va a reproducir {100 * (fps / real - 1):+.0f}% de '
                  f'velocidad — para ubicar un instante usá el reloj impreso '
                  f'en el cuadro, no el del reproductor')


class Robot(object):
    """Un robot del enjambre, tal como lo ve la Base.

    Se identifica por el ID de su marcador ArUco, que es su ID de robot.

    Atributos:
    - id (str): ID del robot y de su marcador.
    - name (str): nombre, de configSystem.json.
    - IP (str): dirección IP del robot.
    - previousPose (tuple): última pose conocida (x, y, ángulo).
    - angleOffset (float): corrección del rumbo propia de su marcador, en grados.
    - wheelDistance (float): media distancia entre ruedas que se le manda al
      registrarlo, o None para dejar la del firmware.
    - ekfPose (tuple): última pose del EKF del firmware (EKF_POSE) o None si
      nunca llegó; ekfStamp es su hora de llegada. Es telemetría pasiva para
      medir la deriva del EKF contra el ArUco.
    - status (dict): último GET_STATUS, campo por campo, para el panel de la GUI;
      statusStamp es su hora de llegada.
    """

    def __init__(self, id, configRobot):
        """Crea el robot y toma su nombre y su pose inicial.

        Parámetros:
        - id (str): ID del robot.
        - configRobot (dict): sección 'robots' de configSystem.json.
        """
        self.id = id
        self.name = ''
        self.IP = ''
        self.previousPose = (-1, -1, -1)
        self.ekfPose = None
        self.ekfStamp = 0.0
        self.status = {}
        self.statusStamp = 0.0
        self.initRobot(configRobot)


    def getPose(self):
        """Devuelve la pose actual del robot según la última detección ArUco.

        Retorna:
        - tuple: (x_mm, y_mm, ángulo_grados) si el robot está a la vista, o
          (-1, -1, -1) si no.
        """
        if self.id in base.currentArucoDetections:
            return base.currentArucoDetections[self.id]
        return (-1, -1, -1)


    def initRobot(self, configRobot):
        """Toma de la configuración el nombre, la corrección de rumbo y la
        distancia entre ruedas, y la pose inicial.

        Parámetros:
        - configRobot (dict): sección 'robots' de configSystem.json.
        """
        self.name = configRobot[self.id]['name']
        self.angleOffset = float(configRobot[self.id].get('angle_offset', 0.0))
        wd = configRobot[self.id].get('wheel_distance')
        self.wheelDistance = float(wd) if wd is not None else None
        self.previousPose = self.getPose()


    def getDisplacement(self):
        """Calcula cuánto se movió el robot desde la última pose registrada.

        Solo cuenta si el avance o el giro llegan a MIN_DISPLACEMENT; en ese
        caso la pose actual pasa a ser la registrada.

        Retorna:
        - tuple: (desplazamiento_mm, giro_grados), o None si el robot no está a
          la vista o se movió menos que eso.
        """
        currentPose = self.getPose()
        if currentPose == (-1, -1, -1):
            return None

        x1, y1, a1 = self.previousPose
        x2, y2, a2 = currentPose

        linearDisp = self.linearDisplacement(x1, y1, a1, x2, y2)
        angularDisp = self.angularDisplacement(a1, a2)

        if abs(angularDisp) >= MIN_DISPLACEMENT or abs(linearDisp) >= MIN_DISPLACEMENT:
            self.previousPose = currentPose
            return linearDisp, angularDisp

        return None


    def angularDisplacement(self, a1, a2):
        """Calcula el giro entre dos ángulos, en el rango [-180, 180].

        Parámetros:
        - a1 (float): ángulo inicial, en grados.
        - a2 (float): ángulo final, en grados.

        Retorna:
        - float: el giro en grados, redondeado a un decimal.
        """
        angularDisplacement = a2 - a1
        if angularDisplacement > 180:
            angularDisplacement -= 360
        elif angularDisplacement < -180:
            angularDisplacement += 360

        return round(angularDisplacement, 1)


    def linearDisplacement(self, x1, y1, a1, x2, y2):
        """Calcula el avance entre dos posiciones, con signo según el rumbo inicial.

        Parámetros:
        - x1 (float): x de la primera posición.
        - y1 (float): y de la primera posición.
        - a1 (float): rumbo en la primera posición, en grados.
        - x2 (float): x de la segunda posición.
        - y2 (float): y de la segunda posición.

        Retorna:
        - float: la distancia entre las dos posiciones, redondeada a un decimal;
          positiva si el robot avanzó hacia donde apuntaba y negativa si retrocedió.
        """
        a1Rad = math.radians(a1)
        dx = x2 - x1
        dy = y2 - y1

        dotProduct = dx * math.cos(a1Rad) + dy * math.sin(a1Rad)
        displacement = round(math.dist((x1, y1), (x2, y2)), 1)

        return displacement if dotProduct >= 0 else -displacement


    def setupIP(self, ip):
        """Registra la IP del robot y le manda su configuración.

        Le manda su ID, la distancia entre ruedas si está configurada y la
        arena del escenario en curso. La arena es la FÍSICA (Base.arenaMm) y no
        el recorte de la cámara: sin ella el firmware usa su valor por defecto
        para ubicar los slots, elegir el lado del escape y validar los destinos
        de GT, y con el recorte de la cámara rechazaría destinos alcanzables.

        Parámetros:
        - ip (str): dirección IP del robot.
        """
        self.IP = ip
        instructions = [f'CONFIG|{self.id}']
        if self.wheelDistance is not None:
            instructions.append(f'NAV_CONFIG|WHEEL_DIST|{self.wheelDistance}')
        arenaW, arenaH = base.arenaMm()
        instructions.append(f'NAV_CONFIG|ARENA|{arenaW:.0f}|{arenaH:.0f}')
        base.sendInstruction(ip, instructions, False)



class SimVision(object):
    """Fuente de visión del modo simulación (--sim), en lugar de la cámara.

    Recibe por UDP los paquetes 'CAM|id,x,y,ang;...' que emite base_camera.py
    (el supervisor de Webots en modo solo cámara) y dibuja un cuadro equivalente
    para el resto del pipeline (video, mapa de cobertura, depuración). Las
    detecciones ya llegan en el marco de la cámara del lab (mm, y hacia abajo,
    ángulo horario) y con el temblor del ArUco que agrega el supervisor, así
    que acá no se suma ruido. Un paquete 'CAM|' vacío simula tapar la lente:
    llegan cuadros sin marcadores.
    """

    def __init__(self, base, visionPort, controlAddr):
        """Abre el puerto de visión y empieza a escuchar el feed.

        Parámetros:
        - base (Base): la Base que usa esta fuente.
        - visionPort (int): puerto local donde llega el feed CAM.
        - controlAddr (tuple): (host, puerto) del supervisor, para sendControl.
        """
        self.base = base
        self.controlAddr = controlAddr
        self.detections = {}
        self.lastPacketTime = 0.0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(('127.0.0.1', visionPort))
        except OSError as e:
            raise Exception(f'Puerto de visión sim {visionPort} ocupado '
                            f'(¿otra base --sim corriendo?): {e}')
        print(f'✓ Visión sim escuchando en 127.0.0.1:{visionPort} '
              f'(feed CAM de base_camera.py)')
        self._recvLoop()

    @runOnThread
    def _recvLoop(self):
        """Actualiza las detecciones con cada paquete CAM del supervisor."""
        while True:
            data, _ = self.sock.recvfrom(2048)
            msg = data.decode().strip()
            if not msg.startswith('CAM|'):
                continue
            detections = {}
            body = msg[4:]
            if body:
                for item in body.split(';'):
                    rid, x, y, ang = item.split(',')
                    detections[rid] = (round(float(x), 1), round(float(y), 1),
                                       round(float(ang), 1))
            self.detections = detections
            self.lastPacketTime = time.time()

    def snapshot(self):
        """Devuelve las detecciones vigentes.

        Retorna:
        - dict: {id: (x, y, ángulo)}; vacío si no llegó feed en SIM_FEED_TIMEOUT_S.
        """
        if time.time() - self.lastPacketTime > SIM_FEED_TIMEOUT_S:
            return {}
        return dict(self.detections)

    def read(self):
        """Equivalente de camera.read(): dibuja el cuadro de la escena.

        Espera SIM_FRAME_PACE_S para no girar en vacío; el resto del ritmo lo
        pone el intervalo de procesamiento de la Base.

        Retorna:
        - tuple: (True, cuadro BGR).
        """
        time.sleep(SIM_FRAME_PACE_S)
        h, w = self.base.cameraResolution
        frame = np.full((h, w, 3), SIM_BACKGROUND_GRAY, dtype=np.uint8)
        mm = self.base.mmPixel
        for rid, (x, y, ang) in self.snapshot().items():
            px, py = int(x / mm), int(y / mm)
            if not (0 <= px < w and 0 <= py < h):
                continue
            color = _ROBOT_COLORS_BGR[int(rid) % len(_ROBOT_COLORS_BGR)]
            r = max(4, int(ROBOT_RADIUS_MM / mm))
            cv2.circle(frame, (px, py), r, color, 2)
            hx = px + int(r * HEADING_LINE_FACTOR * math.cos(math.radians(ang)))
            hy = py + int(r * HEADING_LINE_FACTOR * math.sin(math.radians(ang)))
            cv2.line(frame, (px, py), (hx, hy), color, 2)
            cv2.putText(frame, rid, (px - 5, py + 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
        return True, frame

    def sendControl(self, message):
        """Manda un comando al supervisor de Webots (OCCLUDE.n, COLOR_QUERY.rid).

        Parámetros:
        - message (str): el comando.
        """
        self.sock.sendto(message.encode(), self.controlAddr)


class Base(object):
    """La Base del enjambre: cámara, ArUco, protocolo UDP, conductas globales y logs.

    Hay una sola instancia, la global `base`, que usan Robot, la GUI y el agente.
    Cada robot lleva un marcador ArUco (DICT_4X4_50) cuyo ID es el ID del robot; la
    pose sale de solvePnP sobre las esquinas del marcador y se publica relativa a
    un marcador fijo de referencia que hace de origen del escenario.

    Atributos principales:
    - robots (dict): {id: Robot} de los robots de la sesión.
    - currentArucoDetections (dict): {id: (x_mm, y_mm, ángulo)} del último cuadro;
      lo lee Robot.getPose.
    - arucoDetector: detector ArUco configurado en configVisionSystem.
    - markerSizeMm (float): lado físico de los marcadores.
    - captureFps (float): ritmo real de la cámara, con el que se graba el video;
      None en simulación.
    - originOffsetX, originOffsetY (float): dónde cae el marcador de referencia en
      el sistema de coordenadas publicado (ver configVisionSystem y _anchorOrigin).
    - poseWaitTimeout (float): cuánto se espera una detección buena antes de dejar
      sin responder un REQUEST_POSITION; el ArUco titila y el robot espera varios
      segundos, así que rendirse en el primer cuadro malo sale caro.
    - simMode, simVision, simConfig: modo simulación (--sim) y su fuente de visión.
    - scenarioConfig (dict): sección 'scenario' del JSON, con la arena física.
    - gui: la AttaBotGUI si la Base corre con interfaz, o None en la terminal.
    """

    def __init__(self):
        """Deja todos los atributos en su valor inicial.

        La configuración real la cargan readConfigFile y los config*. El ConsoleLog
        se escribe desde varios hilos (UDP, GUI, consola, calibración), por eso tiene
        su propio lock. Los avisos de la gramática vieja de comandos salen una vez por
        verbo, no en cada comando.
        """
        self.robots = {}
        self.robotsConfig = {}
        self.numRobots = int
        self.debug = False
        self.camera = None
        self.captureFps = None
        self.cameraIndex = None
        self.cameraBackend = None
        self.debugResolution = tuple
        self.mmPixel = float
        self.processInterval = float
        self.startTime = float
        self.cameraMatriz = []
        self.distance = []
        self.sock = None
        self.baseIP = ''
        self._legacyWarned = set()
        self._aiPendiente = []
        self.broadcastIP = ''
        self.port = int
        self.threadInputAlive = True
        self.pathVideo = ''
        self.pathPositionLogs = ''
        self.pathConsolelog = ''
        self._timeLogFile = self._timeLogWriter = None
        self._positionLogFile = self._positionLogWriter = None
        self._consoleLogFile = self._consoleLogWriter = None
        self._consoleLogLock = threading.Lock()
        self.cameraResolution = []
        self.newCameraMatriz = None
        self.roi = None
        self.frameQueue = None
        self.videoThread = threading.Thread()
        self.congregationActive = False
        self.leaderID = None
        self.robotPositions = {}
        self.arucoDetector = None
        self.markerSizeMm = 80.0
        self.currentArucoDetections = {}
        self._lastCorners = ()
        self._lastIds = None
        self._markerSidePx = None
        self.originOffsetX = self.originOffsetY = 0.0
        self._originAnchor = None
        self._originHist = []
        self._originOffHist = []
        self.bigCircleRadius = 10
        self.cellSizeMm = 50.0
        self.coverageGrid = None
        self.cellPx = 1
        self.gui = None
        self._calib = None
        self.simMode = False
        self.simVision = None
        self.simConfig = {}
        self.scenarioConfig = {}
        self.poseWaitTimeout = 0.5
        self.logTag = ''
        self._lastNeighborCast = 0.0
        self._lastSendErrorLog = 0.0


    def arenaMm(self):
        """Devuelve la arena FÍSICA del escenario en curso: dónde el robot PUEDE estar.

        No es lo mismo que el recorte que ve la cámara (cameraFovMm), que es dónde la
        Base puede MEDIRLO y suele ser más chico: con la arena definida por el recorte,
        el firmware rechazaba destinos alcanzables. Sale de la sección 'scenario': el
        preset para esta cantidad de robots si hay uno, si no 'arena_mm'.

        Retorna:
        - tuple: (ancho_mm, alto_mm).
        """
        sc = self.scenarioConfig
        presets = sc.get('presets', {})
        preset = presets.get(str(self.numRobots))
        arena = preset if preset else sc.get('arena_mm', [2400, 1750])
        return float(arena[0]), float(arena[1])


    def cameraFovMm(self):
        """Devuelve el recorte que ve la cámara, en mm (ver arenaMm).

        La escala sale de los marcadores que se están viendo (tamaño físico sobre
        lado aparente), que es la misma con la que solvePnP resuelve las poses. La
        constante mmPixel del JSON se midió a mano y reportaba el 65% de la escala
        real; queda solo de respaldo antes del primer marcador y en simulación. Se usa
        el recorte real (roi), porque el cuadro que se procesa ya viene cortado por la
        corrección de distorsión.

        Retorna:
        - tuple: (ancho_mm, alto_mm).
        """
        mmpx = self.mmPixel
        if self._markerSidePx:
            mmpx = self.markerSizeMm / self._markerSidePx
        if self.roi is not None:
            _, _, w, h = self.roi
            return (w * mmpx, h * mmpx)
        return (self.cameraResolution[1] * mmpx, self.cameraResolution[0] * mmpx)


    def warnIfOutsideFov(self, instruction):
        """Avisa si un GT o un MEET apunta fuera de lo que ve la cámara.

        El destino es válido mientras caiga en la arena física, pero si además queda
        fuera del recorte de la cámara el robot llega a ciegas: la Base deja de
        publicar su pose y el robot se queda esperando, salvo con EKF_NAV|1. No
        bloquea nada; evita diagnosticar "el robot se colgó".

        Parámetros:
        - instruction (str): la instrucción, sin destino (p. ej. 'GT|1200|850').
        """
        parts = instruction.split('|')
        if parts[0] not in ('GT', 'MEET') or len(parts) < 3:
            return
        try:
            x, y = float(parts[1]), float(parts[2])
        except ValueError:
            return

        fovW, fovH = self.cameraFovMm()
        arenaW, arenaH = self.arenaMm()
        if not (0 <= x <= fovW and 0 <= y <= fovH):
            dentro = (0 <= x <= arenaW and 0 <= y <= arenaH)
            self.log(f'⚠ Destino ({x:.0f},{y:.0f}) fuera del FOV de la cámara '
                     f'({fovW:.0f}x{fovH:.0f}mm)'
                     + (f' pero dentro de la arena ({arenaW:.0f}x{arenaH:.0f}mm): '
                        'el robot va a perder la pose al llegar. Activá EKF_NAV|1.'
                        if dentro else
                        f'. Además está fuera de la arena ({arenaW:.0f}x{arenaH:.0f}mm): '
                        'el firmware lo va a rechazar.'))


    def log(self, msg: str):
        """Muestra un mensaje en el log de la GUI, o en la terminal si no hay GUI.

        Parámetros:
        - msg (str): el mensaje.
        """
        if self.gui is not None:
            self.gui.logSignal.emit(msg)
        else:
            print(msg)


    # =========================================================================
    # DETECCIÓN ARUCO
    # =========================================================================

    def _medianGate(self, mid, x, y, ang):
        """Filtra la pose de un marcador con la mediana de sus últimas lecturas.

        Toma las últimas MEDIAN_READINGS lecturas dentro de MEDIAN_WINDOW_S. Un error
        de UN cuadro (identidad confundida, esquina mal refinada) queda en minoría y
        no pasa; un cambio real sostenido gana la mediana al cuadro siguiente. El
        ángulo se elige por distancia circular, para no romperse en el salto de 359 a
        1 grado. Cuesta un cuadro de retardo, que no pesa porque la navegación mide
        con el robot quieto.

        Parámetros:
        - mid (str): ID del marcador.
        - x (float): posición x cruda, en mm.
        - y (float): posición y cruda, en mm.
        - ang (float): ángulo, en grados.

        Retorna:
        - tuple: (x, y, ángulo) filtrados.
        """
        import time as _t
        now = _t.time()
        hist = [h for h in self._poseHist.get(mid, []) if now - h[0] <= MEDIAN_WINDOW_S]
        hist.append((now, x, y, ang))
        self._poseHist[mid] = hist[-MEDIAN_READINGS:]
        if len(self._poseHist[mid]) < MEDIAN_READINGS:
            return (x, y, ang)
        xs, ys, angs = zip(*[(h[1], h[2], h[3]) for h in self._poseHist[mid]])
        angMed = min(angs, key=lambda a: sum(
            abs((a - b + 180.0) % 360.0 - 180.0) for b in angs))
        return (sorted(xs)[1], sorted(ys)[1], angMed)

    def _anchorOrigin(self, refX, refY):
        """Ancla el origen del escenario al marcador de referencia, con memoria.

        La profundidad que da solvePnP para un marcador chico es ruidosa, y como x e
        y son proporcionales a ella, el temblor arrastra la posición del marcador a lo
        largo de la recta cámara-marcador. Si el origen se recalculara con cada
        lectura, ese arrastre aparecería como TODOS los robots moviéndose juntos sin
        que ninguno se mueva. Como el marcador de referencia está fijo al piso, el
        ancla es la mediana de sus lecturas en una ventana de originWindowS, y una
        lectura a más de originJumpMm no la mueve. No corrige la deriva lenta de la
        profundidad (decenas de segundos): el ancla la sigue, como un corrimiento
        uniforme del marco que no se confunde con el movimiento de un robot.

        Si la desviación se sostiene originResyncS, el marcador se movió de verdad: se
        re-ancla ahí, se avisa y se escribe ORIGIN_RESYNC en el ConsoleLog, porque las
        poses de antes y de después están en marcos distintos. El análisis completo
        del problema está en el historial de git (commit 5236604).

        Parámetros:
        - refX (float): posición x cruda del marcador de referencia, en mm.
        - refY (float): posición y cruda del marcador de referencia, en mm.
        """
        now = time.time()

        if self._originAnchor is None:
            self._originAnchor = (refX, refY)
            self._originHist = [(now, refX, refY)]
            self._originOffHist = []
            self.originXmm, self.originYmm = round(refX, 1), round(refY, 1)
            return

        ax, ay = self._originAnchor
        if math.hypot(refX - ax, refY - ay) > self.originJumpMm:
            self._originOffHist = [h for h in self._originOffHist
                                   if now - h[0] <= self.originResyncS * 2]
            self._originOffHist.append((now, refX, refY))
            if now - self._originOffHist[0][0] < self.originResyncS:
                return
            xs = sorted(h[1] for h in self._originOffHist)
            ys = sorted(h[2] for h in self._originOffHist)
            nx, ny = xs[len(xs) // 2], ys[len(ys) // 2]
            moved = math.hypot(nx - ax, ny - ay)
            msg = (f'el marker de referencia {self.referenceMarkerId} se corrió '
                   f'{moved:.0f}mm durante {self.originResyncS:.0f}s — se re-ancla '
                   f'el origen. Las poses anteriores están en OTRO marco.')
            self.log(f'⚠ [ORIGEN] {msg}')
            if self._consoleLogWriter is not None:
                self.addConcoleLog(round(now - self.startTime, 3), '-1', 'Base',
                                   f'ORIGIN_RESYNC|{moved:.0f}|{nx:.1f}|{ny:.1f}')
            self._originAnchor = (nx, ny)
            self._originHist = [(now, nx, ny)]
            self._originOffHist = []
            self.originXmm, self.originYmm = round(nx, 1), round(ny, 1)
            return

        self._originOffHist = []
        hist = [h for h in self._originHist if now - h[0] <= self.originWindowS]
        hist.append((now, refX, refY))
        self._originHist = hist
        xs = sorted(h[1] for h in hist)
        ys = sorted(h[2] for h in hist)
        mx, my = xs[len(xs) // 2], ys[len(ys) // 2]
        self._originAnchor = (mx, my)
        self.originXmm, self.originYmm = round(mx, 1), round(my, 1)


    def recalibrateOrigin(self):
        """Suelta el ancla: la próxima lectura del marcador de referencia manda.

        Es el camino explícito para cuando alguien mueve el marcador a propósito
        (botón 'Recalibrar origen' de la GUI). _anchorOrigin termina dándose cuenta
        solo, pero tarda originResyncS a propósito, porque esa demora es la que lo
        hace inmune al temblor.
        """
        self._originAnchor = None
        self._originHist = []
        self._originOffHist = []
        self.log(f'[ORIGEN] se re-ancla con la próxima lectura del marker '
                 f'{self.referenceMarkerId}')


    def detectArucoMarkers(self, frame):
        """Detecta los marcadores ArUco del cuadro y devuelve sus poses.

        Detecta a resolución completa: los marcadores miden unas decenas de píxeles y
        a media resolución quedan al borde del fallo. Guarda el resultado crudo para
        que drawArucoDebug dibuje sin volver a detectar, porque detectMarkers es lo
        más caro del cuadro. Descarta lo que mida menos de minMarkerSidePx de lado
        (falsos positivos). La pose sale de solvePnP (IPPE_SQUARE); el ángulo, de las
        aristas del marcador si angleFromCorners está activo (ver configVisionSystem).
        Cada pose pasa por _medianGate. Con el lado aparente se actualiza la escala
        real de la imagen (ver cameraFovMm), con un promedio exponencial.

        Después ancla el origen al marcador de referencia y expresa las demás poses
        relativas a él, sumando el angleOffset propio de cada robot (marcador pegado
        algo girado). Coordenadas del plano de la cámara: x a la derecha, y hacia
        abajo, ángulo 0 a la derecha y creciendo en sentido horario.

        Parámetros:
        - frame (ndarray): cuadro BGR ya corregido por distorsión.

        Retorna:
        - dict: {id (str): (x_mm, y_mm, ángulo)}; vacío si no hay marcadores.
        """
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.arucoDetector.detectMarkers(gray)
        self._lastCorners, self._lastIds = corners, ids

        detectedPoses = {}

        if ids is None:
            return detectedPoses

        halfSize = (self.markerSizeMm / 1000.0) / 2.0
        objectPoints = np.array([
            [-halfSize,  halfSize, 0.0],
            [ halfSize,  halfSize, 0.0],
            [ halfSize, -halfSize, 0.0],
            [-halfSize, -halfSize, 0.0]
        ], dtype=np.float32)

        rawPositions = {}
        for i, marker_id in enumerate(ids.flatten()):
            imagePoints = corners[i][0].astype(np.float32)
            side = sum(float(np.linalg.norm(imagePoints[j] - imagePoints[(j + 1) % 4]))
                       for j in range(4)) / 4.0
            if side < getattr(self, 'minMarkerSidePx', 0.0):
                continue
            success, rvec, tvec = cv2.solvePnP(
                objectPoints, imagePoints,
                self.cameraMatriz, self.distance,
                flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if not success:
                continue
            raw_x = float(tvec[0][0]) * 1000.0
            raw_y = float(tvec[1][0]) * 1000.0
            if getattr(self, 'angleFromCorners', False):
                und = cv2.undistortPoints(imagePoints.reshape(-1, 1, 2),
                                          self.cameraMatriz,
                                          self.distance).reshape(4, 2)
                ex, ey = (und[1] - und[0] + und[2] - und[3]) / 2.0
                angle_deg = round(float(np.degrees(np.arctan2(ey, ex))) % 360, 1)
            else:
                rotMatrix, _ = cv2.Rodrigues(rvec)
                angle_rad = np.arctan2(rotMatrix[1][0], rotMatrix[0][0])
                angle_deg = round(float(np.degrees(angle_rad) % 360), 1)
            rawPositions[str(marker_id)] = self._medianGate(
                str(marker_id), raw_x, raw_y, angle_deg)
            self._markerSidePx = (side if self._markerSidePx is None
                                  else MARKER_SIDE_MEMORY * self._markerSidePx + MARKER_SIDE_GAIN * side)

        if self.referenceMarkerId and self.referenceMarkerId in rawPositions:
            ref_x, ref_y, _ = rawPositions[self.referenceMarkerId]
            self._anchorOrigin(ref_x, ref_y)

        for marker_id_str, (raw_x, raw_y, angle_deg) in rawPositions.items():
            if marker_id_str == self.referenceMarkerId:
                detectedPoses[marker_id_str] = (self.originOffsetX,
                                                self.originOffsetY, angle_deg)
                continue
            x_mm = round(raw_x - self.originXmm + self.originOffsetX, 1)
            y_mm = round(raw_y - self.originYmm + self.originOffsetY, 1)
            offset = 0.0
            if marker_id_str in self.robots:
                offset = self.robots[marker_id_str].angleOffset
            corrected_angle = round((angle_deg + offset) % 360, 1)
            detectedPoses[marker_id_str] = (x_mm, y_mm, corrected_angle)

        return detectedPoses


    def drawArucoDebug(self, frame):
        """Dibuja sobre el cuadro los marcadores detectados, sus ejes y su pose.

        Reusa la detección que acaba de hacer detectArucoMarkers sobre este mismo
        cuadro. solvePnP sí se repite, porque es barato y guardar sus resultados
        sería estado de más.

        Parámetros:
        - frame (ndarray): cuadro BGR donde dibujar.

        Retorna:
        - ndarray: el cuadro anotado.
        """
        corners, ids = self._lastCorners, self._lastIds

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            halfSize = (self.markerSizeMm / 1000.0) / 2.0
            objectPoints = np.array([
                [-halfSize,  halfSize, 0.0],
                [ halfSize,  halfSize, 0.0],
                [ halfSize, -halfSize, 0.0],
                [-halfSize, -halfSize, 0.0]
            ], dtype=np.float32)

            for i, marker_id in enumerate(ids.flatten()):
                imagePoints = corners[i][0].astype(np.float32)
                success, rvec, tvec = cv2.solvePnP(
                    objectPoints, imagePoints,
                    self.cameraMatriz, self.distance,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE
                )
                if success:
                    cv2.drawFrameAxes(frame, self.cameraMatriz, self.distance,
                                      rvec, tvec, self.markerSizeMm / 1000.0 * 0.5)

                    cx = int(np.mean(corners[i][0][:, 0]))
                    cy = int(np.mean(corners[i][0][:, 1]))
                    if str(marker_id) in self.currentArucoDetections:
                        x_mm, y_mm, ang = self.currentArucoDetections[str(marker_id)]
                        label = f'ID:{marker_id} ({x_mm},{y_mm}) {ang}deg'
                        cv2.putText(frame, label, (cx - 60, cy - 15),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 100), 1, cv2.LINE_AA)

        return frame


    # =========================================================================
    # BÚSQUEDA Y SETUP DE ROBOTS
    # =========================================================================

    def searchRobotsAruco(self, robots):
        """Devuelve qué robots configurados se ven en el cuadro actual.

        El marcador de referencia no es un robot y se excluye.

        Parámetros:
        - robots (dict): sección 'robots' de la configuración.

        Retorna:
        - tuple: (IDs de los robots vistos, conjunto vacío). El segundo valor queda por
          compatibilidad con quien la llama.
        """
        foundRobots = set()

        for robotId in robots.keys():
            if robotId == self.referenceMarkerId:
                continue
            if robotId in self.currentArucoDetections:
                foundRobots.add(robotId)

        return foundRobots, set()


    def processFoundRobots(self, foundRobots):
        """Crea un Robot por cada ID encontrado, ordenados por ID.

        Parámetros:
        - foundRobots (set): IDs de los robots vistos.
        """
        self.robots = {robot: Robot(robot, self.robotsConfig) for robot in sorted(foundRobots, key=int)}
        if self.gui is not None:
            self.gui.refreshRobots()


    def setupRobots(self, robotIP, robotsIPs, configuredRobots):
        """Un paso de la identificación por giro: qué IP corresponde a qué marcador.

        Si todavía no hay una IP en prueba, guarda el ángulo de cada robot (para
        comparar contra ese instante y no cuadro a cuadro, así un giro con cuadros
        atrasados no se ve en pedazos) y manda girar al robot de la próxima IP. Si ya
        la hay, busca qué marcador giró. Al terminar las IPs, lista los robots.

        Parámetros:
        - robotIP (str): IP en prueba, o None para empezar con la siguiente.
        - robotsIPs (list): IPs que faltan asignar.
        - configuredRobots (set): IDs ya asignados.

        Retorna:
        - tuple: (IP en prueba o None, si el cuadro sirve para comparar).
        """
        if robotIP is None:
            self._setupAngleSnapshot = {}
            for robot in self.robots.values():
                pose = robot.getPose()
                if pose != (-1, -1, -1):
                    self._setupAngleSnapshot[robot.id] = pose[2]
            robotIP = self.setupMoveRobot(robotsIPs)
            isValidFrame = False
        else:
            prevLen = len(robotsIPs)
            self.setupRobotIP(robotsIPs, configuredRobots)
            robotIP = None if len(robotsIPs) < prevLen else robotIP
            isValidFrame = True

        if len(robotsIPs) == 0:
            self.printRobots()
            time.sleep(SETUP_PAUSE_S)

        return robotIP, isValidFrame


    def printRobots(self):
        """Lista los robots con su IP y les manda girar 90 grados, como confirmación."""
        print('Robots encontrados: ')
        for robot in self.robots.values():
            self.sendInstruction(robot.IP, ['TURN|-90'], False)
            print(f"\t{robot.id}. {robot.name}, con IP: {robot.IP}")


    def setupRobotIP(self, robotsIPs, configuredRobots):
        """Asigna la IP en prueba al robot que giró.

        Compara el ángulo actual de cada robot contra el guardado al empezar el giro,
        y el primero que giró IDENT_TURN_DEG o más se queda con la IP. Si un robot no
        se veía al guardar los ángulos, toma su referencia en el primer cuadro en que
        aparece (si no, su giro nunca podría medirse). Cada SETUP_DEBUG_INTERVAL_S
        informa por terminal lo que ve.

        Parámetros:
        - robotsIPs (list): IPs que faltan asignar; se le quita la asignada.
        - configuredRobots (set): IDs ya asignados; se le agrega el nuevo.
        """
        for robot in self.robots.values():
            if robot.id in configuredRobots:
                continue

            pose = robot.getPose()
            snapshot = getattr(self, '_setupAngleSnapshot', {})
            refAngle = snapshot.get(robot.id)

            if refAngle is None and pose != (-1, -1, -1):
                snapshot[robot.id] = pose[2]
                self._setupAngleSnapshot = snapshot
                continue

            now = time.time()
            if now - getattr(self, '_setupDbgTime', 0) >= SETUP_DEBUG_INTERVAL_S:
                self._setupDbgTime = now
                visible = pose != (-1, -1, -1)
                print(f"[Setup-dbg] Robot {robot.id}: visible={visible} "
                      f"ref={refAngle} actual={pose[2] if visible else '—'} "
                      f"disp={robot.angularDisplacement(refAngle, pose[2]) if (visible and refAngle is not None) else '—'}")

            if pose == (-1, -1, -1) or refAngle is None:
                continue

            angularDisp = robot.angularDisplacement(refAngle, pose[2])
            if abs(angularDisp) >= IDENT_TURN_DEG:
                robotIP = robotsIPs.pop()
                robot.setupIP(robotIP)
                configuredRobots.add(robot.id)
                break

        return None


    def assignConfiguredAddresses(self, foundRobots, configuredRobots):
        """Asocia marcador e IP desde configSystem.json, sin el giro de identificación.

        El giro existe para descubrir qué IP corresponde a qué marcador, pero en el
        laboratorio eso lo sabe quien pegó el marcador. Declarándolo en
        robots.<id>.ip la asociación es inmediata y no depende de que el robot gire
        bien. Solo se aplica si todos los marcadores vistos tienen IP declarada y no
        se repiten; si no, se usa el giro. No usa printRobots, que haría girar a los
        robots.

        Parámetros:
        - foundRobots (set): IDs de los marcadores vistos.
        - configuredRobots (set): IDs ya asignados; se le agregan los nuevos.

        Retorna:
        - bool: True si asignó todas las IPs.
        """
        ips = {}
        for rid in foundRobots:
            ip = self.robotsConfig.get(str(rid), {}).get('ip')
            if not ip:
                return False
            ips[str(rid)] = ip

        if len(set(ips.values())) != len(ips):
            print(f'[Setup] ⚠ IPs repetidas en configSystem.json: {ips} — '
                  f'se usa el giro de identificación')
            return False

        for robot in self.robots.values():
            if robot.id in ips:
                robot.setupIP(ips[robot.id])
                configuredRobots.add(robot.id)
        print('[Setup] Identidad tomada de configSystem.json (sin giro):')
        for robot in self.robots.values():
            print(f'\t{robot.id}. {robot.name}, con IP: {robot.IP}')
        return True


    def assignSimAddresses(self, configuredRobots):
        """Asigna las direcciones de los robots en simulación.

        En Webots cada controller escucha en robot_host:(robot_port_base + id), así
        que la asociación es directa, sin giro.

        Parámetros:
        - configuredRobots (set): IDs ya asignados; se le agregan todos.
        """
        host = self.simConfig.get('robot_host', '127.0.0.1')
        portBase = int(self.simConfig.get('robot_port_base', self.port))
        for robot in self.robots.values():
            robot.setupIP(f'{host}:{portBase + int(robot.id)}')
            configuredRobots.add(robot.id)
        self.printRobots()


    def setupMoveRobot(self, robotsIPs):
        """Manda girar al robot de la última IP de la lista y espera su READY.

        Espera hasta IDENT_TIMEOUT_S, leyendo la red cada SETUP_RECV_TIMEOUT_S.

        Parámetros:
        - robotsIPs (list): IPs que faltan asignar.

        Retorna:
        - str: la IP del robot que se mandó girar.
        """
        robotIP = robotsIPs[-1]
        instructions = ['TURN|90', 'MESSAGE_BASE|1']
        self.sendInstruction(robotIP, instructions, False)

        self.sock.settimeout(SETUP_RECV_TIMEOUT_S)
        deadline = time.time() + IDENT_TIMEOUT_S
        while time.time() < deadline:
            try:
                data, addr = self.sock.recvfrom(1024)
                if addr[0] != self.baseIP and robotIP == addr[0]:
                    message = data.decode()
                    print(f"Respuesta de {addr[0]}: {message}")
                    if message == 'READY':
                        print(f"[Setup] Robot {robotIP} listo")
                        break
            except socket.timeout:
                pass

        return robotIP


    # =========================================================================
    # CONFIGURACIÓN
    # =========================================================================

    def readConfigFile(self, filePath):
        """Lee configSystem.json y aplica cada sección.

        Parámetros:
        - filePath (str): ruta del archivo.
        """
        with open(filePath, 'r') as file:
            configuration = json.load(file)

        self.simConfig = configuration.get('simulation', {})
        self.scenarioConfig = configuration.get('scenario', {})
        if self.simMode:
            self.logTag = 'SIM_'

        self.configVisionSystem(configuration['vision_system'])
        self.configUdp(configuration['udp_communication'])
        self.generalConfig(configuration['general'])

        self.robotsConfig = configuration['robots']


    def generalConfig(self, configuration):
        """Aplica la sección 'general': modo de depuración y carpetas de salida.

        Crea las carpetas de video y logs si no existen.

        Parámetros:
        - configuration (dict): sección 'general' del JSON.
        """
        self.debug = configuration['debug_enable']

        self.pathVideo = configuration['path_save_videos']
        self.pathPositionLogs = configuration['path_save_position_logs']
        self.pathConsolelog = configuration['path_save_console_logs']

        for path in [self.pathVideo, self.pathPositionLogs, self.pathConsolelog]:
            if not os.path.exists(path):
                print(f"La ruta {path} no existe.")
                try:
                    os.makedirs(path)
                    print(f"Se ha creado la ruta {path}.")
                except Exception as e:
                    raise Exception(f"Error al crear la ruta: {e}")


    def configUdp(self, configuration):
        """Abre el socket UDP del protocolo.

        Si 'telemetry_port' está en el JSON, abre además un socket aparte para
        espejar las poses a localhost (el puente ROS 2), igual con cámara que en
        simulación. En simulación la Base toma 127.0.0.1:puerto, adonde mandan todo
        los controllers de Webots; sin SO_REUSEPORT a propósito, para que
        base_camera.py, que arranca después, entre en modo solo cámara. Por eso en sim
        la Base se inicia ANTES que Webots. Con robots reales, en Linux el socket se
        ata a la interfaz de red configurada y se liga a 0.0.0.0, para no fallar si la
        IP de la Base todavía no está asignada; la interfaz ya restringe el tráfico.

        Parámetros:
        - configuration (dict): sección 'udp_communication' del JSON.
        """
        self.port = configuration['port']

        self.telemetryPort = configuration.get('telemetry_port', 0)
        self.telemetrySock = None
        if self.telemetryPort:
            self.telemetrySock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        if self.simMode:
            self.baseIP = '127.0.0.1'
            self.broadcastIP = '127.0.0.1'
            self.networkInterface = None
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2**20)
            try:
                self.sock.bind(('127.0.0.1', self.port))
                print(f'✓ Socket UDP bind exitoso en 127.0.0.1:{self.port} (SIM)')
            except OSError as e:
                print(f'✗ Puerto {self.port} ocupado: {e}')
                print('  En modo sim la base debe iniciarse ANTES que Webots.')
                print('  Cerrá Webots (flatpak kill com.cyberbotics.webots) y reintentá.')
                raise
            return

        self.baseIP = configuration['base_ip']
        self.broadcastIP = configuration['broadcast_ip']
        self.networkInterface = configuration.get('network_interface', None)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        if platform.system() == 'Linux':
            try:
                self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
                print('✓ SO_REUSEPORT habilitado (Linux)')
            except AttributeError:
                print('⚠ SO_REUSEPORT no disponible en esta versión de Python')

            if self.networkInterface:
                try:
                    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE,
                                         self.networkInterface.encode())
                    print(f'✓ Socket vinculado a interfaz {self.networkInterface}')
                except (AttributeError, OSError) as e:
                    print(f'⚠ No se pudo vincular a interfaz {self.networkInterface}: {e}')

        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2**20)

        bindAddress = '0.0.0.0' if platform.system() == 'Linux' else self.baseIP
        try:
            self.sock.bind((bindAddress, self.port))
            print(f'✓ Socket UDP bind exitoso en {bindAddress}:{self.port}')
            if bindAddress == '0.0.0.0':
                print(f'  (Tráfico restringido a interfaz {self.networkInterface or "todas"})')
        except OSError as e:
            print(f'✗ Error al hacer bind en {bindAddress}:{self.port}')
            print(f'  Motivo: {e}')
            raise


    def configVisionSystem(self, configuration):
        """Configura la cámara, su calibración y el detector ArUco.

        - La matriz de la cámara se calibró a CALIBRATION_RESOLUTION; si se captura a
          otra, se escala. La corrección de distorsión se pre-calcula como mapas,
          porque remap es varias veces más rápido que undistort.
        - angle_from_corners (por defecto sí): el ángulo sale de las aristas del
          marcador en vez del rvec de solvePnP. Con cámara cenital, IPPE_SQUARE tiene
          dos soluciones casi empatadas y el desempate parpadea, lo que daba unos 4
          grados de ruido con el robot quieto.
        - El origen es el marcador reference_marker_id. origin_offset_mm dice dónde
          cae ese marcador en el sistema publicado: ópticamente conviene tenerlo cerca
          del centro del cuadro, pero el (0,0) del escenario tiene que estar en una
          esquina, porque el firmware valida destinos contra 0..ancho y 0..alto. Se
          mide con cinta desde la esquina elegida. origin_window_s, origin_jump_mm y
          origin_resync_s ajustan el anclaje (ver _anchorOrigin).
        - Detector: los parámetros del umbral adaptativo están pensados para
          marcadores de unas decenas de píxeles a resolución completa, con refinado
          subpíxel de esquinas. errorCorrectionRate está en 0.9; una prueba anterior
          indicaba que 1.0 recuperaba marcadores de unos 40 px que 0.9 descartaba, así
          que su valor queda para decidir con una prueba de detección. minMarkerSidePx
          descarta manchas chicas que salen con un ID válido: un fantasma con el ID de
          un robot inventaría poses.

        Parámetros:
        - configuration (dict): sección 'vision_system' del JSON.
        """
        if self.simMode:
            self.configSimVision(configuration)
            return

        self.setCamera(configuration)

        self.cameraMatriz = np.loadtxt(configuration['path_cameraMatrix'], dtype=float)
        self.distance = np.loadtxt(configuration['path_distance'], dtype=float)

        self.angleFromCorners = bool(configuration.get('angle_from_corners', True))
        self._poseHist = {}
        h, w = self.cameraResolution

        calib_w, calib_h = CALIBRATION_RESOLUTION
        sx, sy = w / calib_w, h / calib_h
        if sx != 1.0 or sy != 1.0:
            self.cameraMatriz = self.cameraMatriz.copy()
            self.cameraMatriz[0, 0] *= sx
            self.cameraMatriz[1, 1] *= sy
            self.cameraMatriz[0, 2] *= sx
            self.cameraMatriz[1, 2] *= sy
            print(f'  Matriz de cámara escalada {calib_w}x{calib_h} → {w}x{h}')

        self.newCameraMatriz, self.roi = cv2.getOptimalNewCameraMatrix(
            self.cameraMatriz, self.distance, (w, h), 1, (w, h)
        )
        self.map1, self.map2 = cv2.initUndistortRectifyMap(
            self.cameraMatriz, self.distance, None, self.newCameraMatriz, (w, h), cv2.CV_16SC2
        )

        numerator, denominator = map(int, configuration['mmPixel'].split('/'))
        self.mmPixel = numerator / denominator
        self.processInterval = configuration['frame_processing_interval']

        self.markerSizeMm = float(configuration['marker_size_mm'])
        self.originXmm = float(configuration.get('origin_x_mm', 0))
        self.originYmm = float(configuration.get('origin_y_mm', 0))
        ref = configuration.get('reference_marker_id', '')
        self.referenceMarkerId = str(ref) if ref != '' else None
        off = configuration.get('origin_offset_mm', [0, 0])
        self.originOffsetX, self.originOffsetY = float(off[0]), float(off[1])
        self.originWindowS = float(configuration.get('origin_window_s', 5.0))
        self.originJumpMm = float(configuration.get('origin_jump_mm', 60.0))
        self.originResyncS = float(configuration.get('origin_resync_s', 5.0))

        self.bigCircleRadius = max(6, int((self.markerSizeMm / self.mmPixel) * 0.5))

        arucoDict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        arucoParams = cv2.aruco.DetectorParameters()

        arucoParams.adaptiveThreshWinSizeMin = 3
        arucoParams.adaptiveThreshWinSizeMax = 23
        arucoParams.adaptiveThreshWinSizeStep = 4
        arucoParams.adaptiveThreshConstant = 7
        arucoParams.minMarkerPerimeterRate = 0.02
        arucoParams.maxMarkerPerimeterRate = 4.0
        arucoParams.polygonalApproxAccuracyRate = 0.05
        arucoParams.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        arucoParams.errorCorrectionRate = 0.9
        arucoParams.perspectiveRemovePixelPerCell = 8
        self.minMarkerSidePx = 15.0

        self.arucoDetector = cv2.aruco.ArucoDetector(arucoDict, arucoParams)
        print(f'✓ Detector ArUco inicializado — DICT_4X4_50, marker: {self.markerSizeMm}mm')


    def configSimVision(self, configuration):
        """Configura la visión del modo simulación: sin cámara ni calibración.

        Las poses llegan por UDP del supervisor de Webots y el cuadro lo dibuja
        SimVision.read, para que el video, la cobertura y la depuración sigan
        funcionando. La escala del cuadro es mm_per_px sobre la arena de 'scenario'
        (con sus presets): en simulación el recorte de la cámara es la arena entera.

        Parámetros:
        - configuration (dict): sección 'vision_system' del JSON; se usan
          frame_processing_interval, marker_size_mm, debug_resolution y
          reference_marker_id.
        """
        sc = self.simConfig
        self.processInterval = configuration['frame_processing_interval']
        self.markerSizeMm = float(configuration['marker_size_mm'])
        self.debugResolution = tuple(map(int, configuration['debug_resolution'].split('x')))
        ref = configuration.get('reference_marker_id', '')
        self.referenceMarkerId = str(ref) if ref != '' else None

        self.mmPixel = float(sc.get('mm_per_px', 2.0))
        arenaW, arenaH = self.arenaMm()
        self.cameraResolution = (int(arenaH / self.mmPixel), int(arenaW / self.mmPixel))
        self.bigCircleRadius = max(6, int((self.markerSizeMm / self.mmPixel) * 0.5))

        visionPort = int(sc.get('vision_port', 6055))
        controlAddr = ('127.0.0.1', int(sc.get('control_port', 6059)))
        self.simVision = SimVision(self, visionPort, controlAddr)
        h, w = self.cameraResolution
        print(f'✓ Visión SIM inicializada — frame {w}x{h}px @ {self.mmPixel}mm/px')


    def setCamera(self, configuration):
        """Abre la cámara y le fija formato, ritmo y óptica.

        Si el JSON no dice qué cámara, prueba los primeros MAX_CAMERA_INDEX índices.
        Los ajustes, todos medidos con la C920:
        - Buffer de CAMERA_BUFFER_FRAMES: con uno solo el driver tiraba el cuadro que
          llegaba mientras se decodificaba el anterior y caía a la mitad de fps; más
          grande acumularía cuadros viejos.
        - MJPEG: sin él V4L2 usa YUYV y no llega a 1080p a 30 fps por USB.
        - CAMERA_FPS: el período de la cámara queda justo arriba del intervalo de
          procesamiento, así se procesa cada cuadro que llega sin decodificar de más.
        - Óptica FIJA, porque los automáticos de la C920 arruinan el ArUco y se pierden
          al desconectar el USB: foco manual al infinito (el autofoco desenfocaba);
          exposición manual (camera_controls.exposure), alta para darle margen al
          umbral adaptativo pero sin saturar; balance de blancos manual, para que no
          corra el punto de corte. Se avisa si el autofoco no quedó apagado, porque
          V4L2 ignora en silencio los ajustes que el driver no soporta.
        - Descarta CAMERA_WARMUP_FRAMES cuadros de arranque y VUELVE a fijar la
          exposición, porque el driver la pisa al empezar a transmitir. Después mide el
          blanco (percentil WHITE_PERCENTILE) y avisa si queda por debajo de
          UNDEREXPOSED_WHITE.

        Parámetros:
        - configuration (dict): sección 'vision_system' del JSON.
        """
        system = platform.system()
        if system == 'Linux':
            backend = cv2.CAP_V4L2
        elif system == 'Windows':
            backend = cv2.CAP_DSHOW
        elif system == 'Darwin':
            backend = cv2.CAP_AVFOUNDATION
        else:
            backend = cv2.CAP_ANY

        camera_index = configuration.get('camera_index', None)

        if camera_index is None:
            print(f'Detectando cámara en {system}...')
            for i in range(MAX_CAMERA_INDEX):
                test_cam = cv2.VideoCapture(i, backend)
                if test_cam.isOpened():
                    camera_index = i
                    test_cam.release()
                    print(f'✓ Cámara encontrada en índice {i}')
                    break

            if camera_index is None:
                print('Error: No se detectó ninguna cámara.')
                exit()

        self.cameraIndex = camera_index
        self.cameraBackend = backend
        self.camera = cv2.VideoCapture(camera_index, backend)
        print(f'Backend de cámara: {backend} (índice {camera_index})')

        self.debugResolution = tuple(map(int, configuration['debug_resolution'].split('x')))
        width, height = map(int, configuration['camera_resolution'].split('x'))
        self.cameraResolution = (height, width)

        self.camera.set(cv2.CAP_PROP_BUFFERSIZE, CAMERA_BUFFER_FRAMES)
        self.camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.camera.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
        cam = configuration.get('camera_controls', {})
        self.camera.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        self.camera.set(cv2.CAP_PROP_FOCUS, float(cam.get('focus', 0)))
        self.camera.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
        self.camera.set(cv2.CAP_PROP_EXPOSURE, float(cam.get('exposure', 250)))
        self.camera.set(cv2.CAP_PROP_AUTO_WB, 0)

        af = self.camera.get(cv2.CAP_PROP_AUTOFOCUS)
        if af not in (0, 0.0, -1):
            print(f'⚠ el autofocus NO quedó apagado (={af}) — si ves markers '
                  f'intermitentes, apagalo a mano:\n'
                  f'  v4l2-ctl -d /dev/video{camera_index} '
                  f'-c focus_automatic_continuous=0 -c focus_absolute=0')

        actual_fps = self.camera.get(cv2.CAP_PROP_FPS)
        actual_w   = int(self.camera.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h   = int(self.camera.get(cv2.CAP_PROP_FRAME_HEIGHT))
        print(f'✓ Cámara: {actual_w}x{actual_h} @ {actual_fps:.0f} FPS')
        self.captureFps = actual_fps if actual_fps and actual_fps > 1 else None

        print('  Calentando cámara...', end='', flush=True)
        for _ in range(CAMERA_WARMUP_FRAMES):
            self.camera.read()
        print(' listo')

        self.camera.set(cv2.CAP_PROP_EXPOSURE, float(cam.get('exposure', 250)))
        for _ in range(CAMERA_REWARM_FRAMES):
            self.camera.read()
        ok, chk = self.camera.read()
        if ok:
            gray = cv2.cvtColor(chk, cv2.COLOR_BGR2GRAY)
            white = float(np.percentile(gray, WHITE_PERCENTILE))
            print(f'  Exposición: blanco={white:.0f}/255 '
                  f'nitidez={cv2.Laplacian(gray, cv2.CV_64F).var():.0f}')
            if white < UNDEREXPOSED_WHITE:
                print('  ⚠ imagen SUBEXPUESTA — el umbral adaptativo de ArUco '
                      'pierde margen; subí camera_controls.exposure en el JSON')

        if not self.camera.isOpened():
            print(f'Error: No se pudo abrir la cámara {camera_index}.')
            for i in range(MAX_CAMERA_INDEX):
                test = cv2.VideoCapture(i, backend)
                if test.isOpened():
                    print(f'  - /dev/video{i} (índice {i})')
                    test.release()
            exit()


    # =========================================================================
    # PROCESAMIENTO DE FRAMES
    # =========================================================================

    def cameraCorrection(self, frame):
        """
        Desdistorsiona y recorta la imagen de la cámara.

        Parámetros:
        - frame (ndarray): La imagen de entrada en formato BGR.

        Returns:
        - frame (ndarray): Imagen corregida en formato BGR.
        """
        x, y, w, h = self.roi
        return cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR)[y:y+h, x:x+w]


    def processFrame(self, frame):
        """
        Procesa un frame de la cámara: corrige distorsión, detecta markers ArUco
        y actualiza currentArucoDetections.

        Reemplaza processFrameColors. Ya no se procesan colores HSV ni se lanzan
        hilos por color — la detección ArUco opera sobre el frame BGR completo.

        Parámetros:
        - frame (ndarray): Frame BGR crudo de la cámara.

        Retorna:
        - frame (ndarray): Frame corregido por distorsión en BGR.
        """
        if self.simMode:
            # Las detecciones vienen del feed CAM (ya en mm/grados del lab)
            raw = self.simVision.snapshot()
        else:
            frame = self.cameraCorrection(frame)
            raw = self.detectArucoMarkers(frame)

        self.currentArucoDetections = raw

        if self.debug:
            self.cameraDebug(frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.debug = 'off'

        return frame


    def cameraDebug(self, frame):
        """
        Muestra una ventana de depuración con los markers ArUco anotados.

        Parámetros:
        - frame (ndarray): Frame BGR ya corregido.
        """
        if self.gui is not None:
            return  # GUI recibe frames via frameSignal; no se necesita ventana separada
        # En sim el frame ya viene anotado por SimVision (no hay markers que detectar)
        debugFrame = frame.copy() if self.simMode else self.drawArucoDebug(frame.copy())
        resized = cv2.resize(debugFrame, self.debugResolution, interpolation=cv2.INTER_AREA)
        try:
            cv2.imshow('Debug ArUco', resized)
        except cv2.error:
            # build de cv2 sin highgui (headless): seguir sin ventana de debug
            print('⚠ cv2 sin soporte de ventanas — debug visual desactivado '
                  '(la vista queda en Webots)')
            self.debug = False


    # =========================================================================
    # LOOP PRINCIPAL
    # =========================================================================

    def cameraProcessing(self):
        """
        Loop principal de procesamiento de cámara.

        Fases:
        1. Detección visual: busca markers ArUco hasta encontrar numRobots robots.
        2. Setup de red: asocia IPs a robots por desplazamiento angular.
        3. Operación: envía poses a los robots en cada frame.

        El flujo es idéntico al sistema de círculos, solo cambia la fuente de
        detección (ArUco en lugar de HSV + contornos).
        """
        robotIP = None
        isValidFrame = True
        robotsIPs = []
        foundRobots = set()
        configuredRobots = set()
        lastProcessedTime = time.time()
        lastStatusTime = time.time()
        executed = False
        setupRetries = 0
        # Frames de gracia para ver el giro de identificación. A ~15-20 FPS los
        # 15 de antes daban ~1s, y un TURN|90 tarda ~2s en ejecutarse y asentarse
        # → la base declaraba timeout y reenviaba el giro antes de que el robot
        # terminara el anterior, desincronizándose.
        MAX_SETUP_RETRIES = 60

        failCount = 0

        while True:
            if self.simMode:
                ret, frame = self.simVision.read()
            else:
                ret, frame = self.camera.read()
            # Sello de tiempo del FRAME, no del final del procesamiento: la
            # detección ArUco tarda distinto en cada frame (según cuántos
            # markers vea), así que timestampear después metía esa varianza
            # dentro del Δt entre filas del log.
            frameTime = time.time()

            if not ret or frame is None:
                failCount += 1
                if failCount % 30 == 1:
                    print(f"[CAM] Fallo de lectura (#{failCount}), reintentando...")
                if failCount >= 30:
                    print("[CAM] Reabriendo cámara...")
                    self.camera.release()
                    self.camera = cv2.VideoCapture(self.cameraIndex, self.cameraBackend)
                    failCount = 0
                continue

            failCount = 0

            if time.time() - lastProcessedTime < self.processInterval or not isValidFrame:
                isValidFrame = True
                if (self.debug == 'off' or not self.threadInputAlive or
                        not self.videoThread.is_alive()) and executed:
                    self.cleanup()
                    break
                continue

            lastProcessedTime = time.time()
            frame = self.processFrame(frame)

            if len(foundRobots) < self.numRobots:
                foundRobots, _ = self.searchRobotsAruco(self.robotsConfig)

                if time.time() - lastStatusTime >= 2.0:
                    lastStatusTime = time.time()
                    visible = list(self.currentArucoDetections.keys())
                    print(f"[Búsqueda] Robots detectados: {sorted(foundRobots)} / "
                          f"necesarios: {self.numRobots} | "
                          f"ArUco visibles: {visible}")

                if len(foundRobots) == self.numRobots:
                    print(f"[Búsqueda] Todos los robots encontrados: {sorted(foundRobots)}")
                    if self.simMode:
                        # Identidad determinista en sim: id → 127.0.0.1:(6060+id).
                        # No hace falta el giro de identificación ni el broadcast.
                        self.processFoundRobots(foundRobots)
                        self.assignSimAddresses(configuredRobots)
                        robotsIPs = []
                    else:
                        robotsIPs = self.searchRobotsUdp()
                        self.processFoundRobots(foundRobots)
                        # Si el JSON declara la IP de cada marker, la identidad ya
                        # está dada y el giro de identificación sobra. Además de
                        # ahorrar tiempo, evita que un robot que gira mal quede
                        # asociado al marker equivocado (o no se asocie nunca).
                        if self.assignConfiguredAddresses(foundRobots, configuredRobots):
                            robotsIPs = []

            elif len(robotsIPs) != 0:
                robotIP, isValidFrame = self.setupRobots(robotIP, robotsIPs, configuredRobots)
                if robotIP is not None:
                    setupRetries += 1
                    if setupRetries >= MAX_SETUP_RETRIES:
                        print("[Setup] Timeout detectando desplazamiento, reintentando giro...")
                        robotIP = None
                        setupRetries = 0
                else:
                    setupRetries = 0

            else:
                if not executed:
                    executed, resultsFrame = self.initializeVideoAndLogging(frame.shape[:2])
                    if not executed:
                        # initializeVideoAndLogging falló — reintentar en el próximo frame
                        continue

                # 3 decimales (ms). Con 1 decimal el redondeo era más grueso que
                # el período de frame (~33-66ms): varias filas caían en el mismo
                # instante y otras saltaban 0.1s, así que cualquier Δt derivado
                # del log (velocidad, tiempo entre eventos) salía escalonado o
                # dividía por cero. Los consumidores (analyze_logs, scan_logs,
                # turn_check) leen con float(), así que aceptan ambos formatos.
                timeLog = round(frameTime - self.startTime, 3)
                processingStart = time.time()
                if time.time() - lastStatusTime >= 2.0:
                    lastStatusTime = time.time()
                self.sendPositions(resultsFrame, timeLog)
                self.addFrame(frame, resultsFrame, timeLog)
                self.addTimeLog(timeLog, round(time.time() - processingStart, 4))


    # =========================================================================
    # ENVÍO DE POSICIONES Y LOGGING
    # =========================================================================

    def sendPositions(self, resultsFrame, timeLog):
        """
        Envía las posiciones de los robots y actualiza el registro de posiciones.

        Parámetros:
        - resultsFrame (ndarray): Frame de resultados donde se dibuja la posición.
        - timeLog (float): Tiempo actual desde el inicio.
        """
        for robot in self.robots.values():
            displacement = robot.getDisplacement()
            if displacement is not None:
                x, y, angle = robot.previousPose
                self._paintCoverage(resultsFrame, robot.id, x, y)

                instruction = f'POSE|{x}|{y}|{angle}'
                self.sendInstruction(robot.IP, [instruction], False)

                if self.telemetrySock:
                    # Mismo dato, gramática del lab, a localhost. Si nadie
                    # escucha el datagrama se descarta: no debe afectar la corrida.
                    try:
                        self.telemetrySock.sendto(
                            f'{robot.id}.{instruction}'.encode(),
                            ('127.0.0.1', self.telemetryPort))
                    except OSError:
                        pass

                self.addPositionLog(timeLog, robot.id, robot.name,
                                    robot.previousPose, displacement, robot)
        self._drawLegend(resultsFrame)

        # NEIGHBOR_POSITIONS a 1 Hz: cada robot conoce dónde están los demás
        # (insumo de dispersión y flocking; los firmware sin soporte lo ignoran)
        now = time.time()
        if now - self._lastNeighborCast >= 1.0:
            self._lastNeighborCast = now
            items = []
            for robot in self.robots.values():
                x, y, _ = robot.previousPose
                if x != -1 and robot.IP:
                    items.append(f'{robot.id},{x},{y}')
            if len(items) >= 2:
                message = 'NEIGHBOR_POSITIONS|' + ';'.join(items)
                for robot in self.robots.values():
                    if robot.IP:
                        self.sock.sendto(message.encode(), self._robotAddr(robot.IP))


    def initializeVideoAndLogging(self, resolution):
        """
        Inicializa el proceso de grabación de video y el registro de posiciones.

        Parámetros:
        - resolution (tuple): (alto, ancho) del frame.

        Returns:
        - tuple: (True, resultsFrame)
        """
        h, w = resolution
        resultsFrame = np.full((h, w, 3), (255, 255, 255), dtype=np.uint8)

        self.cellPx = max(4, int(self.cellSizeMm / self.mmPixel))
        grid_h = (h + self.cellPx - 1) // self.cellPx
        grid_w = (w + self.cellPx - 1) // self.cellPx
        self.coverageGrid = np.full((grid_h, grid_w), -1, dtype=np.int8)

        # Dibujar líneas de grilla tenues para visualizar la cuadrícula vacía
        for gx in range(0, w, self.cellPx):
            cv2.line(resultsFrame, (gx, 0), (gx, h - 1), (220, 220, 220), 1)
        for gy in range(0, h, self.cellPx):
            cv2.line(resultsFrame, (0, gy), (w - 1, gy), (220, 220, 220), 1)

        self.frameQueue = queue.Queue()
        args = (
            resolution,
            self.numRobots,
            self.pathVideo,
            self.processInterval,
            self.frameQueue,
            self.captureFps,
        )
        self.videoThread = threading.Thread(target=videoWriter, args=args, daemon=True)
        self.videoThread.start()
        self.startTime = time.time()
        self.createPositionLog()
        self.createTimeLog()

        for robot in self.robots.values():
            x, y, _ = robot.previousPose
            self._paintCoverage(resultsFrame, robot.id, x, y)
            self.addPositionLog(0, robot.id, robot.name, robot.previousPose, (0, 0))
        self._drawLegend(resultsFrame)

        self.inputInstruction()
        self.readUdpConnection()

        return True, resultsFrame


    def _robotColor(self, robot_id):
        """Retorna el color BGR asignado al robot según su ID."""
        return _ROBOT_COLORS_BGR[int(robot_id) % len(_ROBOT_COLORS_BGR)]

    def _paintCoverage(self, resultsFrame, robot_id, x_mm, y_mm):
        """
        Marca la celda de la grilla de cobertura que corresponde a (x_mm, y_mm)
        y la pinta con el color del robot. Si la celda ya pertenece a este robot,
        no hace nada (evita redibujados innecesarios).
        Coordenadas fuera de la grilla se ignoran silenciosamente.
        """
        if self.coverageGrid is None:
            return
        cell_x = int(x_mm / self.cellSizeMm)
        cell_y = int(y_mm / self.cellSizeMm)
        gh, gw = self.coverageGrid.shape
        if not (0 <= cell_x < gw and 0 <= cell_y < gh):
            return
        robot_idx = int(robot_id)
        if self.coverageGrid[cell_y, cell_x] == robot_idx:
            return
        self.coverageGrid[cell_y, cell_x] = robot_idx
        color = self._robotColor(robot_id)
        px0, py0 = cell_x * self.cellPx, cell_y * self.cellPx
        px1 = min(px0 + self.cellPx, resultsFrame.shape[1])
        py1 = min(py0 + self.cellPx, resultsFrame.shape[0])
        cv2.rectangle(resultsFrame, (px0, py0), (px1 - 1, py1 - 1), color, -1)
        cv2.rectangle(resultsFrame, (px0, py0), (px1 - 1, py1 - 1), (180, 180, 180), 1)

    def _drawLegend(self, resultsFrame):
        """Dibuja la leyenda de colores por robot en la esquina superior derecha del mapa."""
        patch, gap, margin = 18, 4, 8
        x0 = resultsFrame.shape[1] - 130
        y0 = margin
        for robot in self.robots.values():
            color = self._robotColor(robot.id)
            cv2.rectangle(resultsFrame, (x0, y0), (x0 + patch, y0 + patch), color, -1)
            cv2.rectangle(resultsFrame, (x0, y0), (x0 + patch, y0 + patch), (60, 60, 60), 1)
            label = f'R{robot.id}: {robot.name[:7]}'
            cv2.putText(resultsFrame, label, (x0 + patch + 4, y0 + patch - 3),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (30, 30, 30), 1)
            y0 += patch + gap


    def cleanup(self):
        """
        Libera los recursos utilizados por la cámara y cierra las ventanas de OpenCV.
        """
        if self.camera is not None:
            self.camera.release()

        if self.frameQueue is not None:
            # El centinela va al final de la cola: el grabador termina de escribir
            # lo que quede pendiente y recién ahí suelta el archivo. Antes se
            # drenaba la cola después de encolarlo, con lo que el drenaje podía
            # comerse el propio centinela y dejar el .avi sin cerrar.
            self.frameQueue.put(None)
            self.videoThread.join(timeout=10.0)
            if self.videoThread.is_alive():
                print('⚠ el grabador de video no terminó en 10s — '
                      'el .avi puede quedar truncado')

        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass   # build de cv2 sin highgui (headless) — no hay ventanas que cerrar


    def addFrame(self, frame, resultsFrame, timeLog):
        """
        Agrega un fotograma y el frame de resultados a la cola de procesamiento.

        Parámetros:
        - frame (ndarray): Frame actual de la cámara.
        - resultsFrame (ndarray): Frame de resultados.
        - timeLog (float): Tiempo transcurrido en segundos.
        """
        # 1 decimal en el overlay a propósito: el CSV lleva ms, pero en el video
        # un número que cambia en la 3a cifra cada frame no se puede leer.
        cv2.putText(frame, f'Time: {timeLog:.1f} s', (2, 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 200, 200), 1, cv2.LINE_AA)
        # El grabador ya no es un proceso, así que no recibe una copia implícita
        # por pickle: comparte memoria con este loop. `resultsFrame` es el ÚNICO
        # que se muta en el sitio (el mapa de cobertura se va pintando encima
        # frame a frame), así que hay que congelarlo o el video mostraría la
        # cobertura del momento de codificar, no la del cuadro. `frame` es un
        # arreglo nuevo en cada iteración y no hace falta copiarlo.
        # La copia se comparte con la GUI: _npToPixmap convierte y copia de
        # inmediato, nunca se queda con el arreglo.
        mapSnapshot = resultsFrame.copy()
        if self.gui is not None:
            self.gui.frameSignal.emit(frame.copy(), mapSnapshot)
        if self.frameQueue is not None:
            self.frameQueue.put([frame, mapSnapshot])


    # =========================================================================
    # LOGGING
    # =========================================================================

    def _openCsvLog(self, path, header):
        """
        Abre un CSV de log, escribe su cabecera y deja el handle vivo.

        Los tres logs se escriben fila a fila desde el loop de cámara o desde el
        hilo de UDP, y abrir y cerrar el archivo en cada fila costaba 25µs contra
        los 5µs de escribir sobre un handle ya abierto: con 10 robots eran 0.25ms
        de cada ventana de 50ms gastados en syscalls.

        Se hace flush() por fila para que la durabilidad no cambie — igual que
        antes, los datos quedan en manos del sistema operativo apenas se escriben
        y una corrida interrumpida conserva todo lo logueado hasta ese instante.
        Por eso tampoco se cierran los handles en cleanup(): no habría nada que
        salvar, y el hilo de UDP sigue vivo y podría escribir sobre un archivo ya
        cerrado. Los cierra el sistema al terminar el proceso.
        """
        f = open(path, 'w', newline='')
        writer = csv.writer(f)
        writer.writerow(header)
        f.flush()
        return f, writer


    def createTimeLog(self):
        """Crea un archivo CSV de registro de tiempos de procesamiento."""
        currentTime = datetime.now().strftime(r'%d-%m_%H-%M')
        logName = f'Time_Log_{currentTime}_Robots_{self.numRobots}.csv'
        os.makedirs('Logs', exist_ok=True)
        self.pathTimeLogs = os.path.join('Logs', logName)
        self._timeLogFile, self._timeLogWriter = self._openCsvLog(
            self.pathTimeLogs, ['time', 'processingTime'])


    def addTimeLog(self, timeLog, processingTime):
        """Agrega una entrada al registro de tiempo de procesamiento."""
        self._timeLogWriter.writerow([timeLog, processingTime])
        self._timeLogFile.flush()


    def createPositionLog(self):
        """Crea un archivo CSV de registro de posiciones de robots."""
        currentTime = datetime.now().strftime(r'%d-%m_%H-%M')
        logName = f'Position_Log_{self.logTag}{currentTime}_Robots_{self.numRobots}.csv'
        self.pathPositionLogs = os.path.join(self.pathPositionLogs, logName)
        # Las columnas ekf_* van al final para no mover las que ya existen:
        # analyze_logs.py lee con DictReader, así que agregar al final es
        # compatible con los logs viejos (que simplemente no las traen).
        header = ['time', 'idrobot', 'robot', 'x', 'y', 'angle',
                  'linearDisplacement', 'angularDisplacement',
                  'ekf_x', 'ekf_y', 'ekf_angle', 'ekf_age_ms']
        self._positionLogFile, self._positionLogWriter = self._openCsvLog(
            self.pathPositionLogs, header)


    def addPositionLog(self, timeLog, id, name, position, displacement, robot=None):
        """
        Agrega una entrada al registro de posiciones de los robots.

        Si se pasa `robot`, se anexa su última pose de EKF (telemetría pasiva) y
        la antigüedad de esa muestra en ms. Con la pose de cámara y la del EKF en
        la misma fila, el error del EKF es una resta de columnas. `ekf_age_ms`
        importa para no comparar contra una muestra vieja: el EKF llega a 2Hz y
        el log se escribe por frame, así que valores de ~0-500ms son normales.
        """
        row = [timeLog, id, name, *position, *displacement]
        if robot is not None and robot.ekfPose is not None:
            ageMs = (time.time() - robot.ekfStamp) * 1000.0
            row += [*(f'{v:.1f}' for v in robot.ekfPose), f'{ageMs:.0f}']
        else:
            row += ['', '', '', '']
        self._positionLogWriter.writerow(row)
        self._positionLogFile.flush()


    def createConcoleLog(self):
        """Crea un archivo CSV de registro de mensajes UDP recibidos."""
        currentTime = datetime.now().strftime(r'%d-%m_%H-%M')
        logName = f'Console_Log_{self.logTag}{currentTime}_Robots_{self.numRobots}.csv'
        self.pathConsolelog = os.path.join(self.pathConsolelog, logName)
        header = ['time', 'idrobot', 'robot', 'message']
        self._consoleLogFile, self._consoleLogWriter = self._openCsvLog(
            self.pathConsolelog, header)


    def addConcoleLog(self, timeLog, id, name, message):
        """Agrega una entrada al registro de la consola UDP."""
        with self._consoleLogLock:
            self._consoleLogWriter.writerow([timeLog, id, name, message])
            self._consoleLogFile.flush()


    def logCommand(self, dest, instruction):
        """
        Registra en el ConsoleLog un comando que la Base ENVÍA.

        Hasta ahora el log solo tenía lo que decían los robots, así que las fases
        de una corrida había que inferirlas: analyze_logs deduce el arranque del
        MEET por el primer REQUEST_POSITION, porque durante el random walk el
        robot nunca pide su pose. El proxy funciona, pero con el comando en el
        log la fase se SABE en vez de deducirse, y encima queda registrado qué se
        mandó y a quién — hoy eso solo vive en la terminal del operador.

        Las filas llevan el prefijo `CMD|`, que ningún consumidor existente mira:
        analyze_logs filtra por `CHECK_OBSTACLE`, por 'soy líder' y por
        `REQUEST_POSITION` exacto, y scan_logs por patrones de texto del robot.
        Así los logs nuevos se siguen leyendo con el código de siempre.

        Parámetros:
        - dest (str): IP del robot destino, o 'BROADCAST'. Si no corresponde a
          ningún robot conocido la fila va con idrobot -1, igual que hace
          readUdpConnection con los peers que no reconoce.
        - instruction (str): el comando tal cual salió por el socket.
        """
        if self._consoleLogWriter is None:
            return      # la corrida todavía no arrancó: no hay log ni startTime
        if instruction.split('|')[0] in _NO_LOG_CMD:
            return
        robot = next((r for r in self.robots.values() if r.IP == dest), None)
        rid, name = (robot.id, robot.name) if robot else ('-1', dest)
        self.addConcoleLog(round(time.time() - self.startTime, 3), rid, name,
                           f'CMD|{instruction}')


    # =========================================================================
    # COMUNICACIÓN UDP
    # =========================================================================

    def searchRobotsUdp(self):
        """
        Busca robots en la red mediante transmisión UDP.

        Retorna:
        - list: Lista de IPs de robots encontrados.
        """
        instruction = [f'CONFIG|START|{self.broadcastIP}']
        self.sendInstructionBroadcast(instruction)
        robotsIPs = set()

        self.sock.settimeout(2.0)
        while len(robotsIPs) < self.numRobots:
            try:
                data, addr = self.sock.recvfrom(1024)
                if addr[0] != self.baseIP:
                    print(f"Respuesta de {addr[0]}: {data.decode()}")
                    robotsIPs.add(addr[0])
            except socket.timeout:
                try:
                    self.sendInstructionBroadcast(instruction)
                except OSError as e:
                    print(f"⚠ Error al reenviar broadcast: {e}")
                    break

        return list(robotsIPs)


    def _robotAddr(self, ip):
        """
        Traduce la dirección de un robot a tupla (host, puerto).
        Acepta 'ip' (lab: puerto común) o 'ip:puerto' (sim: puerto por robot).
        """
        if ':' in ip:
            host, port = ip.rsplit(':', 1)
            return (host, int(port))
        return (ip, self.port)


    def sendInstructionBroadcast(self, instructions):
        """Envía instrucciones a todos los robots por broadcast."""
        if self.simMode:
            # En localhost no hay broadcast: se emula enviando a cada robot
            for instruction in instructions:
                for robot in self.robots.values():
                    if robot.IP:
                        self.sock.sendto(instruction.encode(), self._robotAddr(robot.IP))
                self.logCommand('BROADCAST', instruction)
                print(f"(Broadcast sim) Mensaje enviado: {instruction}")
            return
        for instruction in instructions:
            self.sock.sendto(instruction.encode(), (self.broadcastIP, self.port))
            self.logCommand('BROADCAST', instruction)
            print(f"(Broadcast) Mensaje enviado: {instruction}")


    def sendInstruction(self, ip, instructions, printing):
        """
        Envía instrucciones a un robot específico por IP (o 'ip:puerto' en sim).

        Es SÍNCRONO. Antes cada llamada arrancaba un hilo, y con el loop de
        posiciones mandando una POSE por robot por cuadro eso eran 80-200 hilos
        por segundo, a 109µs cada uno, para un sendto de 30 bytes por UDP que no
        bloquea. El orden de llegada no era el motivo: medido, 400 envíos
        consecutivos llegaban los 400 en orden con hilos y sin ellos.

        Lo único que el hilo aportaba de verdad era aislar al llamador de un
        OSError — robot apagado, interfaz caída —, y eso no es hipotético: sin
        aislamiento, un envío fallido dentro de sendPositions se lleva puesto el
        loop de cámara y termina la corrida. De eso se encarga ahora el except de
        acá, que además deja un mensaje legible en vez del traceback de un hilo
        muerto.

        Parámetros:
        - ip (str): Dirección IP del robot.
        - instructions (list): Lista de instrucciones a enviar.
        - printing (bool): Si True, imprime confirmación en consola.
        """
        try:
            for instruction in instructions:
                self.sock.sendto(instruction.encode(), self._robotAddr(ip))
                self.logCommand(ip, instruction)
                if printing:
                    # El barrido para resolver el nombre estaba fuera del if y se
                    # descartaba: el loop de posiciones manda con printing=False.
                    name = next((robot.name for robot in self.robots.values()
                                 if robot.IP == ip), ip)
                    self.log(f'Mensaje enviado a {name}: {instruction}')
        except OSError as e:
            # Un robot caído se reintenta a la cadencia del loop de posiciones,
            # así que sin throttle esto son ~20 líneas por segundo por robot.
            now = time.time()
            if now - self._lastSendErrorLog >= 2.0:
                self._lastSendErrorLog = now
                self.log(f'⚠ no se pudo enviar a {ip}: {e} [log 1/2s]')


    @runOnThread
    def readUdpConnection(self):
        """
        Escucha y procesa mensajes recibidos a través de la conexión UDP.
        """
        self.createConcoleLog()
        self.sock.settimeout(None)

        while True:
            data, addr = self.sock.recvfrom(1024)
            ip = addr[0]
            # En sim todos los robots comparten 127.0.0.1 — la identidad la da
            # el puerto de origen (cada controller tiene el suyo)
            peer = f'{addr[0]}:{addr[1]}' if self.simMode else ip

            if self.simMode or ip != self.baseIP:
                message = data.decode()
                # Misma resolución que el PositionLog: analyze_logs cruza ambos
                # por ventana de tiempo y con 0.1s no se podía ordenar el orden
                # real de dos mensajes del mismo décimo de segundo.
                timeLog = round(time.time() - self.startTime, 3)

                robotFound = False
                for robot in self.robots.values():
                    if robot.IP == peer:
                        name, id = robot.name, robot.id
                        robotFound = True
                        break

                if not robotFound:
                    name, id = peer, "-1"

                self.addConcoleLog(timeLog, id, name, message)

                if self._calib is not None and id == self._calib.get('robotID'):
                    self._calibOnMessage(message)

                parts = message.split('|')
                command = parts[0]

                if command == 'REQUEST_POSITION':
                    if robotFound:
                        self.sendPositionToRobot(peer, id)
                    # El firmware manda 'REQUEST_POSITION' pelado (estados.ino).
                    # Acá se parseaba además un 'REQUEST_POSITION|BUG2|...' que
                    # ningún firmware emite desde que se borró ese algoritmo:
                    # era una rama que no podía ejecutarse nunca.
                    self.log(f'Solicitud de posición de {name}')

                elif command == 'LEADER_POSITION':
                    if len(parts) >= 5:
                        leaderID = parts[1]
                        leaderX, leaderY, leaderAngle = float(parts[2]), float(parts[3]), float(parts[4])
                        self.updateRobotPosition(leaderID, leaderX, leaderY, leaderAngle)
                        # El líder difunde a ~4Hz (×2) → loguear cada frame inunda
                        # la terminal. Throttle a 1/3s (la pose igual queda en el
                        # PositionLog completo).
                        now = time.time()
                        if now - getattr(self, '_lastLeaderLogTime', 0) >= 3.0:
                            self._lastLeaderLogTime = now
                            self.log(f'Líder {leaderID} @ ({leaderX:.0f},{leaderY:.0f}) '
                                     f'{leaderAngle:.0f}° [log 1/3s]')
                        if self.simMode:
                            # En el lab esto viaja por broadcast WiFi robot→robots;
                            # en localhost la base lo retransmite a los seguidores
                            for robot in self.robots.values():
                                if robot.id != leaderID and robot.IP:
                                    self.sendInstruction(robot.IP, [message], False)

                elif command == 'EKF_POSE':
                    # Telemetría pasiva del EKF del firmware (2Hz). No se
                    # reenvía ni se actúa sobre ella: se guarda para que
                    # addPositionLog la escriba junto a la pose de ArUco del
                    # mismo instante. Así una corrida normal deja los datos para
                    # medir la deriva del EKF sin dejarlo controlar nada.
                    if robotFound and len(parts) >= 4:
                        try:
                            self.robots[id].ekfPose = (float(parts[1]),
                                                       float(parts[2]),
                                                       float(parts[3]))
                            self.robots[id].ekfStamp = time.time()
                        except ValueError:
                            pass

                elif command == 'STATUS':
                    # Respuesta a GET_STATUS: campos 'clave:valor' separados por
                    # '|'. Se guardan crudos en el robot para que la GUI arme su
                    # panel sin volver a parsear. Antes esta respuesta caía al log
                    # como una línea de 300 caracteres que había que leer a ojo.
                    if robotFound:
                        estado = {}
                        for campo in parts[1:]:
                            if ':' in campo:
                                k, v = campo.split(':', 1)
                                estado[k] = v
                        self.robots[id].status = estado
                        self.robots[id].statusStamp = time.time()

                elif command == 'COLOR_QUERY' and self.simMode:
                    # APDS virtual: el supervisor de Webots conoce los colores
                    # del mundo y responde COLOR_RESPONSE directo al robot
                    if robotFound:
                        self.simVision.sendControl(f'COLOR_QUERY.{id}')

                elif command == 'CHECK_OBSTACLE':
                    continue

                else:
                    self.log(f'Mensaje de {name}: {message}')


    @runOnThread
    def sendPositionToRobot(self, robotIP, robotID):
        """
        Envía la posición actual de un robot específico vía UDP.

        Parámetros:
        - robotIP (str): IP del robot.
        - robotID (str): ID del robot.
        """
        if robotID not in self.robots:
            print(f"Robot {robotID} no encontrado")
            return

        robot = self.robots[robotID]

        # Reintento corto en vez de rendirse en el primer frame malo.
        #
        # getPose() mira SOLO la detección del frame actual, y el ArUco titila
        # según la posición en la arena (reflejo especular del acrílico, zonas de
        # sombra). Antes, un único frame sin detección justo cuando llegaba el
        # pedido hacía que la base no contestara nada, y el robot se comía el
        # timeout completo del firmware (5s) + 500ms de espera antes de reintentar.
        # O sea que un titileo de 30ms costaba 5.5s de inmovilidad: es la causa de
        # los robots que "quedan estáticos" en ciertas zonas (2026-07-29).
        # Acá se espera a la próxima detección buena, que suele llegar en 1-3
        # frames, y se responde con una pose REAL — no interpolada.
        deadline = time.time() + self.poseWaitTimeout
        started = time.time()
        x, y, angle = robot.getPose()
        while x == -1 and time.time() < deadline:
            time.sleep(0.02)
            x, y, angle = robot.getPose()

        waited = time.time() - started
        if x == -1:
            self.log(f'⚠ {robot.name}: sin detección ArUco tras '
                     f'{waited * 1000:.0f}ms — sin responder, el robot va a '
                     f'reintentar')
            return

        message = f'POSITION_RESPONSE|{x}|{y}|{angle}'
        self.sendInstruction(robotIP, [message], False)
        # El titileo recuperado se loguea para poder medirlo después: si esto
        # aparece seguido, el problema de iluminación/reflejo es real y vale
        # atacarlo en el montaje, no solo tolerarlo acá.
        recovered = f' (recuperada tras {waited * 1000:.0f}ms de titileo)' if waited > 0.03 else ''
        self.log(f'Posición enviada a {robot.name}: x={x}, y={y}, '
                 f'angle={angle}{recovered}')


    # =========================================================================
    # CONGREGACIÓN Y NAVEGACIÓN GLOBAL
    # =========================================================================

    def startCongregation(self, leaderID, spacing=300.0):
        """
        Inicia congregación con un líder designado (anillo de estacionamiento).

        Endurecida (2026-07): la Base asigna los slots del anillo (2π·idx/n, el
        mismo fan que calcula el firmware) con la misma lógica wall-safe +
        anti-cruce que startFormation circulo, en vez del orden por ID ciego a
        paredes:
          - valida que TODOS los slots caen dentro del área visible (inset), y
            aborta pidiendo centrar el líder si el anillo no cabe;
          - asigna el slot por bearing del follower alrededor del líder, así el
            robot que ya está a la derecha recibe el slot derecho (mínimo cruce).
        Cambio solo en la Base: el firmware sigue calculando 2π·idx/n para cada
        idx, no requiere reflasheo.
        """
        if leaderID not in self.robots:
            print(f"Error: Robot líder {leaderID} no encontrado")
            return
        lx, ly, _lang = self.robots[leaderID].getPose()
        if lx == -1:
            print(f"Líder {leaderID} no visible por la cámara")
            return

        followers = sorted([rid for rid in self.robots if rid != leaderID])
        n = len(followers)

        # Escalar el anillo con N para que los robots no se solapen: cada slot
        # necesita ~MIN_ARC de arco (huella del robot + margen). Para pocos
        # seguidores (≤7) domina el 300mm por defecto; recién con enjambres
        # grandes (10 robots → r≈358mm) el anillo crece. Genérico lab+sim.
        MIN_ARC = 200.0
        if n > 1:
            spacing = max(spacing, n * MIN_ARC / (2 * math.pi))

        # Slot del anillo idx → posición absoluta (mismo 2π·idx/n del firmware)
        def slotPos(idx):
            ang = 2 * math.pi * idx / max(1, n)
            return lx + spacing * math.cos(ang), ly + spacing * math.sin(ang)

        # Validar que el anillo cabe en el área visible (frame: px × mm/px)
        maxX = self.cameraResolution[1] * self.mmPixel
        maxY = self.cameraResolution[0] * self.mmPixel
        inset = 250.0
        # AVISO, no veto: quien decide el slot es cada robot, que conoce la arena
        # por NAV_CONFIG|ARENA y corrige el ángulo si le queda contra una pared.
        # Además, para n==1 el firmware usa el bearing líder→robot y no este
        # abanico, así que abortar con esta fórmula cancelaba congregaciones
        # perfectamente viables (visto 2026-07-27).
        if not all(inset <= sx <= maxX - inset and inset <= sy <= maxY - inset
                   for sx, sy in (slotPos(i) for i in range(n))):
            print(f'⚠ El anillo nominal (r={spacing:.0f}mm) roza los bordes con el '
                  f'líder en ({lx:.0f},{ly:.0f}); cada robot ajustará su slot. '
                  f'Para menos rodeos, acercá el líder al centro.')

        # Asignación anti-cruce POR POSICIÓN: cada follower al slot LIBRE cuya
        # posición absoluta esté más cerca (mínima distancia de viaje). Se empareja
        # sobre las posiciones de slot (el mismo 2π·idx/n que ejecuta el firmware),
        # no sobre bearings: comparar ángulos cruzaba si la convención de marco de
        # la cámara difería del atan2 del firmware (visto 2026-07-23).
        slotXY = {idx: slotPos(idx) for idx in range(n)}
        pairs = sorted(
            (math.dist(self.robots[rid].getPose()[:2], slotXY[idx]), rid, idx)
            for rid in followers for idx in range(n))
        assign, takenSlots = {}, set()
        for _d, rid, idx in pairs:
            if rid not in assign and idx not in takenSlots:
                assign[rid] = idx
                takenSlots.add(idx)

        self.congregationActive = True
        self.leaderID = leaderID
        self.sendInstruction(self.robots[leaderID].IP,
                             [f'CONGREGATION|{leaderID}|0|{n}'], False)
        for rid in followers:
            idx = assign[rid]
            self.sendInstruction(self.robots[rid].IP,
                                 [f'NAV_CONFIG|PARKING_DIST|{spacing:.0f}',
                                  f'CONGREGATION|{leaderID}|{idx}|{n}'], False)
            print(f"  {self.robots[rid].name}: slot {idx}/{n} (anti-cruce por posición)")

        print(f"Congregación iniciada. Líder: {self.robots[leaderID].name}, "
              f"{n} seguidor(es)")


    def startFormation(self, args):
        """
        Inicia una formación: FORMATION.<figura> <líderID>
        Figuras: linea (fila perpendicular al heading del líder), cuna (V detrás
        del líder), circulo (distribución angular, como la congregación).

        La base asigna los índices de slot conociendo dónde está cada follower
        (mínimo cruce de trayectorias): para linea/cuna se ordenan por su
        coordenada lateral respecto al heading del líder, para circulo por su
        bearing alrededor del líder — el follower que ya está a la derecha
        recibe el slot derecho.
        """
        parts = args.split()
        if len(parts) not in (2, 3) or parts[0] not in ('linea', 'cuna', 'circulo'):
            print('Formato: FORMATION.linea|cuna|circulo líderID [espaciado_mm]')
            return
        shape, leaderID = parts[0], parts[1]
        spacing = float(parts[2]) if len(parts) == 3 else 300.0
        if leaderID not in self.robots:
            print(f'Error: Robot líder {leaderID} no encontrado')
            return
        lx, ly, lang = self.robots[leaderID].getPose()
        if lx == -1:
            print(f'Líder {leaderID} no visible por la cámara')
            return

        followers = sorted([rid for rid in self.robots if rid != leaderID])
        n = len(followers)
        rad = math.radians(lang)

        def slotOffset(shape, idx, axisDeg):
            """Réplica de formation_slot del robot — para validar límites.

            Vale para linea y cuna, que el firmware calcula con esta misma
            fórmula. NO vale para circulo: allá el firmware usa
            SafeRingSlotAngle, que agranda el radio hasta 2.5x y confina los
            slots al arco más largo libre de paredes. Por eso el círculo no se
            valida con esto (ver más abajo).
            """
            if shape == 'circulo':
                ang = 2 * math.pi * idx / max(1, n)
                return spacing * math.cos(ang), spacing * math.sin(ang)
            pa = rad + math.pi / 2 + math.radians(axisDeg)
            k = idx // 2 + 1
            side = 1 if idx % 2 == 0 else -1
            # Dirección unitaria del brazo. La cuña la inclina 45° hacia atrás y
            # se normaliza: los dos sumandos son unitarios y perpendiculares, así
            # que sin el 1/√2 el slot k quedaría a k·spacing·1.414.
            ax, ay = side * math.cos(pa), side * math.sin(pa)
            if shape == 'cuna':
                ax = (ax - math.cos(rad)) * math.sqrt(0.5)
                ay = (ay - math.sin(rad)) * math.sqrt(0.5)
            return k * spacing * ax, k * spacing * ay

        # Validar que TODOS los slots caigan dentro de la ARENA (con margen para
        # staging+robot). Antes el límite era cameraResolution × mmPixel, que no
        # es ni la arena ni el FOV: es la escala del mapa de display. En el lab
        # daba 2170x1221mm contra una arena de 2400x1750, así que el techo caía
        # en y=971 — apenas por encima del centro (y=875) — y CUALQUIER slot
        # colocado más arriba que un líder centrado se rechazaba. La pose real
        # sale de solvePnP, no de esa escala: hay robots medidos en y=1594.
        # Mismo error que en GT el 2026-07-29; ver arenaMm().
        maxX, maxY = self.arenaMm()
        inset = 250.0

        def culpables(axisDeg):
            """Slots que se salen, con cuánto se pasan. Vacío = cabe."""
            fuera = []
            for idx in range(n):
                ox, oy = slotOffset(shape, idx, axisDeg)
                sx, sy = lx + ox, ly + oy
                exceso = max(inset - sx, sx - (maxX - inset),
                             inset - sy, sy - (maxY - inset))
                if exceso > 0:
                    fuera.append((idx, sx, sy, exceso))
            return fuera

        axis = 0.0
        if shape == 'circulo':
            # El círculo NO se rechaza. SafeRingSlotAngle ya garantiza en el
            # firmware que ningún slot toque la pared: agranda el radio hasta
            # 2.5x y reparte los slots en el arco libre más largo, con su propio
            # margen de 200mm. Validarlo acá contra un anillo plano de radio
            # nominal solo producía rechazos falsos — negaba círculos que el
            # robot habría colocado bien. Se avisa, eso sí, porque el radio real
            # puede terminar siendo bastante mayor que el pedido.
            aprietan = culpables(0.0)
            if aprietan:
                print(f'ℹ El anillo de {spacing:.0f}mm no entra entero donde '
                      f'está el líder ({lx:.0f},{ly:.0f}): el firmware va a '
                      f'agrandar el radio o juntar los slots en el arco libre.')
        else:
            fuera = culpables(0.0)
            if fuera and shape == 'linea' and not culpables(90.0):
                axis = 90.0
                print('⚠ La fila perpendicular no cabe — usando el eje del '
                      'heading del líder (columna)')
            elif fuera:
                # Decir QUÉ slot falla y por cuánto. Sin esto, un rechazo por
                # 9mm (pasó el 2026-08-05) es indistinguible de uno por medio
                # metro, y no hay forma de saber cuánto mover al líder.
                print(f'✗ La formación {shape} no cabe con el líder en '
                      f'({lx:.0f},{ly:.0f}). Arena {maxX:.0f}x{maxY:.0f}mm, '
                      f'margen {inset:.0f}mm:')
                for idx, sx, sy, exceso in fuera:
                    print(f'    slot {idx} caería en ({sx:.0f},{sy:.0f}) — '
                          f'se pasa {exceso:.0f}mm')
                print(f'  Movelo al menos {max(f[3] for f in fuera):.0f}mm '
                      f'hacia el centro.')
                return

        pa = rad + math.pi / 2 + math.radians(axis)
        px, py = math.cos(pa), math.sin(pa)   # eje efectivo de la fila

        # Los invisibles van al FINAL, no al medio. Antes devolvían 0.0, que es
        # una coordenada lateral perfectamente válida: un robot que la cámara no
        # veía se colaba entre los visibles y les corría el slot a todos. La
        # asignación anti-cruce se degradaba en silencio justo cuando más falta
        # hacía. Ahora los visibles se reparten sus slots correctamente y los
        # invisibles ocupan los que sobran, en orden de id (determinista).
        invisibles = [rid for rid in followers
                      if self.robots[rid].getPose()[0] == -1]

        def followerKey(rid):
            fx, fy, _ = self.robots[rid].getPose()
            if fx == -1:
                return float('inf')
            if shape == 'circulo':
                return math.atan2(fy - ly, fx - lx) % (2 * math.pi)
            return (fx - lx) * px + (fy - ly) * py

        def slotKey(idx):
            if shape == 'circulo':
                return 2 * math.pi * idx / max(1, n)
            return (1 if idx % 2 == 0 else -1) * (idx // 2 + 1)

        rankedFollowers = sorted(followers, key=followerKey)
        rankedSlots = sorted(range(n), key=slotKey)

        if invisibles:
            nombres = ', '.join(self.robots[r].name for r in invisibles)
            print(f'⚠ {nombres} sin marker visible: se les asigna el slot que '
                  f'sobra, no el más cercano. Pueden cruzarse con los demás.')

        self.congregationActive = True
        self.leaderID = leaderID
        self.sendInstruction(self.robots[leaderID].IP,
                             [f'FORMATION|{shape}|{leaderID}|0|{n}|{axis:.0f}'], False)
        for rank, rid in enumerate(rankedFollowers):
            idx = rankedSlots[rank]
            self.sendInstruction(self.robots[rid].IP,
                                 [f'NAV_CONFIG|PARKING_DIST|{spacing:.0f}',
                                  f'FORMATION|{shape}|{leaderID}|{idx}|{n}|{axis:.0f}'],
                                 False)
            print(f'  {self.robots[rid].name}: slot {idx} ({shape}, {spacing:.0f}mm)')
        print(f'Formación {shape} iniciada. Líder: {self.robots[leaderID].name}, '
              f'{n} seguidor(es)')


    def updateRobotPosition(self, robotID, x, y, angle):
        """
        Actualiza la posición de un robot en el registro interno.

        Parámetros:
        - robotID (str): ID del robot.
        - x, y (float): Coordenadas en mm.
        - angle (float): Ángulo en grados.
        """
        self.robotPositions[robotID] = {
            'x': x, 'y': y, 'angle': angle,
            'timestamp': time.time()
        }


    def getDistanceBetweenRobots(self, robotID1, robotID2):
        """
        Calcula la distancia euclidiana entre dos robots.

        Retorna:
        - float: Distancia en mm, o -1 si algún robot no existe o no tiene pose.
        """
        if robotID1 not in self.robots or robotID2 not in self.robots:
            return -1

        x1, y1, _ = self.robots[robotID1].previousPose
        x2, y2, _ = self.robots[robotID2].previousPose

        if x1 == -1 or x2 == -1:
            return -1

        return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)


    def isCongregationComplete(self, threshold=100):
        """
        Verifica si todos los robots están cerca del líder.

        Parámetros:
        - threshold (float): Distancia máxima en mm para considerar "cerca".

        Retorna:
        - bool: True si todos están dentro del umbral respecto al líder.
        """
        if not self.congregationActive or self.leaderID is None:
            return False

        for robotID in self.robots:
            if robotID == self.leaderID:
                continue
            distance = self.getDistanceBetweenRobots(self.leaderID, robotID)
            if distance == -1 or distance > threshold:
                return False

        return True


    # =========================================================================
    # ENTRADA DE USUARIO
    # =========================================================================

    # =========================================================================
    # CALIBRACIÓN POR ROBOT (gyro yawScale + encoder PPR, cámara como patrón)
    # =========================================================================

    def _calibOnMessage(self, message):
        """Hook desde readUdpConnection: captura eventos del robot en calibración."""
        c = self._calib
        if c is None:
            return
        m = re.search(r'TURN IMU: objetivo=(-?[\d.]+)° real=(-?[\d.]+)°', message)
        if m:
            c['imuReals'].append(float(m.group(2)))
            c['lastEvent'] = time.time()
        elif 'Giro completado' in message or 'Movimiento completado' in message:
            c['completions'] += 1
            c['lastEvent'] = time.time()
        elif 'interrumpido' in message or 'failsafe' in message:
            c['aborted'] = True


    def _calibSampleWindow(self, robotID, duration):
        """
        Muestrea el ángulo ArUco (unwrap continuo desde 0) y la posición durante
        `duration` segundos. Retorna (samples, accum, prevAngle) para encadenar
        ventanas consecutivas sin perder la continuidad del unwrap.
        """
        samples = []          # (t, angleAcumulado, x, y)
        t0 = time.time()
        accum, prevAngle = 0.0, None
        while time.time() - t0 < duration:
            pose = self.currentArucoDetections.get(robotID)
            if pose is not None:
                x, y, a = pose
                if prevAngle is not None:
                    d = a - prevAngle
                    if d > 180.0:
                        d -= 360.0
                    elif d < -180.0:
                        d += 360.0
                    accum += d
                prevAngle = a
                samples.append((time.time(), accum, x, y))
            time.sleep(0.03)
        return samples, accum, prevAngle


    def _calibManeuver(self, robotID, robotIP, instruction, timeout=60):
        """
        Mide una maniobra contra la cámara: captura baseline con el robot quieto,
        envía el comando, trackea hasta que queda quieto de nuevo.

        Retorna (deltaAngle, x0, y0, x1, y1) o None si falla (marker perdido,
        timeout o maniobra interrumpida). Los extremos son promedios de ventanas
        de reposo (≈0.8s), inmunes al jitter de ArUco.
        """
        c = self._calib
        c['imuReals'] = []
        c['completions'] = 0
        c['aborted'] = False
        c['lastEvent'] = time.time()

        def windowMean(window):
            n = len(window)
            return (sum(s[1] for s in window) / n,
                    sum(s[2] for s in window) / n,
                    sum(s[3] for s in window) / n)

        # 1) Baseline ANTES de enviar el comando (robot quieto)
        base, accum, prevAngle = self._calibSampleWindow(robotID, 0.8)
        if not base:
            print('[Calib] Robot no visible al capturar baseline — abortando')
            return None
        a0, x0, y0 = windowMean(base)

        # 2) Enviar comando y trackear el movimiento, continuando el unwrap
        self.sendInstruction(robotIP, [instruction], False)
        samples = []
        t0 = time.time()
        lastSeen = time.time()
        while True:
            now = time.time()
            pose = self.currentArucoDetections.get(robotID)
            if pose is not None:
                x, y, a = pose
                d = a - prevAngle
                if d > 180.0:
                    d -= 360.0
                elif d < -180.0:
                    d += 360.0
                accum += d
                prevAngle = a
                samples.append((now, accum, x, y))
                lastSeen = now

            if c['aborted']:
                print('[Calib] Maniobra interrumpida (obstáculo/failsafe) — abortando')
                return None
            if now - lastSeen > 3.0:
                print('[Calib] Marker perdido >3s — abortando')
                return None
            if now - t0 > timeout:
                print('[Calib] Timeout de maniobra — abortando')
                return None

            # Fin: la maniobra (y su corrección) reportó completado, sin eventos
            # nuevos hace 2s, y llevamos >1.5s desde el envío
            if (c['completions'] > 0 and c['completions'] >= len(c['imuReals'])
                    and now - c['lastEvent'] > 2.0 and now - t0 > 1.5):
                break
            time.sleep(0.03)

        last = [s for s in samples if samples[-1][0] - s[0] <= 0.8]
        a1, x1, y1 = windowMean(last)
        return (a1 - a0, x0, y0, x1, y1)


    @runOnThread
    def startCalibration(self, robotID):
        """
        Rutina de calibración completa de un robot usando la cámara como patrón:

        Fase 1 (gyro): YAW_SCALE=1.0 temporal, 3×TURN|360, escala = giro físico
                       (ArUco) / giro reportado (IMU) → NAV_CONFIG|YAW_SCALE|x|SAVE
        Fase 2 (encoders): PPR nominal temporal, 3×MOVE|500 (con TURN|180 entre
                       avances), PPR = nominal × comandado/medido → SETPPR|x|SAVE

        Requiere: robot visible, área despejada (una evasión aborta la rutina).
        """
        if self._calib is not None:
            print('[Calib] Ya hay una calibración activa')
            return
        if robotID not in self.robots:
            print(f"[Calib] Robot '{robotID}' no encontrado")
            return
        if robotID not in self.currentArucoDetections:
            print(f'[Calib] Robot {robotID} no visible por la cámara')
            return

        robotIP = self.robots[robotID].IP
        nominalPPR = 574.0
        # Rango aceptado del PPR calculado: el MISMO que valida el firmware en
        # SETPPR (100-5000). Antes era [400,800] y rechazaba robots legítimos —
        # hay unidades cuya relación de engranes calibra por encima de 800.
        minPPR, maxPPR = 100.0, 5000.0
        # Avance mínimo para dar la maniobra por buena. Solo sirve para detectar
        # "no se movió" / marker perdido, y NO debe acotar el PPR: durante la
        # fase 2 el robot corre con el PPR nominal, así que uno cuyo PPR real sea
        # alto avanza poco a propósito (mide 500·nominal/real ≈ 250mm si el real
        # es ~1150). Con el mínimo viejo de 250mm esos robots se rechazaban por
        # la razón equivocada, culpando al avance en vez del rango.
        minCalibDistance = 100.0
        self._calib = {'robotID': robotID, 'imuReals': [], 'completions': 0,
                       'aborted': False, 'lastEvent': time.time()}
        try:
            print(f'[Calib] === Calibrando robot {robotID} ({self.robots[robotID].name}) ===')
            self.sendInstruction(robotIP, ['CONFIG|DEBUG|1'], False)
            time.sleep(0.3)
            # Desactivar los 3 IR: durante la calibración no queremos NINGUNA
            # evasión (el IR izquierdo fantasma o un reflejo abortarían la rutina)
            for s in ('L', 'R', 'C'):
                self.sendInstruction(robotIP, [f'SENSOR_MASK|{s}|1'], False)
            print('[Calib] Sensores IR desactivados durante la rutina')
            time.sleep(0.5)

            # --- Fase 1: escala del gyro ---
            self.sendInstruction(robotIP, ['NAV_CONFIG|YAW_SCALE|1.0'], False)
            time.sleep(0.5)
            camTotal, imuTotal = 0.0, 0.0
            for n in range(3):
                result = self._calibManeuver(robotID, robotIP, 'TURN|360')
                if result is None:
                    return
                deltaCam = result[0]
                deltaImu = sum(self._calib['imuReals'])
                if abs(deltaImu) < 300:
                    print(f'[Calib] IMU reportó {deltaImu:.1f}° (esperado ~360) — abortando')
                    return
                camTotal += deltaCam
                imuTotal += deltaImu
                print(f'[Calib] Giro {n+1}/3: cámara={deltaCam:+.1f}° IMU={deltaImu:+.1f}°')

            yawScale = camTotal / imuTotal
            if not 0.9 <= yawScale <= 1.1:
                print(f'[Calib] yaw_scale={yawScale:.4f} fuera de rango [0.9,1.1] — abortando')
                return
            self.sendInstruction(robotIP, [f'NAV_CONFIG|YAW_SCALE|{yawScale:.4f}|SAVE'], False)
            print(f'[Calib] ✓ yaw_scale={yawScale:.4f} guardado en flash')
            time.sleep(0.5)

            # --- Fase 2: PPR de encoders ---
            self.sendInstruction(robotIP, [f'SETPPR|{nominalPPR:.0f}|TEMP'], False)
            time.sleep(0.5)
            distances = []
            for n in range(3):
                result = self._calibManeuver(robotID, robotIP, 'MOVE|500')
                if result is None:
                    return
                _, x0, y0, x1, y1 = result
                dist = math.hypot(x1 - x0, y1 - y0)
                if dist < minCalibDistance:
                    print(f'[Calib] Avance midió {dist:.0f}mm (mínimo {minCalibDistance:.0f}) '
                          f'— el robot no se movió o se perdió el marker; abortando')
                    return
                distances.append(dist)
                print(f'[Calib] Avance {n+1}/3: cámara={dist:.1f}mm')
                # Volver sobre sus pasos para no salir del área (yaw ya calibrado)
                result = self._calibManeuver(robotID, robotIP, 'TURN|180')
                if result is None:
                    return

            measured = sum(distances) / len(distances)
            newPPR = nominalPPR * 500.0 / measured
            if not minPPR <= newPPR <= maxPPR:
                print(f'[Calib] PPR={newPPR:.1f} fuera de rango '
                      f'[{minPPR:.0f},{maxPPR:.0f}] — abortando')
                return
            self.sendInstruction(robotIP, [f'SETPPR|{newPPR:.1f}|SAVE'], False)
            print(f'[Calib] ✓ PPR={newPPR:.1f} guardado en flash (medido {measured:.1f}mm/500mm)')
            print(f'[Calib] === Robot {robotID} calibrado: yaw_scale={yawScale:.4f}, PPR={newPPR:.1f} ===')
        finally:
            # Reactivar IR (default firmware). El IR izquierdo fantasma sigue
            # presente: re-enviar SENSOR_MASK|L|1 si se va a navegar tras calibrar.
            for s in ('L', 'R', 'C'):
                self.sendInstruction(robotIP, [f'SENSOR_MASK|{s}|0'], False)
            print('[Calib] Sensores IR reactivados (re-enviar SENSOR_MASK|L|1 si hace falta)')
            self._calib = None


    def _completer(self, texto, estado):
        """Autocompletado por TAB, sensible a en qué parte del comando estás.

        readline parte la línea por sus delimitadores; acá se los quitamos todos
        (delims = '') para recibir la línea entera y decidir según tenga punto o
        no. Sin eso, el '.' y el '|' cortan el token y las opciones salen mal.
        """
        linea = readline.get_line_buffer().lstrip()
        if '.' not in linea:
            destinos = sorted(self.robots) + ['BROADCAST.', 'BASE.']
            opciones = [d if d.endswith('.') else d + '.'
                        for d in destinos if d.startswith(texto)]
        else:
            destino, resto = linea.split('.', 1)
            tabla = _BASE_CMDS if destino.upper() == 'BASE' else _ROBOT_CMDS
            if '|' in resto:
                # Ya está en los argumentos: no hay nada que completar, pero se
                # muestra la forma esperada como recordatorio.
                verbo = resto.split('|', 1)[0].upper()
                if verbo in tabla and estado == 0:
                    sys.stdout.write(f'\n  {verbo}|{tabla[verbo]}\n')
                    sys.stdout.flush()
                    readline.redisplay()
                return None
            prefijo = resto.upper()
            opciones = [destino + '.' + v for v in sorted(tabla)
                        if v.startswith(prefijo)]
        return opciones[estado] if estado < len(opciones) else None


    def _setupReadline(self):
        """Completado por TAB + historial que sobrevive entre corridas."""
        self._histPath = os.path.join(os.path.expanduser('~'),
                                      '.attabot_history')
        try:
            readline.read_history_file(self._histPath)
        except (OSError, PermissionError):
            pass                      # primera corrida: todavía no existe
        readline.set_history_length(1000)
        readline.set_completer(self._completer)
        readline.set_completer_delims('')     # la línea entera es el token
        readline.parse_and_bind('tab: complete')


    @runOnThread
    def inputInstruction(self):
        """
        Maneja la entrada de instrucciones desde la consola en tiempo real.

        Gramática: DESTINO.VERBO|arg|arg
            BASE.<verbo>       lo ejecuta la Base (BASE.HELP los lista)
            <id>.<verbo>       se envía a ese robot     — 1.MOVE|500
            BROADCAST.<verbo>  se envía a todos         — BROADCAST.DISPERSE|600
            BREAK              termina la corrida

        TAB autocompleta destinos y verbos. Las formas viejas verbo-primero
        (CALIBRATE.1, GOTO.1 x y) siguen aceptándose con un aviso.
        """
        self._setupReadline()
        while True:
            try:
                instructionRaw = input('> ').strip()
            except EOFError:
                break   # stdin cerrado (proceso lanzado sin consola) = BREAK
            if not instructionRaw:
                continue
            if instructionRaw == 'BREAK':
                break
            # 'HELP' suelto es lo que uno teclea cuando no se acuerda de nada,
            # y es justo el momento en que exigirle el prefijo es más inútil.
            if instructionRaw.upper().split('|')[0] == 'HELP':
                self._dispatchBase(instructionRaw, print)
                continue

            try:
                robotId, instruction = map(str.strip, instructionRaw.split('.', 1))
            except ValueError:
                print(f"Formato: DESTINO.VERBO|args  (ej. 1.MOVE|500). "
                      f"HELP lista todo.")
                continue

            self.dispatch(robotId, instruction)

        try:
            readline.write_history_file(self._histPath)
        except (OSError, PermissionError):
            pass
        self.threadInputAlive = False

    def dispatch(self, robotId, instruction, log=print):
        """Ejecuta un 'robotId.instrucción' venga de donde venga.

        La consola y la GUI comparten este método a propósito. Antes cada una
        tenía su propia cadena de if/elif sobre el mismo formato, y la de la GUI
        ya se había quedado atrás: entendía BROADCAST, CONGREGATION, GOTO y
        STATUS, pero no FORMATION, CALIBRATE ni OCCLUDE. Nadie lo notaba porque
        quien usa la GUI termina tecleando el comando crudo.

        `log` es lo único que cambia entre las dos caras: la consola imprime y la
        GUI emite una señal hacia su panel de mensajes.
        """
        robotId, instruction = self._normalizeCommand(robotId, instruction, log)

        if robotId == 'BASE':
            self._dispatchBase(instruction, log)
        elif robotId == 'BROADCAST':
            self.warnIfOutsideFov(instruction)
            self._warnUnknownVerb(instruction, log)
            self.sendInstructionBroadcast([instruction])
        elif robotId in self.robots:
            self.warnIfOutsideFov(instruction)
            self._warnUnknownVerb(instruction, log)
            self.sendInstruction(self.robots[robotId].IP, [instruction], True)
        else:
            log(f"Destino '{robotId}' desconocido. Usá el id de un robot "
                f"({', '.join(sorted(self.robots))}), BROADCAST o BASE. "
                f"Probá BASE.HELP")


    def _warnUnknownVerb(self, instruction, log):
        """Avisa antes de mandar un verbo que el firmware no va a reconocer.

        El firmware descarta en SILENCIO lo que no entiende: no contesta nada, y
        el robot simplemente no hace nada. Eso ya costó tiempo con un
        'MVE1.MOVE1.MOVE|500' del 05-08 que parecía un robot colgado. Con GOTO,
        POSITIONGT y BUG2 recién retirados, teclearlos por costumbre es
        probable, así que conviene decirlo en vez de dejar el silencio.

        Solo avisa: igual se envía, porque la tabla podría quedar corta frente a
        un firmware más nuevo y bloquear no seria peor que el silencio.
        """
        verbo = instruction.split('|')[0].strip().upper()
        if verbo and verbo not in _ROBOT_CMDS:
            log(f"⚠ '{verbo}' no es un comando del firmware — se envía igual, "
                f"pero el robot lo va a descartar sin avisar. BASE.HELP los lista.")


    def _normalizeCommand(self, target, instruction, log):
        """Traduce las formas viejas verbo-primero a la gramática DESTINO.VERBO.

        'CALIBRATE.1' y 'GOTO.1 1200 850' ponían el VERBO donde ahora va el
        DESTINO. Se aceptan igual para no romper la memoria muscular a mitad de
        sesión, pero avisan una vez por verbo y traducen a la forma canónica.
        """
        if target in self.robots or target not in _LEGACY_VERBS:
            return target, instruction

        args = '' if target == 'STATUS' else instruction.strip()
        canonico = target + ('|' + '|'.join(args.split()) if args else '')
        if target not in self._legacyWarned:
            self._legacyWarned.add(target)
            log(f"⚠ '{target}.{instruction}' es la forma vieja — ahora se "
                f"escribe 'BASE.{canonico}'. Sigue andando por ahora.")
        return 'BASE', canonico


    def _dispatchBase(self, instruction, log):
        """Comandos que ejecuta la Base (no viajan por UDP tal cual)."""
        parts = [p.strip() for p in instruction.split('|')]
        verbo, args = parts[0].upper(), [p for p in parts[1:] if p != '']

        def formato():
            log(f'Formato: BASE.{verbo}|{_BASE_CMDS.get(verbo, "")}')

        if verbo == 'HELP':
            self._printHelp(args[0].upper() if args else None, log)

        elif verbo == 'STATUS':
            log(f'Detecciones ArUco activas: '
                f'{list(self.currentArucoDetections.keys())}')
            for rid, robot in self.robots.items():
                x, y, angle = robot.getPose()
                if x != -1:
                    log(f'  Robot {rid} ({robot.name}): '
                        f'x={x:.1f}, y={y:.1f}, angle={angle:.1f}°')
                else:
                    log(f'  Robot {rid} ({robot.name}): no visible')
            if self.congregationActive:
                log(f'Congregación activa. Líder: {self.leaderID}')
                log(f'Completa: {self.isCongregationComplete()}')

        elif verbo == 'CALIBRATE':
            if len(args) != 1:
                return formato()
            self.startCalibration(args[0])

        elif verbo == 'CONGREGATION':
            if not args:
                return formato()
            try:
                if len(args) > 1:
                    self.startCongregation(args[0], float(args[1]))
                else:
                    self.startCongregation(args[0])
            except ValueError:
                formato()

        elif verbo == 'FORMATION':
            # startFormation sigue parseando por espacios; se traduce acá para
            # que el vocabulario del operador sea uniforme con '|'.
            if len(args) < 2:
                return formato()
            self.startFormation(' '.join(args))

        elif verbo == 'AI':
            if not args:
                return formato()
            # La frase puede traer comas o puntos; solo '|' la habría cortado.
            self._proponerAI(' '.join(args), log)

        elif verbo == 'AI_OK':
            if not self._aiPendiente:
                return log('No hay propuesta del agente pendiente. BASE.AI|<frase>')
            pendiente, self._aiPendiente = self._aiPendiente, []
            for destino, instruccion in pendiente:
                self.dispatch(destino, instruccion, log)

        elif verbo == 'OCCLUDE':
            if not self.simMode:
                return log('OCCLUDE solo existe en modo --sim')
            if not args:
                return formato()
            self.simVision.sendControl(f'OCCLUDE.{args[0]}')
            log(f'Cámara sim ocluida por {args[0]}s')

        else:
            log(f"BASE no conoce '{verbo}'. Probá BASE.HELP")


    @runOnThread
    def _proponerAI(self, frase, log):
        """Pide al modelo local el comando para 'frase' y lo deja pendiente.

        En un hilo porque la primera llamada tarda hasta 20 s (carga el modelo
        en la GPU): desde la GUI eso congelaba la ventana. BASE.STATUS se
        ejecuta directo porque solo lee; todo lo que mueve robots espera
        BASE.AI_OK.
        """
        import agente                    # diferido: la Base anda sin Ollama
        ids = sorted(self.robots, key=lambda r: int(r) if r.isdigit() else r)
        poses = {}
        for rid in ids:
            x, y, ang = self.robots[rid].getPose()
            poses[rid] = None if x == -1 else (x, y, ang)
        log(f'🤖 pensando: "{frase}"…')
        try:
            p = agente.proponer(frase, ids, poses, self.arenaMm())
        except ConnectionError as e:
            return log(f'🤖 {e}')

        for aviso in p.avisos:
            log(f'🤖 ⚠ {aviso}')
        if p.texto and not p.comandos:
            log(f'🤖 (no propuso comando) {p.texto[:200]}')
        if not p.comandos:
            self._aiPendiente = []
            return log(f'🤖 sin comando que enviar [{p.segundos:.1f}s]')

        if p.comandos == [('BASE', 'STATUS')]:
            return self._dispatchBase('STATUS', log)
        self._aiPendiente = p.comandos
        for destino, instruccion in p.comandos:
            log(f'🤖 propuesta: {destino}.{instruccion}')
        log(f'🤖 [{p.segundos:.1f}s] BASE.AI_OK para enviarla, o una nueva '
            f'BASE.AI|... para descartarla')


    def _printHelp(self, verbo, log):
        """Ayuda desde el mismo vocabulario que alimenta el autocompletado."""
        if verbo:
            if verbo in _BASE_CMDS:
                log(f'BASE.{verbo}|{_BASE_CMDS[verbo]}')
            elif verbo in _ROBOT_CMDS:
                log(f'<id>.{verbo}|{_ROBOT_CMDS[verbo]}      '
                    f'(o BROADCAST.{verbo}|...)')
            else:
                log(f"No conozco '{verbo}'.")
            return

        log('Gramática:  DESTINO.VERBO|arg|arg')
        log('  BASE.<verbo>       lo ejecuta la Base')
        log('  <id>.<verbo>       se envía a ese robot')
        log('  BROADCAST.<verbo>  se envía a todos')
        log(f'\nDestinos: {", ".join(sorted(self.robots))}, BROADCAST, BASE')
        log('\nDe la Base:')
        for k, v in sorted(_BASE_CMDS.items()):
            log(f'  BASE.{k}' + (f'|{v}' if v else ''))
        log(f'\nA los robots ({len(_ROBOT_CMDS)}):')
        nombres = sorted(_ROBOT_CMDS)
        for i in range(0, len(nombres), 4):
            log('  ' + '  '.join(f'{n:<20}' for n in nombres[i:i + 4]).rstrip())
        log('\nDetalle de uno:  BASE.HELP|MOVE')


# =============================================================================
# PUNTO DE ENTRADA
# =============================================================================

base = Base()


def main():
    """
    Uso:
        python AttaBot_Base.py               # modo lab (cámara C920 + WiFi)
        python AttaBot_Base.py --sim         # visión y robots desde Webots
        python AttaBot_Base.py --sim --headless   # sin ventana de debug
        python AttaBot_Base.py --sim --robots 2   # sin prompt interactivo

    En modo sim: iniciar la base ANTES que Webots (la base toma el puerto 6060
    y base_camera.py, al encontrarlo ocupado, entra en modo solo-cámara).
    """
    # Las rutas del programa son relativas (configSystem.json y los directorios
    # Videos/PositionLogs/ConsoleLogs/Logs), asi que la base solo corria desde
    # Base/. Anclarlas al directorio del script deja lanzarla desde cualquier
    # lado: sin esto, correrla desde la raiz del repo no fallaba al escribir sino
    # que os.makedirs creaba los directorios ahi y desparramaba la corrida.
    os.chdir(os.path.dirname(os.path.abspath(__file__)))

    configurationFilePath = 'configSystem.json'
    base.simMode = '--sim' in sys.argv
    if base.simMode:
        print('=== MODO SIMULACIÓN: visión y robots desde Webots ===')
    if '--robots' in sys.argv:
        base.numRobots = int(sys.argv[sys.argv.index('--robots') + 1])
        print(f'Cantidad de robots en la prueba: {base.numRobots}')
    else:
        base.numRobots = int(input('Cantidad de robots en la prueba: '))
    base.readConfigFile(configurationFilePath)
    if '--headless' in sys.argv:
        base.debug = False
    base.cameraProcessing()


if __name__ == '__main__':
    main()