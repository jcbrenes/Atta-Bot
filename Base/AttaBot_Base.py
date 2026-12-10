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
import cv2, json, math, random, re, sys, time, socket, threading, csv, queue, platform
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
# Color BGR y grosor de la zona de búsqueda en la ventana de depuración.
SEARCH_ZONE_COLOR = (139, 0, 0)
SEARCH_ZONE_THICKNESS = 5
# Las medianas que la parten en cuadrantes, más finas que el borde.
SEARCH_QUADRANT_THICKNESS = 2
# Opacidad del sombreado de la zona de la búsqueda en curso, si es un cuadrante.
SEARCH_ZONE_FILL_ALPHA = 0.25
# Recorrido de cada robot en la ventana de depuración (ver Recorrido): puntos que
# se guardan, paso mínimo entre dos y grosor. Las líneas van sin antialias: con 4
# robots, gruesas y suavizadas costaban ~30 ms por cuadro, más de la mitad del
# intervalo entre cuadros.
TRAIL_MAX_POINTS = 4000
TRAIL_MIN_STEP_MM = 15.0
TRAIL_THICKNESS = 2
# Panel de mapas debajo de la cámara en la ventana de depuración: margen, alto
# del título y gris del fondo; celda de la grilla de zona recorrida.
PANEL_MARGIN_PX = 14
PANEL_TITLE_PX = 30
PANEL_BACKGROUND = 238
# Cada cuánto se redibuja el panel (s): a cada cuadro costaba ~10 ms con los
# recorridos llenos, y 5 Hz alcanza para seguirlo a ojo.
PANEL_REFRESH_S = 0.2
COVERAGE_CELL_MM = 50.0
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
# Lecturas fallidas seguidas de la cámara tras las que se la reabre (y cada
# cuántas se avisa).
CAMERA_REOPEN_AFTER_FAILS = 30
# Cada cuánto se informa el estado de la búsqueda de robots.
STATUS_PRINT_INTERVAL_S = 2.0
# Cada cuánto se difunde NEIGHBOR_POSITIONS a los robots.
NEIGHBOR_CAST_INTERVAL_S = 1.0
# Cuánto se espera al grabador de video al cerrar.
VIDEO_CLOSE_TIMEOUT_S = 10.0
# Red: espera entre broadcasts de descubrimiento y cada cuánto se avisa un
# envío fallido o la pose del líder.
UDP_DISCOVERY_TIMEOUT_S = 2.0
SEND_ERROR_LOG_INTERVAL_S = 2.0
LEADER_LOG_INTERVAL_S = 3.0
# Espera de una detección buena para contestar REQUEST_POSITION: cada cuánto se
# mira, y a partir de qué espera se informa el titileo.
POSE_WAIT_POLL_S = 0.02
FLICKER_REPORT_S = 0.03
# Congregación y formaciones: espaciado por defecto y margen a las paredes con
# que se validan los slots.
FORMATION_DEFAULT_SPACING_MM = 300.0
SLOT_WALL_MARGIN_MM = 250.0
# Misión BUSCAR (ver Base._misionBuscar): espera máxima del hallazgo (la
# patrulla del firmware, searchPatrolDurationMs), espera de la reunión, cada
# cuánto se mira, pausa entre el alto y el MEET, y la geometría del anillo de
# MEET (separación entre slots, la de HandleMeet en el firmware, y radio mínimo)
# más la holgura con que se da por reunido a un robot. La holgura tiene que
# quedar por DENTRO del staging, que el firmware pone 150mm afuera del anillo: con
# dos diámetros (250mm) la misión daba por reunidos a robots que esperaban en el
# staging sin haber entrado (Webots, 2026-10-06). El radio mínimo es el de la
# misión y no el de HandleMeet (200mm): los IR ven el objeto a ~300mm de centro
# a centro, así que con 200 el slot caía donde el robot ya lo esquiva, y dos de
# cuatro deambularon 5 min sin estacionar (lab 30-10). Se manda como tercer
# argumento de MEET.
MISION_BUSQUEDA_S = 600.0
MISION_REUNION_S = 120.0
MISION_POLL_S = 0.5
MISION_PAUSA_S = 0.3
MEET_SLOT_SPACING_MM = 250.0
MEET_MIN_RADIUS_MM = 400.0
MISION_HOLGURA_MM = 100.0
# Margen contra las paredes de la zona de búsqueda por defecto, cuando el JSON no
# trae 'search_zone_mm': el robot ve el objeto a ~150mm y la pared no es candidato.
SEARCH_ZONE_MARGIN_MM = 150.0
# Calibración con la cámara (ver Base.startCalibration): cada cuánto se mira la
# cámara, ventana quieta de los extremos, pérdida del marcador que aborta,
# quietud que da por terminada la maniobra, duración mínima, repeticiones,
# pausas entre comandos, giro mínimo que tiene que informar la IMU, PPR
# nominal, rango aceptado de la escala del gyro, espera del GET_STATUS con que
# se leen los valores previos y cambio máximo de PPR que se guarda solo (el
# 28-10 se guardó 847 en vez de ~578 por un marker_size_mm equivocado).
CALIB_POLL_S = 0.03
CALIB_REST_WINDOW_S = 0.8
CALIB_MARKER_LOST_S = 3.0
CALIB_SETTLE_S = 2.0
CALIB_MIN_MANEUVER_S = 1.5
CALIB_REPETITIONS = 3
CALIB_SHORT_PAUSE_S = 0.3
CALIB_PAUSE_S = 0.5
CALIB_MIN_IMU_TURN_DEG = 300
CALIB_NOMINAL_PPR = 574.0
YAW_SCALE_MIN = 0.9
YAW_SCALE_MAX = 1.1
CALIB_STATUS_TIMEOUT_S = 2.0
CALIB_MAX_PPR_CHANGE = 0.15
# Comandos que guarda el historial de la consola.
HISTORY_LENGTH = 1000


def runOnThread(func):
    """Decorador que corre la función en un hilo daemon.

    El hilo termina solo al salir el programa principal.

    Parámetros:
    - func (callable): la función a correr en segundo plano.

    Retorna:
    - callable: la función decorada; al llamarla arranca el hilo y lo devuelve.
    """
    def wrapper(*args, **kwargs):
        """Arranca el hilo con los argumentos de la llamada y lo devuelve."""
        def executeFunc():
            """Cuerpo del hilo: la función decorada."""
            func(*args, **kwargs)

        thread = threading.Thread(target=executeFunc, daemon=True)
        thread.start()

        return thread

    return wrapper


def interfaceIPv4(name):
    """Lee la IP, la máscara y el broadcast IPv4 de una interfaz de red (Linux).

    Parámetros:
    - name (str): nombre de la interfaz, p. ej. 'enp3s0' o 'wlan0'.

    Retorna:
    - tuple: (ip, máscara, broadcast) como str, o None si la interfaz no existe o
      no tiene IPv4.
    """
    import fcntl, struct
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        req = struct.pack('256s', name.encode()[:15])
        # SIOCGIFADDR, SIOCGIFNETMASK, SIOCGIFBRDADDR
        return tuple(socket.inet_ntoa(fcntl.ioctl(s.fileno(), op, req)[20:24])
                     for op in (0x8915, 0x891b, 0x8919))
    except OSError:
        return None
    finally:
        s.close()


# Colores BGR por ID de robot para el mapa de cobertura
_ROBOT_COLORS_BGR = [
    (220,  70,  30),  # 0: azul
    ( 30, 180,  30),  # 1: verde
    ( 30,  30, 210),  # 2: rojo
    (190,  40, 190),  # 3: magenta
    ( 20, 190, 190),  # 4: amarillo
    ( 20, 130, 220),  # 5: naranja
    (200, 200,  20),  # 6: celeste
    ( 40,  80, 140),  # 7: marrón
    (130, 130, 130),  # 8: gris
    (150, 220, 100),  # 9: verde agua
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
    'RANDOMW':          'segundos',
    'MEET':             'x|y[|radio]',
    'CONGREGATION':     'liderID|indiceSeguidor[|total]',
    'FORMATION':        'figura|liderID|idx|n|eje',
    'DISPERSE':         '[separacion_mm]',
    'CANCEL_CONGREGATION': '',
    'ABORT_NAV':        '',
    'SEARCH_OBJECT':    'rojo|verde|azul[|Q1..Q4 o x0|y0|x1|y1]',
    'SAMPLE':           'colorA|colorB[|segundos]',
    'DECIDE':           'dmvd|dmmd|dc|colorA|colorB[|inicial][|segundos]',
    'CP_CONFIG':        '[clave|valor]',
    'COLOR_READ':       '[ganancia|integracion_ms]',
    'COLOR_WB':         '[R|G|B]  o  RESET',
    'COLOR_K':          '[k[|SAVE]]',
    'RESET':            '',
    'WAIT':             'segundos',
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
    'BUSCAR':       'rojo|verde|azul[|detener|reunir][|Q1..Q4 o x0|y0|x1|y1]',
    'DECIDIR':      'dmvd|dmmd|dc|colorA|colorB[|fraccionA][|segundos]',
    'OCCLUDE':      'segundos   (solo --sim)',
    'AI':           'frase en lenguaje natural',
    'AI_OK':        '',
    'AI_NO':        '',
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
                    'CANCEL_CONGREGATION', 'SEARCH_OBJECT', 'SAMPLE', 'DECIDE',
                    'CP_CONFIG', 'COLOR_READ',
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
        print(f'Video: {escritos} cuadros, {real:.2f} fps reales '
              f'(declarado {fps:.2f})')
        if abs(real - fps) > VIDEO_FPS_TOLERANCE * fps:
            print(f'  Aviso: se va a reproducir {100 * (fps / real - 1):+.0f}% de '
                  f'velocidad — para ubicar un instante usá el reloj impreso '
                  f'en el cuadro, no el del reproductor')


class Recorrido(object):
    """Recorrido de un robot para la ventana de depuración, en mm de la arena.

    Los puntos viven en un arreglo numpy fijo y no en una lista: se dibujan en
    cada cuadro, y convertir 4 recorridos de miles de puntos costaba más que el
    resto del dibujo. Guarda un punto solo si el robot avanzó TRAIL_MIN_STEP_MM
    desde el anterior; lleno, descarta la mitad más vieja.
    """

    def __init__(self):
        self._pts = np.empty((TRAIL_MAX_POINTS, 2), dtype=np.float32)
        self._n = 0

    def add(self, x, y):
        """Agrega (x, y) si queda lejos del último punto."""
        if self._n and math.dist(self._pts[self._n - 1], (x, y)) < TRAIL_MIN_STEP_MM:
            return
        if self._n == TRAIL_MAX_POINTS:
            mitad = TRAIL_MAX_POINTS // 2
            self._pts[:mitad] = self._pts[self._n - mitad:self._n]
            self._n = mitad
        self._pts[self._n] = (x, y)
        self._n += 1

    def puntos(self):
        """Los puntos guardados, del más viejo al más nuevo (vista, sin copiar)."""
        return self._pts[:self._n]

    def __len__(self):
        return self._n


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
        El recorte de la cámara va aparte, como cerca virtual del RANDOM_WALK.

        Parámetros:
        - ip (str): dirección IP del robot.
        """
        self.IP = ip
        instructions = [f'CONFIG|{self.id}']
        if self.wheelDistance is not None:
            instructions.append(f'NAV_CONFIG|WHEEL_DIST|{self.wheelDistance}')
        arenaW, arenaH = base.arenaMm()
        instructions.append(f'NAV_CONFIG|ARENA|{arenaW:.0f}|{arenaH:.0f}')
        x0, y0, x1, y1 = base.searchZoneMm()
        instructions.append(f'NAV_CONFIG|FENCE|{x0:.0f}|{y0:.0f}|{x1:.0f}|{y1:.0f}')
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
        print(f'Visión sim escuchando en 127.0.0.1:{visionPort} '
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
        self.markerToRobot = {}
        self.markerSizeById = {}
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
        self._mision = None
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
        self.poseMatriz = None
        self.roi = None
        self.frameQueue = None
        self.videoThread = threading.Thread()
        self.congregationActive = False
        self.leaderID = None
        self.robotPositions = {}
        self.arucoDetector = None
        self.markerSizeMm = 80.0
        # Lado del marcador de referencia (el 0), que puede no medir lo mismo que
        # las tapas de los robots (ver _markerSizeFor).
        self.referenceMarkerSizeMm = 80.0
        self.currentArucoDetections = {}
        self._lastCorners = ()
        self._lastIds = None
        self._markerSidePx = None
        # Profundidad de las tapas de los robots (mm, promedio exponencial), para
        # proyectar al cuadro puntos de la arena (ver drawSearchZone).
        self._robotDepthMm = None
        # Zona de la última búsqueda enviada; None = la de por defecto.
        self._zonaVista = None
        self._debugWindowReady = False
        # Recorrido de cada robot en mm de la arena, para la ventana de depuración.
        self._trails = {}
        # Celdas de la zona de búsqueda: ID del último robot que pasó, o -1.
        self._coverage = None
        self._panel, self._panelTime = None, 0.0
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


    def searchZoneMm(self):
        """Devuelve la zona de búsqueda por defecto de SEARCH_OBJECT y BUSCAR.

        Sale de 'search_zone_mm' en 'scenario' si está; si no, la arena con
        SEARCH_ZONE_MARGIN_MM de margen. Sin zona el firmware filtraba las paredes
        con una arena que no coincidía con la real y se acercaba a leerles el
        color, y salía del recorte de la cámara (lab 30-10).

        Retorna:
        - tuple: (x0, y0, x1, y1) en mm.
        """
        zona = self.scenarioConfig.get('search_zone_mm')
        if zona:
            return tuple(float(v) for v in zona)
        ancho, alto = self.arenaMm()
        m = SEARCH_ZONE_MARGIN_MM
        return (m, m, ancho - m, alto - m)


    def quadrantZoneMm(self, cuadrante):
        """Devuelve un cuadrante de la zona de búsqueda por defecto.

        Q1 arriba a la izquierda, Q2 arriba a la derecha, Q3 abajo a la izquierda y
        Q4 abajo a la derecha, como se ven en la ventana de la cámara (y crece
        hacia abajo).

        Parámetros:
        - cuadrante (str): 'Q1' a 'Q4', sin importar mayúsculas.

        Retorna:
        - tuple | None: (x0, y0, x1, y1) en mm, o None si no es un cuadrante.
        """
        n = {'Q1': 0, 'Q2': 1, 'Q3': 2, 'Q4': 3}.get(str(cuadrante).upper())
        if n is None:
            return None
        x0, y0, x1, y1 = self.searchZoneMm()
        xm, ym = (x0 + x1) / 2, (y0 + y1) / 2
        xs = (x0, xm) if n % 2 == 0 else (xm, x1)
        ys = (y0, ym) if n < 2 else (ym, y1)
        return (xs[0], ys[0], xs[1], ys[1])


    def _conZona(self, instruction, log):
        """Agrega la zona de búsqueda por defecto a un SEARCH_OBJECT que no la trae.

        Parámetros:
        - instruction (str): la instrucción, sin destino.
        - log (callable): dónde mostrar el error.

        Retorna:
        - str | None: la instrucción a mandar, o None si la zona vino a medias.
        """
        partes = [p.strip() for p in instruction.split('|') if p.strip() != '']
        if not partes or partes[0].upper() != 'SEARCH_OBJECT':
            return instruction
        if len(partes) == 3 and self.quadrantZoneMm(partes[2]):
            zona = self.quadrantZoneMm(partes[2])
            self._zonaVista = zona
            return '|'.join(partes[:2]) + ''.join(f'|{v:.0f}' for v in zona)
        if len(partes) == 6:
            try:
                self._zonaVista = tuple(float(v) for v in partes[2:])
            except ValueError:
                pass
            return instruction
        if len(partes) != 2:
            log('SEARCH_OBJECT lleva el color solo, con un cuadrante o con la zona '
                'entera: SEARCH_OBJECT|rojo, SEARCH_OBJECT|rojo|Q2 o '
                'SEARCH_OBJECT|rojo|x0|y0|x1|y1')
            return None
        zona = self.searchZoneMm()
        self._zonaVista = None
        return instruction + ''.join(f'|{v:.0f}' for v in zona)


    def _markerSizeFor(self, markerId):
        """Devuelve el lado físico, en mm, del marcador con ese ID.

        El marcador de referencia tiene su propio tamaño (reference_marker_size_mm),
        un robot puede traer el suyo (marker_size_mm en su bloque de 'robots') y
        todos los demás usan marker_size_mm de vision_system. Desde el 05-11 las tapas de los
        robots miden 76 mm y el 0 sigue siendo el impreso de 100: con un solo
        tamaño, solvePnP escalaba la pose de los robots ×1,32 respecto del centro
        óptico.

        Parámetros:
        - markerId (str | int): ID del marcador tal como lo da el detector.

        Retorna:
        - float: lado del cuadrado negro en mm.
        """
        if self.referenceMarkerId is not None and str(markerId) == self.referenceMarkerId:
            return self.referenceMarkerSizeMm
        return self.markerSizeById.get(str(markerId), self.markerSizeMm)


    def _squareObjectPoints(self, sizeMm):
        """Devuelve las 4 esquinas de un marcador de lado sizeMm (en metros),
        en el orden de corners de OpenCV, para solvePnP con IPPE_SQUARE."""
        h = (sizeMm / 1000.0) / 2.0
        return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]],
                        dtype=np.float32)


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
            self.log(f'Aviso: Destino ({x:.0f},{y:.0f}) fuera del FOV de la cámara '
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
            self.log(f'Aviso: [ORIGEN] {msg}')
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

        Cada marcador se publica con el ID de su robot: el mismo número, salvo los
        robots con marker_id en la configuración (ver markerToRobot). Después ancla
        el origen al marcador de referencia y expresa las demás poses relativas a
        él, sumando el angleOffset propio de cada robot (marcador pegado algo
        girado). Coordenadas del plano de la cámara: x a la derecha, y hacia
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

        rawPositions = {}
        for i, marker_id in enumerate(ids.flatten()):
            sizeMm = self._markerSizeFor(marker_id)
            objectPoints = self._squareObjectPoints(sizeMm)
            imagePoints = corners[i][0].astype(np.float32)
            side = sum(float(np.linalg.norm(imagePoints[j] - imagePoints[(j + 1) % 4]))
                       for j in range(4)) / 4.0
            if side < getattr(self, 'minMarkerSidePx', 0.0):
                continue
            success, rvec, tvec = cv2.solvePnP(
                objectPoints, imagePoints,
                self.poseMatriz, None,
                flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if not success:
                continue
            raw_x = float(tvec[0][0]) * 1000.0
            raw_y = float(tvec[1][0]) * 1000.0
            if getattr(self, 'angleFromCorners', False):
                und = cv2.undistortPoints(imagePoints.reshape(-1, 1, 2),
                                          self.poseMatriz, None).reshape(4, 2)
                ex, ey = (und[1] - und[0] + und[2] - und[3]) / 2.0
                angle_deg = round(float(np.degrees(np.arctan2(ey, ex))) % 360, 1)
            else:
                rotMatrix, _ = cv2.Rodrigues(rvec)
                angle_rad = np.arctan2(rotMatrix[1][0], rotMatrix[0][0])
                angle_deg = round(float(np.degrees(angle_rad) % 360), 1)
            key = self.markerToRobot.get(str(marker_id), str(marker_id))
            rawPositions[key] = self._medianGate(key, raw_x, raw_y, angle_deg)
            # Lado equivalente al de un marcador de marker_size_mm, para que la
            # escala de cameraFovMm no se mezcle entre tamaños.
            side *= self.markerSizeMm / sizeMm
            self._markerSidePx = (side if self._markerSidePx is None
                                  else MARKER_SIDE_MEMORY * self._markerSidePx + MARKER_SIDE_GAIN * side)
            if key != self.referenceMarkerId:
                z = float(tvec[2][0]) * 1000.0
                self._robotDepthMm = (z if self._robotDepthMm is None
                                      else MARKER_SIDE_MEMORY * self._robotDepthMm
                                      + MARKER_SIDE_GAIN * z)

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

            for i, marker_id in enumerate(ids.flatten()):
                sizeMm = self._markerSizeFor(marker_id)
                objectPoints = self._squareObjectPoints(sizeMm)
                imagePoints = corners[i][0].astype(np.float32)
                success, rvec, tvec = cv2.solvePnP(
                    objectPoints, imagePoints,
                    self.poseMatriz, None,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE
                )
                if success:
                    cv2.drawFrameAxes(frame, self.poseMatriz, None,
                                      rvec, tvec, sizeMm / 1000.0 * 0.5)

                    cx = int(np.mean(corners[i][0][:, 0]))
                    cy = int(np.mean(corners[i][0][:, 1]))
                    key = self.markerToRobot.get(str(marker_id), str(marker_id))
                    if key in self.currentArucoDetections:
                        x_mm, y_mm, ang = self.currentArucoDetections[key]
                        label = f'ID:{marker_id} ({x_mm},{y_mm}) {ang}deg'
                        cv2.putText(frame, label, (cx - 60, cy - 15),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 100), 1, cv2.LINE_AA)

        return frame


    def _arenaToPx(self, x, y):
        """Proyecta un punto de la arena (mm) al píxel del cuadro.

        Deshace el origen de detectArucoMarkers y proyecta con poseMatriz a la
        profundidad de las tapas de los robots, que es donde se miden sus poses.
        Solo vale con _robotDepthMm ya medido.

        Parámetros:
        - x, y (float): punto en mm de la arena.

        Retorna:
        - tuple: (u, v) en píxeles.
        """
        z = self._robotDepthMm
        camX = x - self.originOffsetX + self.originXmm
        camY = y - self.originOffsetY + self.originYmm
        return (int(self.poseMatriz[0, 0] * camX / z + self.poseMatriz[0, 2]),
                int(self.poseMatriz[1, 1] * camY / z + self.poseMatriz[1, 2]))


    def drawTrails(self, frame):
        """Dibuja sobre el cuadro el recorrido de cada robot, en su color.

        Parámetros:
        - frame (ndarray): cuadro BGR donde dibujar.
        """
        if self._robotDepthMm is None or self.poseMatriz is None:
            return
        z = self._robotDepthMm
        f = np.array([self.poseMatriz[0, 0], self.poseMatriz[1, 1]]) / z
        c = np.array([self.poseMatriz[0, 2], self.poseMatriz[1, 2]])
        origen = np.array([self.originXmm - self.originOffsetX,
                           self.originYmm - self.originOffsetY])
        for rid, trail in self._trails.items():
            if len(trail) < 2:
                continue
            # Lo mismo que _arenaToPx, para todo el recorrido de una vez.
            uv = (trail.puntos() + origen) * f + c
            cv2.polylines(frame, [uv.astype(np.int32).reshape(-1, 1, 2)], False,
                          self._robotColor(rid), TRAIL_THICKNESS, cv2.LINE_8)


    def _drawMap(self, img, ox, oy, w, h, cobertura):
        """Dibuja la zona de búsqueda vista desde arriba en un rectángulo de img.

        Misma orientación que la cámara: x a la derecha, y hacia abajo. Lleva los
        cuadrantes y, si la última búsqueda fue en un cuadrante, lo sombrea. El
        mapa del escenario suma el recorrido de cada robot y su pose (círculo con
        el ID y una raya hacia donde mira); el de cobertura pinta cada celda de la
        grilla del color del último robot que pasó por ella.

        Parámetros:
        - img (ndarray): panel BGR donde dibujar.
        - ox, oy, w, h (int): rectángulo del mapa en img, en píxeles.
        - cobertura (bool): True para el mapa de zona recorrida.
        """
        x0, y0, x1, y1 = self.searchZoneMm()
        escala = min(w / (x1 - x0), h / (y1 - y0))
        w, h = int((x1 - x0) * escala), int((y1 - y0) * escala)
        # Se dibuja en la vista del rectángulo: lo que sale de la zona se recorta.
        img, ox, oy = img[oy:oy + h, ox:ox + w], 0, 0

        def mp(x, y):
            """Punto de la arena (mm) → píxel del mapa."""
            return int(ox + (x - x0) * escala), int(oy + (y - y0) * escala)

        img[oy:oy + h, ox:ox + w] = 255
        if cobertura and self._coverage is not None:
            gh, gw = self._coverage.shape
            paleta = np.array(_ROBOT_COLORS_BGR, dtype=np.uint8)
            chica = np.full((gh, gw, 3), 255, dtype=np.uint8)
            visto = self._coverage >= 0
            chica[visto] = paleta[self._coverage[visto] % len(paleta)]
            celda = COVERAGE_CELL_MM * escala
            grande = cv2.resize(chica, (int(round(gw * celda)), int(round(gh * celda))),
                                interpolation=cv2.INTER_NEAREST)
            img[oy:oy + h, ox:ox + w] = grande[:h, :w]
        if self._zonaVista and tuple(self._zonaVista) != (x0, y0, x1, y1):
            a0, b0, a1, b1 = self._zonaVista
            capa = img.copy()
            cv2.rectangle(capa, mp(a0, b0), mp(a1, b1), SEARCH_ZONE_COLOR, -1)
            img[:] = cv2.addWeighted(capa, SEARCH_ZONE_FILL_ALPHA, img,
                                     1 - SEARCH_ZONE_FILL_ALPHA, 0)
        cv2.rectangle(img, (ox, oy), (ox + w - 1, oy + h - 1), SEARCH_ZONE_COLOR, 2)
        xm, ym = mp((x0 + x1) / 2, (y0 + y1) / 2)
        cv2.line(img, (xm, oy), (xm, oy + h - 1), SEARCH_ZONE_COLOR, 1)
        cv2.line(img, (ox, ym), (ox + w - 1, ym), SEARCH_ZONE_COLOR, 1)
        for n, (u, v) in enumerate(((ox, oy), (xm, oy), (ox, ym), (xm, ym)), 1):
            cv2.putText(img, f'Q{n}', (u + 5, v + 18), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, SEARCH_ZONE_COLOR, 1, cv2.LINE_AA)
        if cobertura:
            return

        for rid, trail in self._trails.items():
            if len(trail) >= 2:
                xy = (trail.puntos() - (x0, y0)) * escala + (ox, oy)
                cv2.polylines(img, [xy.astype(np.int32).reshape(-1, 1, 2)], False,
                              self._robotColor(rid), TRAIL_THICKNESS, cv2.LINE_8)
        r = max(5, int(ROBOT_RADIUS_MM * escala))
        for robot in self.robots.values():
            x, y, ang = robot.previousPose
            if x == -1:
                continue
            u, v = mp(x, y)
            cv2.circle(img, (u, v), r, self._robotColor(robot.id), -1, cv2.LINE_AA)
            hx = u + int(r * HEADING_LINE_FACTOR * math.cos(math.radians(ang)))
            hy = v + int(r * HEADING_LINE_FACTOR * math.sin(math.radians(ang)))
            cv2.line(img, (u, v), (hx, hy), (30, 30, 30), 2, cv2.LINE_AA)
            cv2.putText(img, str(robot.id), (u + r + 2, v - r), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (30, 30, 30), 1, cv2.LINE_AA)


    def drawMapsPanel(self, ancho):
        """Arma el panel que va debajo de la cámara: el escenario y la zona recorrida.

        Parámetros:
        - ancho (int): ancho del panel en píxeles, el de la imagen de la cámara.

        Retorna:
        - ndarray: panel BGR.
        """
        x0, y0, x1, y1 = self.searchZoneMm()
        m, titulo = PANEL_MARGIN_PX, PANEL_TITLE_PX
        w = (ancho - 3 * m) // 2
        h = int(w * (y1 - y0) / (x1 - x0))
        panel = np.full((h + titulo + 2 * m, ancho, 3), PANEL_BACKGROUND, dtype=np.uint8)
        cubierto = 0.0
        if self._coverage is not None:
            cubierto = 100.0 * float((self._coverage >= 0).mean())
        for k, (texto, cobertura) in enumerate((
                ('Escenario', False),
                (f'Zona recorrida: {cubierto:.0f}%', True))):
            ox = m + k * (w + m)
            cv2.putText(panel, texto, (ox, m + titulo - 8), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (40, 40, 40), 2, cv2.LINE_AA)
            self._drawMap(panel, ox, m + titulo, w, h, cobertura)
        cv2.putText(panel, 'c: borrar recorridos   q: cerrar', (ancho - m - 265, m + titulo - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (90, 90, 90), 1, cv2.LINE_AA)
        return panel


    def _markCoverage(self, robot_id, x, y):
        """Marca en la grilla de cobertura las celdas que cubre el robot en (x, y).

        La grilla es de la zona de búsqueda en celdas de COVERAGE_CELL_MM y se crea
        con la primera pose; un robot cubre las celdas a menos de su radio.

        Parámetros:
        - robot_id (str): ID del robot.
        - x, y (float): posición en mm.
        """
        x0, y0, x1, y1 = self.searchZoneMm()
        if self._coverage is None:
            self._coverage = np.full((int(math.ceil((y1 - y0) / COVERAGE_CELL_MM)),
                                      int(math.ceil((x1 - x0) / COVERAGE_CELL_MM))),
                                     -1, dtype=np.int16)
        gh, gw = self._coverage.shape
        rad = ROBOT_RADIUS_MM / COVERAGE_CELL_MM
        ci, cj = (x - x0) / COVERAGE_CELL_MM, (y - y0) / COVERAGE_CELL_MM
        for j in range(max(0, int(cj - rad)), min(gh, int(cj + rad) + 1)):
            for i in range(max(0, int(ci - rad)), min(gw, int(ci + rad) + 1)):
                if (i + 0.5 - ci) ** 2 + (j + 0.5 - cj) ** 2 <= rad ** 2:
                    self._coverage[j, i] = int(robot_id)


    def drawSearchZone(self, frame):
        """Dibuja la zona de búsqueda sobre el cuadro.

        Es la inversa de detectArucoMarkers: cada esquina en mm de la arena vuelve
        al plano de la cámara (deshaciendo el origen) a la profundidad de las tapas
        de los robots, que es donde se miden sus poses, y se proyecta con
        poseMatriz. Sin un robot visto todavía no hay profundidad y no se dibuja.
        Las medianas la parten en cuadrantes, sin rótulo para no tapar la imagen:
        los nombres Q1-Q4 van en los mapas del panel (ver drawMapsPanel). Si la
        última búsqueda fue en otra zona (un cuadrante), se sombrea encima.

        Parámetros:
        - frame (ndarray): cuadro BGR donde dibujar.
        """
        if self._robotDepthMm is None or self.poseMatriz is None:
            return
        x0, y0, x1, y1 = self.searchZoneMm()
        xm, ym = (x0 + x1) / 2, (y0 + y1) / 2
        px = self._arenaToPx

        if self._zonaVista and tuple(self._zonaVista) != (x0, y0, x1, y1):
            a0, b0, a1, b1 = self._zonaVista
            activa = np.array([px(a0, b0), px(a1, b0), px(a1, b1), px(a0, b1)],
                              dtype=np.int32).reshape(-1, 1, 2)
            capa = frame.copy()
            cv2.fillPoly(capa, [activa], SEARCH_ZONE_COLOR)
            cv2.addWeighted(capa, SEARCH_ZONE_FILL_ALPHA, frame,
                            1 - SEARCH_ZONE_FILL_ALPHA, 0, dst=frame)

        poligono = np.array([px(x0, y0), px(x1, y0), px(x1, y1), px(x0, y1)],
                            dtype=np.int32).reshape(-1, 1, 2)
        cv2.polylines(frame, [poligono], True, SEARCH_ZONE_COLOR,
                      SEARCH_ZONE_THICKNESS, cv2.LINE_AA)
        for a, b in (((xm, y0), (xm, y1)), ((x0, ym), (x1, ym))):
            cv2.line(frame, px(*a), px(*b), SEARCH_ZONE_COLOR,
                     SEARCH_QUADRANT_THICKNESS, cv2.LINE_AA)
        u, v = poligono[0][0]
        cv2.putText(frame, 'zona de busqueda', (int(u) + 8, int(v) + 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, SEARCH_ZONE_COLOR, 2, cv2.LINE_AA)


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
            print(f'[Setup] Aviso: IPs repetidas en configSystem.json: {ips} — '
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
        # marker_id: el robot lleva un marcador con otro número que su ID (p. ej. el
        # de su ID deja una pieza suelta al calar la tapa de acrílico). Las poses se
        # publican con el ID del robot, así que el resto del sistema no se entera.
        self.markerToRobot = {str(cfg['marker_id']): rid
                              for rid, cfg in self.robotsConfig.items()
                              if 'marker_id' in cfg}
        # marker_size_mm por robot: para los que todavía llevan otro tamaño que el
        # de vision_system (p. ej. el papel de 100 mientras no tienen la tapa de 76).
        # Se registra con su ID y con su marker_id, por si todavía lleva el papel
        # con su propio número.
        self.markerSizeById = {}
        for rid, cfg in self.robotsConfig.items():
            if 'marker_size_mm' in cfg:
                for mid in {str(rid), str(cfg.get('marker_id', rid))}:
                    self.markerSizeById[mid] = float(cfg['marker_size_mm'])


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


    def _checkNetworkInterface(self):
        """Toma la IP y el broadcast de la interfaz configurada y avisa de doble ruta.

        base_ip y broadcast_ip del JSON quedan de respaldo: si la interfaz tiene IPv4,
        mandan los de ella, así da igual si la red llega por cable (DHCP) o por WiFi
        con la .10 fija. Si otra interfaz está en la misma subred, el broadcast puede
        salir por ella con otra IP de remitente: los robots le contestan a esa y la
        Base, atada a esta interfaz, no los oye (28-10, cable y WiFi a la vez).
        """
        addr = interfaceIPv4(self.networkInterface)
        if addr is None:
            print(f'Aviso: La interfaz {self.networkInterface} no tiene IPv4 '
                  f'(¿cable desconectado?): se usa base_ip={self.baseIP} del JSON')
            return
        ip, mask, broadcast = addr
        if ip != self.baseIP:
            print(f'  base_ip del JSON ({self.baseIP}) no es la de '
                  f'{self.networkInterface}: se usa {ip}')
        self.baseIP, self.broadcastIP = ip, broadcast

        def subnet(a):
            return [int(x) & int(m) for x, m in zip(a.split('.'), mask.split('.'))]
        for _, other in socket.if_nameindex():
            if other == self.networkInterface:
                continue
            otherAddr = interfaceIPv4(other)
            if otherAddr and subnet(otherAddr[0]) == subnet(ip):
                print(f'Aviso: {other} ({otherAddr[0]}) está en la misma red que '
                      f'{self.networkInterface}: los robots pueden contestarle a esa IP '
                      f'y la Base no los oye. Desconectarla: nmcli dev disconnect {other}')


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
                print(f'Socket UDP bind exitoso en 127.0.0.1:{self.port} (SIM)')
            except OSError as e:
                print(f'Error: Puerto {self.port} ocupado: {e}')
                print('  En modo sim la base debe iniciarse ANTES que Webots.')
                print('  Cerrá Webots (flatpak kill com.cyberbotics.webots) y reintentá.')
                raise
            return

        self.baseIP = configuration['base_ip']
        self.broadcastIP = configuration['broadcast_ip']
        self.networkInterface = configuration.get('network_interface', None)
        if self.networkInterface and platform.system() == 'Linux':
            self._checkNetworkInterface()

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        if platform.system() == 'Linux':
            try:
                self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
                print('SO_REUSEPORT habilitado (Linux)')
            except AttributeError:
                print('Aviso: SO_REUSEPORT no disponible en esta versión de Python')

            if self.networkInterface:
                try:
                    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE,
                                         self.networkInterface.encode())
                    print(f'Socket vinculado a interfaz {self.networkInterface}')
                except (AttributeError, OSError) as e:
                    print(f'Aviso: No se pudo vincular a interfaz {self.networkInterface}: {e}')

        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2**20)

        bindAddress = '0.0.0.0' if platform.system() == 'Linux' else self.baseIP
        try:
            self.sock.bind((bindAddress, self.port))
            print(f'Socket UDP bind exitoso en {bindAddress}:{self.port}')
            if bindAddress == '0.0.0.0':
                print(f'  (Tráfico restringido a interfaz {self.networkInterface or "todas"})')
        except OSError as e:
            print(f'Error al hacer bind en {bindAddress}:{self.port}')
            print(f'  Motivo: {e}')
            raise


    def configVisionSystem(self, configuration):
        """Configura la cámara, su calibración y el detector ArUco.

        - La matriz de la cámara se calibró a CALIBRATION_RESOLUTION; si se captura a
          otra, se escala. La corrección de distorsión se pre-calcula como mapas,
          porque remap es varias veces más rápido que undistort.
        - El cuadro que llega al detector ya está corregido y recortado al roi, así
          que las poses se resuelven con poseMatriz (newCameraMatriz con el centro
          corrido por el recorte) y sin coeficientes de distorsión. Antes se usaba la
          matriz original con la distorsión otra vez: la escala variaba por zona de
          la arena (un MOVE|500 medía 465-480 mm en el lado izquierdo y ~500 en el
          derecho) y la calibración de PPR dependía de dónde se pusiera el robot.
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
        self.poseMatriz = self.newCameraMatriz.copy()
        self.poseMatriz[0, 2] -= self.roi[0]
        self.poseMatriz[1, 2] -= self.roi[1]

        numerator, denominator = map(int, configuration['mmPixel'].split('/'))
        self.mmPixel = numerator / denominator
        self.processInterval = configuration['frame_processing_interval']

        self.markerSizeMm = float(configuration['marker_size_mm'])
        self.referenceMarkerSizeMm = float(configuration.get('reference_marker_size_mm',
                                                             self.markerSizeMm))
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
        print(f'Detector ArUco inicializado — DICT_4X4_50, robots: {self.markerSizeMm:g} mm, '
              f'referencia {self.referenceMarkerId}: {self.referenceMarkerSizeMm:g} mm')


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
        self.referenceMarkerSizeMm = float(configuration.get('reference_marker_size_mm',
                                                             self.markerSizeMm))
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
        print(f'Visión SIM inicializada — frame {w}x{h}px @ {self.mmPixel}mm/px')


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
                    print(f'Cámara encontrada en índice {i}')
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
            print(f'Aviso: el autofocus NO quedó apagado (={af}) — si ves markers '
                  f'intermitentes, apagalo a mano:\n'
                  f'  v4l2-ctl -d /dev/video{camera_index} '
                  f'-c focus_automatic_continuous=0 -c focus_absolute=0')

        actual_fps = self.camera.get(cv2.CAP_PROP_FPS)
        actual_w   = int(self.camera.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h   = int(self.camera.get(cv2.CAP_PROP_FRAME_HEIGHT))
        print(f'Cámara: {actual_w}x{actual_h} @ {actual_fps:.0f} FPS')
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
                print('  Aviso: imagen SUBEXPUESTA — el umbral adaptativo de ArUco '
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
        """Corrige la distorsión del cuadro y lo recorta a la zona válida.

        Parámetros:
        - frame (ndarray): cuadro BGR de la cámara.

        Retorna:
        - ndarray: el cuadro corregido.
        """
        x, y, w, h = self.roi
        return cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR)[y:y+h, x:x+w]


    def processFrame(self, frame):
        """Procesa un cuadro: corrige la distorsión, detecta los marcadores y
        actualiza currentArucoDetections.

        En simulación las detecciones llegan hechas del feed CAM. Con depuración
        activa muestra la ventana de depuración; la tecla q la cierra.

        Parámetros:
        - frame (ndarray): cuadro BGR crudo.

        Retorna:
        - ndarray: el cuadro corregido.
        """
        if self.simMode:
            raw = self.simVision.snapshot()
        else:
            frame = self.cameraCorrection(frame)
            raw = self.detectArucoMarkers(frame)

        self.currentArucoDetections = raw

        if self.debug:
            self.cameraDebug(frame)
            tecla = cv2.waitKey(1) & 0xFF
            if tecla == ord('q'):
                self.debug = 'off'
            elif tecla == ord('c'):
                self._trails.clear()
                self._coverage = None

        return frame


    def cameraDebug(self, frame):
        """Muestra la ventana de depuración con los marcadores anotados.

        Con GUI no hace nada, porque la GUI recibe los cuadros por su señal. En
        simulación el cuadro ya viene dibujado. Si cv2 no tiene soporte de ventanas,
        apaga la depuración y sigue.

        Parámetros:
        - frame (ndarray): cuadro BGR ya corregido.
        """
        if self.gui is not None:
            return
        debugFrame = frame.copy() if self.simMode else self.drawArucoDebug(frame.copy())
        if not self.simMode:
            self.drawSearchZone(debugFrame)
            self.drawTrails(debugFrame)
        resized = cv2.resize(debugFrame, self.debugResolution, interpolation=cv2.INTER_AREA)
        ahora = time.time()
        if (self._panel is None or self._panel.shape[1] != resized.shape[1]
                or ahora - self._panelTime >= PANEL_REFRESH_S):
            self._panel, self._panelTime = self.drawMapsPanel(resized.shape[1]), ahora
        vista = cv2.vconcat([resized, self._panel])
        try:
            if not self._debugWindowReady:
                # WINDOW_NORMAL: se agranda arrastrando el borde; KEEPRATIO: sin
                # franjas vacías arriba y abajo.
                cv2.namedWindow('Debug ArUco', cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
                cv2.resizeWindow('Debug ArUco', vista.shape[1], vista.shape[0])
                self._debugWindowReady = True
            cv2.imshow('Debug ArUco', vista)
        except cv2.error:
            print('Aviso: cv2 sin soporte de ventanas — debug visual desactivado '
                  '(la vista queda en Webots)')
            self.debug = False


    # =========================================================================
    # LOOP PRINCIPAL
    # =========================================================================

    def cameraProcessing(self):
        """Lazo principal: lee la cámara y procesa un cuadro por intervalo.

        Pasa por tres fases:
        1. Búsqueda: espera a ver los numRobots marcadores configurados.
        2. Identificación: asocia cada marcador con su IP, desde el JSON si están
           declaradas, por dirección fija en simulación, o haciendo girar a los robots
           uno por uno. Si un giro no se ve en MAX_SETUP_RETRIES cuadros se repite; el
           margen cubre lo que tarda el robot en girar y asentarse.
        3. Operación: arranca el video y los logs y, en cada cuadro, manda las poses y
           graba.

        El tiempo de cada fila de log es el de la LECTURA del cuadro, no el del final
        del procesamiento (que varía con la cantidad de marcadores), y va con
        milisegundos: con menos precisión varias filas caían en el mismo instante y
        las velocidades derivadas salían escalonadas. Si la cámara falla
        CAMERA_REOPEN_AFTER_FAILS lecturas seguidas, se reabre. Termina cuando se
        cierra la depuración, la entrada de comandos o el grabador.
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
        MAX_SETUP_RETRIES = 60

        failCount = 0

        while True:
            if self.simMode:
                ret, frame = self.simVision.read()
            else:
                ret, frame = self.camera.read()
            frameTime = time.time()

            if not ret or frame is None:
                failCount += 1
                if failCount % CAMERA_REOPEN_AFTER_FAILS == 1:
                    print(f"[CAM] Fallo de lectura (#{failCount}), reintentando...")
                if failCount >= CAMERA_REOPEN_AFTER_FAILS:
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

                if time.time() - lastStatusTime >= STATUS_PRINT_INTERVAL_S:
                    lastStatusTime = time.time()
                    visible = list(self.currentArucoDetections.keys())
                    print(f"[Búsqueda] Robots detectados: {sorted(foundRobots)} / "
                          f"necesarios: {self.numRobots} | "
                          f"ArUco visibles: {visible}")

                if len(foundRobots) == self.numRobots:
                    print(f"[Búsqueda] Todos los robots encontrados: {sorted(foundRobots)}")
                    if self.simMode:
                        self.processFoundRobots(foundRobots)
                        self.assignSimAddresses(configuredRobots)
                        robotsIPs = []
                    else:
                        robotsIPs = self.searchRobotsUdp()
                        self.processFoundRobots(foundRobots)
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
                        continue

                timeLog = round(frameTime - self.startTime, 3)
                processingStart = time.time()
                if time.time() - lastStatusTime >= STATUS_PRINT_INTERVAL_S:
                    lastStatusTime = time.time()
                self.sendPositions(resultsFrame, timeLog)
                self.addFrame(frame, resultsFrame, timeLog)
                self.addTimeLog(timeLog, round(time.time() - processingStart, 4))


    # =========================================================================
    # ENVÍO DE POSICIONES Y LOGGING
    # =========================================================================

    def sendPositions(self, resultsFrame, timeLog):
        """Manda a cada robot su pose, si se movió, y la registra.

        Solo manda POSE cuando el robot se movió lo suficiente (Robot.getDisplacement).
        Con telemetry_port configurado, espeja la misma pose a localhost; si nadie
        escucha, el datagrama se pierde sin afectar la corrida. Cada
        NEIGHBOR_CAST_INTERVAL_S difunde NEIGHBOR_POSITIONS con las posiciones de
        todos, que los robots usan para dispersarse y para repartirse los slots de MEET.

        Parámetros:
        - resultsFrame (ndarray): mapa de cobertura donde se pinta el recorrido.
        - timeLog (float): segundos desde el inicio de la corrida.
        """
        for robot in self.robots.values():
            displacement = robot.getDisplacement()
            if displacement is not None:
                x, y, angle = robot.previousPose
                self._paintCoverage(resultsFrame, robot.id, x, y)
                self._trails.setdefault(robot.id, Recorrido()).add(x, y)
                self._markCoverage(robot.id, x, y)

                instruction = f'POSE|{x}|{y}|{angle}'
                self.sendInstruction(robot.IP, [instruction], False)

                if self.telemetrySock:
                    try:
                        self.telemetrySock.sendto(
                            f'{robot.id}.{instruction}'.encode(),
                            ('127.0.0.1', self.telemetryPort))
                    except OSError:
                        pass

                self.addPositionLog(timeLog, robot.id, robot.name,
                                    robot.previousPose, displacement, robot)
        self._drawLegend(resultsFrame)

        now = time.time()
        if now - self._lastNeighborCast >= NEIGHBOR_CAST_INTERVAL_S:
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
        """Arranca la grabación, los logs y los hilos de entrada.

        Prepara el mapa de cobertura (una grilla de celdas de cellSizeMm), arranca el
        hilo grabador, crea los logs de posiciones y de tiempos, registra la pose
        inicial de cada robot y arranca la lectura de comandos y de UDP.

        Parámetros:
        - resolution (tuple): (alto, ancho) del cuadro.

        Retorna:
        - tuple: (True, mapa de cobertura).
        """
        h, w = resolution
        resultsFrame = np.full((h, w, 3), (255, 255, 255), dtype=np.uint8)

        self.cellPx = max(4, int(self.cellSizeMm / self.mmPixel))
        grid_h = (h + self.cellPx - 1) // self.cellPx
        grid_w = (w + self.cellPx - 1) // self.cellPx
        self.coverageGrid = np.full((grid_h, grid_w), -1, dtype=np.int8)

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
        """Devuelve el color BGR de un robot en el mapa.

        Parámetros:
        - robot_id (str): ID del robot.

        Retorna:
        - tuple: color BGR.
        """
        return _ROBOT_COLORS_BGR[int(robot_id) % len(_ROBOT_COLORS_BGR)]

    def _paintCoverage(self, resultsFrame, robot_id, x_mm, y_mm):
        """Pinta en el mapa de cobertura la celda donde está el robot.

        Si la celda ya es de ese robot no redibuja; lo que cae fuera de la grilla se
        ignora.

        Parámetros:
        - resultsFrame (ndarray): mapa de cobertura.
        - robot_id (str): ID del robot.
        - x_mm (float): posición x, en mm.
        - y_mm (float): posición y, en mm.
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
        """Dibuja la leyenda de colores por robot en la esquina superior derecha
        del mapa.

        Parámetros:
        - resultsFrame (ndarray): mapa de cobertura.
        """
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
        """Libera la cámara, cierra el video y las ventanas de OpenCV.

        Pone el fin de la cola al final, así el grabador termina de escribir lo
        pendiente antes de cerrar el archivo, y lo espera hasta VIDEO_CLOSE_TIMEOUT_S.
        """
        if self.camera is not None:
            self.camera.release()

        if self.frameQueue is not None:
            self.frameQueue.put(None)
            self.videoThread.join(timeout=VIDEO_CLOSE_TIMEOUT_S)
            if self.videoThread.is_alive():
                print('Aviso: el grabador de video no terminó en 10s — '
                      'el .avi puede quedar truncado')

        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass


    def addFrame(self, frame, resultsFrame, timeLog):
        """Encola el cuadro y el mapa para el video y los manda a la GUI.

        Imprime sobre el cuadro el tiempo de la corrida, con un decimal para que se
        pueda leer en el video. El mapa se copia porque se sigue pintando encima
        cuadro a cuadro y el grabador, que corre en un hilo, lo codifica después; el
        cuadro de la cámara es nuevo en cada vuelta y no hace falta copiarlo.

        Parámetros:
        - frame (ndarray): cuadro de la cámara.
        - resultsFrame (ndarray): mapa de cobertura.
        - timeLog (float): segundos desde el inicio de la corrida.
        """
        cv2.putText(frame, f'Time: {timeLog:.1f} s', (2, 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 200, 200), 1, cv2.LINE_AA)
        mapSnapshot = resultsFrame.copy()
        if self.gui is not None:
            self.gui.frameSignal.emit(frame.copy(), mapSnapshot)
        if self.frameQueue is not None:
            self.frameQueue.put([frame, mapSnapshot])


    # =========================================================================
    # LOGGING
    # =========================================================================

    def _openCsvLog(self, path, header):
        """Abre un CSV de log, le escribe la cabecera y deja el archivo abierto.

        Los logs se escriben fila a fila, y abrir y cerrar el archivo en cada fila
        costaba varias veces más que escribir. Cada fila se vuelca al sistema
        operativo, así una corrida interrumpida conserva todo lo registrado. Los
        archivos no se cierran en cleanup porque el hilo de UDP puede seguir
        escribiendo; los cierra el sistema al terminar.

        Parámetros:
        - path (str): ruta del archivo.
        - header (list): nombres de las columnas.

        Retorna:
        - tuple: (archivo, escritor csv).
        """
        f = open(path, 'w', newline='')
        writer = csv.writer(f)
        writer.writerow(header)
        f.flush()
        return f, writer


    def createTimeLog(self):
        """Crea el log de tiempos de procesamiento (Logs/Time_Log_*.csv).

        La fila k corresponde al cuadro k del video, así que es el mapa exacto entre
        cuadro y tiempo de la corrida.
        """
        currentTime = datetime.now().strftime(r'%d-%m_%H-%M')
        logName = f'Time_Log_{currentTime}_Robots_{self.numRobots}.csv'
        os.makedirs('Logs', exist_ok=True)
        self.pathTimeLogs = os.path.join('Logs', logName)
        self._timeLogFile, self._timeLogWriter = self._openCsvLog(
            self.pathTimeLogs, ['time', 'processingTime'])


    def addTimeLog(self, timeLog, processingTime):
        """Agrega una fila al log de tiempos.

        Parámetros:
        - timeLog (float): segundos desde el inicio de la corrida.
        - processingTime (float): lo que tardó el procesamiento del cuadro, en s.
        """
        self._timeLogWriter.writerow([timeLog, processingTime])
        self._timeLogFile.flush()


    def createPositionLog(self):
        """Crea el log de posiciones de los robots.

        Las columnas ekf_* van al final para que los lectores de logs viejos, que leen
        por nombre de columna, sigan funcionando.
        """
        currentTime = datetime.now().strftime(r'%d-%m_%H-%M')
        logName = f'Position_Log_{self.logTag}{currentTime}_Robots_{self.numRobots}.csv'
        self.pathPositionLogs = os.path.join(self.pathPositionLogs, logName)
        header = ['time', 'idrobot', 'robot', 'x', 'y', 'angle',
                  'linearDisplacement', 'angularDisplacement',
                  'ekf_x', 'ekf_y', 'ekf_angle', 'ekf_age_ms']
        self._positionLogFile, self._positionLogWriter = self._openCsvLog(
            self.pathPositionLogs, header)


    def addPositionLog(self, timeLog, id, name, position, displacement, robot=None):
        """Agrega una fila al log de posiciones.

        Si se pasa el robot, agrega su última pose del EKF y la antigüedad de esa
        muestra: con la pose de la cámara y la del EKF en la misma fila, el error del
        EKF es una resta de columnas. El EKF llega a 2 Hz y el log se escribe por
        cuadro, así que antigüedades de hasta unos 500 ms son normales.

        Parámetros:
        - timeLog (float): segundos desde el inicio de la corrida.
        - id (str): ID del robot.
        - name (str): nombre del robot.
        - position (tuple): (x, y, ángulo).
        - displacement (tuple): (desplazamiento_mm, giro_grados).
        - robot (Robot): el robot, para agregar su pose del EKF.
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
        """Crea el log de consola: los mensajes UDP recibidos y los comandos enviados."""
        currentTime = datetime.now().strftime(r'%d-%m_%H-%M')
        logName = f'Console_Log_{self.logTag}{currentTime}_Robots_{self.numRobots}.csv'
        self.pathConsolelog = os.path.join(self.pathConsolelog, logName)
        header = ['time', 'idrobot', 'robot', 'message']
        self._consoleLogFile, self._consoleLogWriter = self._openCsvLog(
            self.pathConsolelog, header)


    def addConcoleLog(self, timeLog, id, name, message):
        """Agrega una fila al log de consola; es seguro llamarla desde varios hilos.

        Parámetros:
        - timeLog (float): segundos desde el inicio de la corrida.
        - id (str): ID del robot, o -1.
        - name (str): nombre del robot o de quien escribe.
        - message (str): el mensaje.
        """
        with self._consoleLogLock:
            self._consoleLogWriter.writerow([timeLog, id, name, message])
            self._consoleLogFile.flush()


    def logCommand(self, dest, instruction):
        """Registra en el log de consola un comando que la Base ENVÍA.

        Con el comando en el log, las fases de una corrida se saben en vez de
        deducirse, y queda registrado qué se mandó y a quién. Las filas llevan el
        prefijo CMD|, que los analizadores de logs existentes ignoran. No se registra
        la telemetría de alta frecuencia (_NO_LOG_CMD) ni nada antes de que arranque
        la corrida.

        Parámetros:
        - dest (str): IP del robot destino, o 'BROADCAST'; si no es de un robot
          conocido, la fila va con ID -1.
        - instruction (str): el comando tal como salió por el socket.
        """
        if self._consoleLogWriter is None:
            return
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
        """Busca los robots en la red con CONFIG|START por broadcast.

        Repite el broadcast cada UDP_DISCOVERY_TIMEOUT_S hasta que respondan numRobots
        robots distintos. CONFIG|START además les dice a los robots cuál es la Base.

        Retorna:
        - list: IPs de los robots que respondieron.
        """
        instruction = [f'CONFIG|START|{self.broadcastIP}']
        self.sendInstructionBroadcast(instruction)
        robotsIPs = set()

        self.sock.settimeout(UDP_DISCOVERY_TIMEOUT_S)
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
                    print(f"Error al reenviar broadcast: {e}")
                    break

        return list(robotsIPs)


    def _robotAddr(self, ip):
        """Traduce la dirección de un robot a (host, puerto).

        Parámetros:
        - ip (str): 'ip' en el laboratorio (puerto común) o 'ip:puerto' en simulación
          (un puerto por robot).

        Retorna:
        - tuple: (host, puerto).
        """
        if ':' in ip:
            host, port = ip.rsplit(':', 1)
            return (host, int(port))
        return (ip, self.port)


    def sendInstructionBroadcast(self, instructions):
        """Manda instrucciones a todos los robots y las registra.

        En simulación no hay broadcast en localhost, así que se manda a cada robot.

        Parámetros:
        - instructions (list): instrucciones a mandar.
        """
        if self.simMode:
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
        """Manda instrucciones a un robot y las registra.

        Es síncrono: un sendto por UDP no bloquea, y un hilo por envío era carísimo
        con una POSE por robot por cuadro. Un error de envío (robot apagado,
        interfaz caída) se atrapa acá, para que no termine la corrida desde el lazo de
        posiciones, y se avisa a lo sumo cada SEND_ERROR_LOG_INTERVAL_S.

        Parámetros:
        - ip (str): IP del robot ('ip:puerto' en simulación).
        - instructions (list): instrucciones a mandar.
        - printing (bool): si True, informa cada envío con el nombre del robot.
        """
        try:
            for instruction in instructions:
                self.sock.sendto(instruction.encode(), self._robotAddr(ip))
                self.logCommand(ip, instruction)
                if printing:
                    name = next((robot.name for robot in self.robots.values()
                                 if robot.IP == ip), ip)
                    self.log(f'Mensaje enviado a {name}: {instruction}')
        except OSError as e:
            now = time.time()
            if now - self._lastSendErrorLog >= SEND_ERROR_LOG_INTERVAL_S:
                self._lastSendErrorLog = now
                self.log(f'Aviso: no se pudo enviar a {ip}: {e} [log 1/2s]')


    @runOnThread
    def readUdpConnection(self):
        """Escucha los mensajes de los robots y los atiende (corre en un hilo).

        Registra cada mensaje en el log de consola, con milisegundos para poder
        ordenarlo contra el log de posiciones. En simulación todos los robots
        comparten 127.0.0.1 y se los distingue por el puerto de origen. Según el
        mensaje:
        - REQUEST_POSITION: contesta la pose (sendPositionToRobot).
        - LEADER_POSITION: registra la pose del líder (se informa a lo sumo cada
          LEADER_LOG_INTERVAL_S). En simulación además la retransmite a los demás
          robots, porque en localhost no hay broadcast entre robots.
        - EKF_POSE: guarda la pose del EKF del robot para el log de posiciones; es
          telemetría pasiva, no se actúa sobre ella.
        - STATUS: guarda la respuesta a GET_STATUS campo por campo, para la GUI.
        - COLOR_QUERY (solo simulación): se lo pasa al supervisor de Webots, que
          conoce los colores del mundo y le contesta al robot.
        - OBJECT_FOUND: lo muestra y, si hay una misión BUSCAR en curso, le pasa
          el primer hallazgo; los siguientes se ignoran.
        - CHECK_OBSTACLE: se ignora (es entre robots).
        - Cualquier otro: se muestra.
        Si hay una calibración en curso para ese robot, también le pasa el mensaje.

        Cada mensaje se atiende en _handleUdpMessage dentro de su propio try: uno
        malformado (UTF-8 cortado, un número que no parsea) se descarta con aviso. Antes
        la excepción mataba este hilo y la Base dejaba de contestar poses sin decir nada.
        """
        self.createConcoleLog()
        self.sock.settimeout(None)

        while True:
            try:
                data, addr = self.sock.recvfrom(1024)
            except (ConnectionResetError, ConnectionRefusedError):
                # Un ICMP de puerto inalcanzable de un envío anterior; no es un
                # mensaje y el socket sigue sano.
                continue
            try:
                self._handleUdpMessage(data, addr)
            except Exception as e:
                self.log(f'Aviso: Mensaje descartado de {addr[0]}:{addr[1]} '
                         f'({type(e).__name__}: {e}): {data[:80]!r}')


    def _handleUdpMessage(self, data, addr):
        """Atiende un mensaje de un robot (ver readUdpConnection).

        Parámetros:
        - data (bytes): el datagrama.
        - addr (tuple): (ip, puerto) de origen.
        """
        ip = addr[0]
        peer = f'{addr[0]}:{addr[1]}' if self.simMode else ip

        if self.simMode or ip != self.baseIP:
            message = data.decode(errors='replace')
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
                self.log(f'Solicitud de posición de {name}')

            elif command == 'LEADER_POSITION':
                if len(parts) >= 5:
                    leaderID = parts[1]
                    leaderX, leaderY, leaderAngle = float(parts[2]), float(parts[3]), float(parts[4])
                    self.updateRobotPosition(leaderID, leaderX, leaderY, leaderAngle)
                    now = time.time()
                    if now - getattr(self, '_lastLeaderLogTime', 0) >= LEADER_LOG_INTERVAL_S:
                        self._lastLeaderLogTime = now
                        self.log(f'Líder {leaderID} @ ({leaderX:.0f},{leaderY:.0f}) '
                                 f'{leaderAngle:.0f}° [log 1/3s]')
                    if self.simMode:
                        for robot in self.robots.values():
                            if robot.id != leaderID and robot.IP:
                                self.sendInstruction(robot.IP, [message], False)

            elif command == 'EKF_POSE':
                if robotFound and len(parts) >= 4:
                    try:
                        self.robots[id].ekfPose = (float(parts[1]),
                                                   float(parts[2]),
                                                   float(parts[3]))
                        self.robots[id].ekfStamp = time.time()
                    except ValueError:
                        pass

            elif command == 'STATUS':
                if robotFound:
                    estado = {}
                    for campo in parts[1:]:
                        if ':' in campo:
                            k, v = campo.split(':', 1)
                            estado[k] = v
                    self.robots[id].status = estado
                    self.robots[id].statusStamp = time.time()

            elif command == 'COLOR_QUERY' and self.simMode:
                if robotFound:
                    self.simVision.sendControl(f'COLOR_QUERY.{id}')

            elif command == 'OBJECT_FOUND':
                self.log(f'{name} encontró un objeto: {message}')
                mision = self._mision
                if (mision and robotFound and len(parts) >= 5
                        and not mision['hallazgo'].is_set()):
                    try:
                        mision['objeto'] = (parts[1], float(parts[2]),
                                            float(parts[3]), parts[4])
                        mision['hallazgo'].set()
                    except ValueError:
                        pass

            elif command == 'SAMPLE':
                # SAMPLE|id|x|y|clase|R|G|B|C|nA|nB|ninguno|agotadas. Completo
                # queda en el log de consola; acá solo la línea corta.
                if len(parts) >= 13:
                    self.log(f'{name} muestra {parts[4]} en ({parts[2]},{parts[3]}) '
                             f'[A {parts[9]} / B {parts[10]} / ninguno {parts[11]} '
                             f'/ agotadas {parts[12]}]')
                else:
                    self.log(f'Mensaje de {name}: {message}')

            elif command == 'SAMPLE_END':
                # SAMPLE_END|id|colorA|nA|colorB|nB|ninguno|agotadas|motivo
                if len(parts) >= 9:
                    try:
                        nA, nB = int(parts[3]), int(parts[5])
                        frac = f'{nA / (nA + nB):.2f}' if nA + nB else '-'
                    except ValueError:
                        frac = '?'
                    self.log(f'{name} terminó el muestreo ({parts[8]}): '
                             f'{parts[2]} {parts[3]}, {parts[4]} {parts[5]}, '
                             f'ninguno {parts[6]}, agotadas {parts[7]}; '
                             f'fracción de {parts[2]} = {frac}')
                else:
                    self.log(f'Mensaje de {name}: {message}')

            elif command == 'DECISION':
                # DECISION|id|fase|opinion|calidad|vecinos|ronda|cambios. Solo se
                # muestran las decisiones y el final; las demás fases quedan en el
                # log de consola.
                if len(parts) >= 8 and parts[2] in ('decide', 'fin'):
                    self.log(f'{name} {parts[2]}: {parts[3]} (q={parts[4]}, '
                             f'oyó {parts[5]}, ronda {parts[6]}, cambios {parts[7]})')

            elif command in ('CHECK_OBSTACLE', 'OPINION'):
                # Broadcasts entre robots; OPINION ya quedó en el log de consola.
                return

            else:
                self.log(f'Mensaje de {name}: {message}')


    @runOnThread
    def sendPositionToRobot(self, robotIP, robotID):
        """Contesta un REQUEST_POSITION con la pose del robot (corre en un hilo).

        La detección de un solo cuadro puede fallar (el ArUco titila en ciertas zonas
        por reflejos o sombras), y no contestar le cuesta al robot todo su timeout.
        Por eso se espera hasta poseWaitTimeout a la próxima detección buena,
        mirando cada POSE_WAIT_POLL_S, y se contesta con una pose real, no
        interpolada. Si igual no hay detección no se contesta y el robot reintenta.
        Cuando la pose se recupera tras más de FLICKER_REPORT_S de espera se informa,
        para poder medir qué tan seguido titila el marcador.

        Parámetros:
        - robotIP (str): IP del robot.
        - robotID (str): ID del robot.
        """
        if robotID not in self.robots:
            print(f"Robot {robotID} no encontrado")
            return

        robot = self.robots[robotID]

        deadline = time.time() + self.poseWaitTimeout
        started = time.time()
        x, y, angle = robot.getPose()
        while x == -1 and time.time() < deadline:
            time.sleep(POSE_WAIT_POLL_S)
            x, y, angle = robot.getPose()

        waited = time.time() - started
        if x == -1:
            self.log(f'Aviso: {robot.name}: sin detección ArUco tras '
                     f'{waited * 1000:.0f}ms — sin responder, el robot va a '
                     f'reintentar')
            return

        message = f'POSITION_RESPONSE|{x}|{y}|{angle}'
        self.sendInstruction(robotIP, [message], False)
        recovered = f' (recuperada tras {waited * 1000:.0f}ms de titileo)' if waited > FLICKER_REPORT_S else ''
        self.log(f'Posición enviada a {robot.name}: x={x}, y={y}, '
                 f'angle={angle}{recovered}')


    # =========================================================================
    # CONGREGACIÓN Y NAVEGACIÓN GLOBAL
    # =========================================================================

    def startCongregation(self, leaderID, spacing=FORMATION_DEFAULT_SPACING_MM):
        """Inicia una congregación alrededor de un robot líder (BASE.CONGREGATION).

        El radio del anillo crece con la cantidad de seguidores para que quepan, con
        un mínimo de spacing. Cada seguidor recibe el slot libre más cercano a donde
        está (asignación sin cruces), sobre el mismo reparto 2π·idx/n que calcula el
        firmware; el ajuste contra las paredes lo hace cada robot, que conoce la arena.
        Si el anillo nominal roza los bordes solo se avisa, porque el firmware corrige
        el slot. Nota: ese aviso compara contra cameraResolution × mmPixel, que es la
        escala del mapa de pantalla y no la arena; startFormation ya usa arenaMm.

        Parámetros:
        - leaderID (str): ID del robot líder.
        - spacing (float): radio mínimo del anillo, en mm.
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

        MIN_ARC = 200.0
        if n > 1:
            spacing = max(spacing, n * MIN_ARC / (2 * math.pi))

        def slotPos(idx):
            """Posición absoluta del slot idx del anillo, en mm."""
            ang = 2 * math.pi * idx / max(1, n)
            return lx + spacing * math.cos(ang), ly + spacing * math.sin(ang)

        maxX = self.cameraResolution[1] * self.mmPixel
        maxY = self.cameraResolution[0] * self.mmPixel
        inset = SLOT_WALL_MARGIN_MM
        if not all(inset <= sx <= maxX - inset and inset <= sy <= maxY - inset
                   for sx, sy in (slotPos(i) for i in range(n))):
            print(f'Aviso: El anillo nominal (r={spacing:.0f}mm) roza los bordes con el '
                  f'líder en ({lx:.0f},{ly:.0f}); cada robot ajustará su slot. '
                  f'Para menos rodeos, acercá el líder al centro.')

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
        """Inicia una formación (BASE.FORMATION|figura|líder[|espaciado]).

        Figuras: linea (fila perpendicular al rumbo del líder), cuna (V detrás del
        líder) y circulo (como la congregación). Antes de mandar nada verifica, con la
        misma fórmula que el firmware, que los slots de la línea o la cuña caigan
        dentro de la ARENA (arenaMm) con SLOT_WALL_MARGIN_MM de margen. Si la línea no
        entra, prueba como columna sobre el rumbo del líder; si igual no entra, dice
        qué slot se sale y por cuánto, para saber cuánto mover al líder. El círculo no
        se rechaza: el firmware agranda el radio o junta los slots en el arco libre;
        solo se avisa.

        Los slots se asignan según dónde está cada seguidor para que no se crucen: en
        la línea y la cuña por su posición lateral respecto del líder, en el círculo
        por su rumbo alrededor del líder. Los robots que la cámara no ve van al final,
        con los slots que sobran, para no correr los de los demás.

        Parámetros:
        - args (str): 'figura líderID [espaciado_mm]'.
        """
        parts = args.split()
        if len(parts) not in (2, 3) or parts[0] not in ('linea', 'cuna', 'circulo'):
            print('Formato: FORMATION.linea|cuna|circulo líderID [espaciado_mm]')
            return
        shape, leaderID = parts[0], parts[1]
        spacing = float(parts[2]) if len(parts) == 3 else FORMATION_DEFAULT_SPACING_MM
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
            """Desplazamiento del slot idx respecto del líder, en mm.

            Es la misma fórmula del firmware para la línea y la cuna; en la
            cuña el brazo se inclina 45 grados hacia atrás y se normaliza. Para
            el círculo es solo el anillo nominal: el firmware lo corrige contra
            las paredes, por eso no se valida con esto.
            """
            if shape == 'circulo':
                ang = 2 * math.pi * idx / max(1, n)
                return spacing * math.cos(ang), spacing * math.sin(ang)
            pa = rad + math.pi / 2 + math.radians(axisDeg)
            k = idx // 2 + 1
            side = 1 if idx % 2 == 0 else -1
            ax, ay = side * math.cos(pa), side * math.sin(pa)
            if shape == 'cuna':
                ax = (ax - math.cos(rad)) * math.sqrt(0.5)
                ay = (ay - math.sin(rad)) * math.sqrt(0.5)
            return k * spacing * ax, k * spacing * ay

        maxX, maxY = self.arenaMm()
        inset = SLOT_WALL_MARGIN_MM

        def culpables(axisDeg):
            """Slots que se salen de la arena con este eje, y cuánto se pasan.

            Retorna una lista de (idx, x, y, exceso_mm); vacía si todo cabe.
            """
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
            aprietan = culpables(0.0)
            if aprietan:
                print(f'ℹ El anillo de {spacing:.0f}mm no entra entero donde '
                      f'está el líder ({lx:.0f},{ly:.0f}): el firmware va a '
                      f'agrandar el radio o juntar los slots en el arco libre.')
        else:
            fuera = culpables(0.0)
            if fuera and shape == 'linea' and not culpables(90.0):
                axis = 90.0
                print('Aviso: La fila perpendicular no cabe — usando el eje del '
                      'heading del líder (columna)')
            elif fuera:
                print(f'Error: La formación {shape} no cabe con el líder en '
                      f'({lx:.0f},{ly:.0f}). Arena {maxX:.0f}x{maxY:.0f}mm, '
                      f'margen {inset:.0f}mm:')
                for idx, sx, sy, exceso in fuera:
                    print(f'    slot {idx} caería en ({sx:.0f},{sy:.0f}) — '
                          f'se pasa {exceso:.0f}mm')
                print(f'  Movelo al menos {max(f[3] for f in fuera):.0f}mm '
                      f'hacia el centro.')
                return

        pa = rad + math.pi / 2 + math.radians(axis)
        px, py = math.cos(pa), math.sin(pa)

        invisibles = [rid for rid in followers
                      if self.robots[rid].getPose()[0] == -1]

        def followerKey(rid):
            """Orden de un seguidor: posición lateral o rumbo; invisibles al final."""
            fx, fy, _ = self.robots[rid].getPose()
            if fx == -1:
                return float('inf')
            if shape == 'circulo':
                return math.atan2(fy - ly, fx - lx) % (2 * math.pi)
            return (fx - lx) * px + (fy - ly) * py

        def slotKey(idx):
            """Orden de un slot, con el mismo criterio que followerKey."""
            if shape == 'circulo':
                return 2 * math.pi * idx / max(1, n)
            return (1 if idx % 2 == 0 else -1) * (idx // 2 + 1)

        rankedFollowers = sorted(followers, key=followerKey)
        rankedSlots = sorted(range(n), key=slotKey)

        if invisibles:
            nombres = ', '.join(self.robots[r].name for r in invisibles)
            print(f'Aviso: {nombres} sin marker visible: se les asigna el slot que '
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
        """Guarda la última pose conocida de un robot con la hora de llegada.

        Parámetros:
        - robotID (str): ID del robot.
        - x (float): posición x, en mm.
        - y (float): posición y, en mm.
        - angle (float): rumbo, en grados.
        """
        self.robotPositions[robotID] = {
            'x': x, 'y': y, 'angle': angle,
            'timestamp': time.time()
        }


    def getDistanceBetweenRobots(self, robotID1, robotID2):
        """Calcula la distancia entre dos robots según su última pose registrada.

        Parámetros:
        - robotID1 (str): ID del primer robot.
        - robotID2 (str): ID del segundo robot.

        Retorna:
        - float: distancia en mm, o -1 si algún robot no existe o no tiene pose.
        """
        if robotID1 not in self.robots or robotID2 not in self.robots:
            return -1

        x1, y1, _ = self.robots[robotID1].previousPose
        x2, y2, _ = self.robots[robotID2].previousPose

        if x1 == -1 or x2 == -1:
            return -1

        return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)


    def isCongregationComplete(self, threshold=100):
        """Dice si todos los seguidores están cerca del líder.

        Parámetros:
        - threshold (float): distancia máxima al líder, en mm.

        Retorna:
        - bool: True si hay congregación activa y todos están dentro del umbral.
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
    # CALIBRACIÓN POR ROBOT (gyro yawScale + encoder PPR, cámara como patrón)
    # =========================================================================

    def _calibOnMessage(self, message):
        """Anota los eventos del robot que se está calibrando.

        La llama readUdpConnection con cada mensaje de ese robot: guarda el giro real
        que midió la IMU, cuenta las maniobras completadas y marca si una se
        interrumpió.

        Parámetros:
        - message (str): mensaje del robot.
        """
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
        """Registra el ángulo acumulado y la posición del robot durante un tiempo.

        El ángulo se desenrolla desde 0 (sin saltos de 360 a 0), mirando la cámara
        cada CALIB_POLL_S.

        Parámetros:
        - robotID (str): ID del robot.
        - duration (float): duración de la ventana, en s.

        Retorna:
        - tuple: (muestras [(t, ángulo_acumulado, x, y)], ángulo acumulado, último
          ángulo leído), para poder seguir desenrollando en la ventana siguiente.
        """
        samples = []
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
            time.sleep(CALIB_POLL_S)
        return samples, accum, prevAngle


    def _calibManeuver(self, robotID, robotIP, instruction, timeout=60):
        """Mide una maniobra con la cámara.

        Toma una ventana de CALIB_REST_WINDOW_S con el robot quieto, manda la
        instrucción y sigue el movimiento, desenrollando el ángulo, hasta que el robot
        informa que terminó (con sus correcciones) y pasan CALIB_SETTLE_S sin eventos.
        Los extremos son promedios de ventanas quietas, así el temblor del ArUco se
        cancela. Falla si la maniobra se interrumpe, si el marcador se pierde más de
        CALIB_MARKER_LOST_S o si se pasa el tiempo.

        Parámetros:
        - robotID (str): ID del robot.
        - robotIP (str): IP del robot.
        - instruction (str): la maniobra (TURN|360, MOVE|500...).
        - timeout (float): tiempo máximo de la maniobra, en s.

        Retorna:
        - tuple: (giro_grados, x0, y0, x1, y1), o None si falló.
        """
        c = self._calib
        c['imuReals'] = []
        c['completions'] = 0
        c['aborted'] = False
        c['lastEvent'] = time.time()

        def windowMean(window):
            """Promedio de ángulo, x e y de una ventana de muestras."""
            n = len(window)
            return (sum(s[1] for s in window) / n,
                    sum(s[2] for s in window) / n,
                    sum(s[3] for s in window) / n)

        base, accum, prevAngle = self._calibSampleWindow(robotID, CALIB_REST_WINDOW_S)
        if not base:
            print('[Calib] Robot no visible al capturar baseline — abortando')
            return None
        a0, x0, y0 = windowMean(base)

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
            if now - lastSeen > CALIB_MARKER_LOST_S:
                print('[Calib] Marker perdido >3s — abortando')
                return None
            if now - t0 > timeout:
                print('[Calib] Timeout de maniobra — abortando')
                return None

            if (c['completions'] > 0 and c['completions'] >= len(c['imuReals'])
                    and now - c['lastEvent'] > CALIB_SETTLE_S and now - t0 > CALIB_MIN_MANEUVER_S):
                break
            time.sleep(CALIB_POLL_S)

        last = [s for s in samples if samples[-1][0] - s[0] <= CALIB_REST_WINDOW_S]
        a1, x1, y1 = windowMean(last)
        return (a1 - a0, x0, y0, x1, y1)


    def _calibReadPrevious(self, robotID, robotIP):
        """Lee el PPR y la escala del gyro que el robot tiene antes de calibrar.

        Pide GET_STATUS y espera hasta CALIB_STATUS_TIMEOUT_S a que llegue una
        respuesta nueva; readUdpConnection la guarda en robot.status, y el campo
        Cal trae los dos valores.

        Parámetros:
        - robotID (str): ID del robot.
        - robotIP (str): IP del robot.

        Retorna:
        - tuple: (ppr, yaw_scale), o None si el robot no contestó.
        """
        robot = self.robots[robotID]
        asked = time.time()
        self.sendInstruction(robotIP, ['GET_STATUS'], False)
        while time.time() - asked < CALIB_STATUS_TIMEOUT_S:
            if robot.statusStamp >= asked:
                m = re.search(r'ppr=([\d.]+),yaw_s=([\d.]+)',
                              robot.status.get('Cal', ''))
                return (float(m.group(1)), float(m.group(2))) if m else None
            time.sleep(CALIB_POLL_S)
        return None


    @runOnThread
    def startCalibration(self, robotID):
        """Calibra un robot usando la cámara como patrón (BASE.CALIBRATE|id).

        Corre en un hilo. Durante la rutina enmascara los tres sensores de obstáculo,
        porque una evasión la abortaría, y al final los reactiva.

        Fase 1, escala del gyro: con YAW_SCALE en 1, da CALIB_REPETITIONS vueltas de
        360 grados; la escala es el giro que midió la cámara sobre el que informó la
        IMU, y se guarda con NAV_CONFIG|YAW_SCALE|x|SAVE si cae entre YAW_SCALE_MIN y
        YAW_SCALE_MAX.

        Fase 2, pulsos por revolución: con el PPR nominal, avanza 500 mm
        CALIB_REPETITIONS veces (dando media vuelta entre avances para no salirse del
        área); el PPR es el nominal por lo pedido sobre lo medido, y se guarda con
        SETPPR|x|SAVE si cae en el mismo rango que acepta el firmware y no se aleja
        más de CALIB_MAX_PPR_CHANGE del que el robot ya tenía (si se aleja, imprime
        el comando para guardarlo a mano). El avance
        mínimo solo detecta que el robot no se movió o se perdió el marcador: no acota
        el PPR, porque un robot con PPR real alto avanza poco a propósito en esta fase.

        Antes de empezar lee los valores que el robot ya tiene. Si la rutina aborta,
        le devuelve los de la fase que no llegó a guardarse (la escala en 1 o el PPR
        nominal quedan solo en RAM, y el robot andaría con ellos hasta reiniciarse).
        Al terminar, bien o mal, apaga el modo debug que prendió.

        Parámetros:
        - robotID (str): ID del robot; tiene que estar a la vista y con el área
          despejada.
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
        previous = self._calibReadPrevious(robotID, robotIP)
        if previous is None:
            print(f'[Calib] Robot {robotID} no contestó GET_STATUS: sin sus valores '
                  f'actuales no se podrían restaurar si la rutina aborta — cancelada')
            return
        prevPPR, prevYawScale = previous
        nominalPPR = CALIB_NOMINAL_PPR
        minPPR, maxPPR = 100.0, 5000.0
        minCalibDistance = 100.0
        yawSaved = pprSaved = False
        self._calib = {'robotID': robotID, 'imuReals': [], 'completions': 0,
                       'aborted': False, 'lastEvent': time.time()}
        try:
            print(f'[Calib] === Calibrando robot {robotID} ({self.robots[robotID].name}) ===')
            print(f'[Calib] Valores actuales: PPR={prevPPR:.1f}, yaw_scale={prevYawScale:.4f}')
            self.sendInstruction(robotIP, ['CONFIG|DEBUG|1'], False)
            time.sleep(CALIB_SHORT_PAUSE_S)
            for s in ('L', 'R', 'C'):
                self.sendInstruction(robotIP, [f'SENSOR_MASK|{s}|1'], False)
            print('[Calib] Sensores IR desactivados durante la rutina')
            time.sleep(CALIB_PAUSE_S)

            self.sendInstruction(robotIP, ['NAV_CONFIG|YAW_SCALE|1.0'], False)
            time.sleep(CALIB_PAUSE_S)
            camTotal, imuTotal = 0.0, 0.0
            for n in range(CALIB_REPETITIONS):
                result = self._calibManeuver(robotID, robotIP, 'TURN|360')
                if result is None:
                    return
                deltaCam = result[0]
                deltaImu = sum(self._calib['imuReals'])
                if abs(deltaImu) < CALIB_MIN_IMU_TURN_DEG:
                    print(f'[Calib] IMU reportó {deltaImu:.1f}° (esperado ~360) — abortando')
                    return
                camTotal += deltaCam
                imuTotal += deltaImu
                print(f'[Calib] Giro {n+1}/3: cámara={deltaCam:+.1f}° IMU={deltaImu:+.1f}°')

            yawScale = camTotal / imuTotal
            if not YAW_SCALE_MIN <= yawScale <= YAW_SCALE_MAX:
                print(f'[Calib] yaw_scale={yawScale:.4f} fuera de rango [0.9,1.1] — abortando')
                return
            self.sendInstruction(robotIP, [f'NAV_CONFIG|YAW_SCALE|{yawScale:.4f}|SAVE'], False)
            yawSaved = True
            print(f'[Calib] yaw_scale={yawScale:.4f} guardado en flash')
            time.sleep(CALIB_PAUSE_S)

            self.sendInstruction(robotIP, [f'SETPPR|{nominalPPR:.0f}|TEMP'], False)
            time.sleep(CALIB_PAUSE_S)
            distances = []
            for n in range(CALIB_REPETITIONS):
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
                result = self._calibManeuver(robotID, robotIP, 'TURN|180')
                if result is None:
                    return

            measured = sum(distances) / len(distances)
            newPPR = nominalPPR * 500.0 / measured
            if not minPPR <= newPPR <= maxPPR:
                print(f'[Calib] PPR={newPPR:.1f} fuera de rango '
                      f'[{minPPR:.0f},{maxPPR:.0f}] — abortando')
                return
            if abs(newPPR / prevPPR - 1.0) > CALIB_MAX_PPR_CHANGE:
                print(f'[Calib] PPR={newPPR:.1f} se aleja más de '
                      f'{CALIB_MAX_PPR_CHANGE:.0%} del que tenía ({prevPPR:.1f}) — no se '
                      f'guarda. Revisar marker_size_mm contra el marcador montado. Si el '
                      f'valor es correcto (robot nuevo o motores cambiados): '
                      f'{robotID}.SETPPR|{newPPR:.1f}|SAVE')
                return
            self.sendInstruction(robotIP, [f'SETPPR|{newPPR:.1f}|SAVE'], False)
            pprSaved = True
            print(f'[Calib] PPR={newPPR:.1f} guardado en flash (medido {measured:.1f}mm/500mm)')
            print(f'[Calib] === Robot {robotID} calibrado: yaw_scale={yawScale:.4f}, PPR={newPPR:.1f} ===')
        finally:
            for s in ('L', 'R', 'C'):
                self.sendInstruction(robotIP, [f'SENSOR_MASK|{s}|0'], False)
            print('[Calib] Sensores IR reactivados (re-enviar SENSOR_MASK|L|1 si hace falta)')
            # Sin SAVE: lo de la flash no se tocó, solo hay que devolverle a la RAM
            # lo que la rutina cambió y no llegó a guardar.
            if not yawSaved:
                self.sendInstruction(robotIP, [f'NAV_CONFIG|YAW_SCALE|{prevYawScale:.4f}'], False)
                print(f'[Calib] yaw_scale restaurado a {prevYawScale:.4f}')
            if not pprSaved:
                self.sendInstruction(robotIP, [f'SETPPR|{prevPPR:.2f}|TEMP'], False)
                print(f'[Calib] PPR restaurado a {prevPPR:.2f}')
            self.sendInstruction(robotIP, ['CONFIG|DEBUG|0'], False)
            self._calib = None


    def _completer(self, texto, estado):
        """Autocompletado por TAB según la parte del comando que se está escribiendo.

        readline recibe la línea entera (sin delimitadores), así el punto y la barra
        no cortan el token. Sin punto completa destinos; con punto, verbos del destino;
        en los argumentos no completa, pero muestra la forma esperada.

        Parámetros:
        - texto (str): lo que se está completando.
        - estado (int): índice de la opción que pide readline.

        Retorna:
        - str: la opción, o None cuando no quedan más.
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
        """Activa el autocompletado por TAB y el historial de comandos.

        El historial se guarda en ~/.attabot_history, hasta HISTORY_LENGTH comandos,
        y sobrevive entre corridas.
        """
        self._histPath = os.path.join(os.path.expanduser('~'),
                                      '.attabot_history')
        try:
            readline.read_history_file(self._histPath)
        except (OSError, PermissionError):
            pass
        readline.set_history_length(HISTORY_LENGTH)
        readline.set_completer(self._completer)
        readline.set_completer_delims('')
        readline.parse_and_bind('tab: complete')


    @runOnThread
    def inputInstruction(self):
        """Lee comandos de la consola y los ejecuta (corre en un hilo).

        Gramática: DESTINO.VERBO|arg|arg
            BASE.<verbo>       lo ejecuta la Base (BASE.HELP los lista)
            <id>.<verbo>       se envía a ese robot     — 1.MOVE|500
            BROADCAST.<verbo>  se envía a todos         — BROADCAST.DISPERSE|600
            BREAK              termina la corrida

        HELP se acepta también sin prefijo. TAB autocompleta. Si se cierra la entrada
        estándar (la Base se lanzó sin consola) es como BREAK.
        """
        self._setupReadline()
        while True:
            try:
                instructionRaw = input('> ').strip()
            except EOFError:
                break
            if not instructionRaw:
                continue
            if instructionRaw == 'BREAK':
                break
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
        """Ejecuta un comando 'destino.instrucción', venga de la consola o de la GUI.

        Las dos comparten este método, así no hay dos despachadores que se
        desincronicen; solo cambia a dónde van los mensajes (log). Antes de mandar a
        un robot avisa si el destino cae fuera de la cámara o si el verbo no existe.
        Un ABORT_NAV a todos cancela además la misión en curso (BASE.BUSCAR).

        Parámetros:
        - robotId (str): destino: ID de robot, BROADCAST o BASE.
        - instruction (str): la instrucción.
        - log (callable): dónde mostrar los mensajes.
        """
        robotId, instruction = self._normalizeCommand(robotId, instruction, log)

        if robotId == 'BASE':
            self._dispatchBase(instruction, log)
            return

        instruction = self._conZona(instruction, log)
        if instruction is None:
            return
        if robotId == 'BROADCAST':
            self.warnIfOutsideFov(instruction)
            self._warnUnknownVerb(instruction, log)
            if self._mision and instruction.strip().upper() == 'ABORT_NAV':
                self._mision['cancelada'].set()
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
        """Avisa si el verbo no es un comando del firmware.

        El firmware descarta en SILENCIO lo que no entiende, y el robot parece colgado.
        Solo avisa y se envía igual, por si el firmware es más nuevo que la tabla.

        Parámetros:
        - instruction (str): la instrucción.
        - log (callable): dónde mostrar el aviso.
        """
        verbo = instruction.split('|')[0].strip().upper()
        if verbo and verbo not in _ROBOT_CMDS:
            log(f"Aviso: '{verbo}' no es un comando del firmware — se envía igual, "
                f"pero el robot lo va a descartar sin avisar. BASE.HELP los lista.")


    def _normalizeCommand(self, target, instruction, log):
        """Traduce las formas viejas verbo-primero a la gramática DESTINO.VERBO.

        'CALIBRATE.1' ponía el verbo donde ahora va el destino. Se acepta igual y avisa
        una vez por verbo.

        Parámetros:
        - target (str): lo que vino antes del punto.
        - instruction (str): lo que vino después.
        - log (callable): dónde mostrar el aviso.

        Retorna:
        - tuple: (destino, instrucción) en la forma canónica.
        """
        if target in self.robots or target not in _LEGACY_VERBS:
            return target, instruction

        args = '' if target == 'STATUS' else instruction.strip()
        canonico = target + ('|' + '|'.join(args.split()) if args else '')
        if target not in self._legacyWarned:
            self._legacyWarned.add(target)
            log(f"Aviso: '{target}.{instruction}' es la forma vieja — ahora se "
                f"escribe 'BASE.{canonico}'. Sigue andando por ahora.")
        return 'BASE', canonico


    def _dispatchBase(self, instruction, log):
        """Ejecuta un comando de la Base: HELP, STATUS, CALIBRATE, CONGREGATION,
        FORMATION, BUSCAR, AI, AI_OK, AI_NO u OCCLUDE.

        Parámetros:
        - instruction (str): 'VERBO|arg|arg'.
        - log (callable): dónde mostrar los mensajes.
        """
        parts = [p.strip() for p in instruction.split('|')]
        verbo, args = parts[0].upper(), [p for p in parts[1:] if p != '']

        def formato():
            """Muestra la forma correcta del verbo."""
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
            if len(args) < 2:
                return formato()
            self.startFormation(' '.join(args))

        elif verbo == 'BUSCAR':
            color = args[0].lower() if args else ''
            resto = args[1:]
            luego = 'detener'
            if resto and resto[0].lower() in ('detener', 'reunir'):
                luego, resto = resto[0].lower(), resto[1:]
            if len(resto) == 1 and self.quadrantZoneMm(resto[0]):
                zona = self.quadrantZoneMm(resto[0])
            else:
                try:
                    zona = tuple(float(v) for v in resto) if resto else self.searchZoneMm()
                except ValueError:
                    return formato()
            if color not in ('rojo', 'verde', 'azul') or len(zona) != 4:
                return formato()
            self._misionBuscar(color, luego, log, zona)

        elif verbo == 'DECIDIR':
            self._decidir(args, formato, log)

        elif verbo == 'AI':
            if not args:
                return formato()
            self._proponerAI(' '.join(args), log)

        elif verbo == 'AI_OK':
            if not self._aiPendiente:
                return log('No hay propuesta del agente pendiente. BASE.AI|<frase>')
            pendiente, self._aiPendiente = self._aiPendiente, []
            for destino, instruccion in pendiente:
                self.dispatch(destino, instruccion, log)

        elif verbo == 'AI_NO':
            if self._aiPendiente:
                self._aiPendiente = []
                log('[Agente] Propuesta descartada')

        elif verbo == 'OCCLUDE':
            if not self.simMode:
                return log('OCCLUDE solo existe en modo --sim')
            if not args:
                return formato()
            self.simVision.sendControl(f'OCCLUDE.{args[0]}')
            log(f'Cámara sim ocluida por {args[0]}s')

        else:
            log(f"BASE no conoce '{verbo}'. Probá BASE.HELP")


    def aiPendiente(self):
        """Devuelve la propuesta del agente que espera BASE.AI_OK (vacía si no hay).

        Retorna:
        - list: pares (destino, instrucción), una copia.
        """
        return list(self._aiPendiente)


    @runOnThread
    def _proponerAI(self, frase, log):
        """Le pide al modelo local el comando para una frase y lo deja pendiente
        (BASE.AI).

        Corre en un hilo porque la primera llamada tarda mientras carga el modelo, y
        desde la GUI congelaba la ventana. BASE.STATUS se ejecuta directo porque solo
        lee; todo lo que mueve robots espera BASE.AI_OK. El módulo del agente se
        importa acá para que la Base funcione sin Ollama.

        Parámetros:
        - frase (str): la orden en lenguaje natural.
        - log (callable): dónde mostrar los mensajes.
        """
        import agente
        ids = sorted(self.robots, key=lambda r: int(r) if r.isdigit() else r)
        poses = {}
        for rid in ids:
            x, y, ang = self.robots[rid].getPose()
            poses[rid] = None if x == -1 else (x, y, ang)
        log(f'[Agente] pensando: "{frase}"…')
        try:
            p = agente.proponer(frase, ids, poses, self.arenaMm())
        except ConnectionError as e:
            return log(f'[Agente] {e}')

        for aviso in p.avisos:
            log(f'[Agente] Aviso: {aviso}')
        if p.texto and not p.comandos:
            log(f'[Agente] (no propuso comando) {p.texto[:200]}')
        if not p.comandos:
            self._aiPendiente = []
            return log(f'[Agente] sin comando que enviar [{p.segundos:.1f}s]')

        if p.comandos == [('BASE', 'STATUS')]:
            return self._dispatchBase('STATUS', log)
        self._aiPendiente = p.comandos
        for destino, instruccion in p.comandos:
            log(f'[Agente] propuesta: {agente.describir(destino, instruccion)}   '
                f'[{destino}.{instruccion}]')
        log(f'[Agente] [{p.segundos:.1f}s] BASE.AI_OK para enviarla, o una nueva '
            f'BASE.AI|... para descartarla')


    @runOnThread
    def _decidir(self, args, formato, log):
        """BASE.DECIDIR: arranca DECIDE en todos los robots registrados.

        Con fraccionA reparte las opiniones iniciales: round(fraccionA * n) robots,
        elegidos al azar, empiezan con colorA y el resto con colorB. Sin ella cada
        robot sortea la suya. Las perillas (alcance, pérdida, tiempos) se fijan
        antes con BROADCAST.CP_CONFIG.

        Parámetros:
        - args (list): regla, colorA, colorB y opcionales fraccionA, segundos.
        - formato (callable): muestra la forma correcta.
        - log (callable): dónde mostrar los mensajes.
        """
        if len(args) < 3:
            return formato()
        regla, colorA, colorB = args[0].lower(), args[1].lower(), args[2].lower()
        if (regla not in ('dmvd', 'dmmd', 'dc') or colorA == colorB
                or {colorA, colorB} - {'rojo', 'verde', 'azul'}):
            return formato()
        try:
            fraccion = float(args[3]) if len(args) > 3 else None
            segundos = int(args[4]) if len(args) > 4 else None
        except ValueError:
            return formato()
        if fraccion is not None and not 0.0 <= fraccion <= 1.0:
            return formato()
        robots = [r for r in self.robots.values() if r.IP]
        if not robots:
            return log('[Decidir] No hay robots registrados')
        if fraccion is None:
            iniciales = ['azar'] * len(robots)
        else:
            nA = round(fraccion * len(robots))
            iniciales = [colorA] * nA + [colorB] * (len(robots) - nA)
            random.shuffle(iniciales)
        cola = f'|{segundos}' if segundos is not None else ''
        for robot, inicial in zip(robots, iniciales):
            self.sendInstruction(robot.IP,
                                 [f'DECIDE|{regla}|{colorA}|{colorB}|{inicial}{cola}'],
                                 True)
        reparto = ', '.join(f'{r.name}={i}' for r, i in zip(robots, iniciales))
        log(f'[Decidir] {regla.upper()} {colorA} contra {colorB}: {reparto}')


    def _misionBuscar(self, color, luego, log, zona):
        """Misión BUSCAR: todos buscan un color y, con luego='reunir', se juntan
        alrededor del primero que lo encuentre (corre en un hilo).

        La secuencia la decide la Base, no el modelo de lenguaje: el modelo elige la
        misión y sus argumentos, y de ahí en adelante todo es determinista. Manda
        SEARCH_OBJECT a todos y espera el primer OBJECT_FOUND, que le entrega
        readUdpConnection. Entonces manda ABORT_NAV a todos, porque el firmware solo
        detiene al que lo encontró y los demás seguirían los 10 minutos de patrulla.
        Con 'reunir' sigue con un MEET sobre el objeto y vigila hasta que todos estén
        dentro del anillo del firmware más MISION_HOLGURA_MM, o informa cómo quedaron
        si no llegan en MISION_REUNION_S. La cancela un ABORT_NAV a todos o una misión
        nueva. Los ABORT_NAV propios salen por sendInstructionBroadcast y no por
        dispatch, que los tomaría por un alto del operador.

        Parámetros:
        - color (str): rojo, verde o azul.
        - luego (str): 'detener' o 'reunir'.
        - log (callable): dónde mostrar los mensajes.
        - zona (tuple): (x0, y0, x1, y1) en mm, donde buscan.
        """
        if self._mision:
            self._mision['cancelada'].set()
        mision = {'hallazgo': threading.Event(), 'cancelada': threading.Event(),
                  'objeto': None}
        self._mision = mision
        try:
            x0, y0, x1, y1 = zona
            self._zonaVista = tuple(zona)
            self.sendInstructionBroadcast(
                [f'SEARCH_OBJECT|{color}|{x0:.0f}|{y0:.0f}|{x1:.0f}|{y1:.0f}'])
            log(f'[Misión] Todos buscan {color} en ({x0:.0f},{y0:.0f})-'
                f'({x1:.0f},{y1:.0f})'
                + (' y después se reúnen ahí' if luego == 'reunir' else ''))
            t0 = time.time()
            while not mision['hallazgo'].wait(MISION_POLL_S):
                if mision['cancelada'].is_set():
                    return log('[Misión] Cancelada')
                if time.time() - t0 > MISION_BUSQUEDA_S:
                    self.sendInstructionBroadcast(['ABORT_NAV'])
                    return log(f'[Misión] Nadie encontró {color} en '
                               f'{MISION_BUSQUEDA_S:.0f}s; robots detenidos')

            rid, ox, oy, _ = mision['objeto']
            self.sendInstructionBroadcast(['ABORT_NAV'])
            log(f'[Misión] El robot {rid} encontró {color} en ({ox:.0f}, {oy:.0f}) a los '
                f'{time.time() - t0:.0f}s; los demás se detienen')
            if luego != 'reunir':
                return

            ancho, alto = self.arenaMm()
            x, y = min(max(ox, 0.0), ancho), min(max(oy, 0.0), alto)
            time.sleep(MISION_PAUSA_S)
            n = len(self.robots)
            anillo = MEET_MIN_RADIUS_MM
            if n >= 2:
                anillo = max(anillo, MEET_SLOT_SPACING_MM / (2 * math.sin(math.pi / n)))
            self.sendInstructionBroadcast([f'MEET|{x:.0f}|{y:.0f}|{anillo:.0f}'])
            limite = anillo + MISION_HOLGURA_MM
            log(f'[Misión] Todos a reunirse en ({x:.0f}, {y:.0f})')

            t1 = time.time()
            while time.time() - t1 < MISION_REUNION_S:
                if mision['cancelada'].wait(MISION_POLL_S):
                    return log('[Misión] Cancelada')
                distancias = {}
                for r, robot in self.robots.items():
                    px, py, _ = robot.getPose()
                    distancias[r] = None if px == -1 else math.hypot(px - x, py - y)
                if all(d is not None and d <= limite for d in distancias.values()):
                    return log(f'[Misión] Reunidos alrededor del objeto {color} en '
                               f'{time.time() - t1:.0f}s')
            estado = ', '.join(f'{r}: ' + ('no visible' if d is None else f'{d:.0f}mm')
                               for r, d in sorted(distancias.items()))
            log(f'[Misión] A los {MISION_REUNION_S:.0f}s no están todos a menos de '
                f'{limite:.0f}mm del objeto ({estado})')
        finally:
            if self._mision is mision:
                self._mision = None


    def _printHelp(self, verbo, log):
        """Muestra la ayuda de comandos, desde el mismo vocabulario del
        autocompletado.

        Parámetros:
        - verbo (str): verbo del que mostrar la forma, o None para la lista completa.
        - log (callable): dónde mostrar la ayuda.
        """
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
    """Arranca la Base desde la línea de comandos.

    Uso:
        python AttaBot_Base.py                    # laboratorio (cámara + WiFi)
        python AttaBot_Base.py --sim              # visión y robots desde Webots
        python AttaBot_Base.py --sim --headless   # sin ventana de depuración
        python AttaBot_Base.py --sim --robots 2   # sin preguntar la cantidad

    En simulación la Base se inicia ANTES que Webots (ver configUdp). Las rutas
    del programa son relativas, así que primero se cambia al directorio del
    script: se puede lanzar desde cualquier lado sin desparramar los logs.
    """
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