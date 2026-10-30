#!/usr/bin/env python3
"""
ir_check.py — Banco de prueba EN VIVO de los sensores IR de un AttaBot.

Complementa a `analyze_logs.py --ir` (que es post-hoc sobre logs). Esta
herramienta habla UDP directo con el robot y muestra el estado L/C/R en tiempo
real, para que puedas mover la mano / poner una caja frente a cada sensor y ver
al instante cuál dispara. Sirve para:
  - VERIFICAR que cada canal responde (no está muerto ni desalineado),
  - DETECTAR fantasmas (dispara sin nada enfrente → reflejo del chasis),
  - RECOMENDAR / aplicar SENSOR_MASK por canal.

Usa los comandos del firmware —
  GET_STATUS   → responde  ...|Sensors:L?-C?-R?|Prox:N|Thr:N|Mask:L?-C?-R?|...
                 (Prox/Thr/Mask sólo en firmware ≥ 07/2026; `Prox` = lectura CRUDA
                  0..255 del APDS9960 central, la que se compara contra el umbral)
  SENSOR_MASK|L/C/R|0/1        → des/enmascara un canal (1 = ignorar).
  SENSOR_THRESHOLD|C|N[|SAVE]  → umbral del central (SAVE lo persiste en NVS).
  COLOR_READ                   → responde  COLOR: R=n G=n B=n C=n  (RGBC crudo
                                 del APDS9960, para calibrar MatchColor).

IMPORTANTE — la base debe estar CERRADA:
  El robot responde siempre a  Base-IP:6060, así que este tool toma el puerto
  6060. Si la base sigue corriendo, cerrala (BREAK) antes de usar ir_check.

Canales:  IZQ = L (IR izq, pin 33) · CEN = C (APDS9960) · DER = R (IR der, pin 27)
Los laterales IZQ/DER son módulos HW-488 con DOS potenciómetros ajustables; el
central es el APDS9960 (no tiene pot — su umbral es software).

Uso:
  python3 Base/ir_check.py --ip 192.168.1.101          # calibración guiada (1 robot)
  python3 Base/ir_check.py --ip 192.168.1.101 --monitor # lectura L/C/R en vivo
  python3 Base/ir_check.py --ip 192.168.1.101 --pot R   # tunear los pots del HW-488 derecho
  python3 Base/ir_check.py --ip 192.168.1.101 --pot C --apply  # umbral del central (guiado)
  python3 Base/ir_check.py --ip 192.168.1.101 --thr 25 --save  # fijar umbral a mano
  python3 Base/ir_check.py --ip 192.168.1.101 --color   # calibrar COLOR (rojo vs azul)
  python3 Base/ir_check.py --ip 192.168.1.101 --color rojo,verde,azul --samples 50
  python3 Base/ir_check.py --serial /dev/ttyUSB0 --wb  # balance de blancos por USB
  python3 Base/ir_check.py --serial /dev/ttyUSB0 --color rojo,verde,azul  # color sin red
  python3 Base/ir_check.py                              # descubre por broadcast y usa el 1º
  python3 Base/ir_check.py --monitor --all             # monitor de todos los que respondan
"""
import argparse
import json
import os
import platform
import re
import socket
import sys
import time
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(os.path.dirname(HERE), 'configSystem.json')

# Canal → (letra de máscara, etiqueta) — mismo mapeo que analyze_logs.py
CHANNELS = [('L', 'IZQ'), ('C', 'CEN'), ('R', 'DER')]
SENS_RE = re.compile(r'Sensors:L(\d)-C(\d)-R(\d)')
ID_RE = re.compile(r'ID:([^|]+)')
EVAD_RE = re.compile(r'Evading:(\d)')
# Firmware nuevo (SENSOR_THRESHOLD): proximidad cruda del APDS, umbral y máscaras
PROX_RE = re.compile(r'Prox:(-?\d+)')
THR_RE = re.compile(r'Thr:(\d+)')
MASK_RE = re.compile(r'Mask:L(\d)-C(\d)-R(\d)')
# Respuesta de COLOR_READ (comandos.ino) — lectura RGBC cruda del APDS9960.
COLOR_RE = re.compile(r'COLOR: R=(\d+) G=(\d+) B=(\d+) C=(\d+)')
# Si el robot tiene balance de blancos (COLOR_WB), la respuesta agrega los
# canales ya divididos por lo que ese sensor lee sobre el patrón neutro.
NORM_RE = re.compile(r'norm=([\d.]+)/([\d.]+)/([\d.]+)')
# COLOR_READ también dice a qué proximidad se midió (firmware ≥ 2026-09-28).
# Por serie es la única fuente: sin WiFi el robot no refresca el Prox de GET_STATUS.
COLOR_PROX_RE = re.compile(r'prox=(\d+)')

# Proximidad a la que el firmware se detiene a leer color (searchProxNear en
# AttaBot.ino). Calibrar a otra distancia mide una lectura que el robot nunca va
# a tomar, así que el modo --color guía hasta este valor antes de muestrear.
SEARCH_PROX_NEAR = 180
# k de MatchColor() (motores.ino): `rn > gn * k && rn > bn * k`. Es el default
# del firmware; --color lo reemplaza por el que el robot reporta con COLOR_K.
FW_COLOR_K = 1.5
COLOR_K_RE = re.compile(r'COLOR_K: ([\d.]+)')
# Guard de MatchColor(): con el canal claro por debajo de esto la proporción
# entre canales no significa nada y la lectura se descarta.
FW_CLEAR_MIN = 10


def load_net():
    """broadcast_ip, port, interface desde configSystem.json."""
    try:
        u = json.load(open(CONFIG))['udp_communication']
        return u.get('broadcast_ip', '255.255.255.255'), int(u.get('port', 6060)), \
            u.get('network_interface')
    except Exception as e:
        print(f'Aviso: No pude leer {CONFIG} ({e}); usando defaults.')
        return '255.255.255.255', 6060, None


def make_socket(port, interface):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if platform.system() == 'Linux':
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except (AttributeError, OSError):
            pass
        if interface:
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE,
                             interface.encode())
            except (PermissionError, OSError):
                pass  # requiere root; seguimos igual
    try:
        s.bind(('', port))
    except OSError as e:
        sys.exit(f'Error: No pude tomar el puerto {port} ({e}).\n'
                 f'  ¿La base sigue corriendo? Cerrala (escribí BREAK) y reintentá.')
    s.settimeout(0.25)
    return s


class SerialLink:
    """El robot por USB con la interfaz del socket UDP (sendto/recvfrom).

    Para calibrar con el robot fuera de la red: el firmware manda a su
    despachador lo que llega por la consola serie y repite la respuesta ahí.
    Cada línea que imprime el robot es un "datagrama"; las trazas de debug que
    no matchean ninguna regex se ignoran solas."""

    def __init__(self, port):
        import serial  # pyserial: solo hace falta en este modo
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate = port, 115200
        # Sin tocar DTR/RTS: con ellos el auto-reset del ESP32 reinicia el robot.
        self.ser.dtr = self.ser.rts = False
        try:
            self.ser.open()
        except serial.SerialException as e:
            sys.exit(f'Error: No pude abrir {port} ({e}).')
        self.timeout = 0.25

    def settimeout(self, t):
        self.timeout = t

    def sendto(self, data, _addr):
        self.ser.write(data.rstrip(b'\n') + b'\n')

    def recvfrom(self, _n):
        self.ser.timeout = self.timeout
        line = self.ser.readline()
        if not line:
            raise socket.timeout()
        return line.strip(), ('serie', 0)

    def recv(self, n):
        return self.recvfrom(n)[0]


def parse_status(msg):
    """'STATUS|...|Sensors:L1-C0-R1|Prox:37|Thr:2|Mask:L0-C0-R1|...' → dict o None.

    `prox`/`thr`/`mask` son None si el robot corre firmware viejo (sin esos campos)."""
    m = SENS_RE.search(msg)
    if not m:
        return None
    rid = ID_RE.search(msg)
    ev = EVAD_RE.search(msg)
    prox, thr, mask = PROX_RE.search(msg), THR_RE.search(msg), MASK_RE.search(msg)
    return {
        'id': rid.group(1).strip() if rid else '?',
        'sens': {'L': m.group(1) == '1', 'C': m.group(2) == '1', 'R': m.group(3) == '1'},
        'evade': bool(ev and ev.group(1) == '1'),
        'prox': int(prox.group(1)) if prox else None,
        'thr': int(thr.group(1)) if thr else None,
        'mask': ({'L': mask.group(1) == '1', 'C': mask.group(2) == '1',
                  'R': mask.group(3) == '1'} if mask else None),
    }


def send(sock, target, port, msg):
    sock.sendto(msg.encode(), (target, port))


def drain(sock):
    """Vacía el buffer de recepción (respuestas viejas)."""
    sock.settimeout(0.01)
    try:
        while True:
            sock.recv(2048)
    except socket.timeout:
        pass
    finally:
        sock.settimeout(0.25)


def register(sock, target, port, bcast):
    """CONFIG|START para que el robot nos guarde como Base y responda a este tool."""
    found = {}  # ip → id (por CONFIG|RECEIVED / primer STATUS)
    for _ in range(4):
        send(sock, target, port, f'CONFIG|START|{bcast}')
        send(sock, target, port, 'GET_STATUS')
        t0 = time.time()
        while time.time() - t0 < 0.5:
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                break
            msg = data.decode(errors='replace')
            st = parse_status(msg)
            if st:
                found[addr[0]] = st['id']
            elif 'CONFIG|RECEIVED' in msg:
                found.setdefault(addr[0], '?')
        if found and target != bcast:
            break
    return found


def set_masks(sock, target, port, values):
    """values: dict letra→0/1. Envía y da tiempo a que el robot aplique."""
    for letter, val in values.items():
        send(sock, target, port, f'SENSOR_MASK|{letter}|{val}')
        time.sleep(0.05)


def sample(sock, target, port, seconds):
    """Sondea GET_STATUS durante `seconds`; devuelve por-ip:
       {ip: {'id':.., 'n':N, 'L':active_count, 'C':.., 'R':.., 'evade':cnt,
             'prox':[lecturas crudas del APDS]}}."""
    acc = {}
    t0 = time.time()
    last_poll = 0.0
    while time.time() - t0 < seconds:
        now = time.time()
        if now - last_poll >= 0.15:
            send(sock, target, port, 'GET_STATUS')
            last_poll = now
        try:
            data, addr = sock.recvfrom(2048)
        except socket.timeout:
            continue
        st = parse_status(data.decode(errors='replace'))
        if not st:
            continue
        a = acc.setdefault(addr[0], {'id': st['id'], 'n': 0, 'L': 0, 'C': 0, 'R': 0,
                                     'evade': 0, 'prox': []})
        a['n'] += 1
        a['id'] = st['id']
        for letter in ('L', 'C', 'R'):
            if st['sens'][letter]:
                a[letter] += 1
        if st['evade']:
            a['evade'] += 1
        if st['prox'] is not None:
            a['prox'].append(st['prox'])
    return acc


# ── Modo monitor: lectura en vivo ────────────────────────────────────────────
def monitor(sock, target, port, interval, show_all):
    print('\nMonitor IR en vivo — mové la mano/caja frente a cada sensor. Ctrl-C para salir.\n')
    counts = {}  # ip → dict de conteos acumulados
    try:
        last_poll = 0.0
        while True:
            now = time.time()
            if now - last_poll >= interval:
                send(sock, target, port, 'GET_STATUS')
                last_poll = now
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            st = parse_status(data.decode(errors='replace'))
            if not st:
                continue
            c = counts.setdefault(addr[0], {'id': st['id'], 'n': 0, 'L': 0, 'C': 0,
                                            'R': 0, 'prox': None})
            c['id'] = st['id']
            c['n'] += 1
            c['prox'] = st['prox']
            for letter in ('L', 'C', 'R'):
                if st['sens'][letter]:
                    c[letter] += 1
            ips = sorted(counts) if show_all else [addr[0]]
            line = '  '.join(_fmt_live(ip, counts[ip],
                                       st['sens'] if ip == addr[0] else None, st['evade'])
                              for ip in ips)
            print('\r' + line + '   ', end='', flush=True)
    except KeyboardInterrupt:
        print('\n')
        _summary_counts(counts)


def _fmt_live(ip, c, sens, evad):
    boxes = ''
    for letter, tag in CHANNELS:
        on = sens[letter] if sens else (c[letter] > 0)
        boxes += f'{tag}[{"█" if on else " "}] '
        if letter == 'C' and c.get('prox') is not None:
            boxes += f'prox={c["prox"]:3d} '
    ev = ' EVADE' if evad else ''
    return f'{c["id"]}({ip.split(".")[-1]}) {boxes}{ev}'


def _summary_counts(counts):
    print('Resumen (fracción de muestras activa por canal):')
    for ip in sorted(counts):
        c = counts[ip]
        n = max(c['n'], 1)
        parts = '  '.join(f'{tag}={c[l] / n * 100:4.0f}%' for l, tag in CHANNELS)
        print(f'  {c["id"]} ({ip}): {parts}   (n={c["n"]})')


# ── Modo calibración guiada ──────────────────────────────────────────────────
def _countdown(prompt, secs):
    """Reemplaza a input(): imprime la consigna y hace una cuenta regresiva.
    Evita depender del ENTER (la terminal de VS Code no siempre traduce CR→LF)."""
    print(prompt)
    for k in range(int(secs), 0, -1):
        print(f'  … empieza en {k}s ', end='\r', flush=True)
        time.sleep(1)
    print('  … ¡muestreando!            ')


def guided(sock, target, port, libre_s, obst_s, countdown, apply):
    print('\n═══ Calibración guiada de IR ═══')
    print('Se prueba UN robot. Todos los canales se des-enmascaran primero (lectura cruda).')
    print(f'(auto-avanza con cuenta regresiva de {countdown:.0f}s; sin ENTER)\n')
    set_masks(sock, target, port, {'L': 0, 'C': 0, 'R': 0})
    drain(sock)

    # Paso 1 — LIBRE: nada enfrente → cualquier canal activo es FANTASMA
    _countdown('PASO 1/4 · LIBRE — despejá TODO el frente del robot.', countdown)
    print(f'  muestreando {libre_s:.0f}s…')
    libre = sample(sock, target, port, libre_s)
    if not libre:
        sys.exit('Error: Sin respuesta del robot. ¿IP correcta? ¿base cerrada? ¿robot encendido/en WiFi?')
    ip = _pick_ip(libre, target)
    a = libre[ip]
    n = max(a['n'], 1)
    phantom_frac = {l: a[l] / n for l, _ in CHANNELS}
    print(f'  robot {a["id"]} ({ip}), n={a["n"]} muestras:')
    for l, tag in CHANNELS:
        f = phantom_frac[l]
        flag = '  ← FANTASMA' if f > 0.2 else ''
        print(f'    {tag}: {f * 100:4.0f}% activo{flag}')

    # Pasos 2-4 — obstáculo frente a cada canal → debe activarse
    responds = {}
    for l, tag in CHANNELS:
        _countdown(f'\nPASO · {tag} — poné una caja/mano a ~10cm frente al sensor {tag}.',
                   countdown)
        print(f'  muestreando {obst_s:.0f}s…')
        drain(sock)
        s = sample(sock, target, port, obst_s)
        aa = s.get(ip, {'n': 0, l: 0})
        nn = max(aa['n'], 1)
        frac = aa.get(l, 0) / nn
        responds[l] = frac
        status = 'OK responde' if frac > 0.5 else (
            'INTERMITENTE' if frac > 0.2 else 'NO RESPONDE (muerto/desalineado)')
        print(f'    {tag}: {frac * 100:4.0f}% activo con obstáculo → {status}')
        # cross-talk informativo
        others = [f'{t}={aa.get(x, 0) / nn * 100:.0f}%' for x, t in CHANNELS if x != l]
        print(f'    (otros canales: {"  ".join(others)})')

    _report(phantom_frac, responds, sock, target, port, apply)


def _pick_ip(acc, target):
    if target in acc:
        return target
    return sorted(acc, key=lambda ip: -acc[ip]['n'])[0]


def _report(phantom_frac, responds, sock, target, port, apply):
    print('\n═══ Diagnóstico ═══')
    masks = {}
    for l, tag in CHANNELS:
        ph = phantom_frac[l] > 0.2
        resp = responds.get(l, 0)
        if ph and resp > 0.5:
            verdict = 'FANTASMA + responde → enmascarar (pierde ese lado en evasión)'
            masks[l] = 1
        elif ph:
            verdict = 'FANTASMA (y no confirmó obstáculo) → enmascarar'
            masks[l] = 1
        elif resp > 0.5:
            verdict = 'OK — limpio y responde'
        elif resp > 0.2:
            verdict = 'INTERMITENTE — revisá alineación/umbral'
        else:
            verdict = 'MUERTO/DESALINEADO — revisá cableado o pin (máscara no ayuda)'
        print(f'  {tag} ({l}): {verdict}')

    if masks:
        print('\nRecomendación de máscaras (fantasmas):')
        print('  En la consola de la base, por robot <id>:  ' +
              '  '.join(f'<id>.SENSOR_MASK|{l}|1' for l in masks))
        if apply:
            set_masks(sock, target, port, masks)
            time.sleep(0.2)
            drain(sock)
            chk = sample(sock, target, port, 1.0)
            ip = _pick_ip(chk, target) if chk else None
            if ip:
                a = chk[ip]
                nn = max(a['n'], 1)
                left = [tag for l, tag in CHANNELS if l in masks and a[l] / nn > 0.2]
                print('  Máscaras aplicadas.' +
                      (f' Aviso: Aún activo: {left}' if left else ' Fantasmas silenciados.'))
            print('  Nota: las máscaras viven en RAM del robot — si lo reiniciás/apagás se pierden;'
                  ' re-enviá desde la base tras un power-cycle.')
        else:
            print('  (corré con --apply para que ir_check las mande ahora mismo)')
    else:
        print('\nSin fantasmas: no hace falta enmascarar. Los IR están limpios.')


# ── Modo calibración de potenciómetros (HW-488) ──────────────────────────────
def _letter(channel):
    """'IZQ'/'l'/'C'… → 'L'/'C'/'R' (sale con error si no es un canal válido)."""
    letter = {'IZQ': 'L', 'CEN': 'C', 'DER': 'R'}.get(channel.upper(), channel.upper())
    if letter not in ('L', 'C', 'R'):
        sys.exit(f'Canal inválido: {channel} (usá L/C/R o IZQ/CEN/DER)')
    return letter


def _pct(values, q):
    """Percentil q (0..1) sin numpy."""
    if not values:
        return None
    s = sorted(values)
    return s[min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))]


def _sample_prox(sock, target, port, seconds, label):
    """Muestrea la proximidad CRUDA del APDS mostrando barra en vivo.
    Devuelve la lista de lecturas (vacía si el firmware no reporta Prox)."""
    vals = []
    t0 = last_poll = 0.0
    t0 = time.time()
    while time.time() - t0 < seconds:
        now = time.time()
        if now - last_poll >= 0.1:
            send(sock, target, port, 'GET_STATUS')
            last_poll = now
        try:
            data, _ = sock.recvfrom(2048)
        except socket.timeout:
            continue
        st = parse_status(data.decode(errors='replace'))
        if not st or st['prox'] is None:
            continue
        vals.append(st['prox'])
        n = int(st['prox'] * 24 / 255)
        print(f'\r  {label} prox={st["prox"]:3d} [{"#" * n}{" " * (24 - n)}] '
              f'(n={len(vals)})', end='', flush=True)
    print()
    return vals


def central_calibrate(sock, target, port, libre_s, obst_s, countdown, apply):
    """Calibración guiada del APDS9960 central: mide el piso de ruido con el
    frente libre y el nivel a la distancia de disparo deseada, y recomienda el
    umbral (firmware: centralDistance > umbral). Requiere firmware con Prox:."""
    print('\n═══ Calibración del IR CENTRAL (APDS9960) ═══')
    print('El central NO tiene potenciómetros: su umbral es software.')
    set_masks(sock, target, port, {'C': 0})
    drain(sock)

    _countdown('PASO 1/2 · LIBRE — despejá TODO el frente del robot.', countdown)
    libre = _sample_prox(sock, target, port, libre_s, 'LIBRE ')
    if not libre:
        sys.exit('Error: El robot no reporta «Prox:» — tiene firmware viejo.\n'
                 '  Flasheá (OTA) el AttaBot.ino actual y reintentá.')

    _countdown('\nPASO 2/2 · OBSTÁCULO — poné la caja a la distancia a la que '
               'QUERÉS que dispare\n  (medila con regla; ej. 15cm).', countdown)
    obst = _sample_prox(sock, target, port, obst_s, 'OBST  ')

    noise_hi = _pct(libre, 0.95)
    obst_lo = _pct(obst, 0.05)
    print(f'\n  LIBRE:    máx={max(libre)}  p95={noise_hi}  mediana={_pct(libre, 0.5)}')
    if obst:
        print(f'  OBSTÁCULO: mín={min(obst)}  p05={obst_lo}  mediana={_pct(obst, 0.5)}')

    if not obst or obst_lo is None:
        print('\nAviso: Sin lecturas con obstáculo — no puedo recomendar umbral.')
        return
    if obst_lo <= noise_hi + 2:
        print(f'\nAviso: Los rangos se SOLAPAN (ruido≈{noise_hi}, obstáculo≈{obst_lo}): a esa '
              'distancia\n  el APDS no distingue. Acercá el objetivo de disparo o usá '
              'objetos más reflectivos.')
        return
    rec = int((noise_hi + obst_lo) / 2)
    print(f'\n  → Umbral recomendado: {rec}   (ruido {noise_hi} · disparo {obst_lo})')
    print(f'    Firmware: centralDistance > {rec}. Hoy el default es 2 (hiper-sensible:'
          '\n    dispara de lejos y confunde robots con obstáculos).')
    print(f'  Aplicar a mano desde la consola de la base: '
          f'<id>.SENSOR_THRESHOLD|C|{rec}|SAVE')
    if apply:
        send(sock, target, port, f'SENSOR_THRESHOLD|C|{rec}|SAVE')
        time.sleep(0.3)
        drain(sock)
        chk = sample(sock, target, port, 1.0)
        ip = _pick_ip(chk, target) if chk else None
        print(f'  Enviado SENSOR_THRESHOLD|C|{rec}|SAVE (persiste en NVS).')
        if ip and chk[ip]['n']:
            print(f'    Verificación: C activo {chk[ip]["C"] / chk[ip]["n"] * 100:.0f}% '
                  'del tiempo con el frente como esté ahora.')


def pot_calibrate(sock, target, port, channel):
    """Tuneo en vivo de UN canal mientras girás los pots del HW-488.
    Muestra el estado del OUT (DETECTA/libre) a ~10Hz y avisa si titila
    (chatter = pot en el filo del umbral). Robot alimentado y en WiFi;
    el sensor puede estar desarmado con tal de que siga cableado al ESP32."""
    letter = _letter(channel)
    tag = {'L': 'IZQ', 'C': 'CEN', 'R': 'DER'}[letter]
    set_masks(sock, target, port, {letter: 0})   # des-enmascarar → lectura cruda
    drain(sock)

    print(f'\n═══ Calibración de pots · canal {tag} ({letter}) ═══')
    print('Módulo HW-488 (2 pots). OUT es activo-BAJO: LOW = detecta.\n'
          '  • Un pot ajusta DISTANCIA/sensibilidad (el que corre el punto de disparo).\n'
          '  • El otro ajusta UMBRAL/frecuencia fino (estabilidad).\n'
          '  (los clones varían — identificá cuál es cuál mirando el feedback en vivo).\n'
          'Procedimiento:\n'
          '  1. Frente DESPEJADO → debe quedar «libre». Si dispara solo, bajá sensibilidad.\n'
          '  2. Poné un objeto a la distancia deseada (regla, ej. 15cm) y girá el pot de\n'
          '     distancia hasta que JUSTO pase a «detecta».\n'
          '  3. Sacá el objeto → debe volver a «libre» SIN titilar. Si titila, afiná el 2º pot.\n'
          '  4. Verificá acercando/alejando. Ctrl-C para salir.\n')

    flips = deque()          # timestamps de cambios de estado (ventana 2s)
    last = None
    det = tot = 0
    last_poll = 0.0
    try:
        while True:
            now = time.time()
            if now - last_poll >= 0.1:
                send(sock, target, port, 'GET_STATUS')
                last_poll = now
            try:
                data, _ = sock.recvfrom(2048)
            except socket.timeout:
                continue
            st = parse_status(data.decode(errors='replace'))
            if not st:
                continue
            state = st['sens'][letter]
            tot += 1
            det += 1 if state else 0
            if last is not None and state != last:
                flips.append(now)
            last = state
            while flips and now - flips[0] > 2.0:
                flips.popleft()
            bar = '██████████' if state else '░░░░░░░░░░'
            lbl = 'DETECTA (LOW) ' if state else 'libre   (HIGH)'
            stab = f'Aviso: TITILA ({len(flips)}/2s)' if len(flips) >= 4 else 'estable       '
            print(f'\r  {tag} {bar} {lbl}  {stab}', end='', flush=True)
    except KeyboardInterrupt:
        print('\n')
        print(f'Resumen {tag}: {det / max(tot, 1) * 100:.0f}% del tiempo DETECTA '
              f'(n={tot}). Ideal: ~0% con frente libre, salto limpio al acercar.')


# ── Modo calibración de COLOR (APDS9960 → SEARCH_OBJECT / percepción colectiva) ─
def _match_color(target, r, g, b, c, k=None):
    """Réplica de MatchColor() (motores.ino) para correr las lecturas medidas
    contra la regla REAL del firmware sin tener que flashear ni adivinar.

    r, g, b tienen que llegar YA divididos por el balance de blancos si el robot
    lo tiene (ver _normalizar): el firmware compara los canales normalizados, y
    comparar los crudos daba otra matriz de confusión que la del robot. Compara
    en float, como el firmware desde que existe COLOR_WB."""
    if k is None:
        k = FW_COLOR_K
    if c < FW_CLEAR_MIN:
        return False
    own, others = _channels(target, r, g, b)
    if own is None:
        return False
    return all(own > o * k for o in others)


def _balance_blancos(observados):
    """Divisores de COLOR_WB del robot, reconstruidos de sus propias lecturas.

    COLOR_READ no informa los divisores, sino crudo y normalizado; el cociente
    los devuelve. La mediana absorbe el redondeo a 2 decimales de 'norm='.
    None si el robot no tiene balance de blancos (el firmware compara crudo)."""
    if not observados:
        return None
    return tuple(_pct([o[i] for o in observados], 0.5) for i in range(3))


def _normalizar(v, wb):
    """(r, g, b) como los ve MatchColor: divididos por el balance, o crudos."""
    r, g, b = v[:3]
    if not wb:
        return float(r), float(g), float(b)
    return r / wb[0], g / wb[1], b / wb[2]


def _channels(target, r, g, b):
    """(canal propio, otros dos) para el color pedido, o (None, ()) si no existe."""
    return {'rojo': (r, (g, b)),
            'verde': (g, (r, b)),
            'azul': (b, (r, g))}.get(target, (None, ()))


def _discriminant(target, r, g, b):
    """El k más grande con el que esta lectura todavía se clasificaría como
    `target`. Comparable directo contra el 1.5 del firmware: si da 3.2, la
    lectura pasa con holgura; si da 1.1, el firmware la rechaza."""
    own, others = _channels(target, r, g, b)
    worst = max(others) if others else 0
    if own is None:
        return 0.0
    return own / worst if worst else float('inf')


def _position_with_prox(sock, target, port, prompt, secs):
    """Cuenta regresiva mostrando la proximidad EN VIVO.

    A diferencia de _countdown, acá la distancia es parte de la medición: el
    firmware solo lee color con readProximity() >= SEARCH_PROX_NEAR, así que
    conviene ver el número mientras se acomoda el objeto."""
    print(prompt)
    prox = None
    t0 = time.time()
    last_poll = 0.0
    while time.time() - t0 < secs:
        now = time.time()
        if now - last_poll >= 0.1:
            send(sock, target, port,
                 'COLOR_READ' if isinstance(sock, SerialLink) else 'GET_STATUS')
            last_poll = now
        try:
            data, _ = sock.recvfrom(2048)
        except socket.timeout:
            continue
        msg = data.decode(errors='replace')
        st = parse_status(msg)
        cp = COLOR_PROX_RE.search(msg) if COLOR_RE.search(msg) else None
        if st and st['prox'] is not None:
            prox = st['prox']
        elif cp:
            prox = int(cp.group(1))
        ptxt = str(prox) if prox is not None else '?'
        marca = 'en rango' if (prox or 0) >= SEARCH_PROX_NEAR else '… acercá  '
        left = secs - (time.time() - t0)
        print(f'\r  prox={ptxt:>4} (objetivo ≥{SEARCH_PROX_NEAR}) {marca}  '
              f'empieza en {left:3.0f}s', end='', flush=True)
    print('\n  … muestreando')
    return prox


def _sample_color(sock, target, port, n, label, wb_obs=None):
    """Dispara COLOR_READ hasta juntar n lecturas RGBC.

    Request/response en vez de sondeo libre como _sample_prox: HandleColorRead
    bloquea hasta 300ms esperando colorDataReady, así que mandar más rápido no
    produce más datos. Devuelve None si el robot dice que no tiene el sensor.
    Si la respuesta trae 'norm=', agrega a wb_obs los divisores que implica."""
    vals = []
    deadline = time.time() + n * 1.5 + 5
    while len(vals) < n and time.time() < deadline:
        send(sock, target, port, 'COLOR_READ')
        t1 = time.time()
        while time.time() - t1 < 1.0:
            try:
                data, _ = sock.recvfrom(2048)
            except socket.timeout:
                continue
            msg = data.decode(errors='replace')
            if 'COLOR_READ: APDS9960 no disponible' in msg:
                print()
                return None
            m = COLOR_RE.search(msg)
            if m:
                vals.append(tuple(int(g) for g in m.groups()))
                nm = NORM_RE.search(msg)
                if nm is not None and wb_obs is not None:
                    crudo = vals[-1][:3]
                    norm = [float(x) for x in nm.groups()]
                    if all(norm):
                        wb_obs.append(tuple(c / n for c, n in zip(crudo, norm)))
                break
        if vals:
            r, g, b, c = vals[-1]
            print(f'\r  {label} R={r:5d} G={g:5d} B={b:5d} C={c:5d}  '
                  f'(n={len(vals)}/{n})', end='', flush=True)
    print()
    return vals


def _leer_k_del_robot(sock, target, port):
    """El informe tiene que juzgar con el k que el robot usa DE VERDAD."""
    global FW_COLOR_K
    send(sock, target, port, 'COLOR_K')
    t0 = time.time()
    while time.time() - t0 < 1.5:
        try:
            m = COLOR_K_RE.search(sock.recvfrom(2048)[0].decode(errors='replace'))
        except socket.timeout:
            continue
        if m:
            FW_COLOR_K = float(m.group(1))
            print(f'k del robot: {FW_COLOR_K:.2f}')
            return
    print(f'Aviso: El robot no contestó COLOR_K (¿firmware viejo?): uso k={FW_COLOR_K}.')


def color_calibrate(sock, target, port, classes, samples, countdown, robot=None):
    """Mide RGBC por clase de objeto y evalúa si MatchColor() los separa.

    El objetivo NO es solo ver números: es correr las lecturas reales contra la
    regla del firmware y sacar la matriz de confusión. Los umbrales de
    MatchColor son "de primera pasada" por su propio comentario, y la luz
    despareja de la arena se confundiría con heterogeneidad entre robots."""
    print('\n═══ Calibración de color (APDS9960) ═══')
    print('Se mide UN robot. El color solo es confiable a la MISMA distancia a la')
    print(f'que el robot se detiene a leer (prox ≥ {SEARCH_PROX_NEAR}); la cuenta')
    print('regresiva muestra la proximidad en vivo para acomodar el objeto ahí.')
    print(f'Clases: {", ".join(classes)} + FONDO (lo que ve sin objeto).\n')
    set_masks(sock, target, port, {'C': 0})
    drain(sock)
    _leer_k_del_robot(sock, target, port)

    data = {}
    proxs = {}
    wb_obs = []
    for name in classes:
        # A otra distancia cambia el TONO, no solo el brillo (la hoja blanca
        # daba 16% más azul a prox 95 que pegada): no se muestrea hasta que
        # el objeto esté donde el robot lee de verdad.
        prox = _position_with_prox(
            sock, target, port,
            f'\nPASO · {name.upper()} — poné el objeto {name} PEGADO al sensor (~1 cm).',
            countdown)
        while (prox or 0) < SEARCH_PROX_NEAR:
            prox = _position_with_prox(
                sock, target, port,
                f'  Aviso: prox={prox}: más cerca, hasta «en rango».', countdown)
        proxs[name] = prox
        drain(sock)
        vals = _sample_color(sock, target, port, samples, f'{name.upper():6s}',
                             wb_obs)
        if vals is None:
            sys.exit('Error: El robot responde «APDS9960 no disponible»: el sensor no\n'
                     '  arrancó. Revisá el cableado I²C — el escaneo del setup debe\n'
                     '  ver la dirección 0x39.')
        if not vals:
            sys.exit(f'Error: Sin respuestas COLOR: para {name}. ¿Firmware sin COLOR_READ?\n'
                     '  Flasheá (OTA) el AttaBot.ino actual y reintentá.')
        data[name] = vals

    # FONDO no es un extra: en la arena la mayoría de las lecturas NO son de un
    # objeto de color, así que el falso positivo contra el fondo es el error que
    # más muestras contamina.
    _position_with_prox(
        sock, target, port,
        '\nPASO · FONDO — despejá el frente (o poné el piso/pared de la arena).',
        countdown)
    drain(sock)
    fondo = _sample_color(sock, target, port, samples, 'FONDO ', wb_obs)
    wb = _balance_blancos(wb_obs)
    _guardar_color(robot or target, data, fondo or [], wb, proxs)
    _color_report(data, fondo or [], classes, wb)


def _guardar_color(robot, data, fondo, wb, proxs):
    """Las lecturas crudas a ConsoleLogs/, para comparar robots y elegir k
    con todos juntos: la pantalla se pierde y el informe no alcanza."""
    carpeta = os.path.join(os.path.dirname(HERE), 'ConsoleLogs')
    os.makedirs(carpeta, exist_ok=True)
    nombre = re.sub(r'[^\w.-]', '_', str(robot))
    ruta = os.path.join(carpeta,
                        f'Color_{nombre}_{time.strftime("%Y%m%d_%H%M%S")}.json')
    with open(ruta, 'w') as f:
        json.dump({'robot': robot, 'fecha': time.strftime('%Y-%m-%d %H:%M:%S'),
                   'wb': wb, 'k_firmware': FW_COLOR_K, 'prox': proxs,
                   'rgbc': {**data, 'fondo': fondo}}, f)
    print(f'\n  Lecturas guardadas en {os.path.relpath(ruta)}')


def white_balance(sock, target, port, countdown):
    """COLOR_WB guiado: patrón neutro a la distancia de lectura, y verificación.

    Lo guardado es sensor + luz: medirlo con la luz de la arena y a
    prox ≥ SEARCH_PROX_NEAR, que es donde lee SEARCH_APPROACH."""
    print('\n═══ Balance de blancos (COLOR_WB) ═══')
    prox = _position_with_prox(
        sock, target, port,
        '\nPoné el patrón NEUTRO (hoja blanca doblada) frente al sensor, con la luz de la arena.',
        countdown)
    if (prox or 0) < SEARCH_PROX_NEAR:
        sys.exit(f'Error: prox={prox} < {SEARCH_PROX_NEAR}: el patrón quedaría medido a '
                 'otra distancia que la de lectura. Acercalo y repetí.')
    drain(sock)
    send(sock, target, port, 'COLOR_WB')
    t0 = time.time()
    resp = None
    while resp is None and time.time() - t0 < 3:
        try:
            msg = sock.recvfrom(2048)[0].decode(errors='replace')
        except socket.timeout:
            continue
        if 'COLOR_WB:' in msg:
            resp = msg[msg.index('COLOR_WB:'):]
    print(f'  {resp or "Error: sin respuesta a COLOR_WB"}')
    if not resp or 'GUARDADO' not in resp:
        sys.exit(1)
    # Verificación: sobre el mismo patrón los normalizados tienen que dar ≈1.
    wb_obs = []
    vals = _sample_color(sock, target, port, 5, 'VERIF ', wb_obs)
    wb = _balance_blancos(wb_obs)
    if not vals or not wb:
        sys.exit('Error: COLOR_READ no devolvió norm=: el balance no quedó puesto.')
    # MatchColor compara razones entre canales: el brillo se cancela y lo que
    # cuenta es el tono. Se mide cada norm contra el promedio de los tres.
    norms = [_normalizar(v, wb) for v in vals]
    tono = max(abs(x / (sum(n) / 3) - 1) for n in norms for x in n)
    brillo = [sum(n) / 3 for n in norms]
    print(f'  norm sobre el patrón: desvío de tono {tono:.1%} '
          f'{"ok" if tono < 0.05 else "Aviso: revisá: la luz cambió de color"}'
          f'  (brillo {min(brillo):.2f}-{max(brillo):.2f}, no afecta)')


def _color_report(data, fondo, classes, wb=None):
    print('\n═══ Lecturas ═══')
    if wb:
        print(f'  Balance de blancos del robot: R/{wb[0]:.0f} G/{wb[1]:.0f} '
              f'B/{wb[2]:.0f} — la clasificación usa los canales normalizados,')
        print('  como MatchColor. Las medianas de abajo siguen siendo crudas.')
    else:
        print('  Aviso: El robot NO tiene balance de blancos (COLOR_WB): el firmware '
              'compara\n    crudo, y el sesgo de fábrica de cada sensor entra '
              'entero en la regla.')
    for name in classes:
        vals = data[name]
        med = [_pct([v[i] for v in vals], 0.5) for i in range(4)]
        disc = sorted(_discriminant(name, *_normalizar(v, wb)) for v in vals)
        print(f'  {name.upper():6s} n={len(vals):3d}  mediana '
              f'R={med[0]:5d} G={med[1]:5d} B={med[2]:5d} C={med[3]:5d}')
        print(f'         k que la clasifica: peor={disc[0]:.2f}  '
              f'mediana={_pct(disc, 0.5):.2f}')
    if fondo:
        med = [_pct([v[i] for v in fondo], 0.5) for i in range(4)]
        print(f'  FONDO  n={len(fondo):3d}  mediana '
              f'R={med[0]:5d} G={med[1]:5d} B={med[2]:5d} C={med[3]:5d}')

    todas = [v for vals in data.values() for v in vals] + list(fondo)
    oscuras = sum(1 for v in todas if v[3] < FW_CLEAR_MIN)
    if oscuras:
        print(f'\n  Aviso: {oscuras}/{len(todas)} lecturas con C < {FW_CLEAR_MIN}: el firmware '
              'las descarta por\n    oscuras. Más luz sobre la arena o el objeto más cerca.')
    if any(v[3] >= 65535 for v in todas):
        print('\n  Aviso: Canal claro SATURADO (65535): bajá la ganancia o la luz, las '
              'proporciones\n    entre canales dejan de ser fiables al tope de escala.')

    # La prueba que importa: qué haría el firmware TAL CUAL está hoy.
    print(f'\n═══ Regla actual del firmware (MatchColor, k={FW_COLOR_K}) ═══')
    rows = [(n, data[n]) for n in classes] + ([('fondo', fondo)] if fondo else [])
    hdr = '  '.join(f'{c:>7s}' for c in classes)
    print(f'  {"real":7s} → {hdr}  {"ninguno":>7s}  {"ambos":>6s}')
    ok = tot = 0
    for name, vals in rows:
        counts = {c: 0 for c in classes}
        none = both = 0
        for v in vals:
            rn, gn, bn = _normalizar(v, wb)
            hits = [cl for cl in classes if _match_color(cl, rn, gn, bn, v[3])]
            if len(hits) > 1:
                both += 1
            elif hits:
                counts[hits[0]] += 1
            else:
                none += 1
            tot += 1
            # El fondo acierta cuando NO dispara ninguna clase.
            if hits == [name] or (name == 'fondo' and not hits):
                ok += 1
        cells = '  '.join(f'{counts[c]:7d}' for c in classes)
        print(f'  {name:7s} → {cells}  {none:7d}  {both:6d}')
    print(f'  → {ok}/{tot} correctas ({ok / max(tot, 1) * 100:.0f}%)')

    # Rango de k viable por clase: por encima del cruce (rechaza a las demás) y
    # por debajo del peor propio (acepta a las suyas).
    print('\n═══ Veredicto por clase ═══')
    # Solo las lecturas que pasan el guard de oscuridad: en las que no lo pasan
    # el firmware nunca llega a comparar canales, así que meterlas acá haría
    # recomendar un k para muestras que se descartan igual.
    validas = {n: [v for v in data[n] if v[3] >= FW_CLEAR_MIN] for n in classes}
    fondo_ok = [v for v in fondo if v[3] >= FW_CLEAR_MIN]
    for name in classes:
        vals = validas[name]
        if not vals:
            print(f'  {name.upper():6s}: Error: las {len(data[name])} lecturas se descartan '
                  f'por C < {FW_CLEAR_MIN} (muy oscuro).\n          El color ni se llega '
                  'a evaluar: subí la luz o acercá el objeto.')
            continue
        descartadas = len(data[name]) - len(vals)
        nota = f'  ({descartadas} descartadas por oscuras)' if descartadas else ''
        peor = min(_discriminant(name, *_normalizar(v, wb)) for v in vals)
        ajenas = [v for m in classes if m != name for v in validas[m]] + fondo_ok
        cruce = max((_discriminant(name, *_normalizar(v, wb)) for v in ajenas),
                    default=0.0)
        if cruce >= peor:
            print(f'  {name.upper():6s}: Error: NO SEPARABLE — alguna lectura ajena '
                  f'({cruce:.2f}) parece más\n          {name} que la peor propia '
                  f'({peor:.2f}). Ningún k arregla esto: cambiá\n          el objeto, '
                  'la luz, o clasificá por proporción normalizada.')
            continue
        rec = (cruce + peor) / 2
        if cruce < FW_COLOR_K < peor:
            print(f'  {name.upper():6s}: separable — k válido en ({cruce:.2f}, '
                  f'{peor:.2f}); el {FW_COLOR_K} del firmware cae adentro.{nota}')
        else:
            lado = 'muy bajo (deja pasar ajenas)' if FW_COLOR_K <= cruce else \
                   'muy alto (rechaza propias)'
            print(f'  {name.upper():6s}: Aviso: separable pero el {FW_COLOR_K} del firmware es '
                  f'{lado}.\n          k válido en ({cruce:.2f}, {peor:.2f}) → '
                  f'recomendado {rec:.2f}{nota}')

    print('\n  El k se cambia en vivo con COLOR_K|valor (y |SAVE para guardarlo en\n'
          '  NVS). Antes de fijarlo, medir los 4 robots: el k es de la flota.')


def motors(sock, target, port, pct):
    """Diagnóstico de tracción: lanza SELFTEST y traduce el resultado.

    El firmware mueve cada motor por separado y reporta los pulsos de AMBOS
    encoders más el giro de la IMU. Ese cruce es lo que separa fallas que a
    simple vista son idénticas (el robot "no anda"):
      · motor muerto   → sus pulsos ≈0 Y la IMU no gira
      · encoder muerto → sus pulsos ≈0 PERO la IMU gira (el motor sí empuja)
      · motor flojo    → pulsos muy por debajo del otro lado
    """
    print(f'\n═══ Diagnóstico de motores (PWM {pct}%) ═══')
    print('El robot GIRA sobre su eje en cada paso: dejá ~30cm libres alrededor.')
    for k in range(3, 0, -1):
        print(f'  … empieza en {k}s ', end='\r', flush=True)
        time.sleep(1)
    print('  … ejecutando            ')

    drain(sock)
    send(sock, target, port, f'SELFTEST|{pct}')
    fases, t0 = {}, time.time()
    while time.time() - t0 < 25:
        try:
            data, _ = sock.recvfrom(2048)
        except socket.timeout:
            continue
        msg = data.decode(errors='replace')
        if 'SELFTEST' not in msg:
            continue
        print(f'  {msg.split("SELFTEST")[-1].strip(": ")}')
        m = re.search(r'SELFTEST (\w+ \w+): pulsos_izq=(-?\d+) pulsos_der=(-?\d+)'
                      r' dyaw=(-?[\d.]+)', msg)
        if m:
            fases[m.group(1)] = (int(m.group(2)), int(m.group(3)), float(m.group(4)))
        if 'fin' in msg:
            break

    if len(fases) < 3:
        print('\nError: El robot no completó el test (¿firmware sin SELFTEST? '
              '¿IP correcta?).')
        return

    li, ld, lyaw = fases['IZQ sola']
    ri, rd, ryaw = fases['DER sola']
    bi, bd, byaw = fases['AMBAS']
    print('\n═══ Veredicto ═══')

    def lado(nombre, propios, ajenos, dyaw):
        if abs(propios) < 20:
            if abs(dyaw) > 8:
                return f'{nombre}: ENCODER MUERTO — el motor empuja (IMU {dyaw:+.0f}°) pero no cuenta'
            return f'{nombre}: MOTOR MUERTO — sin pulsos y sin giro ({dyaw:+.0f}°)'
        if abs(ajenos) > abs(propios) * 0.4:
            return (f'{nombre}: Aviso: el otro encoder también contó '
                    f'({propios} vs {ajenos}) — revisá cableado cruzado')
        return f'{nombre}: ok ({propios} pulsos, IMU {dyaw:+.0f}°)'

    print('  ' + lado('IZQUIERDO', li, ld, lyaw))
    print('  ' + lado('DERECHO', rd, ri, ryaw))

    if abs(bi) > 20 and abs(bd) > 20:
        ratio = min(abs(bi), abs(bd)) / max(abs(bi), abs(bd))
        flojo = 'izquierdo' if abs(bi) < abs(bd) else 'derecho'
        if ratio < 0.75:
            print(f'  AMBAS: Aviso: DESBALANCE {ratio*100:.0f}% — el motor {flojo} '
                  f'rinde menos ({bi} vs {bd}); el robot se irá de lado al avanzar')
        elif abs(byaw) > 12:
            print(f'  AMBAS: Aviso: avanza torcido (IMU {byaw:+.0f}° en línea recta)')
        else:
            print(f'  AMBAS: ok ({bi} vs {bd}, desvío {byaw:+.0f}°)')
    else:
        print(f'  AMBAS: Error: no avanzó ({bi} vs {bd})')


def main():
    ap = argparse.ArgumentParser(description='Banco de prueba en vivo de IR (AttaBot).')
    ap.add_argument('--ip', help='IP del robot a probar (unicast). Si se omite, broadcast.')
    ap.add_argument('--broadcast', help='IP de broadcast (default: configSystem.json)')
    ap.add_argument('--port', type=int, help='puerto UDP (default: configSystem.json)')
    ap.add_argument('--monitor', action='store_true', help='lectura L/C/R en vivo (Ctrl-C sale)')
    ap.add_argument('--pot', metavar='CANAL',
                    help='tuneo en vivo de UN canal (L/R = pots HW-488; '
                         'C = calibración guiada del umbral del APDS)')
    ap.add_argument('--color', nargs='?', const='rojo,azul', metavar='CLASES',
                    help='calibración guiada de COLOR del APDS9960: mide RGBC por '
                         'clase de objeto y evalúa si MatchColor() las separa '
                         "(default 'rojo,azul'; también sirve 'rojo,verde,azul')")
    ap.add_argument('--wb', action='store_true',
                    help='balance de blancos guiado: COLOR_WB sobre el beige a '
                         'distancia de lectura, y verificación norm≈1')
    ap.add_argument('--serial', metavar='PUERTO',
                    help='hablar con el robot por USB (p.ej. /dev/ttyUSB0) en vez '
                         'de UDP: para calibrar color sin estar en la red')
    ap.add_argument('--robot', metavar='NOMBRE',
                    help='con --color: nombre para el archivo de lecturas '
                         '(p.ej. Atta_1; default la IP o el puerto)')
    ap.add_argument('--samples', type=int, default=30, metavar='N',
                    help='con --color: lecturas por clase (default 30)')
    ap.add_argument('--motors', nargs='?', const=40, type=int, metavar='PWM%',
                    help='diagnóstico de tracción: mueve cada motor por separado '
                         'y distingue motor muerto / encoder muerto / motor flojo '
                         '(default 40%%; subilo si el robot no arranca)')
    ap.add_argument('--thr', type=int, metavar='N',
                    help='fija el umbral del IR central (0..255) y sale; usa --save '
                         'para persistirlo en el robot')
    ap.add_argument('--save', action='store_true',
                    help='con --thr: persiste el umbral en NVS (sobrevive apagón)')
    ap.add_argument('--all', action='store_true', help='monitor: mostrar todos los robots')
    ap.add_argument('--interval', type=float, default=0.2, help='periodo de sondeo (s)')
    ap.add_argument('--libre', type=float, default=5.0, help='segundos del muestreo LIBRE')
    ap.add_argument('--obst', type=float, default=3.0, help='segundos por canal con obstáculo')
    ap.add_argument('--countdown', type=float, default=5.0,
                    help='segundos de cuenta regresiva antes de cada paso (sin ENTER)')
    ap.add_argument('--apply', action='store_true',
                    help='aplica las máscaras recomendadas al final (sin preguntar)')
    a = ap.parse_args()

    bcast_cfg, port_cfg, iface = load_net()
    bcast = a.broadcast or bcast_cfg
    port = a.port or port_cfg
    target = a.ip or bcast

    if a.serial:
        if not (a.color is not None or a.wb):
            sys.exit('--serial solo sirve con --color o --wb (el resto necesita el '
                     'ciclo de sensores, que sin WiFi no corre).')
        sock = SerialLink(a.serial)
        print(f'ir_check — por serie en {a.serial}.')
        found = {}
    else:
        sock = make_socket(port, iface)
        print(f'ir_check — puerto {port}, objetivo {target} '
              f'({"unicast" if a.ip else "broadcast"}).')
        found = register(sock, target, port, bcast)
    if a.serial:
        pass  # por serie hay un solo robot y ya está enfocado
    elif found:
        who = '  '.join(f'{rid}@{ip}' for ip, rid in sorted(found.items()))
        print(f'Robot(s) detectado(s): {who}')
        if not a.ip and len(found) == 1:
            target = next(iter(found))  # enfocá el único que respondió
            print(f'Enfocando {target}.')
    else:
        print('Aviso: Nadie respondió todavía (seguirá intentando en el sondeo).')

    drain(sock)
    if a.wb:
        white_balance(sock, target, port, a.countdown)
    elif a.color is not None:
        clases = [c.strip().lower() for c in a.color.split(',') if c.strip()]
        malas = [c for c in clases if c not in ('rojo', 'verde', 'azul')]
        if malas:
            sys.exit(f'Color(es) inválido(s): {", ".join(malas)}. '
                     'MatchColor() solo conoce rojo/verde/azul.')
        color_calibrate(sock, target, port, clases, a.samples, a.countdown,
                        a.robot)
    elif a.motors is not None:
        motors(sock, target, port, a.motors)
    elif a.thr is not None:
        send(sock, target, port,
             f'SENSOR_THRESHOLD|C|{a.thr}' + ('|SAVE' if a.save else ''))
        time.sleep(0.3)
        drain(sock)
        chk = sample(sock, target, port, 1.0)
        ip = _pick_ip(chk, target) if chk else None
        thr = None
        if ip:
            send(sock, target, port, 'GET_STATUS')
            try:
                st = parse_status(sock.recvfrom(2048)[0].decode(errors='replace'))
                thr = st['thr'] if st else None
            except socket.timeout:
                pass
        print(f'Umbral central → {a.thr}{" (guardado en NVS)" if a.save else " (solo RAM)"}'
              f'{f"; el robot reporta Thr:{thr}" if thr is not None else ""}')
    elif a.pot:
        if _letter(a.pot) == 'C':
            central_calibrate(sock, target, port, a.libre, a.obst, a.countdown, a.apply)
        else:
            pot_calibrate(sock, target, port, a.pot)
    elif a.monitor:
        monitor(sock, target, port, a.interval, a.all)
    else:
        guided(sock, target, port, a.libre, a.obst, a.countdown, a.apply)


if __name__ == '__main__':
    main()
