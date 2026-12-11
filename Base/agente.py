#!/usr/bin/env python3
"""
agente.py — traduce una orden en lenguaje natural a comandos del enjambre,
con un modelo local (Qwen vía Ollama).

El modelo PROPONE, no manda
--------------------------------------------------------------------------
proponer() devuelve comandos ya armados y validados, pero no envía nada: la
Base los muestra y espera BASE.AI_OK. Un modelo de 1.7B se equivoca una de
cada cinco o seis órdenes (banco del 2026-09-23), y varios de esos errores son
comandos VÁLIDOS que hacen otra cosa — un 'deténganse' que salía como WAIT,
un 've a x,y' que salía como GET_YAW. Ningún validador atrapa eso; solo quien
lee la propuesta antes de enviarla.

Y el modelo no entra al lazo de control: tarda de 2 a 20 s por respuesta. Elige
la maniobra (qué formación, a dónde); la navegación sigue siendo del firmware.

Lo que aprendimos del banco y está resuelto acá
--------------------------------------------------------------------------
- Con las 36 herramientas acierta 6/12; con las 9 del enjambre, 10/12. La
  latencia casi no cambia (Ollama reusa el prefijo ya procesado): lo que se
  pierde es PRECISIÓN. Por eso HERRAMIENTAS es un subconjunto. Con eso y lo de
  abajo, 15/15 en Base/herramientas/banco_agente.py — correrlo antes y después
  de tocar una descripción del esquema o el prompt.
- A veces escribe la llamada como JSON en el texto en lugar de en tool_calls.
  _llamadas_en_texto() las recupera.
- Inventa argumentos opcionales ('congreguen alrededor del 2' salía con
  espaciado_mm=100: robots casi tocándose). Un opcional numérico que no figura
  en la frase se descarta, y el comando usa el valor por defecto de la Base o
  del firmware.
- El estado (poses) va en el mensaje del usuario, no en el del sistema: el
  prefijo sistema+herramientas queda idéntico entre llamadas y Ollama no lo
  vuelve a procesar.

Uso suelto (sin Base, para probar):
    python Base/agente.py "formen una línea con el 1 de líder"
"""

from __future__ import annotations

import atexit
import json
import os
import re
import shutil
import subprocess
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from typing import Any

import comandos_schema as cs

OLLAMA_URL = 'http://127.0.0.1:11434'
MODELO = 'qwen3:1.7b'
TIMEOUT_S = 120            # la primera llamada carga el modelo en la GPU
# Con 4096 el caché KV ocupa 448 MB y en la MX250 (2 GB) quedaban 9 de 29 capas
# en CPU. Con Webots corriendo, el CPU saturado bajó la generación de 21 a 3
# tokens/s (latencia 3 s → 13 s). Los prompts rondan los 1000 tokens: 2048 sobra.
NUM_CTX = 2048
# Y aun así Ollama dejaba 5 capas afuera por estimar de más. Forzadas las 29
# usa 1.4 de 2 GB y genera a 25 tokens/s con Webots corriendo (2-3 s por orden).
NUM_GPU = 99
# Ollama no queda corriendo de fondo: la primera orden lo levanta y se apaga
# con la Base. Corre como el usuario, así que los modelos van en una carpeta
# suya; desde Ollama 0.40 el server escribe en la carpeta de modelos al arrancar
# y con la del servicio (/var/lib/ollama) todo respondía 500.
MODELOS_DIR = os.path.expanduser('~/.ollama/models')
ARRANQUE_S = 15
_servidor: subprocess.Popen | None = None

# Subconjunto del esquema que ve el modelo. BASE.CONGREGATION y BASE.FORMATION
# en lugar de sus pares del firmware: esos piden índice de seguidor, que el
# modelo no puede saber, y con ellos a la vista los elegía y armaba mal.
HERRAMIENTAS = ('BASE.FORMATION', 'BASE.CONGREGATION', 'BASE.STATUS',
                'DISPERSE', 'GT', 'MEET', 'ABORT_NAV', 'RANDOMW',
                'SEARCH_OBJECT')

# Argumentos que el modelo no debe tocar aunque existan en la firma: los
# llenaba con valores inventados y el defecto del firmware es el correcto. El
# radio de MEET además lo confundía con las coordenadas: 'júntense en 1200,
# 875' salía con radio=1200, y '1200 875' sin comas con x=875 y sin y (Webots,
# 2026-09-23). La fórmula del firmware ya elige el radio según cuántos son.
OCULTOS = {'GT': {'segmento_mm'}, 'MEET': {'radio'},
           # La zona la pone la Base: el modelo no sabe dónde está la arena.
           'SEARCH_OBJECT': {'x0', 'y0', 'x1', 'y1'},
           # El cuadrante sale de la frase (_cuadrante), no del modelo.
           'BASE.BUSCAR': {'cuadrante'}}

# Argumentos requeridos por el firmware que el modelo ve como opcionales, con el
# valor que va cuando la frase no lo dice. 'exploren la arena al azar' no trae
# duración, y RANDOMW sin segundos no camina: el firmware lee 0 (2026-10-06).
# 60 s es lo que dura el random walk de las corridas del lab.
DEFECTOS = {'randomw': {'segundos': 60}}

# Argumentos que fija el agente y el modelo no ve, por nombre de herramienta.
# MEET es una maniobra de grupo, y con 'destino' a la vista el modelo corría
# los argumentos un lugar: 'júntense en 1000, 800' salía como destino=1000,
# x=800, sin y.
FIJOS = {'meet': {'destino': 'BROADCAST'},
         'base_buscar': {'luego': 'detener'},
         'base_buscar_y_reunir': {'luego': 'reunir'}}

# Herramientas extra que son un comando del esquema con un argumento fijo, y
# su descripción. BASE.BUSCAR con 'luego' a la vista salía con luego=reunir en
# 'todos busquen un objeto azul', y 'busquen verde y júntense' se armaba como
# SEARCH_OBJECT a un robot más un MEET al centro (banco, 2026-10-06). Un 1.7B
# elige mejor entre dos nombres que entre dos valores de un opcional.
VARIANTES = {
    'base_buscar': ('BASE.BUSCAR',
                    'TODOS los robots buscan un objeto de ese color; el primero '
                    'que lo encuentra avisa y todos se detienen. Solo buscar.'),
    'base_buscar_y_reunir': ('BASE.BUSCAR',
                             'TODOS los robots buscan un objeto de ese color y, '
                             'cuando uno lo encuentra, se juntan todos alrededor '
                             'del objeto: buscar y después unirse, juntarse, '
                             'reunirse o ir hacia él.'),
}

# Coordenadas que se comparan contra la arena del escenario.
_COORDS = {'GT', 'MEET'}


def _sistema(ids: list[str]) -> str:
    return (f"Controlas un enjambre de robots AttaBot con ids {', '.join(ids)}. "
            "Las coordenadas son en mm. Responde SIEMPRE llamando una "
            "herramienta. Si la orden es para todos los robots usa destino "
            "'BROADCAST'. No inventes argumentos opcionales: inclúyelos solo "
            "si la orden da el valor. Juntarse en un PUNTO (x, y) es meet; "
            "reunirse alrededor de un ROBOT líder es congregación. Si la orden "
            "no es algo que los robots puedan hacer, usa no_puedo.")


def _nombre(clave: str) -> str:
    return clave.replace('.', '_').lower()


# Descripciones que ve el modelo en lugar de la del esquema, que es para el
# humano. '¡alto!', 'paren' y 'quietos todos' salían como BASE.STATUS con
# 'Detiene al robot: cancela la navegación en curso' (banco, 2026-10-06): un
# 1.7B necesita las palabras con que la gente lo pide.
DESCRIPCIONES = {
    'abort_nav': 'Detiene a los robots y cancela lo que estén haciendo, también '
                 'una búsqueda: alto, paren, quietos, stop, deténganse, cancelen.',
}

# Una salida para lo que el enjambre no hace. Sin ella el prompt obliga a
# llamar alguna herramienta, y 'tráiganme un café' salía como cuatro GT a la
# esquina (banco, 2026-10-06). No es un comando: deja la propuesta vacía con
# el motivo como texto.
NO_PUEDO = 'no_puedo'
_NO_PUEDO = {'type': 'function', 'function': {
    'name': NO_PUEDO,
    'description': 'La orden no es una tarea de los robots (traer cosas, bailar, '
                   'hablar) o ninguna otra herramienta la cumple. No la uses si '
                   'alguna otra herramienta sirve.',
    'parameters': {'type': 'object', 'required': ['motivo'],
                   'properties': {'motivo': {'type': 'string',
                                             'description': 'por qué no se puede'}}}}}

_POR_NOMBRE = {_nombre(k): k for k in HERRAMIENTAS}
_POR_NOMBRE.update({n: clave for n, (clave, _) in VARIANTES.items()})


def herramientas_ollama() -> list[dict[str, Any]]:
    """tool_schemas() del subconjunto, en el formato de Ollama (OpenAI)."""
    esquemas = {t['name']: t for t in cs.tool_schemas()}
    salida = []
    for nombre, clave in _POR_NOMBRE.items():
        t = esquemas[_nombre(clave)]
        params = json.loads(json.dumps(t['input_schema']))
        for oculto in (*OCULTOS.get(clave, ()), *FIJOS.get(nombre, {})):
            params['properties'].pop(oculto, None)
            if oculto in params['required']:
                params['required'].remove(oculto)
        for opcional in DEFECTOS.get(nombre, {}):
            if opcional in params['required']:
                params['required'].remove(opcional)
        salida.append({'type': 'function',
                       'function': {'name': nombre,
                                    'description': VARIANTES.get(
                                        nombre, (clave, DESCRIPCIONES.get(
                                            nombre, t['description'])))[1],
                                    'parameters': params}})
    salida.append(_NO_PUEDO)
    return salida


@dataclass
class Propuesta:
    comandos: list[tuple[str, str]] = field(default_factory=list)  # (destino, instrucción)
    avisos: list[str] = field(default_factory=list)
    texto: str = ''            # lo que dijo el modelo si no llamó herramientas
    segundos: float = 0.0


def _llamadas_en_texto(contenido: str) -> list[dict[str, Any]]:
    """Recupera una llamada que el modelo escribió como JSON en el texto."""
    m = re.search(r'\{.*\}', contenido or '', re.S)
    if not m:
        return []
    try:
        j = json.loads(m.group(0))
    except ValueError:
        return []
    if isinstance(j, dict) and (j.get('name') in _POR_NOMBRE or j.get('name') == NO_PUEDO):
        return [{'function': {'name': j['name'],
                              'arguments': j.get('arguments') or {}}}]
    return []


_UNIDADES = {'m': 1000, 'metro': 1000, 'metros': 1000, 'cm': 10,
             'centimetro': 10, 'centimetros': 10, 'centímetro': 10, 'centímetros': 10}
_PALABRAS = {'uno': 1, 'una': 1, 'un': 1, 'dos': 2, 'tres': 3, 'cuatro': 4,
             'cinco': 5, 'seis': 6, 'siete': 7, 'ocho': 8, 'nueve': 9, 'diez': 10,
             'medio': 0.5}


def normalizar(frase: str) -> str:
    """Pasa a mm las distancias en m o cm, y a cifras los números en palabras
    que nombran un robot o una distancia.

    El modelo hace mal estas cuentas, y el filtro de opcionales inventados mira
    los números de la frase: 'que se separen a un metro' tiene que traer 1000
    para que un DISPERSE|1000 cuente como dicho, y 'robot dos' salía como un
    DISPERSE al robot 2 (banco, 2026-10-06).
    """
    palabras = '|'.join(_PALABRAS)
    unidades = '|'.join(sorted(_UNIDADES, key=len, reverse=True))

    def a_mm(m: re.Match) -> str:
        crudo = m.group(1).replace(',', '.')
        valor = float(crudo) if crudo[0].isdigit() else _PALABRAS[crudo.lower()]
        return f'{valor * _UNIDADES[m.group(2).lower()]:.0f} mm'

    frase = re.sub(rf'\b(\d+(?:[.,]\d+)?|{palabras})\s*({unidades})\b', a_mm,
                   frase, flags=re.I)
    return re.sub(rf'\b(robot|el|al|del)\s+({palabras})\b',
                  lambda m: f'{m.group(1)} {_PALABRAS[m.group(2).lower()]:g}',
                  frase, flags=re.I)


_PIDE_REUNIR = re.compile(r'j[uú]nt|re[uú]n|[uú]n[ae]n|unirse|agrup|congreg|'
                          r'alrededor|hacia|para all[aá]|vayan a[hl]|todos ah[ií]',
                          re.I)


def _cuadrante(frase: str) -> str | None:
    """El cuadrante de la zona de búsqueda que nombra la frase, o None.

    Se lee de la frase y no se le pide al modelo: con un opcional a la vista lo
    inventaba (ver 'luego'). Vale 'Q2', 'cuadrante 2' o arriba/abajo con
    izquierda/derecha, como se ve en la ventana de la cámara.
    """
    m = re.search(r'\b(?:q|cuadrante)\s*([1-4])\b', frase, re.I)
    if m:
        return f'Q{m.group(1)}'
    arriba = re.search(r'arriba|superior', frase, re.I)
    abajo = re.search(r'abajo|inferior', frase, re.I)
    izq = re.search(r'izquierd', frase, re.I)
    der = re.search(r'derech', frase, re.I)
    if bool(arriba) == bool(abajo) or bool(izq) == bool(der):
        return None
    return {(True, True): 'Q1', (True, False): 'Q2',
            (False, True): 'Q3', (False, False): 'Q4'}[(bool(arriba), bool(izq))]


def _numeros(frase: str) -> set[float]:
    return {float(n) for n in re.findall(r'-?\d+(?:[.,]\d+)?',
                                         frase.replace(',', ' '))}


def _armar(llamada: dict[str, Any], frase: str, ids: list[str],
           arena: tuple[float, float] | None,
           avisos: list[str]) -> tuple[str, str] | None:
    """Una tool_call del modelo → (destino, instrucción) validada, o None."""
    f = llamada['function']
    clave = _POR_NOMBRE.get(f['name'])
    if clave is None:
        avisos.append(f"el modelo pidió '{f['name']}', que no está entre sus herramientas")
        return None
    args = f.get('arguments') or {}
    if isinstance(args, str):                       # algunos modelos la mandan serializada
        try:
            args = json.loads(args)
        except ValueError:
            args = {}
    cmd = cs.SCHEMA[clave]
    args.update(FIJOS.get(f['name'], {}))
    # La reunión es un paso extra que la frase tiene que pedir: el modelo elegía
    # buscar_y_reunir en 'encuentren lo verde' y 'a ver quién encuentra primero
    # el objeto azul' (banco, 2026-10-06). Mismo criterio que los opcionales.
    if args.get('luego') == 'reunir' and not _PIDE_REUNIR.search(frase):
        avisos.append('no pediste que se junten: solo buscan y se detienen')
        args['luego'] = 'detener'
    if clave == 'BASE.BUSCAR':
        args.pop('cuadrante', None)
        cuadrante = _cuadrante(frase)
        if cuadrante:
            args['cuadrante'] = cuadrante

    # Opcionales numéricos inventados: si el número no está en la frase, fuera.
    dichos = _numeros(frase)
    for arg in cmd.args:
        if arg.requerido or arg.nombre not in args or arg.tipo not in ('int', 'float'):
            continue
        if arg.nombre in OCULTOS.get(clave, ()):
            args.pop(arg.nombre)
            continue
        try:
            if float(args[arg.nombre]) not in dichos:
                avisos.append(f"descarto {arg.nombre}={args[arg.nombre]}: "
                              "no lo dijiste, va el valor por defecto")
                args.pop(arg.nombre)
        except (TypeError, ValueError):
            args.pop(arg.nombre)
    for nombre, defecto in DEFECTOS.get(f['name'], {}).items():
        try:
            dicho = float(args[nombre]) in dichos
        except (KeyError, TypeError, ValueError):
            dicho = False
        if not dicho:
            if nombre in args:
                avisos.append(f"descarto {nombre}={args[nombre]}: no lo dijiste, "
                              f"va {defecto}")
            args[nombre] = defecto

    # Un color que la frase no nombra lo eligió el modelo, no el usuario:
    # 'busquen el morado' salía como azul (banco, 2026-10-06). Se compara por la
    # raíz para aceptar 'roja', 'verdes'.
    color = str(args.get('color', ''))
    if color and color[:-1].lower() not in frase.lower():
        avisos.append(f"no dijiste '{color}', y solo conozco {', '.join(cs.COLORES)}")
        return None

    if cmd.destino == 'robot':
        destino = str(args.get('destino', '')).strip()
        if destino.upper() in ('BROADCAST', 'TODOS', 'ALL'):
            args['destino'] = 'BROADCAST'
        elif destino not in ids:
            avisos.append(f"destino '{destino}' no es un robot conectado "
                          f"({', '.join(ids)})")
            return None

    if 'liderID' in args and str(args['liderID']) not in ids:
        avisos.append(f"líder '{args['liderID']}' no es un robot conectado "
                      f"({', '.join(ids)})")
        return None

    if clave in _COORDS and arena:
        try:
            x, y = float(args['x']), float(args['y'])
        except (KeyError, TypeError, ValueError):
            avisos.append(f'{clave} sin coordenadas x, y válidas')
            return None
        if not (0 <= x <= arena[0] and 0 <= y <= arena[1]):
            avisos.append(f'({x:.0f}, {y:.0f}) queda fuera de la arena '
                          f'({arena[0]:.0f}x{arena[1]:.0f}mm)')
            return None

    try:
        texto = cs.formatear(clave, args)
    except KeyError as e:
        avisos.append(f'{clave}: {e.args[0]}')
        return None
    ok, error = cs.validar(texto)
    if not ok:
        avisos.append(error)
        return None
    destino, instruccion = texto.split('.', 1)
    return destino, instruccion


_DONDE = {'Q1': 'Q1 (arriba a la izquierda)', 'Q2': 'Q2 (arriba a la derecha)',
          'Q3': 'Q3 (abajo a la izquierda)', 'Q4': 'Q4 (abajo a la derecha)'}


def describir(destino: str, instruccion: str) -> str:
    """Un comando propuesto, dicho en palabras para quien no conoce la gramática.

    Es lo que lee el usuario antes de confirmar con BASE.AI_OK, así que tiene que
    decir lo que el comando HACE, no repetir la frase que lo pidió: si el modelo
    entendió mal, la diferencia se tiene que notar acá. Un verbo sin plantilla
    devuelve el comando tal cual.
    """
    verbo, *a = instruccion.split('|')
    todos = destino == 'BROADCAST'
    quien = 'Todos los robots' if todos else f'El robot {destino}'
    if verbo == 'BUSCAR':
        texto = f'Todos los robots buscan un objeto {a[0]}'
        if len(a) > 2:
            texto += f' en {_DONDE[a[2]]}'
        if a[1:2] == ['reunir']:
            return texto + '; cuando uno lo encuentra, se juntan todos alrededor'
        return texto + '; cuando uno lo encuentra, todos se detienen'
    if verbo == 'FORMATION':
        figura = {'linea': 'línea', 'cuna': 'cuña', 'circulo': 'círculo'}[a[0]]
        texto = f'Formación en {figura} con el robot {a[1]} de líder'
        return texto + (f', a {a[2]} mm entre robots' if len(a) > 2 else '')
    if verbo == 'CONGREGATION' and destino == 'BASE':
        return f'Todos se reúnen alrededor del robot {a[0]}'
    if verbo == 'STATUS':
        return 'Mostrar dónde está cada robot'
    if verbo == 'MEET':
        return f'Todos los robots se juntan en el punto ({a[0]}, {a[1]})'
    if verbo == 'GT':
        return f"{quien} {'van' if todos else 'va'} al punto ({a[0]}, {a[1]})"
    if verbo == 'DISPERSE':
        return (f"{quien} {'se dispersan' if todos else 'se aleja de los demás'}"
                + (f' hasta quedar a {a[0]} mm' if a else ''))
    if verbo == 'ABORT_NAV':
        return f"{quien} {'se detienen' if todos else 'se detiene'}"
    if verbo == 'RANDOMW':
        return f"{quien} {'exploran' if todos else 'explora'} al azar durante {a[0]} s"
    if verbo == 'SEARCH_OBJECT':
        return f"{quien} {'buscan' if todos else 'busca'} un objeto {a[0]}"
    return f'{destino}.{instruccion}'


def _responde(url: str) -> bool:
    try:
        with urllib.request.urlopen(f'{url}/api/version', timeout=1):
            return True
    except (urllib.error.URLError, TimeoutError, ConnectionError):
        return False


def _apagar_servidor() -> None:
    if _servidor and _servidor.poll() is None:
        _servidor.terminate()
        try:
            _servidor.wait(5)
        except subprocess.TimeoutExpired:
            _servidor.kill()


def levantar_ollama(url: str = OLLAMA_URL) -> None:
    """Levanta `ollama serve` si no hay uno respondiendo en `url`.

    El server lanzado acá se apaga al salir del proceso (atexit). Si ya había
    uno corriendo, se usa ese y no se toca. Lanza ConnectionError si no arranca.
    """
    global _servidor
    if _responde(url):
        return
    if _servidor is None or _servidor.poll() is not None:
        ollama = shutil.which('ollama')
        if not ollama:
            raise ConnectionError('No está instalado ollama (no aparece en el PATH).')
        entorno = dict(os.environ, OLLAMA_MODELS=MODELOS_DIR,
                       OLLAMA_HOST=url.split('://', 1)[-1])
        _servidor = subprocess.Popen([ollama, 'serve'], env=entorno,
                                     stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL)
        atexit.register(_apagar_servidor)
    limite = time.time() + ARRANQUE_S
    while time.time() < limite:
        if _responde(url):
            return
        if _servidor.poll() is not None:
            break
        time.sleep(0.3)
    raise ConnectionError(f'ollama serve no arrancó en {url}. Probalo a mano con:\n'
                          f'  OLLAMA_MODELS={MODELOS_DIR} ollama serve')


def _post(url: str, ruta: str, cuerpo: dict[str, Any]) -> dict[str, Any]:
    req = urllib.request.Request(f'{url}{ruta}', json.dumps(cuerpo).encode(),
                                 {'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=TIMEOUT_S) as r:
            return json.load(r)
    except urllib.error.HTTPError as e:
        raise ConnectionError(f'Ollama respondió {e.code}: {e.read().decode()[:200]}') from e
    except (urllib.error.URLError, TimeoutError) as e:
        raise ConnectionError(
            f'Ollama no responde en {url} ({e}).') from e


def _crudo_qwen(url: str, cuerpo: dict[str, Any]) -> str:
    """El mismo pedido por /api/generate en crudo, con el template de Qwen.

    Devuelve el texto tal cual lo escribió el modelo, <tool_call> incluido.
    """
    herramientas = '\n'.join(json.dumps(t, ensure_ascii=False) for t in cuerpo['tools'])
    sistema, usuario = (m['content'] for m in cuerpo['messages'])
    prompt = ('<|im_start|>system\n' + sistema + '\n\n# Tools\n\nYou may call one '
              'or more functions to assist with the user query.\n\nYou are provided '
              'with function signatures within <tools></tools> XML tags:\n<tools>\n'
              + herramientas + '\n</tools>\n\nFor each function call, return a json '
              'object with function name and arguments within <tool_call></tool_call> '
              'XML tags:\n<tool_call>\n{"name": <function-name>, "arguments": '
              '<args-json-object>}\n</tool_call><|im_end|>\n<|im_start|>user\n'
              + usuario + '<|im_end|>\n<|im_start|>assistant\n')
    if cuerpo.get('think') is False:
        prompt += '<think>\n\n</think>\n\n'
    r = _post(url, '/api/generate', {'model': cuerpo['model'], 'raw': True,
                                     'stream': False, 'prompt': prompt,
                                     'options': cuerpo['options']})
    return r.get('response', '')


def proponer(frase: str, ids: list[str],
             poses: dict[str, tuple[float, float, float] | None] | None = None,
             arena: tuple[float, float] | None = None,
             modelo: str = MODELO, url: str = OLLAMA_URL) -> Propuesta:
    """Frase → comandos propuestos. No envía nada.

    `poses` es {id: (x, y, ángulo)} o None si el robot no se ve; va en el
    mensaje del usuario para que el modelo pueda resolver 'el más cercano' o
    'al centro'. `arena` es (ancho, alto) en mm para rechazar destinos fuera.
    Levanta Ollama si no está corriendo. Lanza ConnectionError si no responde.
    """
    levantar_ollama(url)
    frase = normalizar(frase)
    estado = []
    if arena:
        # El centro va calculado: 've al centro' salía como GT|2400|1750, las
        # dimensiones copiadas en vez de divididas. Un 1.7B no hace esa cuenta.
        estado.append(f'Arena: {arena[0]:.0f} x {arena[1]:.0f} mm, '
                      f'centro en ({arena[0] / 2:.0f}, {arena[1] / 2:.0f}).')
    for rid in ids:
        p = (poses or {}).get(rid)
        estado.append(f'Robot {rid}: ' + (f'x={p[0]:.0f} y={p[1]:.0f} ángulo={p[2]:.0f}°'
                                          if p else 'no visible'))
    usuario = frase if not estado else f"{frase}\n\n[estado]\n" + '\n'.join(estado)

    cuerpo = {'model': modelo, 'stream': False, 'tools': herramientas_ollama(),
              'options': {'temperature': 0, 'num_ctx': NUM_CTX,
                          'num_gpu': NUM_GPU},
              'messages': [{'role': 'system', 'content': _sistema(ids)},
                           {'role': 'user', 'content': usuario}]}
    # Sin pensar: con thinking genera cientos de tokens (~15 s) antes de una
    # llamada que ocupa 30. Solo los modelos que lo soportan aceptan la clave.
    if modelo.startswith('qwen3'):
        cuerpo['think'] = False

    t0 = time.time()
    respuesta = _post(url, '/api/chat', cuerpo)
    mensaje = respuesta.get('message', {})
    llamadas = mensaje.get('tool_calls') or _llamadas_en_texto(mensaje.get('content', ''))
    # Ollama 0.34.3 a veces descarta una llamada que el modelo SÍ escribió:
    # devuelve content y tool_calls vacíos con tokens generados. Visto con
    # '¿dónde están los robots?' y un robot 'no visible' en el estado; en crudo
    # el modelo había escrito <tool_call>{"name": "base_status", ...}. Se repite
    # con el template armado acá y se lee la llamada sin el parser de Ollama.
    if (not llamadas and not (mensaje.get('content') or '').strip()
            and respuesta.get('eval_count') and modelo.startswith('qwen')):
        llamadas = _llamadas_en_texto(_crudo_qwen(url, cuerpo))
    propuesta = Propuesta(segundos=time.time() - t0)
    if not llamadas:
        propuesta.texto = (mensaje.get('content') or '').strip()
        # O escribe el nombre de la herramienta como texto en vez de llamarla.
        if propuesta.texto.strip('`"\' ').lower() == NO_PUEDO:
            propuesta.texto = 'la orden no es algo que el enjambre pueda hacer'
        return propuesta
    for llamada in llamadas:
        if llamada['function'].get('name') == NO_PUEDO:
            args = llamada['function'].get('arguments') or {}
            motivo = args.get('motivo', '') if isinstance(args, dict) else str(args)
            # A veces repite el nombre de la herramienta como motivo (Webots, 2026-10-06).
            if not motivo or motivo.strip().lower() == NO_PUEDO:
                motivo = 'la orden no es algo que el enjambre pueda hacer'
            propuesta.texto = motivo
            propuesta.comandos = []
            return propuesta
        armado = _armar(llamada, frase, ids, arena, propuesta.avisos)
        if armado:
            propuesta.comandos.append(armado)
    # La misma instrucción a cada robot conectado es un BROADCAST: 'exploren la
    # arena al azar' volvía como cuatro RANDOMW, uno por robot (2026-10-06).
    for instruccion in dict.fromkeys(i for _, i in propuesta.comandos):
        destinos = {d for d, i in propuesta.comandos if i == instruccion}
        if len(ids) > 1 and destinos == set(ids):
            primero = next(k for k, c in enumerate(propuesta.comandos) if c[1] == instruccion)
            propuesta.comandos = [c for c in propuesta.comandos if c[1] != instruccion]
            propuesta.comandos.insert(primero, ('BROADCAST', instruccion))
    # Una misión ocupa a todo el enjambre hasta terminar: cualquier otra
    # maniobra en la misma propuesta la rompe. 'encuentren algo verde y después
    # júntense alrededor' volvía como BUSCAR|verde|reunir + MEET al centro, y el
    # MEET habría cortado la búsqueda apenas salía (banco, 2026-10-06).
    misiones = [c for c in propuesta.comandos if c[1].startswith('BUSCAR|')]
    if misiones and len(propuesta.comandos) > 1:
        propuesta.avisos.append('descarto lo que venía con la misión: '
                                + ', '.join(f'{d}.{i}' for d, i in propuesta.comandos
                                            if (d, i) != misiones[0]))
        propuesta.comandos = misiones[:1]
    # Un ABORT_NAV DESPUÉS de una maniobra la cancela apenas sale. 'rompan el
    # círculo y dispérsense' volvía como DISPERSE + ABORT_NAV, en ese orden, y
    # en Webots los robots no se movieron (2026-09-23). Detener y después
    # actuar es el único orden con sentido.
    paradas = [c for c in propuesta.comandos if c[1] == 'ABORT_NAV']
    if paradas and len(propuesta.comandos) > 1 and propuesta.comandos[0][1] != 'ABORT_NAV':
        propuesta.comandos = paradas + [c for c in propuesta.comandos
                                        if c[1] != 'ABORT_NAV']
        propuesta.avisos.append('ABORT_NAV adelantado: después de la maniobra '
                                'la habría cancelado')
    return propuesta


if __name__ == '__main__':
    import sys
    frase = ' '.join(sys.argv[1:]) or 'formen una línea con el robot 1 de líder'
    p = proponer(frase, ['1', '2', '3', '4'], arena=(2400, 1750))
    for d, i in p.comandos:
        print(f'{d}.{i}')
    for a in p.avisos:
        print(f'Aviso: {a}')
    if p.texto:
        print(f'(sin comando) {p.texto}')
    print(f'[{p.segundos:.1f}s]')
