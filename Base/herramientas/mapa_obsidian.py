#!/usr/bin/env python3
"""Genera un mapa navegable del firmware como vault de Obsidian.

Lee el código de Controller/AttaBot y escribe una nota por función, por estado
de la máquina de estados, por comando del protocolo, por mensaje que emite el
robot y por archivo, enlazadas entre sí con [[...]]. Abierta la carpeta como
vault, la vista de grafo muestra el sistema entero conectado.

Todo sale del código: los textos son los recuadros de documentación de cada
función, y los enlaces se deducen de las llamadas, de las asignaciones a
`state`, de lo que se encola en `fsmInstruction` y de la cadena de
DispatchCommand. Por eso el mapa no se desactualiza: después de cambiar el
firmware se vuelve a correr el script. Solo se reescribe la carpeta Firmware/
y el índice; las notas propias y la configuración de Obsidian se conservan.

Uso:
  python3 Base/herramientas/mapa_obsidian.py
  python3 Base/herramientas/mapa_obsidian.py --salida ~/otra/carpeta
"""
import argparse
import json
import re
import shutil
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
FIRMWARE = REPO / 'Controller' / 'AttaBot'
SALIDA_POR_DEFECTO = Path.home() / 'Documents' / 'attabot-notas' / 'mapa'

UTILITARIAS = {'SendMessage', 'MessageDebugf', 'DegToArc', 'DegToRad',
               'CalculateDistance', 'NormalizeAngle', 'SeparateCommand'}
PALABRAS_RESERVADAS = {'if', 'for', 'while', 'switch', 'return', 'sizeof',
                       'else', 'case', 'static_cast', 'reinterpret_cast'}
MENSAJES_IGNORADOS = {'DEBUG'}
DESTINOS = {'Base', 'Broadcast'}

COLORES_GRAFO = {
    'funcion': 0x4A90D9,
    'metodo': 0x7FB3E6,
    'estado': 0xE67E22,
    'comando': 0x27AE60,
    'mensaje': 0xC0392B,
}
# Las notas de índice (archivos, Índice, Parámetros) sirven para navegar pero en
# el grafo son centros que no explican nada: se ocultan con este filtro.
FILTRO_GRAFO = '-tag:#indice'


def limpiar_codigo(texto):
    """Reemplaza comentarios y literales de texto por espacios.

    Conserva la longitud y los saltos de línea, así las posiciones del texto
    limpio sirven para indexar el original.

    Parámetros:
    - texto (str): código C++.

    Retorna:
    - str: el mismo código sin comentarios ni contenido de literales.
    """
    salida = list(texto)
    i = 0
    n = len(texto)
    while i < n:
        if texto.startswith('//', i):
            while i < n and texto[i] != '\n':
                salida[i] = ' '
                i += 1
        elif texto.startswith('/*', i):
            while i < n and not texto.startswith('*/', i):
                if texto[i] != '\n':
                    salida[i] = ' '
                i += 1
            if i < n:
                salida[i] = salida[i + 1] = ' '
                i += 2
        elif texto[i] in '"\'':
            cierre = texto[i]
            i += 1
            while i < n and texto[i] != cierre:
                if texto[i] == '\\':
                    salida[i] = ' '
                    i += 1
                if i < n and texto[i] != '\n':
                    salida[i] = ' '
                i += 1
            i += 1
        else:
            i += 1
    return ''.join(salida)


def fin_de_bloque(limpio, apertura):
    """Encuentra la llave que cierra el bloque abierto en `apertura`.

    Parámetros:
    - limpio (str): código sin comentarios ni literales.
    - apertura (int): posición de la llave de apertura.

    Retorna:
    - int: posición de la llave de cierre.
    """
    profundidad = 0
    for i in range(apertura, len(limpio)):
        if limpio[i] == '{':
            profundidad += 1
        elif limpio[i] == '}':
            profundidad -= 1
            if profundidad == 0:
                return i
    return len(limpio) - 1


def recuadro_encima(lineas, inicio):
    """Extrae el texto del recuadro de documentación que precede a una línea.

    Parámetros:
    - lineas (list[str]): el archivo original, por líneas.
    - inicio (int): índice de la primera línea de la firma.

    Retorna:
    - str: el texto del recuadro, sin las barras ni los bordes de asteriscos.
    """
    texto = []
    i = inicio - 1
    while i >= 0 and lineas[i].strip().startswith('//'):
        texto.insert(0, lineas[i].strip())
        i -= 1
    limpio = []
    for linea in texto:
        if re.fullmatch(r'//\*{3,}', linea):
            continue
        limpio.append(re.sub(r'^//\s?', '', linea))
    return '\n'.join(limpio).strip()


def buscar_funciones(archivo):
    """Encuentra las funciones y métodos definidos en un archivo.

    Reconoce las funciones de nivel superior y los métodos definidos dentro de
    un struct. Los métodos se nombran Struct.Metodo; lo mismo las definiciones
    fuera de la clase (Struct::Metodo).

    Parámetros:
    - archivo (Path): archivo .ino o .h.

    Retorna:
    - list[dict]: una entrada por función con nombre, archivo, línea, firma,
      documentación, cuerpo (original y limpio) y struct al que pertenece.
    """
    original = archivo.read_text(encoding='utf-8')
    limpio = limpiar_codigo(original)
    lineas = original.split('\n')
    lineas_limpias = limpio.split('\n')
    offsets = [0]
    for linea in lineas:
        offsets.append(offsets[-1] + len(linea) + 1)

    funciones = []
    struct_actual = None
    fin_struct = -1
    i = 0
    while i < len(lineas_limpias):
        linea = lineas_limpias[i]
        if offsets[i] > fin_struct:
            struct_actual = None
        m_struct = re.match(r'struct (\w+)\s*\{', linea)
        if m_struct:
            struct_actual = m_struct.group(1)
            fin_struct = fin_de_bloque(limpio, offsets[i] + linea.index('{'))
            i += 1
            continue
        nivel_superior = linea and not linea[0].isspace()
        metodo = struct_actual and re.match(r'\t[^\t\s]', linea)
        if not (nivel_superior or metodo) or linea.lstrip().startswith(('#', '}')):
            i += 1
            continue
        firma = ''
        j = i
        while j < len(lineas_limpias):
            firma += lineas_limpias[j] + '\n'
            if '{' in lineas_limpias[j] or ';' in lineas_limpias[j]:
                break
            j += 1
        antes_llave = firma.split('{')[0]
        es_definicion = ('{' in firma and ';' not in antes_llave and '(' in antes_llave
                         and '=' not in antes_llave.split('(')[0]
                         and not re.match(r'\s*(struct|enum|class|namespace|typedef)\b', firma))
        if not es_definicion:
            i = j + 1
            continue
        nombre = re.findall(r'([\w:~]+)\s*\(', antes_llave)[0]
        if nombre in PALABRAS_RESERVADAS or (struct_actual and nombre == struct_actual):
            i = j + 1
            continue
        nombre = nombre.replace('::', '.')
        if metodo and struct_actual:
            nombre = f'{struct_actual}.{nombre}'
        apertura = offsets[j] + lineas_limpias[j].index('{')
        cierre = fin_de_bloque(limpio, apertura)
        funciones.append({
            'nombre': nombre,
            'archivo': archivo.name,
            'linea': i + 1,
            'firma': ' '.join(original[offsets[i]:apertura].split()),
            'doc': recuadro_encima(lineas, i),
            'cuerpo': original[apertura:cierre + 1],
            'cuerpo_limpio': limpio[apertura:cierre + 1],
            'struct': nombre.split('.')[0] if '.' in nombre else None,
        })
        fin_linea = limpio.count('\n', 0, cierre)
        i = max(fin_linea + 1, j + 1)
    return funciones


def buscar_globales(archivos):
    """Relaciona cada objeto global y cada miembro de struct con su tipo.

    Parámetros:
    - archivos (list[Path]): archivos del firmware.

    Retorna:
    - dict[str, str]: nombre del objeto → nombre del tipo.
    """
    tipos = {}
    for archivo in archivos:
        for linea in limpiar_codigo(archivo.read_text(encoding='utf-8')).split('\n'):
            m = re.match(r'\t?([A-Z]\w+)\s+(\w+)\s*[;(]', linea)
            if m:
                tipos[m.group(2)] = m.group(1)
    return tipos


def buscar_constantes(archivo):
    """Lee las constantes globales con su valor y su comentario.

    Parámetros:
    - archivo (Path): AttaBot.ino.

    Retorna:
    - dict[str, dict]: nombre → {'valor': texto, 'doc': comentario de encima}.
    """
    lineas = archivo.read_text(encoding='utf-8').split('\n')
    constantes = {}
    for i, linea in enumerate(lineas):
        m = re.match(r'const [\w:<>, ]+?\b(\w+)\s*=\s*(.+?);', linea)
        if m:
            constantes[m.group(1)] = {'valor': m.group(2).strip(),
                                      'doc': recuadro_encima(lineas, i)}
    return constantes


def buscar_estados(archivo_utils):
    """Lee los valores del enum RobotState.

    Parámetros:
    - archivo_utils (Path): utils.h.

    Retorna:
    - list[str]: los estados, en orden.
    """
    texto = limpiar_codigo(archivo_utils.read_text(encoding='utf-8'))
    cuerpo = re.search(r'enum RobotState\s*\{(.*?)\}', texto, re.S).group(1)
    return [re.match(r'\s*(\w+)', v).group(1) for v in cuerpo.split(',') if v.strip()]


def mensajes_emitidos(cuerpo, cuerpo_limpio):
    """Encuentra los mensajes del protocolo que manda una función.

    Solo cuentan los textos que salen por UDP: los que están dentro de una
    llamada a SendMessage o del snprintf que arma el mensaje. El nombre es la
    palabra en mayúsculas con que empieza el texto (LEADER_POSITION|..., COLOR:
    ..., READY). Se toma el primer texto de la llamada, que es el que nombra al
    mensaje; los demás son valores que van adentro. También cuenta el texto que
    se guarda antes en una variable `message`, como hacen SendPose y
    StateMessageBase.

    Parámetros:
    - cuerpo (str): cuerpo original de la función.
    - cuerpo_limpio (str): el mismo cuerpo sin comentarios ni literales.

    Retorna:
    - set[str]: nombres de los mensajes.
    """
    mensajes = set()
    for llamada in re.finditer(r'\b(SendMessage|snprintf)\s*\(', cuerpo_limpio):
        apertura = llamada.end() - 1
        profundidad = 0
        for cierre in range(apertura, len(cuerpo_limpio)):
            if cuerpo_limpio[cierre] == '(':
                profundidad += 1
            elif cuerpo_limpio[cierre] == ')':
                profundidad -= 1
                if profundidad == 0:
                    break
        textos = [t for t in re.findall(r'"((?:[^"\\]|\\.)*)"', cuerpo[apertura:cierre])
                  if t not in DESTINOS]
        nombre = re.match(r'([A-Z][A-Z_]{2,})(?=[|:]|$)', textos[0]) if textos else None
        if nombre and nombre.group(1) not in MENSAJES_IGNORADOS:
            mensajes.add(nombre.group(1))
    for nombre in re.findall(r'\bmessage\s*=\s*"([A-Z][A-Z_]{2,})(?=[|:"])', cuerpo):
        mensajes.add(nombre)
    return mensajes


def analizar(funciones, tipos, estados, constantes):
    """Deduce las relaciones entre funciones, estados, comandos y mensajes.

    Parámetros:
    - funciones (list[dict]): lo que devuelve buscar_funciones.
    - tipos (dict): lo que devuelve buscar_globales.
    - estados (list[str]): lo que devuelve buscar_estados.
    - constantes (dict): lo que devuelve buscar_constantes.

    Retorna:
    - dict: relaciones listas para escribir las notas.
    """
    nombres = {f['nombre'] for f in funciones}
    llama = defaultdict(set)
    llamada_por = defaultdict(set)
    pasa_a = defaultdict(set)
    encola = defaultdict(set)
    emite = defaultdict(set)
    usa = defaultdict(set)
    ejecuta_estado = {}
    comandos = {}

    for f in funciones:
        cuerpo = f['cuerpo_limpio']
        nombre = f['nombre']
        for llamado in re.findall(r'(?<![\w.])(\w+)\s*\(', cuerpo):
            if llamado in nombres and llamado != nombre:
                llama[nombre].add(llamado)
            elif f['struct'] and f"{f['struct']}.{llamado}" in nombres:
                llama[nombre].add(f"{f['struct']}.{llamado}")
        for registrada in re.findall(r'attachInterrupt\s*\([^,]+\),\s*(\w+)', cuerpo):
            if registrada in nombres:
                llama[nombre].add(registrada)
        for objeto, metodo in re.findall(r'\b(\w+)\.(\w+)\s*\(', cuerpo):
            tipo = tipos.get(objeto)
            if tipo and f'{tipo}.{metodo}' in nombres:
                llama[nombre].add(f'{tipo}.{metodo}')
        for destino in re.findall(r'\bstate\s*=\s*(\w+)', cuerpo):
            if destino in estados:
                pasa_a[nombre].add(destino)
        for encolado in re.findall(r'fsmInstruction\[0\]\s*=\s*(\w+)', cuerpo):
            if encolado in estados:
                encola[nombre].add(encolado)
        for mensaje in mensajes_emitidos(f['cuerpo'], cuerpo):
            emite[nombre].add(mensaje)
        for constante in constantes:
            if re.search(rf'\b{constante}\b', cuerpo):
                usa[nombre].add(constante)
        if nombre == 'loop':
            for estado, funcion in re.findall(r'case (\w+):\s*(\w+)\(', cuerpo):
                ejecuta_estado[estado] = funcion
        if nombre == 'DispatchCommand':
            for rama in re.split(r'\}\s*else\s+if|\bif\s*\(', f['cuerpo'])[1:]:
                handler = re.search(r'(Handle\w+)\(', rama)
                for comando in re.findall(r'command == "(\w+)"', rama):
                    if handler:
                        comandos[comando] = handler.group(1)

    for origen, destinos in llama.items():
        for destino in destinos:
            llamada_por[destino].add(origen)
    return {'llama': llama, 'llamada_por': llamada_por, 'pasa_a': pasa_a,
            'encola': encola, 'emite': emite, 'usa': usa,
            'ejecuta_estado': ejecuta_estado, 'comandos': comandos}


def enlace(nombre):
    """Arma el enlace a una función, o su nombre en código si es utilitaria.

    Parámetros:
    - nombre (str): nombre de la función.

    Retorna:
    - str: [[nombre]] o `nombre`.
    """
    return f'`{nombre}`' if nombre in UTILITARIAS else f'[[{nombre}]]'


def lista(titulo, elementos):
    """Arma una sección de la nota con una lista, o nada si está vacía.

    Parámetros:
    - titulo (str): encabezado de la sección.
    - elementos (iterable[str]): renglones ya formateados.

    Retorna:
    - str: la sección en markdown.
    """
    elementos = sorted(elementos)
    if not elementos:
        return ''
    return f'\n## {titulo}\n' + '\n'.join(f'- {e}' for e in elementos) + '\n'


def escribir(ruta, etiqueta, cuerpo, extra=''):
    """Escribe una nota con su frontmatter.

    Parámetros:
    - ruta (Path): archivo de la nota.
    - etiqueta (str): tag de Obsidian, que decide el color en el grafo.
    - cuerpo (str): contenido en markdown.
    - extra (str): líneas adicionales para el frontmatter.
    """
    ruta.parent.mkdir(parents=True, exist_ok=True)
    ruta.write_text(f'---\ntags: [{etiqueta}]\n{extra}---\n{cuerpo}', encoding='utf-8')


def escribir_vault(salida, funciones, rel, estados, constantes, archivos):
    """Escribe todas las notas del firmware y el índice.

    Parámetros:
    - salida (Path): carpeta del vault.
    - funciones (list[dict]): funciones encontradas.
    - rel (dict): relaciones de analizar().
    - estados (list[str]): estados de la FSM.
    - constantes (dict): constantes globales.
    - archivos (list[Path]): archivos del firmware.
    """
    base = salida / 'Firmware'
    if base.exists():
        shutil.rmtree(base)
    comandos_por_handler = defaultdict(set)
    for comando, handler in rel['comandos'].items():
        comandos_por_handler[handler].add(comando)
    comandos = set(rel['comandos'])
    handlers = set(rel['comandos'].values())
    estado_de = {f: e for e, f in rel['ejecuta_estado'].items()}

    def es_despacho(origen, destino):
        return ((origen == 'DispatchCommand' and destino in handlers)
                or (origen == 'loop' and destino in estado_de))

    def efectos(funcion):
        alcanzadas, pendientes = set(), [funcion]
        while pendientes:
            actual = pendientes.pop()
            if actual in alcanzadas or actual in UTILITARIAS:
                continue
            alcanzadas.add(actual)
            pendientes.extend(x for x in rel['llama'][actual] if not es_despacho(actual, x))
        return set().union(*(rel['pasa_a'][x] | rel['encola'][x] for x in alcanzadas))

    encolables = set().union(*rel['encola'].values())
    emisores = defaultdict(set)
    for funcion, mensajes in rel['emite'].items():
        for mensaje in mensajes:
            emisores[mensaje].add(funcion)

    for f in funciones:
        n = f['nombre']
        if n in UTILITARIAS:
            continue
        cuerpo = f'# {n}\n\n'
        if f['doc']:
            cuerpo += '\n'.join('> ' + l if l else '>' for l in f['doc'].split('\n')) + '\n\n'
        cuerpo += f"**Archivo:** [[{f['archivo']}]] · línea {f['linea']}\n\n"
        cuerpo += f"```cpp\n{f['firma']}\n```\n"
        if n in handlers:
            cuerpo += '\nLa despacha `DispatchCommand` al llegar el comando.\n'
        if n in estado_de:
            cuerpo += (f'\nLa ejecuta `loop` en cada vuelta mientras el robot esta en '
                       f'[[Estado {estado_de[n]}]].\n')
        cuerpo += lista('Responde al comando', [f'[[Comando {c}]]' for c in comandos_por_handler[n]])
        cuerpo += lista('Llama a', [enlace(x) for x in rel['llama'][n] if not es_despacho(n, x)])
        cuerpo += lista('La llaman', [enlace(x) for x in rel['llamada_por'][n] if not es_despacho(x, n)])
        if n == 'DispatchCommand':
            cuerpo += lista('Despacha', [f'`{c}` → `{h}`' for c, h in rel['comandos'].items()])
        if n == 'loop':
            cuerpo += lista('Ejecuta segun el estado',
                            [f'`{e}` → `{x}`' for e, x in rel['ejecuta_estado'].items()])
        cuerpo += lista('Pasa al estado', [f'[[Estado {e}]]' for e in rel['pasa_a'][n]])
        cuerpo += lista('Encola', [f'[[Estado {e}]]' for e in rel['encola'][n]])
        cuerpo += lista('Emite', [f'[[Mensaje {m}]]' for m in rel['emite'][n]])
        if rel['usa'][n]:
            cuerpo += '\n## Parámetros que usa\n' + ', '.join(f'`{c}`' for c in sorted(rel['usa'][n])) + '\n'
        etiqueta = 'metodo' if f['struct'] else 'funcion'
        escribir(base / 'Funciones' / f'{n}.md', etiqueta, cuerpo,
                 f"archivo: {f['archivo']}\nlinea: {f['linea']}\n")

    for e in estados:
        ejecutor = rel['ejecuta_estado'].get(e)
        cuerpo = f'# Estado {e}\n\n'
        if ejecutor:
            cuerpo += f'Lo ejecuta {enlace(ejecutor)} en cada vuelta de `loop`.\n'
        siguientes = efectos(ejecutor) - {e} if ejecutor else set()
        if ejecutor == 'StateReadInstruction':
            siguientes |= encolables
            cuerpo += ('\nPasa al estado que saca de la cola, que puede ser cualquiera de los '
                       'que alguien encola.\n')
        previos = {x for x, f in rel['ejecuta_estado'].items()
                   if x != e and (e in efectos(f)
                                  or (f == 'StateReadInstruction' and e in encolables))}
        cuerpo += lista('Puede seguir con', [f'[[Estado {x}]]' for x in siguientes])
        cuerpo += lista('Viene de', [f'[[Estado {x}]]' for x in previos])
        cuerpo += lista('Pasan a este estado', [enlace(x) for x, v in rel['pasa_a'].items() if e in v])
        cuerpo += lista('Lo encolan', [enlace(x) for x, v in rel['encola'].items() if e in v])
        escribir(base / 'Estados' / f'Estado {e}.md', 'estado', cuerpo)

    for comando, handler in rel['comandos'].items():
        cuerpo = f'# Comando {comando}\n\nLo atiende {enlace(handler)}, despachado por `DispatchCommand`.\n'
        if comando in emisores:
            cuerpo += lista('Lo mandan otros robots desde', [enlace(x) for x in emisores[comando]])
        escribir(base / 'Comandos' / f'Comando {comando}.md', 'comando', cuerpo)

    for mensaje, desde in emisores.items():
        cuerpo = f'# Mensaje {mensaje}\n\nTexto que el robot manda por UDP (a la Base o a otros robots).\n'
        if mensaje in comandos:
            cuerpo += f'\nOtro robot lo recibe como [[Comando {mensaje}]].\n'
        cuerpo += lista('Lo emite', [enlace(x) for x in desde])
        escribir(base / 'Mensajes' / f'Mensaje {mensaje}.md', 'mensaje', cuerpo)

    for archivo in archivos:
        texto = archivo.read_text(encoding='utf-8').split('\n')
        cabecera = []
        for linea in texto:
            if not linea.startswith('//'):
                break
            cabecera.append(re.sub(r'^//\s?', '', linea))
        propias = [f for f in funciones if f['archivo'] == archivo.name]
        cuerpo = f'# {archivo.name}\n\n' + '\n'.join(cabecera).strip() + '\n'
        cuerpo += '\n## Funciones\n' + '\n'.join(
            f"- {enlace(f['nombre'])} (línea {f['linea']})" for f in propias) + '\n'
        escribir(base / 'Archivos' / f'{archivo.name}.md', 'indice', cuerpo)

    parametros = '# Parámetros del firmware\n\nConstantes globales de AttaBot.ino, con su valor y su porqué.\n'
    for nombre, c in sorted(constantes.items()):
        parametros += f"\n## `{nombre}` = `{c['valor']}`\n"
        if c['doc']:
            parametros += c['doc'] + '\n'
    escribir(base / 'Parámetros.md', 'indice', parametros)

    indice = ('# Mapa del firmware AttaBot\n\n'
              'Generado desde el código por `Base/herramientas/mapa_obsidian.py`. No editar a '
              'mano lo que está en Firmware/: se reescribe en cada corrida.\n\n'
              '**Cómo leerlo:** los comandos llegan por UDP a [[DispatchCommand]], que los reparte '
              'a su handler. Los handlers encolan estados; [[loop]] ejecuta el estado en curso y '
              '[[StateReadInstruction]] saca el siguiente de la cola.\n\n'
              'Colores del grafo: funciones azul, métodos celeste, estados naranja, comandos '
              'verde, mensajes rojo. El grafo oculta las notas de índice (esta, los archivos y '
              'los parámetros), y los estados se enlazan entre sí: siguiendo los naranjas se ve '
              'la máquina de estados. Tampoco se enlazan DispatchCommand y loop con lo que '
              'despachan, porque cada comando y cada estado ya se une a su función. Las '
              'funciones utilitarias ('
              + ', '.join(f'`{u}`' for u in sorted(UTILITARIAS)) +
              ') no se enlazan, porque las llama casi todo.\n\n'
              '## Archivos\n' + '\n'.join(f'- [[{a.name}]]' for a in archivos) + '\n'
              '- [[Parámetros]]\n'
              '\n## Estados\n' + '\n'.join(f'- [[Estado {e}]]' for e in estados) + '\n'
              '\n## Comandos\n' + '\n'.join(f'- [[Comando {c}]]' for c in sorted(comandos)) + '\n')
    escribir(salida / 'Índice.md', 'indice', indice)


def configurar_grafo(salida):
    """Fija los colores del grafo por tipo de nota y el filtro que oculta los
    índices.

    Conserva el resto de la configuración que el usuario haya cambiado en
    Obsidian. Si Obsidian está abierto, hay que cerrar y volver a abrir la vista
    de grafo para que lo tome.

    Parámetros:
    - salida (Path): carpeta del vault.
    """
    config = salida / '.obsidian' / 'graph.json'
    config.parent.mkdir(parents=True, exist_ok=True)
    try:
        ajustes = json.loads(config.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        ajustes = {}
    ajustes['colorGroups'] = [{'query': f'tag:#{tag}', 'color': {'a': 1, 'rgb': rgb}}
                              for tag, rgb in COLORES_GRAFO.items()]
    ajustes['search'] = FILTRO_GRAFO
    ajustes.setdefault('showTags', False)
    config.write_text(json.dumps(ajustes, indent=2) + '\n', encoding='utf-8')


def main():
    """Lee el firmware y escribe el vault."""
    parser = argparse.ArgumentParser(description='Mapa del firmware como vault de Obsidian.')
    parser.add_argument('--salida', type=Path, default=SALIDA_POR_DEFECTO,
                        help=f'carpeta del vault (por defecto {SALIDA_POR_DEFECTO})')
    args = parser.parse_args()
    salida = args.salida.expanduser()

    archivos = [FIRMWARE / 'AttaBot.ino'] + sorted(
        p for p in FIRMWARE.glob('*.ino') if p.name != 'AttaBot.ino') + [FIRMWARE / 'utils.h']
    funciones = [f for a in archivos for f in buscar_funciones(a)]
    tipos = buscar_globales(archivos)
    estados = buscar_estados(FIRMWARE / 'utils.h')
    constantes = buscar_constantes(FIRMWARE / 'AttaBot.ino')
    rel = analizar(funciones, tipos, estados, constantes)
    escribir_vault(salida, funciones, rel, estados, constantes, archivos)
    configurar_grafo(salida)

    enlaces = sum(len(v) for v in rel['llama'].values())
    print(f'Mapa escrito en {salida}')
    print(f'  {len(funciones)} funciones, {len(estados)} estados, {len(rel["comandos"])} comandos, '
          f'{len(set().union(*rel["emite"].values()))} mensajes, {enlaces} llamadas')


if __name__ == '__main__':
    main()
