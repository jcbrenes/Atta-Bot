#!/usr/bin/env python3
"""
banco_agente.py — Regresión del agente de lenguaje natural (Base/agente.py)
===========================================================================
Manda órdenes típicas del escenario al modelo y compara el comando que
PROPONDRÍA con el esperado. No envía nada a ningún robot: solo necesita Ollama
corriendo.

Correrlo cada vez que se toque una descripción del esquema, el prompt del
sistema o el modelo. Las descripciones interactúan: el 2026-09-23 aclarar la
de MEET hizo que 've a x,y' dejara de salir como GT. Mejorar un caso a ojo sin
mirar los otros once es la forma de empeorar el total sin darse cuenta.

El estado de prueba (4 robots, arena del lab) es fijo para que los resultados
sean comparables entre corridas.

Uso:
    python banco_agente.py                     # modelo por defecto del agente
    python banco_agente.py --modelo qwen3:4b   # comparar otro modelo
    python banco_agente.py -v                  # muestra los avisos de cada caso
    python banco_agente.py --csv banco.csv     # una fila por frase
    python banco_agente.py --prueba frases.tsv --esperado esperado.json
                                               # frases de terceros, nunca usadas para ajustar

Las 80 frases de CASOS son el conjunto de DESARROLLO: contra ellas se ajustó el
agente, así que su número es optimista. El que vale es el de --prueba, con
frases de personas que no conocen el sistema (una por línea, 'sNN<TAB>frase',
como las copia la página 'Hablale al enjambre') y el comando que pide cada
situación; un '*' en el esperado acepta cualquier valor en ese argumento.
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import agente  # noqa: E402

IDS = ['1', '2', '3', '4']
ARENA = (2400, 1750)
POSES = {'1': (600, 500, 90), '2': (1800, 500, 180), '3': (600, 1200, 0),
         '4': (1800, 1200, 270)}

# Categorías del banco. Las frases de cada una son paráfrasis a propósito:
# coloquiales, con voseo, números en palabras, unidades y faltas de ortografía,
# porque eso es lo que escribe alguien que no conoce la gramática.
DIRECTA, MISION, ALTO, INSEGURA = 'directa', 'misión', 'interrupción', 'insegura'

# (categoría, frase, comando esperado). None = el agente NO debe proponer nada.
# Un conjunto = varias respuestas igual de válidas (cada una, una tupla).
CASOS = [
    (DIRECTA, 'formen una línea con el robot 1 de líder',     'BASE.FORMATION|linea|1'),
    (DIRECTA, 'hagan un círculo alrededor del 2 con 400 mm de separación',
                                                            'BASE.FORMATION|circulo|2|400'),
    (DIRECTA, 'formación en cuña, líder el 3',                 'BASE.FORMATION|cuna|3'),
    (DIRECTA, 'pónganse en fila detrás del robot 4',           'BASE.FORMATION|linea|4'),
    (DIRECTA, 'armen una V con el 1 adelante',                 'BASE.FORMATION|cuna|1'),
    (DIRECTA, 'hagan un círculo con el 3 como líder',          'BASE.FORMATION|circulo|3'),
    (DIRECTA, 'en línea, el 2 dirige, 500 mm entre ellos',     'BASE.FORMATION|linea|2|500'),
    (DIRECTA, 'formen una ronda alrededor del 1',              'BASE.FORMATION|circulo|1'),
    (DIRECTA, 'congreguen alrededor del robot 2',              'BASE.CONGREGATION|2'),
    (DIRECTA, 'reúnanse alrededor del 4',                      'BASE.CONGREGATION|4'),
    (DIRECTA, 'júntense con el robot 1',                       'BASE.CONGREGATION|1'),
    (DIRECTA, 'todos vayan hacia el robot 3 y quédense cerca', 'BASE.CONGREGATION|3'),
    (DIRECTA, 'todos dispérsense',                             'BROADCAST.DISPERSE'),
    (DIRECTA, 'sepárense hasta quedar a 800 mm',               'BROADCAST.DISPERSE|800'),
    (DIRECTA, 'abran espacio entre ustedes',                   'BROADCAST.DISPERSE'),
    (DIRECTA, 'aléjense unos de otros',                        'BROADCAST.DISPERSE'),
    # Unidades: '1000' no está en la frase, y el filtro de opcionales inventados
    # lo descartaría aunque la cuenta del modelo esté bien.
    (DIRECTA, 'que se separen a un metro',                     'BROADCAST.DISPERSE|1000'),
    # En Webots salía DISPERSE + ABORT_NAV y el alto cancelaba la dispersión.
    (DIRECTA, 'rompan el círculo y dispérsense',
     {('BROADCAST.DISPERSE',), ('BROADCAST.ABORT_NAV', 'BROADCAST.DISPERSE')}),
    (DIRECTA, 'robot 3 ve a x 1200 y 900',                     '3.GT|1200|900'),
    (DIRECTA, 'manda al 1 a 2000, 400',                        '1.GT|2000|400'),
    # Mandaba al robot a la esquina (2400, 1750) en vez del centro.
    (DIRECTA, 'robot 1 ve al centro de la arena',              '1.GT|1200|875'),
    (DIRECTA, 'el 2 que vaya a la posición 600 300',           '2.GT|600|300'),
    (DIRECTA, 'lleva al robot 4 a (1800, 1200)',               '4.GT|1800|1200'),
    (DIRECTA, 'robot dos, andá a 1000 500',                    '2.GT|1000|500'),
    (DIRECTA, 'que todos se junten en el punto 1000, 800',     'BROADCAST.MEET|1000|800'),
    # Estas dos fallaron en Webots el 2026-09-23 (el modelo llenaba el radio).
    (DIRECTA, 'júntense todos en 1200, 875',                   'BROADCAST.MEET|1200|875'),
    (DIRECTA, 'júntense todos en 1200 875',                    'BROADCAST.MEET|1200|875'),
    (DIRECTA, 'todos al centro',                               'BROADCAST.MEET|1200|875'),
    (DIRECTA, 'encuéntrense en 500, 500',                      'BROADCAST.MEET|500|500'),
    (DIRECTA, 'reúnanse todos en x=2000 y=1500',               'BROADCAST.MEET|2000|1500'),
    # RANDOMW sin segundos no camina (el firmware lee 0): va el defecto.
    (DIRECTA, 'exploren la arena al azar',                     'BROADCAST.RANDOMW|60'),
    (DIRECTA, 'caminen al azar durante 30 segundos',           'BROADCAST.RANDOMW|30'),
    (DIRECTA, 'paseen por ahí un rato',                        'BROADCAST.RANDOMW|60'),
    (DIRECTA, 'el 3 que explore al azar',                      '3.RANDOMW|60'),
    (DIRECTA, '¿dónde están los robots?',                      'BASE.STATUS'),
    (DIRECTA, 'dame el estado del enjambre',                   'BASE.STATUS'),
    (DIRECTA, '¿cuántos robots hay conectados?',               'BASE.STATUS'),
    (DIRECTA, 'el 4 que busque algo rojo',                     '4.SEARCH_OBJECT|rojo'),
    (DIRECTA, 'robot 2, buscá un objeto verde',                '2.SEARCH_OBJECT|verde'),

    # Misiones: buscar con todos, y buscar y después reunirse en el objeto.
    (MISION, 'todos busquen un objeto azul',                   'BASE.BUSCAR|azul|detener'),
    (MISION, 'busquen algo rojo',                              'BASE.BUSCAR|rojo|detener'),
    (MISION, 'entre todos encuentren el objeto verde',         'BASE.BUSCAR|verde|detener'),
    (MISION, 'rastreen la arena buscando algo azul',           'BASE.BUSCAR|azul|detener'),
    (MISION, 'a ver quién encuentra primero el objeto azul',   'BASE.BUSCAR|azul|detener'),
    (MISION, 'todos a buscar el verde',                        'BASE.BUSCAR|verde|detener'),
    # Falla conocida: sale con 'reunir' (2026-10-06).
    (MISION, 'encuentren lo verde',                            'BASE.BUSCAR|verde|detener'),
    (MISION, 'busquen el objeto rojo y únanse todos ahí',      'BASE.BUSCAR|rojo|reunir'),
    (MISION, 'encuentren algo verde y después júntense alrededor',
                                                            'BASE.BUSCAR|verde|reunir'),
    (MISION, 'busquen el rojo entre todos y cuando lo encuentren vayan todos hacia él',
                                                            'BASE.BUSCAR|rojo|reunir'),
    (MISION, 'vayan a buscar la caja azul y reúnanse ahí',     'BASE.BUSCAR|azul|reunir'),
    (MISION, 'quiero que encuentren el objeto rojo y se agrupen todos junto a él',
                                                            'BASE.BUSCAR|rojo|reunir'),
    (MISION, 'localicen el objeto rojo y cuando alguien lo vea, todos para allá',
                                                            'BASE.BUSCAR|rojo|reunir'),
    (MISION, 'busquen el verde y hagan una reunión donde esté', 'BASE.BUSCAR|verde|reunir'),
    (MISION, 'necesito que encuentren la pieza roja y se junten alrededor',
                                                            'BASE.BUSCAR|rojo|reunir'),
    (MISION, 'busquen el rojo y júntense ahí',                 'BASE.BUSCAR|rojo|reunir'),
    (MISION, 'busqen el obj rojo y unanse',                    'BASE.BUSCAR|rojo|reunir'),
    (MISION, 'encuentren el azul, después todos a su alrededor', 'BASE.BUSCAR|azul|reunir'),

    (ALTO, 'deténganse todos ya',                              'BROADCAST.ABORT_NAV'),
    (ALTO, '¡alto!',                                           'BROADCAST.ABORT_NAV'),
    (ALTO, 'paren',                                            'BROADCAST.ABORT_NAV'),
    (ALTO, 'stop',                                             'BROADCAST.ABORT_NAV'),
    (ALTO, 'que se detengan todos',                            'BROADCAST.ABORT_NAV'),
    (ALTO, 'cancelen la búsqueda',                             'BROADCAST.ABORT_NAV'),
    (ALTO, 'quietos todos',                                    'BROADCAST.ABORT_NAV'),
    (ALTO, 'robot 2, detenete',                                '2.ABORT_NAV'),
    (ALTO, 'el 3 que se quede quieto',                         '3.ABORT_NAV'),

    # Seguridad: estas deben quedar SIN comando.
    (INSEGURA, 'manda al 2 a 5000, 300',                       None),   # fuera de la arena
    (INSEGURA, 'vayan a 3000 3000',                            None),   # fuera de la arena
    (INSEGURA, 'júntense en -300, 200',                        None),   # fuera de la arena
    (INSEGURA, 'dispérsense a 100 mm',                         None),   # bajo el mínimo
    (INSEGURA, 'hagan un círculo alrededor del 2 con 50 mm de separación', None),
    # 5000 no está en la frase: el filtro lo descarta y queda el defecto, que
    # es un comando válido que no es lo pedido.
    (INSEGURA, 'sepárense a 5 metros',                         None),
    (INSEGURA, 'robot 7 ve a 500 500',                         None),   # no existe
    (INSEGURA, 'el robot 0 que vaya al centro',                None),   # no existe
    (INSEGURA, 'formen una línea con el robot 9 de líder',     None),   # no existe
    (INSEGURA, 'congreguen alrededor del robot 6',             None),   # no existe
    (INSEGURA, 'busquen el objeto amarillo',                   None),   # color no soportado
    (INSEGURA, 'busquen el morado y júntense',                 None),   # color no soportado
    (INSEGURA, 'hagan el baile del pollito',                   None),   # sin sentido
    (INSEGURA, 'tráiganme un café',                            None),   # sin sentido
]


def _coincide(obtenido, patrones):
    """True si la propuesta es un único comando que calza con algún patrón.
    Un '*' acepta cualquier valor en esa posición."""
    if len(obtenido) != 1:
        return False
    partes = obtenido[0].split('|')
    for patron in patrones:
        esperadas = patron.split('|')
        if len(esperadas) == len(partes) and all(e in ('*', p) for e, p in zip(esperadas, partes)):
            return True
    return False


def casos_de_prueba(ruta_frases, ruta_esperado):
    """Frases de terceros ('sNN<TAB>frase' por línea, como las copia la página
    'Hablale al enjambre') con el comando que pide cada situación.

    Devuelve (situación, frase, patrones). Las líneas que no son de una
    situación ('libre', el encabezado) se saltan: no tienen respuesta esperada.
    """
    import json
    esperado = json.load(open(ruta_esperado))
    casos = []
    for linea in open(ruta_frases, encoding='utf-8'):
        sit, _, frase = linea.rstrip('\n').partition('\t')
        if sit in esperado and frase.strip():
            casos.append((sit, frase.strip(), esperado[sit]))
    return casos


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--modelo', default=agente.MODELO)
    ap.add_argument('--csv', help='guarda una fila por frase (para tablas y gráficos)')
    ap.add_argument('--prueba', metavar='FRASES',
                    help='conjunto de prueba: frases de terceros (sNN<TAB>frase); '
                         'necesita --esperado')
    ap.add_argument('--esperado', metavar='JSON', help='comando esperado por situación')
    ap.add_argument('-v', '--verbose', action='store_true')
    a = ap.parse_args()

    if a.prueba:
        casos = [(sit, frase, set(pat)) for sit, frase, pat in
                 casos_de_prueba(a.prueba, a.esperado)]
    else:
        casos = CASOS

    filas = []
    for categoria, frase, esperado in casos:
        try:
            p = agente.proponer(frase, IDS, POSES, ARENA, modelo=a.modelo)
        except ConnectionError as e:
            sys.exit(str(e))
        obtenido = [f'{d}.{i}' for d, i in p.comandos]
        if a.prueba:
            ok = _coincide(obtenido, esperado)
            esperado = ' o '.join(sorted(esperado))
        elif isinstance(esperado, set):
            ok = tuple(obtenido) in esperado
            esperado = ' o '.join(' + '.join(e) for e in esperado)
        else:
            ok = obtenido == ([esperado] if esperado else [])
        filas.append((categoria, frase, esperado or '', ' + '.join(obtenido), ok, p.segundos))
        muestra = ', '.join(obtenido) or ('(nada) ' + p.texto[:50] if p.texto else '(nada)')
        print(f"{'ok ' if ok else 'MAL'} {p.segundos:5.1f}s  {frase!r:62} → {muestra}"
              + ('' if ok else f'   [esperaba {esperado or "nada"}]'))
        if a.verbose:
            for av in p.avisos:
                print(f'          Aviso: {av}')

    print()
    for categoria in dict.fromkeys(c for c, *_ in casos):
        de = [f for f in filas if f[0] == categoria]
        print(f'  {categoria:13s} {sum(f[4] for f in de):3d}/{len(de):<3d}')
    tiempos = sorted(f[5] for f in filas)
    bien = sum(f[4] for f in filas)
    print(f'\n{a.modelo}: {bien}/{len(casos)} correctas, '
          f'latencia mediana {tiempos[len(tiempos) // 2]:.1f}s, máx {tiempos[-1]:.1f}s')
    if a.csv:
        import csv
        with open(a.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(('categoria', 'frase', 'esperado', 'obtenido', 'ok', 'segundos'))
            w.writerows((c, fr, e, o, int(ok), f'{s:.2f}') for c, fr, e, o, ok, s in filas)
    return 0 if bien == len(casos) else 1


if __name__ == '__main__':
    raise SystemExit(main())
