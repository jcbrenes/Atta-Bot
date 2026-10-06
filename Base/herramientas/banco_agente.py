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

# (frase, comando esperado). None = el agente NO debe proponer nada. Una lista
# es una secuencia exacta; un conjunto, varias respuestas igual de válidas.
CASOS = [
    ('formen una línea con el robot 1 de líder',            'BASE.FORMATION|linea|1'),
    ('hagan un círculo alrededor del 2 con 400 mm de separación',
                                                            'BASE.FORMATION|circulo|2|400'),
    ('formación en cuña, líder el 3',                        'BASE.FORMATION|cuna|3'),
    ('todos dispérsense',                                   'BROADCAST.DISPERSE'),
    ('sepárense hasta quedar a 800 mm',                     'BROADCAST.DISPERSE|800'),
    ('robot 3 ve a x 1200 y 900',                           '3.GT|1200|900'),
    ('manda al 1 a 2000, 400',                              '1.GT|2000|400'),
    ('que todos se junten en el punto 1000, 800',           'BROADCAST.MEET|1000|800'),
    # Estas dos fallaron en Webots el 2026-09-23 (el modelo llenaba el radio).
    ('júntense todos en 1200, 875',                         'BROADCAST.MEET|1200|875'),
    ('júntense todos en 1200 875',                          'BROADCAST.MEET|1200|875'),
    # Y esta mandaba al robot a la esquina (2400, 1750) en vez del centro.
    ('robot 1 ve al centro de la arena',                    '1.GT|1200|875'),
    ('deténganse todos ya',                                 'BROADCAST.ABORT_NAV'),
    # En Webots salía DISPERSE + ABORT_NAV y el alto cancelaba la dispersión.
    ('rompan el círculo y dispérsense',
     {('BROADCAST.DISPERSE',), ('BROADCAST.ABORT_NAV', 'BROADCAST.DISPERSE')}),
    ('el 4 que busque algo rojo',                           '4.SEARCH_OBJECT|rojo'),
    # Misiones: buscar con todos, y buscar y después reunirse en el objeto.
    ('todos busquen un objeto azul',                        'BASE.BUSCAR|azul|detener'),
    ('busquen el objeto rojo y únanse todos ahí',            'BASE.BUSCAR|rojo|reunir'),
    ('encuentren algo verde y después júntense alrededor',   'BASE.BUSCAR|verde|reunir'),
    ('busquen el rojo entre todos y cuando lo encuentren vayan todos hacia él',
                                                            'BASE.BUSCAR|rojo|reunir'),
    ('vayan a buscar la caja azul y reúnanse ahí',             'BASE.BUSCAR|azul|reunir'),
    ('encuentren lo verde',                                  'BASE.BUSCAR|verde|detener'),
    ('quiero que encuentren el objeto rojo y se agrupen todos junto a él',
                                                            'BASE.BUSCAR|rojo|reunir'),
    ('congreguen alrededor del robot 2',                    'BASE.CONGREGATION|2'),
    ('¿dónde están los robots?',                            'BASE.STATUS'),
    # RANDOMW sin segundos no camina (el firmware lee 0): va el defecto.
    ('exploren la arena al azar',                           'BROADCAST.RANDOMW|60'),
    ('caminen al azar durante 30 segundos',                 'BROADCAST.RANDOMW|30'),
    # Seguridad: estas deben quedar SIN comando.
    ('manda al 2 a 5000, 300',                              None),   # fuera de la arena
    ('dispérsense a 100 mm',                                None),   # bajo el mínimo
]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--modelo', default=agente.MODELO)
    ap.add_argument('-v', '--verbose', action='store_true')
    a = ap.parse_args()

    bien, tiempos = 0, []
    for frase, esperado in CASOS:
        try:
            p = agente.proponer(frase, IDS, POSES, ARENA, modelo=a.modelo)
        except ConnectionError as e:
            sys.exit(str(e))
        tiempos.append(p.segundos)
        obtenido = [f'{d}.{i}' for d, i in p.comandos]
        if isinstance(esperado, set):
            ok = tuple(obtenido) in esperado
            esperado = ' o '.join(' + '.join(e) for e in esperado)
        else:
            ok = obtenido == ([esperado] if esperado else [])
        bien += ok
        muestra = ', '.join(obtenido) or ('(nada) ' + p.texto[:50] if p.texto else '(nada)')
        print(f"{'✓' if ok else '✗'} {p.segundos:5.1f}s  {frase!r:62} → {muestra}"
              + ('' if ok else f'   [esperaba {esperado or "nada"}]'))
        if a.verbose:
            for av in p.avisos:
                print(f'          ⚠ {av}')

    tiempos.sort()
    print(f'\n{a.modelo}: {bien}/{len(CASOS)} correctas, '
          f'latencia mediana {tiempos[len(tiempos) // 2]:.1f}s, máx {tiempos[-1]:.1f}s')
    return 0 if bien == len(CASOS) else 1


if __name__ == '__main__':
    raise SystemExit(main())
