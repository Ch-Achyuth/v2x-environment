#!/usr/bin/env python3
"""Validate actual SUMO movements, including returns at clipped boundaries."""
from collections import defaultdict
from pathlib import Path
import json
import sys
import xml.etree.ElementTree as ET

BASE = Path(__file__).resolve().parents[1] / 'network'


def reachable(graph, start):
    seen = set()
    pending = [start]
    while pending:
        current = pending.pop()
        if current not in seen:
            seen.add(current)
            pending.extend(graph[current] - seen)
    return seen


def validate():
    scene = json.loads((BASE / 'campus_trace_spec.json').read_text())
    net = ET.parse(BASE / 'campus.net.xml').getroot()
    plain = ET.parse(BASE / 'edges.edg.xml').getroot()
    errors = []
    if net.get('lefthand') != 'true':
        errors.append('Expected left-hand traffic')
    if list(map(float,net.find('location').get('netOffset').split(','))) != scene['sumo_net_offset']:
        errors.append('Scene offset differs from SUMO')
    expected = {e['id']:e for e in scene['edges']}
    source = {e.get('id'):e for e in plain.findall('edge')}
    edges = {e.get('id'):e for e in net.findall('edge[@from]') if not e.get('function')}
    if not edges or edges.keys() != expected.keys() or edges.keys() != source.keys():
        errors.append(f'Edge ID differences with scene {edges.keys() ^ expected.keys()}, plain {edges.keys() ^ source.keys()}')
    segments = defaultdict(list)
    for key, edge in edges.items():
        lanes = edge.findall('lane')
        if len(lanes) != 1 or float(lanes[0].get('width','0')) != 3.25 or edge.find('lane/neigh') is not None:
            errors.append(f'{key} invalid lane count, width or opposite-lane access')
        if key not in expected or key not in source:
            continue
        e = expected[key]
        segments[e['segment']].append(e)
        shape = [list(map(float,p.split(','))) for p in source[key].get('shape','').split()]
        if (any(item.get(k) != e[k] for k in ('from','to') for item in (edge,source[key]))
                or shape != e['shape'] or source[key].get('numLanes') != '1'):
            errors.append(f'{key} topology or shape mismatch')
    for name, pair in segments.items():
        if (len(pair) != 2 or pair[0]['from'] != pair[1]['to'] or pair[0]['to'] != pair[1]['from']
                or pair[0]['shape'] != pair[1]['shape'][::-1]):
            errors.append(f'{name} missing or invalid reverse edge')
    excluded = set(scene['excluded_edges'])
    if excluded - edges.keys():
        errors.append('Unknown exclusions')
    active = edges.keys() - excluded
    if not active:
        return errors + ['No active edges']
    outgoing = {k:set() for k in active}
    incoming = {k:set() for k in active}
    neighbors = defaultdict(set)
    for key in active:
        edge = edges[key]
        neighbors[edge.get('from')].add(edge.get('to'))
    for c in net.findall('connection'):
        a,b = c.get('from'), c.get('to')
        if a in active and b in active:
            if edges[a].get('to') != edges[b].get('from'):
                errors.append(f'Discontinuous movement {a} -> {b}')
            outgoing[a].add(b)
            incoming[b].add(a)
    terminals = set()
    for k in sorted(active):
        end = edges[k].get('to')
        if not outgoing[k]:
            errors.append(f'Dead-end trap {k} at {end}')
        if len(neighbors[end]) == 1:
            terminals.add(end)
            if not any(edges[r].get('to') == edges[k].get('from') for r in outgoing[k]):
                errors.append(f'No return at {end}')
    root = min(active)
    for graph, direction in [(outgoing,'from'),(incoming,'to')]:
        missing = active - reachable(graph,root)
        if missing:
            errors.append(f'No path {direction} {root} for {sorted(missing)}')
    print(f'{len(neighbors)} active nodes | {len(segments)} segments | {len(active)} active directed edges | '
          f'{len(excluded)} excluded | {sum(map(len,outgoing.values()))} turns')
    print('Review boundary turnarounds:', ', '.join(sorted(terminals)) or 'none')
    return errors


if __name__ == '__main__':
    problems = validate()
    if problems:
        sys.exit('\n'.join(problems))
    print('PASS: paired single lanes, strongly connected turn graph, no dead-end traps.')
