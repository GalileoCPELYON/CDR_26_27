# Copyright 2026 Équipe Galileo
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Places and sequences taken from one theme into another."""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Dict, Iterable, List, Optional

from galileo_config.geometry import Pose
from galileo_strategy_editor.sequences import parse_sequences, PLACED, Sequence
from galileo_strategy_editor.theme import HOME_DEFAULT, load_anchors, load_points, load_walls


@dataclass
class ThemeParts:
    """What a theme holds that another can take: its places and its sequences."""

    points: Dict[str, Pose] = field(default_factory=dict)
    # Edge each place recalibrates against (ADR-032), element it serves (ADR-040).
    walls: Dict[str, str] = field(default_factory=dict)
    anchors: Dict[str, str] = field(default_factory=dict)
    sequences: Dict[str, Sequence] = field(default_factory=dict)


def read_parts(folder: Path) -> ThemeParts:
    """Read the places and sequences of a theme folder as the engine would."""
    text = (folder / 'points.yaml').read_text(encoding='utf-8')
    parts = ThemeParts(load_points(text), load_walls(text), load_anchors(text))
    for path in sorted((folder / 'sequences').glob('*.xml')):
        for sequence in parse_sequences(path.read_text(encoding='utf-8'), path.name):
            # A name defined twice stops the engine: the first one is shown.
            parts.sequences.setdefault(sequence.name, sequence)
    return parts


class Match(Enum):
    """How an entry of the source compares with the theme it would go into."""

    NEW = 'nouveau'
    SAME = 'identique'
    DIFFERENT = 'différent ici'
    # Written by hand: its file may hold other subtrees, the editor never copies it.
    HAND_WRITTEN = 'écrite à la main'


def _place(parts: ThemeParts, name: str) -> tuple:
    return parts.points[name], parts.walls.get(name), parts.anchors.get(name)


def place_match(source: ThemeParts, target: ThemeParts, name: str) -> Match:
    """Compare a place of ``source`` with the one of that name in ``target``."""
    if name not in target.points:
        return Match.NEW
    return Match.SAME if _place(source, name) == _place(target, name) else Match.DIFFERENT


def _contents(sequence: Sequence) -> tuple:
    return sequence.parameters, sequence.actions, sequence.description


def sequence_match(source: ThemeParts, target: ThemeParts, name: str) -> Match:
    """Compare a sequence of ``source`` with the one of that name in ``target``."""
    sequence = source.sequences[name]
    if not sequence.editable:
        return Match.HAND_WRITTEN
    if name not in target.sequences:
        return Match.NEW
    there = target.sequences[name]
    return Match.SAME if there.editable and _contents(sequence) == _contents(there) else (
        Match.DIFFERENT)


def places_used(sequence: Sequence) -> List[str]:
    """Return the places a sequence names itself, parameters and the start aside."""
    return list(dict.fromkeys(
        action.target for action in sequence.actions or ()
        if action.kind in PLACED and action.target and not action.parameter
        and action.target != HOME_DEFAULT))


@dataclass
class Report:
    """What an import did, in the operator's words."""

    places: List[str] = field(default_factory=list)
    sequences: List[str] = field(default_factory=list)
    # Names kept as the target had them, though the source's differ.
    kept: List[str] = field(default_factory=list)
    # Places a sequence names that the source does not hold either.
    missing: List[str] = field(default_factory=list)
    hand_written: List[str] = field(default_factory=list)

    def text(self, planned: bool = False) -> str:
        """Say what came, and what did not; or, ``planned``, what would."""
        parts = []
        if self.places:
            parts.append(f'{len(self.places)} lieu(x) : {", ".join(self.places)}')
        if self.sequences:
            parts.append(f'{len(self.sequences)} séquence(s) : {", ".join(self.sequences)}')
        verb = 'Importera ' if planned else 'Importé '
        said = [verb + ' ; '.join(parts) + '.' if parts else 'Rien de nouveau à importer.']
        if self.kept:
            said.append(f'Gardés tels qu’ici (différents là-bas) : {", ".join(self.kept)}.')
        if self.missing:
            said.append(f'Lieux introuvables dans le thème source : {", ".join(self.missing)}.')
        if self.hand_written:
            said.append('Séquences écrites à la main, non copiées : '
                        f'{", ".join(self.hand_written)}.')
        return ' '.join(said)


def import_parts(
    target: ThemeParts, source: ThemeParts, places: Iterable[str],
    sequences: Iterable[str], overwrite: bool = False,
) -> Report:
    """
    Copy places and sequences of ``source`` into ``target``.

    A sequence brings the places it names itself, unless it is kept; a place
    or sequence that ``target`` already holds differently is kept unless
    ``overwrite``. An
    imported sequence is written on the next save, under its own file.
    """
    report = Report()
    wanted = list(dict.fromkeys(places))
    for name in sequences:
        sequence = source.sequences.get(name)
        if sequence is None:
            continue
        match = sequence_match(source, target, name)
        if match is Match.HAND_WRITTEN:
            report.hand_written.append(name)
            continue
        if match is Match.SAME:
            wanted.extend(places_used(sequence))
            continue
        there: Optional[Sequence] = target.sequences.get(name)
        # A hand-written one here shares its file with others: never replaced.
        if match is Match.DIFFERENT and (not overwrite or not there or not there.editable):
            report.kept.append(name)
            continue
        copied = copy.deepcopy(sequence)
        # Replacing keeps the target's file; a new one is named on save.
        copied.file = there.file if there is not None else ''
        target.sequences[name] = copied
        report.sequences.append(name)
        wanted.extend(places_used(sequence))
    for name in dict.fromkeys(wanted):
        if name not in source.points:
            if name not in target.points:
                report.missing.append(name)
            continue
        match = place_match(source, target, name)
        if match is Match.SAME:
            continue
        if match is Match.DIFFERENT and not overwrite:
            report.kept.append(name)
            continue
        target.points[name] = source.points[name]
        for mine, theirs in ((target.walls, source.walls), (target.anchors, source.anchors)):
            if name in theirs:
                mine[name] = theirs[name]
            else:
                mine.pop(name, None)
        report.places.append(name)
    return report
