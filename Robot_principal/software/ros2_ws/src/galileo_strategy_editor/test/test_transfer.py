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

from pathlib import Path

from galileo_config.geometry import Pose
from galileo_strategy_editor.sequences import Action, Kind, render_sequence, Sequence
from galileo_strategy_editor.theme import dump_points
from galileo_strategy_editor.transfer import (
    import_parts,
    Match,
    place_match,
    places_used,
    read_parts,
    sequence_match,
    ThemeParts,
)

DOCK = Pose(0.4, 1.0, 3.1416)
PARK = Pose(0.9, 1.4, 0.0)


def _source() -> ThemeParts:
    dock = Sequence('Dock', ['place'], [
        Action(Kind.GO, target='{place}'), Action(Kind.RECALIBRATE, target='recal'),
        Action(Kind.GO, target='park'), Action(Kind.GO, target='start')])
    return ThemeParts(
        {'recal': DOCK, 'park': PARK, 'other': Pose(1.0, 1.0, 0.0)}, {'recal': 'west'}, {},
        {'Dock': dock, 'Old': Sequence('Old', [], None)})


def test_a_sequence_brings_the_places_it_names_itself() -> None:
    source = _source()
    assert places_used(source.sequences['Dock']) == ['recal', 'park']
    target = ThemeParts()
    report = import_parts(target, source, [], ['Dock'])
    assert list(target.sequences) == ['Dock'] and target.sequences['Dock'].file == ''
    assert target.points == {'recal': DOCK, 'park': PARK}
    assert target.walls == {'recal': 'west'}, 'a place keeps the edge it docks'
    assert report.sequences == ['Dock'] and report.places == ['recal', 'park']
    # A copy: editing it here leaves the source theme alone.
    assert target.sequences['Dock'] is not source.sequences['Dock']


def test_what_differs_here_is_kept_unless_replaced() -> None:
    source = _source()
    mine = Sequence('Dock', ['place'], [Action(Kind.WAIT, value=1.0)], file='dock.xml')
    target = ThemeParts({'park': Pose(0.5, 0.5, 0.0)}, {}, {}, {'Dock': mine})
    assert place_match(source, target, 'park') is Match.DIFFERENT
    assert place_match(source, target, 'recal') is Match.NEW
    assert sequence_match(source, target, 'Dock') is Match.DIFFERENT
    report = import_parts(target, source, ['park'], ['Dock'])
    assert target.sequences['Dock'] is mine and target.points['park'] == Pose(0.5, 0.5, 0.0)
    # The sequence kept here brings nothing: its places are the source's.
    assert report.kept == ['Dock', 'park'] and report.places == []
    report = import_parts(target, source, ['park'], ['Dock'], overwrite=True)
    assert target.sequences['Dock'].actions == source.sequences['Dock'].actions
    assert target.sequences['Dock'].file == 'dock.xml', 'replaced in its own file'
    assert target.points['park'] == PARK and report.places == ['park', 'recal']
    assert place_match(source, target, 'park') is Match.SAME
    assert 'Rien de nouveau' in import_parts(target, source, ['park'], ['Dock']).text()


def test_a_hand_written_sequence_is_never_copied_nor_replaced() -> None:
    source = _source()
    assert sequence_match(source, ThemeParts(), 'Old') is Match.HAND_WRITTEN
    target = ThemeParts()
    report = import_parts(target, source, [], ['Old'], overwrite=True)
    assert not target.sequences and report.hand_written == ['Old']
    assert 'à la main' in report.text()
    # One written by hand here shares its file with others: kept as it is.
    target = ThemeParts(sequences={'Dock': Sequence('Dock', ['place'], None, file='all.xml')})
    import_parts(target, source, [], ['Dock'], overwrite=True)
    assert target.sequences['Dock'].actions is None


def test_a_theme_is_read_as_the_editor_loads_it(tmp_path: Path) -> None:
    folder = tmp_path / 'demo'
    (folder / 'sequences').mkdir(parents=True)
    (folder / 'points.yaml').write_text(
        dump_points({'recal': DOCK}, walls={'recal': 'west'}), encoding='utf-8')
    dock = Sequence('Dock', ['place'], [Action(Kind.GO, target='{place}')])
    (folder / 'sequences' / 'dock.xml').write_text(render_sequence(dock), encoding='utf-8')
    parts = read_parts(folder)
    assert parts.points['recal'].x == DOCK.x and parts.walls == {'recal': 'west'}
    assert parts.sequences['Dock'].actions == dock.actions
    assert parts.sequences['Dock'].file == 'dock.xml'
