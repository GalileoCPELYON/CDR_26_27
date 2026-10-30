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

"""Offscreen check of the editor: edit a theme, save it, read it back."""

from dataclasses import replace
import math
import os
from pathlib import Path
from typing import List

from galileo_config import installed_config_paths, load_project_config
from galileo_config.geometry import Pose
from galileo_strategy_editor.action_dialog import ActionChoices, ActionDialog
from galileo_strategy_editor.canvas import Mode, snap, snap_heading
from galileo_strategy_editor.cards import CardState, STATE
from galileo_strategy_editor.editor_window import EditorWindow
from galileo_strategy_editor.import_dialog import ImportDialog
from galileo_strategy_editor.live import LiveState, PREPARING, RUNNING
from galileo_strategy_editor.sequences import (
    Action,
    Kind,
    parse_sequences,
    render_sequence,
    Sequence,
)
from galileo_strategy_editor.step_options import StepOptionsDialog
from galileo_strategy_editor.theme import (
    dump_points,
    load_anchors,
    load_points,
    load_walls,
    Motion,
    parse_tree,
    Plan,
    render_tree,
    Step,
)
from galileo_strategy_editor.transfer import read_parts, ThemeParts
import pytest
from python_qt_binding.QtCore import QEvent, QPoint, Qt
from python_qt_binding.QtGui import QMouseEvent
from python_qt_binding.QtTest import QTest
from python_qt_binding.QtWidgets import QApplication, QDialogButtonBox

# A fixed theme of its own: the real demo is edited by the team.
PLACES = {
    'tour_a': Pose(0.9, 1.4, 0.0), 'tour_b': Pose(1.2, 0.7, -1.5708),
    'tour_c': Pose(0.8, 0.6, 3.1416),
}
MOTION = Motion(v_max=0.4, w_max=2.0, linear_accel=0.8, angular_accel=4.0)


@pytest.fixture(scope='session')
def application() -> QApplication:
    """Keep one application alive: its destruction deletes every widget."""
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    return QApplication.instance() or QApplication([])


@pytest.fixture
def editor(application: QApplication, tmp_path: Path) -> EditorWindow:
    """Open a known theme in a scratch folder, never the sources."""
    folder = tmp_path / 'demo'
    folder.mkdir()
    (folder / 'points.yaml').write_text(dump_points(PLACES), encoding='utf-8')
    plan = Plan([Step(target=name) for name in PLACES])
    (folder / 'tree.xml').write_text(render_tree(plan), encoding='utf-8')
    window = EditorWindow(load_project_config(*installed_config_paths()), MOTION, tmp_path)
    window.confirm_discard = lambda: True
    window.resize(1480, 860)
    window.show()
    return window


def test_the_demo_opens_with_its_plan(editor: EditorWindow) -> None:
    assert editor.theme_box.currentText() == 'demo'
    assert editor.places.rowCount() == 3
    assert editor.steps.count() == 3
    assert 'Retour à start' in editor.timeline.text()
    assert editor.errors() == []


def test_a_new_place_joins_the_plan_and_is_saved(editor: EditorWindow, tmp_path: Path) -> None:
    name = editor.add_place(1.2, 1.5)
    editor.go_button.click()
    assert editor.rename_place(name, 'pile_1') is None
    assert editor.save()
    points = load_points((tmp_path / 'demo' / 'points.yaml').read_text(encoding='utf-8'))
    assert points['pile_1'].x == pytest.approx(1.2)
    plan = parse_tree((tmp_path / 'demo' / 'tree.xml').read_text(encoding='utf-8'))
    assert plan is not None and Step(target='pile_1') in plan.steps


def test_a_place_on_a_map_element_serves_it_and_is_named_after_it(
    editor: EditorWindow, tmp_path: Path,
) -> None:
    # The rules' map names elements; the editor never invents another name.
    name = editor.add_place(0.85, 0.75)
    assert name == 'tower_south_front'
    assert editor.places.item(editor.places.rowCount() - 1, 4).text() == name
    editor._points[name] = Pose(1.1, 0.75, 3.1416)
    assert editor.save()
    text = (tmp_path / 'demo' / 'points.yaml').read_text(encoding='utf-8')
    assert load_anchors(text) == {name: name}
    assert editor.add_place(0.86, 0.76) == 'tower_south_front_1'
    editor.undo()
    # A place renamed away from its element blocks saving until unlinked.
    assert editor.rename_place(name, 'pillar') is None
    assert not editor.save()
    assert 'named after' in editor.messages.text()
    editor.set_anchor('pillar', '')
    assert editor.errors() == []
    editor.undo()
    assert editor._anchors == {'pillar': name}


def test_a_place_too_close_to_the_stones_is_shown_and_refused(
    editor: EditorWindow,
) -> None:
    name = editor.add_place(1.3, 0.5)
    assert name in editor._invalid_places()
    assert any('initial stones' in error for error in editor.errors())


def test_the_route_is_drawn_around_the_stones(editor: EditorWindow) -> None:
    """The dashed route passes the detour corners navigation will drive."""
    editor._points['beyond'] = Pose(2.70, 0.40, 0.0)
    editor._plan = Plan([Step(target='beyond')])
    editor.refresh()
    path = editor.canvas.route_path()
    assert path[0] == editor._config.field.start_pose('yellow')
    # Out around the quarry, then back home around it again.
    assert editor._points['beyond'] in path and len(path) > 4


def test_a_place_against_a_wall_blocks_saving(editor: EditorWindow, tmp_path: Path) -> None:
    before = (tmp_path / 'demo' / 'points.yaml').read_text(encoding='utf-8')
    editor.add_place(0.05, 0.05)
    assert not editor.save()
    assert 'room to turn' in editor.messages.text()
    assert (tmp_path / 'demo' / 'points.yaml').read_text(encoding='utf-8') == before


def test_deleting_a_place_removes_its_steps(editor: EditorWindow) -> None:
    editor.delete_place('tour_b')
    assert editor.steps.count() == 2
    assert editor.errors() == []


def test_a_new_theme_is_named_like_a_folder(editor: EditorWindow, tmp_path: Path) -> None:
    assert editor.new_theme('Mauvais nom') is not None
    assert editor.new_theme('demo') is not None
    assert editor.new_theme('coupe_2027') is None
    assert editor.errors() == ['ajoutez au moins un lieu']
    editor.add_place(1.0, 1.0)
    assert editor.save()
    assert (tmp_path / 'coupe_2027' / 'tree.xml').is_file()


def _press(editor: EditorWindow, x: float, y: float) -> QPoint:
    point = editor.canvas.to_widget(x, y).toPoint()
    QTest.mouseClick(editor.canvas, Qt.MouseButton.LeftButton, pos=point)
    return point


def test_snapping_keeps_files_readable() -> None:
    assert snap(1.234, 0.05) == pytest.approx(1.25)
    assert snap(1.234, 0.0) == 1.234
    assert snap_heading(math.radians(40.0), free=False) == pytest.approx(math.radians(45.0))
    assert snap_heading(0.7, free=True) == 0.7


def test_a_tap_only_adds_a_place_in_add_mode(editor: EditorWindow) -> None:
    _press(editor, 1.8, 1.0)
    assert editor.places.rowCount() == 3, 'selection mode never creates a place'
    editor.set_mode(Mode.ADD)
    _press(editor, 1.8, 1.0)
    assert editor.places.rowCount() == 4
    assert editor.duplicate_button.isEnabled()


def test_the_handle_turns_the_selected_place(editor: EditorWindow) -> None:
    editor._select('tour_a')
    grip = editor.canvas.handle(PLACES['tour_a']).toPoint()
    above = editor.canvas.to_widget(0.9, 1.8).toPoint()
    QTest.mousePress(editor.canvas, Qt.MouseButton.LeftButton, pos=grip)
    # QTest.mouseMove delivers nothing offscreen: send the drag itself.
    QApplication.sendEvent(editor.canvas, QMouseEvent(
        QEvent.Type.MouseMove, editor.canvas.to_widget(0.9, 1.8), Qt.MouseButton.NoButton,
        Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier))
    QTest.mouseRelease(editor.canvas, Qt.MouseButton.LeftButton, pos=above)
    theta = float(editor.places.item(0, 3).text())
    assert theta == pytest.approx(90.0)


def test_every_change_can_be_undone_and_redone(editor: EditorWindow) -> None:
    editor._select('tour_a')
    editor.nudge_selected(5, 0)
    editor.turn_selected(math.radians(15.0))
    copy = editor.duplicate_selected()
    assert copy == 'tour_2' or copy.startswith('tour')
    assert editor.places.rowCount() == 4
    editor.undo()
    assert editor.places.rowCount() == 3
    editor.undo()
    editor.undo()
    assert editor.places.item(0, 1).text() == '0.900'
    editor.redo()
    assert editor.places.item(0, 1).text() == '0.950'
    assert editor.redo_button.isEnabled()


def test_the_return_can_first_raise_the_lift(editor: EditorWindow, tmp_path: Path) -> None:
    box = editor.before_home_box
    assert box.currentText() == 'ne rien bouger'
    index = box.findText('lift → carry')
    assert index > 0
    box.setCurrentIndex(index)
    box.activated.emit(index)
    assert editor.save()
    plan = parse_tree((tmp_path / 'demo' / 'tree.xml').read_text(encoding='utf-8'))
    assert plan is not None and plan.before_home == ('lift', 'carry')
    editor.undo()
    assert editor.before_home_box.currentText() == 'ne rien bouger'


def test_the_plan_follows_a_drag_of_its_steps(editor: EditorWindow) -> None:
    item = editor.steps.takeItem(0)
    editor.steps.addItem(item)
    editor._on_steps_dragged()
    assert editor.steps.item(0).text().endswith('tour_b')
    assert editor.steps.item(2).text().endswith('tour_a')


def test_switching_theme_asks_before_losing_work(editor: EditorWindow, tmp_path: Path) -> None:
    (tmp_path / 'other').mkdir()
    (tmp_path / 'other' / 'points.yaml').write_text(dump_points(PLACES), encoding='utf-8')
    editor.nudge_selected(1, 0) if editor._selected else editor.add_place(1.5, 1.5)
    editor.confirm_discard = lambda: False
    editor._switch_theme('other')
    assert editor.windowTitle().endswith('*'), 'refused: the work stays'
    editor.confirm_discard = lambda: True
    editor._switch_theme('other')
    assert 'other' in editor.windowTitle()


def test_saving_also_updates_the_installed_copy(
    application: QApplication, tmp_path: Path,
) -> None:
    """The bringup reads install/: a save must reach it without a rebuild."""
    themes = tmp_path / 'ws' / 'src' / 'galileo_strategy' / 'themes'
    installed = tmp_path / 'ws' / 'install' / 'galileo_strategy' / 'share' / 'galileo_strategy'
    (themes / 'demo').mkdir(parents=True)
    (themes / 'demo' / 'points.yaml').write_text(dump_points(PLACES), encoding='utf-8')
    (themes / 'demo' / 'sequences').mkdir()
    (themes / 'demo' / 'sequences' / 'go.xml').write_text('<root/>', encoding='utf-8')
    (installed / 'themes' / 'demo').mkdir(parents=True)
    (installed / 'themes' / 'demo' / 'points.yaml').write_text('stale', encoding='utf-8')
    editor = EditorWindow(load_project_config(*installed_config_paths()), MOTION, themes)
    # Off every element of the rules' map: a plain waypoint keeps a free name.
    editor.add_place(1.2, 1.5)
    assert editor.save()
    copied = load_points(
        (installed / 'themes' / 'demo' / 'points.yaml').read_text(encoding='utf-8'))
    assert 'place_1' in copied
    assert (installed / 'themes' / 'demo' / 'tree.xml').is_file()
    assert (installed / 'themes' / 'demo' / 'sequences' / 'go.xml').is_file()
    assert 'Relancer le bringup' in editor.messages.text()


def test_a_place_keeps_its_edge_through_a_rename_and_a_save(
    application: QApplication, tmp_path: Path,
) -> None:
    """The editor does not edit edges (ADR-032), but must never lose them."""
    (tmp_path / 'demo').mkdir()
    (tmp_path / 'demo' / 'points.yaml').write_text(
        dump_points({'recal': Pose(0.4, 1.0, math.pi)}, {'recal': 'west'}), encoding='utf-8',
    )
    editor = EditorWindow(load_project_config(*installed_config_paths()), MOTION, tmp_path)
    assert editor.rename_place('recal', 'recal_west') is None
    assert editor.save()
    text = (tmp_path / 'demo' / 'points.yaml').read_text(encoding='utf-8')
    assert load_walls(text) == {'recal_west': 'west'}


def _steps(editor: EditorWindow) -> List[Step]:
    assert editor._plan is not None
    return editor._plan.steps


def _answers(editor: EditorWindow, *actions: Action) -> List[ActionChoices]:
    """Fill the next action dialogs in order, as an operator would; keep what they offered."""
    offered: List[ActionChoices] = []
    queue = list(actions)

    def answer(kind: Kind, choices: ActionChoices, current: object) -> Action:
        offered.append(choices)
        assert queue[0].kind is kind
        return queue.pop(0)

    editor.ask_action = answer
    return offered


def test_a_sequence_is_written_in_the_editor_and_saved_for_the_engine(
    editor: EditorWindow, tmp_path: Path,
) -> None:
    assert editor.new_sequence('pick') is not None, 'a sequence name starts upper case'
    assert editor.new_sequence('Wait') is not None, 'a leaf of the engine'
    assert editor.new_sequence('Pick') is None
    offered = _answers(
        editor, Action(Kind.GO, target='{place}'),
        Action(Kind.ACTUATOR, actuator='lift', position='down'),
        Action(Kind.TRANSLATE, value=-0.15), Action(Kind.ROTATE, value=math.pi / 2))
    editor.add_action(Kind.GO)
    editor.add_action(Kind.ACTUATOR)
    editor.toggle_together()
    editor.add_action(Kind.TRANSLATE)
    editor.add_action(Kind.ROTATE)
    assert offered[0].places[0] == '{place}', 'its parameters come first'
    assert not offered[0].can_join and offered[1].can_join
    assert editor.actions.count() == 4
    assert editor.actions.item(1).text().startswith('   ∥'), 'lowered while driving'
    editor.describe_sequence('Pick an item up.')
    assert editor.errors() == []
    assert editor.save()
    path = tmp_path / 'demo' / 'sequences' / 'pick.xml'
    (read,) = parse_sequences(path.read_text(encoding='utf-8'), 'pick.xml')
    assert read.parameters == ['place'] and read.description == 'Pick an item up.'
    assert [action.kind for action in read.actions or []] == [
        Kind.GO, Kind.ACTUATOR, Kind.TRANSLATE, Kind.ROTATE]
    assert read.actions is not None and read.actions[1].with_previous
    assert read.actions[2].value == pytest.approx(-0.15)
    assert read.actions[3].value == pytest.approx(math.pi / 2, abs=1e-4)


def test_the_plan_plays_a_sequence_at_a_place(editor: EditorWindow, tmp_path: Path) -> None:
    editor.new_sequence('Pick')
    _answers(editor, Action(Kind.GO, target='{place}'))
    editor.add_action(Kind.GO)
    before = editor.steps.count()
    editor._select('tour_b')
    editor.add_call('Pick', 'tour_b')
    assert editor.steps.count() == before + 1
    assert 'Pick (tour_b)' in editor.steps.item(editor.steps.currentRow()).text()
    # Its places are given again in the step dialog, with its decisions.
    editor.ask_options = lambda step: replace(step, places=(('place', 'tour_c'),))
    editor.edit_step_options(editor.steps.currentRow())
    assert _steps(editor)[-1].given == {'place': 'tour_c'}
    assert editor.save()
    tree = (tmp_path / 'demo' / 'tree.xml').read_text(encoding='utf-8')
    assert '<SubTree ID="Pick" place="tour_c"/>' in tree
    # An editor-made sequence is timed, action by action.
    assert 'durée inconnue' not in editor.timeline.text()


def test_renaming_a_place_or_a_sequence_follows_every_use(
    editor: EditorWindow, tmp_path: Path,
) -> None:
    editor.new_sequence('Pick')
    _answers(editor, Action(Kind.GO, target='tour_a'))
    editor.add_action(Kind.GO)
    editor.add_call('Pick', 'tour_b')
    assert editor.save()
    assert editor.rename_place('tour_b', 'depot') is None
    assert _steps(editor)[-1].given == {'place': 'depot'}
    assert editor.rename_place('tour_a', 'stock') is None
    assert (editor._sequences['Pick'].actions or [])[0].target == 'stock'
    assert editor.rename_sequence('Pick', 'Grab') is None
    assert _steps(editor)[-1].sequence == 'Grab'
    assert editor.save()
    folder = tmp_path / 'demo' / 'sequences'
    assert sorted(path.name for path in folder.iterdir()) == ['grab.xml']
    editor.delete_sequence('Grab')
    assert all(not step.is_call for step in _steps(editor))
    assert editor.save()
    assert list(folder.iterdir()) == []


def test_a_parameter_added_or_removed_reaches_every_call(editor: EditorWindow) -> None:
    editor.new_sequence('Swap')
    _answers(editor, Action(Kind.GO, target='{place}'))
    editor.add_action(Kind.GO)
    editor.add_call('Swap', 'tour_a')
    assert editor.add_parameter('to') is None
    assert _steps(editor)[-1].given == {'place': 'tour_a', 'to': 'start'}
    assert editor.add_parameter('to') is not None
    editor.remove_parameter('place')
    assert _steps(editor)[-1].given == {'to': 'start'}
    assert any('non déclaré' in problem for problem in editor.errors())


def test_sequence_edits_are_undone_like_any_other(editor: EditorWindow) -> None:
    editor.new_sequence('Pick')
    _answers(editor, Action(Kind.WAIT, value=2.0))
    editor.add_action(Kind.WAIT)
    editor.undo()
    assert editor._sequences['Pick'].actions == []
    editor.undo()
    assert 'Pick' not in editor._sequences
    editor.redo()
    editor.redo()
    assert (editor._sequences['Pick'].actions or [])[0].value == 2.0


def test_a_hand_written_sequence_is_callable_but_left_as_written(
    application: QApplication, tmp_path: Path,
) -> None:
    folder = tmp_path / 'demo'
    (folder / 'sequences').mkdir(parents=True)
    (folder / 'points.yaml').write_text(dump_points(PLACES), encoding='utf-8')
    (folder / 'tree.xml').write_text(render_tree(Plan()), encoding='utf-8')
    hand = (
        '<root BTCPP_format="4"><BehaviorTree ID="Loop"><Fallback><Wait seconds="1"/>'
        '</Fallback></BehaviorTree><TreeNodesModel><SubTree ID="Loop">'
        '<input_port name="where"/></SubTree></TreeNodesModel></root>'
    )
    (folder / 'sequences' / 'loop.xml').write_text(hand, encoding='utf-8')
    window = EditorWindow(load_project_config(*installed_config_paths()), MOTION, tmp_path)
    window.confirm_discard = lambda: True
    assert not window.hand_written_label.isHidden()
    assert not window.actions.isEnabled()
    window.add_call('Loop', 'tour_a')
    assert window.errors() == []
    assert 'durée inconnue' in window.timeline.text()
    assert window.save()
    assert (folder / 'sequences' / 'loop.xml').read_text(encoding='utf-8') == hand


def test_a_step_decides_and_its_decisions_are_saved(
    editor: EditorWindow, tmp_path: Path,
) -> None:
    decided = replace(
        _steps(editor)[1], time_above=30.0, retries=1,
        otherwise=Step(target='tour_c'), then=(('b_done', True),))
    editor.ask_options = lambda step: decided
    editor.steps.setCurrentRow(1)
    editor.options_button.click()
    assert _steps(editor)[1] == decided
    assert 'réessaie 1× si bloqué' in editor.steps.item(1).text()
    assert editor.errors() == []
    assert editor.save()
    plan = parse_tree((tmp_path / 'demo' / 'tree.xml').read_text(encoding='utf-8'))
    assert plan is not None and plan.steps[1] == decided
    editor.undo()
    assert not _steps(editor)[1].decides


def test_a_place_that_only_replaced_a_step_leaves_it_in_the_plan(editor: EditorWindow) -> None:
    editor.ask_options = lambda step: replace(step, otherwise=Step(target='tour_c'))
    editor.edit_step_options(0)
    editor.delete_place('tour_c')
    assert _steps(editor)[0] == Step(target='tour_a'), 'the alternative went, not the step'
    assert editor.rename_place('tour_b', 'depot') is None
    editor.ask_options = lambda step: replace(step, otherwise=Step(target='depot'))
    editor.edit_step_options(0)
    assert editor.rename_place('depot', 'stock') is None
    assert _steps(editor)[0].otherwise == Step(target='stock')


def test_a_flag_nothing_raises_blocks_saving(editor: EditorWindow) -> None:
    editor.ask_options = lambda step: replace(step, when=(('holding', True),))
    editor.edit_step_options(0)
    assert not editor.save()
    assert 'holding' in editor.messages.text()
    editor.new_sequence('Grab')
    _answers(editor, Action(Kind.FLAG, flag='holding'))
    editor.add_action(Kind.FLAG)
    assert editor.actions.item(0).text().endswith('Lever le drapeau holding')
    assert editor.errors() == []


def test_the_decisions_dialog_gives_back_what_it_shows(application: QApplication) -> None:
    pick = Sequence('Pick', ['place'], [])
    step = Step(sequence='Pick', places=(('place', 'tour_a'),))
    dialog = StepOptionsDialog(
        step, ['start', 'tour_a', 'tour_b'], {'Pick': pick, 'Park': Sequence('Park')},
        ['holding'], 100.0)
    assert dialog.step() == step, 'unchanged, it decides nothing'
    labels = [dialog.otherwise.itemText(i) for i in range(dialog.otherwise.count())]
    assert 'Pick à tour_b' in labels and 'Jouer Park' in labels and 'Aller à start' in labels
    dialog.time_above.setValue(20.0)
    dialog.when_lowered.setText('holding')
    dialog.retries.setValue(2)
    dialog.otherwise.setCurrentIndex(labels.index('Pick à tour_b'))
    dialog.then_raised.setText('holding, tour_a_done')
    assert dialog.step() == replace(
        step, time_above=20.0, when=(('holding', False),), retries=2,
        otherwise=Step(sequence='Pick', places=(('place', 'tour_b'),)),
        then=(('holding', True), ('tour_a_done', True)))
    wait = StepOptionsDialog(Step(seconds=1.0), ['start'], {}, [], 100.0)
    assert not wait.retries.isEnabled(), 'a wait is never blocked'


def test_saving_places_preserves_a_partially_understood_tree_byte_for_byte(
    editor: EditorWindow, tmp_path: Path,
) -> None:
    path = tmp_path / 'demo' / 'tree.xml'
    text = path.read_text(encoding='utf-8').replace(
        '<Sequence>\n      <Fallback',
        '<Sequence>\n      <Wait seconds="17"/>\n      <Fallback', 1)
    path.write_text(text, encoding='utf-8')
    editor.load_theme('demo')
    editor.add_place(1.2, 1.5)
    assert editor.save()
    assert path.read_text(encoding='utf-8') == text


def test_engine_validation_refuses_invalid_opaque_xml_before_any_write(
    editor: EditorWindow, tmp_path: Path,
) -> None:
    folder = tmp_path / 'demo'
    text = ('<root BTCPP_format="4"><BehaviorTree ID="Main">'
            '<UnknownRobotAction/></BehaviorTree></root>')
    (folder / 'tree.xml').write_text(text, encoding='utf-8')
    before = (folder / 'points.yaml').read_bytes()
    editor.load_theme('demo')
    editor.add_place(1.2, 1.5)
    assert not editor.save()
    assert 'Moteur de stratégie' in editor.messages.text()
    assert (folder / 'points.yaml').read_bytes() == before
    assert (folder / 'tree.xml').read_text(encoding='utf-8') == text


def test_initial_plan_can_be_compared_with_the_background(editor: EditorWindow) -> None:
    """The optional map is visible for both colours independently of waypoints."""
    assert editor.canvas.initial_layout_visible
    QApplication.processEvents()
    point = editor.canvas.to_widget(0.75, 0.055).toPoint()
    visible = editor.canvas.grab().toImage().pixelColor(point)
    editor.layout_box.setChecked(False)
    QApplication.processEvents()
    assert not editor.canvas.initial_layout_visible
    assert editor.canvas.grab().toImage().pixelColor(point) != visible
    editor.mirror_box.setChecked(True)
    assert not editor.canvas.initial_layout_visible
    editor.layout_box.setChecked(True)
    assert editor.canvas.initial_layout_visible


def test_the_step_dialog_also_changes_what_the_step_does(application: QApplication) -> None:
    places = ['start', 'tour_a', 'tour_b']
    dialog = StepOptionsDialog(Step(target='tour_a'), places, {}, [], 100.0)
    dialog.target.setCurrentText('tour_b')
    assert dialog.step() == Step(target='tour_b')
    wait = StepOptionsDialog(Step(seconds=1.0), places, {}, [], 100.0)
    wait.seconds.setValue(2.5)
    assert wait.step() == Step(seconds=2.5)
    call = Step(sequence='Pick', places=(('place', 'tour_a'),))
    dialog = StepOptionsDialog(call, places, {'Pick': Sequence('Pick', ['place'])}, [], 100.0)
    dialog.given['place'].setCurrentText('start')
    assert dialog.step().given == {'place': 'start'}
    lost = StepOptionsDialog(Step(target='gone'), places, {}, [], 100.0)
    assert lost.step() == Step(target='gone'), 'an unknown place is kept, not replaced'


def test_the_action_dialog_speaks_in_centimetres_and_degrees(
    application: QApplication,
) -> None:
    choices = ActionChoices(places=['{place}', 'start'], actuators={
        'lift': ['up', 'down'], 'vacuum': ['grip', 'release']}, flags=['holding'])
    back = ActionDialog(Kind.TRANSLATE, choices)
    back.direction.setCurrentIndex(1)
    back.number.setValue(15.0)
    assert back.action().value == pytest.approx(-0.15)
    turn = ActionDialog(Kind.ROTATE, choices, Action(Kind.ROTATE, value=-math.pi / 2))
    assert turn.direction.currentIndex() == 1 and turn.number.value() == pytest.approx(90.0)
    assert turn.action().value == pytest.approx(-math.pi / 2)
    actuator = ActionDialog(Kind.ACTUATOR, choices)
    actuator.actuator.setCurrentText('vacuum')
    assert [actuator.position.itemText(i) for i in range(actuator.position.count())] == [
        'grip', 'release'], 'positions follow the actuator'
    assert actuator.action() == Action(Kind.ACTUATOR, actuator='vacuum', position='grip')
    flag = ActionDialog(Kind.FLAG, choices)
    ok = flag.findChild(QDialogButtonBox).button(QDialogButtonBox.StandardButton.Ok)
    assert not ok.isEnabled(), 'no flag without a name'
    flag.flag.setText('Holding')
    assert not ok.isEnabled()
    flag.flag.setText('holding')
    flag.raised.setCurrentIndex(1)
    assert ok.isEnabled()
    assert flag.action() == Action(Kind.FLAG, flag='holding', raised=False)
    first = ActionDialog(Kind.GO, replace(choices, can_join=False),
                         Action(Kind.GO, target='start', with_previous=True))
    assert not first.together.isEnabled() and first.action() == Action(Kind.GO, target='start')


def test_steps_read_as_cards_numbered_like_the_table(editor: EditorWindow) -> None:
    editor.ask_options = lambda step: replace(step, when=(('holding', True),))
    editor.edit_step_options(1)
    assert editor.steps.item(1).data(STATE) == CardState.WRONG.value, 'nothing raises holding'
    assert editor.steps.item(0).data(STATE) == CardState.PLAYED.value
    assert [label for _, label in editor._markers()] == ['1', '2', '3', '⌂']
    editor.steps.setCurrentRow(1)
    assert editor._focus() == {'tour_b'}


def test_a_problem_leads_to_what_it_is_about(editor: EditorWindow) -> None:
    editor.ask_options = lambda step: replace(step, when=(('holding', True),))
    editor.edit_step_options(2)
    editor.steps.setCurrentRow(0)
    problem = editor.problems.item(0).data(Qt.ItemDataRole.UserRole)
    assert problem.startswith('étape 3')
    editor.tabs.setCurrentIndex(0)
    editor.go_to_problem(problem)
    assert editor.tabs.currentWidget() is editor._plan_page
    assert editor.steps.currentRow() == 2


def test_a_step_is_added_only_once_filled_in(editor: EditorWindow) -> None:
    editor.new_sequence('Pick')
    before = editor.steps.count()
    editor.ask_options = lambda step: None
    editor._add_call_asking('Pick')
    assert editor.steps.count() == before, 'cancelled: nothing added'
    editor.ask_options = lambda step: replace(step, places=(('place', 'tour_b'),))
    editor._add_call_asking('Pick')
    assert _steps(editor)[-1].given == {'place': 'tour_b'}
    editor._fill_step_menu()
    titles = [action.text() for action in editor.step_menu.actions()]
    assert titles == ['Aller à un lieu', 'Jouer une séquence', 'Attendre…']


def _other_theme(tmp_path: Path) -> None:
    """Save a second theme beside the demo, with a sequence that docks a wall."""
    folder = tmp_path / 'other'
    (folder / 'sequences').mkdir(parents=True)
    places = {'recal': Pose(0.4, 1.0, 3.1416), 'tour_a': Pose(0.5, 0.5, 0.0)}
    (folder / 'points.yaml').write_text(
        dump_points(places, walls={'recal': 'west'}), encoding='utf-8')
    (folder / 'tree.xml').write_text(render_tree(Plan()), encoding='utf-8')
    dock = Sequence('Dock', ['place'], [
        Action(Kind.GO, target='{place}'), Action(Kind.RECALIBRATE, target='recal')])
    (folder / 'sequences' / 'dock.xml').write_text(render_sequence(dock), encoding='utf-8')


def test_places_and_sequences_come_from_another_theme(
    editor: EditorWindow, tmp_path: Path,
) -> None:
    _other_theme(tmp_path)
    editor._reload_theme_list('demo')
    assert editor.other_themes() == ['other']
    said = editor.import_from('other', ['tour_a'], ['Dock'])
    # tour_a differs here: kept; the sequence brings the wall place it docks.
    assert 'Dock' in said and 'tour_a' in said
    assert editor._points['tour_a'] == PLACES['tour_a']
    assert editor._points['recal'].x == pytest.approx(0.4)
    assert editor._walls['recal'] == 'west'
    assert 'Dock' in editor._sequences and editor.errors() == []
    editor.undo()
    assert 'Dock' not in editor._sequences and 'recal' not in editor._points
    editor.redo()
    assert editor.save()
    written = (tmp_path / 'demo' / 'sequences' / 'dock.xml').read_text(encoding='utf-8')
    assert '<Recalibrate target="recal"/>' in written
    # Nothing new the second time: no undo step for it.
    depth = len(editor._undo)
    assert 'Rien de nouveau' in editor.import_from('other', [], ['Dock'])
    assert len(editor._undo) == depth


def test_the_import_dialog_says_what_would_come(
    application: QApplication, editor: EditorWindow, tmp_path: Path,
) -> None:
    _other_theme(tmp_path)
    editor._reload_theme_list('demo')
    target = ThemeParts(editor._points, editor._walls, editor._anchors, editor._sequences)
    dialog = ImportDialog(['other'], lambda name: read_parts(tmp_path / name), target)
    labels = [dialog.places.item(row).text() for row in range(dialog.places.count())]
    assert any('tour_a' in label and 'différent' in label for label in labels)
    ok = dialog.buttons.button(QDialogButtonBox.StandardButton.Ok)
    assert not ok.isEnabled(), 'nothing checked yet'
    dialog.sequences.item(0).setCheckState(Qt.CheckState.Checked)
    assert ok.isEnabled() and 'recal' in dialog.preview.text()
    assert dialog.choice().sequences == ['Dock'] and not dialog.choice().overwrite
    assert 'Dock' not in editor._sequences, 'the preview imports into a copy'


class FakeSimulation:
    """Answers as a prepared simulation would, and remembers what it was asked."""

    def __init__(self) -> None:
        self.live = LiveState(connected=True, match=PREPARING, engine='editor')
        self.asked: List[tuple] = []

    def state(self) -> LiveState:
        return self.live

    def follow(self, theme: str) -> None:
        pass

    def reload(self, theme: str) -> bool:
        self.asked.append(('reload', theme))
        return True

    def launch_gazebo(self, theme: str) -> None:
        self.asked.append(('gazebo', theme))

    def play_sequence(self, theme: str, sequence: str, parameters: List[str],
                      places: List[str]) -> bool:
        self.asked.append(('sequence', theme, sequence, parameters, places))
        return True

    def play_match(self, theme: str) -> bool:
        self.asked.append(('match', theme))
        return True

    def stop(self) -> bool:
        return True

    def reset(self) -> bool:
        return True


def test_the_simulation_plays_what_the_table_shows_once_saved(
    application: QApplication, tmp_path: Path,
) -> None:
    folder = tmp_path / 'demo'
    folder.mkdir()
    (folder / 'points.yaml').write_text(dump_points(PLACES), encoding='utf-8')
    (folder / 'tree.xml').write_text(render_tree(Plan()), encoding='utf-8')
    simulation = FakeSimulation()
    window = EditorWindow(load_project_config(*installed_config_paths()), MOTION, tmp_path,
                          simulation=simulation)
    window.confirm_discard = lambda: True
    panel = window.sim_panel
    assert panel is not None
    window.new_sequence('Pick')
    _answers(window, Action(Kind.GO, target='{place}'))
    window.add_action(Kind.GO)
    window.tabs.setCurrentWidget(window._sequences_page)
    window._select('tour_b')
    assert window.sequence_to_play() == ('Pick', ['place'], ['tour_b'])
    panel.poll()
    assert panel.sequence_button.isEnabled()
    # Unsaved: saved first, the engine started again on it, then played.
    assert panel.play_sequence()
    assert not window._dirty
    assert simulation.asked == [
        ('reload', 'demo'), ('sequence', 'demo', 'Pick', ['place'], ['tour_b'])]
    window.add_call('Pick', 'tour_c')
    window.tabs.setCurrentWidget(window._plan_page)
    assert window.sequence_to_play() == ('Pick', ['place'], ['tour_c'])
    window.steps.setCurrentRow(-1)
    assert window.sequence_to_play() is None
    panel.poll()
    assert not panel.sequence_button.isEnabled()
    simulation.live = replace(simulation.live, match=RUNNING, robot=Pose(1.0, 1.0, 0.0))
    panel.poll()
    assert not panel.match_button.isEnabled() and panel.stop_button.isEnabled()
    assert window.canvas._robot == Pose(1.0, 1.0, 0.0)
