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

"""Command line: listing, decoding a bus capture, generating the C codec."""

import io
from pathlib import Path

from conftest import SOURCE_CATALOG
from galileo_can_catalog import Catalog
from galileo_can_catalog.cli import decode_line, describe, main
import pytest


def test_list_shows_every_frame_and_the_fingerprint(catalog: Catalog) -> None:
    """One line per frame, ordered by identifier, after the fingerprint and the load."""
    lines = describe(catalog).splitlines()
    assert lines[0].startswith(f'fingerprint 0x{catalog.fingerprint:08X}')
    assert len(lines) == 1 + len(catalog.messages)
    assert lines[1].startswith('0x010  drive_grant')
    assert 'duration:u16*0.001s(down)' in lines[1]


@pytest.mark.parametrize('line, expected', [
    ('  can0  010   [4]  03 01 78 00',
     '0x010 drive_grant txn=3 allowed=true duration=0.12'),
    ('(1760000000.000000) can0 610#34127011010009',
     '0x610 motors_heartbeat boot_id=4660 uptime_ms=70000 status={imu_ok,link_open}'),
    ('can0 211#0102000000000001',
     '0x211 motion_status INVALID: motion_status.phase: '
     '0 is not a motion_phase a frame may carry'),
    ('can0 7F0#00', '0x7F0 (not in the catalogue) 00'),
    ('interface can0 is down', None),
    ('can0 010#030', None),
    ('  can0  010   [4]  03 01 78', None),
])
def test_capture_lines_are_decoded(catalog: Catalog, line: str, expected: str) -> None:
    """Lines of candump and candump -L both decode; anything else is skipped."""
    assert decode_line(catalog, line) == expected


def test_generate_writes_the_c_codec(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """The firmware build calls this with the source catalogue."""
    assert main(['--catalog', str(SOURCE_CATALOG), 'generate-c', str(tmp_path)]) == 0
    assert sorted(path.name for path in tmp_path.iterdir()) == ['can_catalog.c', 'can_catalog.h']
    assert str(tmp_path / 'can_catalog.h') in capsys.readouterr().out


def test_decode_reads_stdin(monkeypatch: pytest.MonkeyPatch,
                            capsys: pytest.CaptureFixture[str]) -> None:
    """A capture piped in comes out decoded, one frame per line."""
    monkeypatch.setattr('sys.stdin', io.StringIO('can0 114#09380F\nnoise\n'))
    assert main(['--catalog', str(SOURCE_CATALOG), 'decode']) == 0
    assert capsys.readouterr().out == '0x114 motion_translate txn=9 distance=3.896\n'


def test_a_broken_catalogue_fails_cleanly(
    tmp_path: Path, capsys: pytest.CaptureFixture[str],
) -> None:
    """An invalid file is reported in one line, with a failing status."""
    broken = tmp_path / 'catalog.yaml'
    broken.write_text('bus: {bitrate: 500000}\n')
    assert main(['--catalog', str(broken), 'list']) == 1
    assert 'missing classes' in capsys.readouterr().err
