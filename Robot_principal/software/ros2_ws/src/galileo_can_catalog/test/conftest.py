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

"""Shared fixtures: the catalogue of this source tree and sample values for every frame."""

from pathlib import Path
from typing import Callable, Dict, List

from galileo_can_catalog import Catalog, Field, load_catalog, Message
import pytest


SOURCE_CATALOG = Path(__file__).resolve().parents[1] / 'config' / 'catalog.yaml'
VARIANTS = 2


def sample_value(field: Field, variant: int) -> object:
    """Return a valid value of ``field``, different for each variant."""
    if field.kind == 'bool':
        return variant % 2 == 0
    if field.enumeration is not None:
        labels = field.enumeration.labels
        return labels[-1 - variant % len(labels)]
    if field.bits:
        return frozenset(bit for i, bit in enumerate(field.bits) if (i + variant) % 2 == 0)
    raw = field.raw_bounds[1] // 3 + 7 * variant + 1
    if field.signed and variant % 2:
        raw = -raw
    if field.scale is None:
        return raw
    # Three tenths of a step: nearest and down keep raw, up moves to raw + 1.
    return (raw + 0.3) * field.scale


def sample_values(message: Message, variant: int) -> Dict[str, object]:
    """Return one valid value per field of ``message``."""
    return {field.name: sample_value(field, variant) for field in message.fields}


@pytest.fixture(scope='session')
def catalog() -> Catalog:
    """Return the catalogue of this source tree."""
    return load_catalog(str(SOURCE_CATALOG))


@pytest.fixture(scope='session')
def samples(catalog: Catalog) -> Dict[str, List[Dict[str, object]]]:
    """Return sample values of every message, one entry per variant."""
    return {
        name: [sample_values(message, variant) for variant in range(VARIANTS)]
        for name, message in catalog.messages.items()
    }


@pytest.fixture
def sample() -> Callable[[Message, int], Dict[str, object]]:
    """Return the sample builder, for tests that alter one value."""
    return sample_values
