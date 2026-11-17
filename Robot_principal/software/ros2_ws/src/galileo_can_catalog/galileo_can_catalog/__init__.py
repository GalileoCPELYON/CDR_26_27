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

"""The CAN catalogue shared by the Pi bridge and the board firmware (ADR-048)."""

from galileo_can_catalog.catalog import (
    Catalog,
    CatalogError,
    CodecError,
    Enumeration,
    Field,
    installed_catalog_path,
    load_catalog,
    Message,
    parse_catalog,
    quantize,
    Value,
)

__all__ = [
    'Catalog',
    'CatalogError',
    'CodecError',
    'Enumeration',
    'Field',
    'installed_catalog_path',
    'load_catalog',
    'Message',
    'parse_catalog',
    'quantize',
    'Value',
]
