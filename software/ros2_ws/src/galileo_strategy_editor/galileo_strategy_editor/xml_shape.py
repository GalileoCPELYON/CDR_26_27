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

"""Only rewrite XML when the complete executable document is represented."""

import xml.etree.ElementTree as ElementTree


def same_structure(source: str, rendered: str) -> bool:
    """Compare every element and attribute, including comments inside the root."""
    def read(text: str) -> ElementTree.Element:
        parser = ElementTree.XMLParser(target=ElementTree.TreeBuilder(insert_comments=True))
        return ElementTree.fromstring(text, parser=parser)

    def same(left: ElementTree.Element, right: ElementTree.Element) -> bool:
        return (
            left.tag == right.tag and left.attrib == right.attrib
            and (left.text or '').strip() == (right.text or '').strip()
            and (left.tail or '').strip() == (right.tail or '').strip()
            and len(left) == len(right)
            and all(same(a, b) for a, b in zip(left, right))
        )

    try:
        return same(read(source), read(rendered))
    except ElementTree.ParseError:
        return False
