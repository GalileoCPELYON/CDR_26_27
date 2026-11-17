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

"""Robot HAL: the one contract of galileo_hal_core over the motor board on CAN."""

from galileo_hal_can.backend import CanBackend
from galileo_hal_core.hal_node import HalNode
from galileo_hal_core.runtime import spin


def main() -> None:
    """Serve the HAL contract over the CAN bus."""
    spin(lambda: HalNode('hal_can', CanBackend()))


if __name__ == '__main__':
    main()
