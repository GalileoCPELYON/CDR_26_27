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

"""Lock-agnostic state for motion interruption invariants."""

from dataclasses import dataclass
import math


@dataclass
class MotionState:
    """Remember interruptions even after their visible latch is acknowledged."""

    reserved: bool = False
    deadline: float = math.inf
    estopped: bool = False
    estop_generation: int = 0
    reserved_estop_generation: int = 0
    authority_generation: int = 0
    fault: str = ''
    fault_generation: int = 0
    reserved_fault_generation: int = 0

    def reserve(self, authority_generation: int) -> None:
        self.reserved = True
        self.reserved_estop_generation = self.estop_generation
        self.authority_generation = authority_generation
        self.reserved_fault_generation = self.fault_generation

    def start(self, timeout: float, now: float) -> None:
        self.deadline = now + timeout

    def finish(self) -> None:
        self.reserved = False
        self.deadline = math.inf

    def record_fault(self, detail: str) -> None:
        self.fault_generation += 1
        self.fault = detail

    def set_estop(self, engage: bool, clear_fault: bool) -> str:
        self.estopped = engage
        if engage:
            self.estop_generation += 1
            return ''
        cleared = self.fault if clear_fault else ''
        if clear_fault:
            self.fault = ''
        return cleared

    def interrupted(self, authority_generation: int) -> bool:
        return (
            self.estop_generation != self.reserved_estop_generation
            or authority_generation != self.authority_generation
            or self.fault_generation != self.reserved_fault_generation
        )
