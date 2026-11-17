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

"""Run the operator screen: Qt in the main thread, ROS in a background one."""

from __future__ import annotations

import signal
import sys
import threading

from galileo_hmi import theme
from galileo_hmi.operator_node import OperatorNode
from galileo_hmi.operator_window import OperatorWindow
from galileo_hmi.screen_model import present
from python_qt_binding.QtCore import QTimer
from python_qt_binding.QtWidgets import QApplication
import rclpy
from rclpy.experimental import EventsExecutor


# The display polls a snapshot rather than receiving ROS callbacks: Qt widgets
# may only be touched from the Qt thread, and 10 Hz is ample for a human.
REFRESH_PERIOD_MS = 100


def main() -> None:
    """Run the screen until its window closes or ROS shuts down."""
    rclpy.init()
    node = OperatorNode()
    # Every call here completes in a callback, never blocks one: one thread,
    # woken by events rather than rebuilding its wait set, is enough.
    executor = EventsExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    app = QApplication(sys.argv)
    theme.apply(app)
    # Qt's event loop holds the interpreter; the refresh timer gives Python a
    # chance to run this handler, so Ctrl+C and the launch shutdown close the
    # window instead of printing a traceback from inside a slot.
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    window = OperatorWindow(
        node.start_sequence, node.cancel_sequence, node.set_emergency_stop,
        node.select_side, node.reset, node.initial_side,
        config=node.project_config(), table_image=node.table_image,
        match_action=node.match_action,
        select_strategy=node.select_strategy,
        play_sequence=node.play_sequence,
        stop_sequence=node.stop_sequence,
        move_actuator=node.move_actuator,
        recover_navigation=node.recover_navigation,
        home_lift=node.home_lift,
    )

    def refresh() -> None:
        if not rclpy.ok():
            app.quit()
            return
        window.render(present(
            node.robot_state(), node.sequence_state(), window.side, node.tool_state(),
        ))

    timer = QTimer()
    timer.timeout.connect(refresh)
    timer.start(REFRESH_PERIOD_MS)
    refresh()
    if node.fullscreen:
        window.showFullScreen()
    else:
        window.show()
    # Qt 6 names it exec, Qt 5 bindings also accept exec_.
    run = getattr(app, 'exec', None) or getattr(app, 'exec_')
    try:
        run()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
