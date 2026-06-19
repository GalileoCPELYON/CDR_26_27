"""HAL simulation : implémente le contrat de mouvement en imitant le 3 temps.

Expose les actions du contrat (GoToPose, Rotate, Translate, Recalibrate) et les
réalise en pilotant la base différentielle de Gazebo via /cmd_vel (Twist), en
asservissant sur /odom. Le /cmd_vel et /odom sont SOUS le HAL : les couches du
dessus ne voient que les actions (ADR-004).

GoToPose = 3 temps : rotation initiale (face au point) -> translation -> rotation
finale (cap visé). Asservissement proportionnel simple, borné, avec tolérances.
"""
import math
import threading

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from galileo_interfaces.action import GoToPose, Rotate, Translate, Recalibrate
from galileo_interfaces.msg import Pose2D


def normalize_angle(a):
    """Ramène un angle dans [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(q):
    """Extrait le cap (yaw) d'un quaternion geometry_msgs."""
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class HalSim(Node):
    def __init__(self):
        super().__init__("hal_sim")

        # Paramètres d'asservissement (provisoires, ajustables).
        self.declare_parameter("v_max", 0.4)
        self.declare_parameter("w_max", 2.0)
        self.declare_parameter("v_min", 0.03)
        self.declare_parameter("w_min", 0.06)
        self.declare_parameter("k_lin", 1.5)
        self.declare_parameter("k_ang", 3.0)
        self.declare_parameter("dist_tol", 0.015)
        self.declare_parameter("ang_tol", 0.02)
        self.declare_parameter("control_dt", 0.05)
        self.declare_parameter("timeout", 40.0)

        g = lambda n: self.get_parameter(n).value
        self.v_max, self.w_max = g("v_max"), g("w_max")
        self.v_min, self.w_min = g("v_min"), g("w_min")
        self.k_lin, self.k_ang = g("k_lin"), g("k_ang")
        self.dist_tol, self.ang_tol = g("dist_tol"), g("ang_tol")
        self.dt, self.timeout = g("control_dt"), g("timeout")

        self._pose = None  # (x, y, theta)
        self._pose_lock = threading.Lock()
        self._busy = False
        self._state_lock = threading.Lock()

        cb = ReentrantCallbackGroup()
        self._cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10, callback_group=cb)

        self._gotopose = ActionServer(
            self, GoToPose, "go_to_pose", execute_callback=self._exec_gotopose,
            goal_callback=self._goal_cb, cancel_callback=self._cancel_cb, callback_group=cb)
        self._rotate = ActionServer(
            self, Rotate, "rotate", execute_callback=self._exec_rotate,
            goal_callback=self._goal_cb, cancel_callback=self._cancel_cb, callback_group=cb)
        self._translate = ActionServer(
            self, Translate, "translate", execute_callback=self._exec_translate,
            goal_callback=self._goal_cb, cancel_callback=self._cancel_cb, callback_group=cb)
        self._recalibrate = ActionServer(
            self, Recalibrate, "recalibrate", execute_callback=self._exec_recalibrate,
            goal_callback=self._goal_cb, cancel_callback=self._cancel_cb, callback_group=cb)

        self.get_logger().info("hal_sim prêt (sim 3 temps). En attente d'odométrie...")

    # ---------- État ----------
    def _on_odom(self, msg):
        p = msg.pose.pose
        with self._pose_lock:
            self._pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

    def _get_pose(self):
        with self._pose_lock:
            return self._pose

    def _goal_cb(self, _goal):
        with self._state_lock:
            if self._busy:
                self.get_logger().warn("Mouvement déjà en cours : nouveau but rejeté.")
                return GoalResponse.REJECT
            return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal):
        return CancelResponse.ACCEPT

    def _publish(self, lin=0.0, ang=0.0):
        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self._cmd_pub.publish(t)

    def _stop(self):
        for _ in range(3):
            self._publish(0.0, 0.0)

    def _wait_for_pose(self, goal_handle, timeout=5.0):
        start = self.get_clock().now()
        while self._get_pose() is None:
            if (self.get_clock().now() - start).nanoseconds * 1e-9 > timeout:
                return False
            if goal_handle.is_cancel_requested:
                return False
            self._sleep()
        return True

    def _sleep(self):
        # Sommeil mural : la boucle relit l'odométrie la plus récente à chaque tour.
        import time
        time.sleep(self.dt)

    # ---------- Phases élémentaires ----------
    # Retours : "ok", "canceled", "timeout".
    def _rotate_to(self, target_abs, goal_handle, feedback_cb):
        start = self.get_clock().now()
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return "canceled"
            if (self.get_clock().now() - start).nanoseconds * 1e-9 > self.timeout:
                return "timeout"
            _, _, th = self._get_pose()
            err = normalize_angle(target_abs - th)
            if abs(err) < self.ang_tol:
                return "ok"
            w = clamp(self.k_ang * err, -self.w_max, self.w_max)
            if abs(w) < self.w_min:
                w = math.copysign(self.w_min, err)
            self._publish(0.0, w)
            feedback_cb(err)
            self._sleep()
        return "canceled"

    def _translate_to(self, tx, ty, goal_handle, feedback_cb):
        start = self.get_clock().now()
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return "canceled"
            if (self.get_clock().now() - start).nanoseconds * 1e-9 > self.timeout:
                return "timeout"
            x, y, th = self._get_pose()
            dist = math.hypot(tx - x, ty - y)
            if dist < self.dist_tol:
                return "ok"
            head_err = normalize_angle(math.atan2(ty - y, tx - x) - th)
            v = clamp(self.k_lin * dist, 0.0, self.v_max) * max(0.0, math.cos(head_err))
            if v < self.v_min:
                v = self.v_min
            w = clamp(self.k_ang * head_err, -self.w_max, self.w_max)
            self._publish(v, w)
            feedback_cb(dist, head_err)
            self._sleep()
        return "canceled"

    # ---------- Serveurs d'action ----------
    def _enter(self):
        with self._state_lock:
            self._busy = True

    def _leave(self):
        self._stop()
        with self._state_lock:
            self._busy = False

    def _exec_gotopose(self, goal_handle):
        self._enter()
        result = GoToPose.Result()
        try:
            if not self._wait_for_pose(goal_handle):
                goal_handle.abort()
                result.success = False
                result.outcome = GoToPose.Result.OUTCOME_ABORTED
                return result
            tgt = goal_handle.request.target

            def fb(phase, dist_rem=0.0, ang_rem=0.0):
                f = GoToPose.Feedback()
                f.phase = phase
                f.distance_remaining = float(dist_rem)
                f.angle_remaining = float(ang_rem)
                goal_handle.publish_feedback(f)

            x, y, _ = self._get_pose()
            # Phase 1 : rotation initiale vers le point cible (si assez loin).
            if math.hypot(tgt.x - x, tgt.y - y) > self.dist_tol:
                heading = math.atan2(tgt.y - y, tgt.x - x)
                r = self._rotate_to(heading, goal_handle,
                                    lambda e: fb(GoToPose.Feedback.PHASE_ROTATE_INIT, 0.0, e))
                if r != "ok":
                    return self._finish_gotopose(goal_handle, result, r)
                # Phase 2 : translation.
                r = self._translate_to(tgt.x, tgt.y, goal_handle,
                                       lambda d, e: fb(GoToPose.Feedback.PHASE_TRANSLATE, d, e))
                if r != "ok":
                    return self._finish_gotopose(goal_handle, result, r)
            # Phase 3 : rotation finale vers le cap visé.
            r = self._rotate_to(tgt.theta, goal_handle,
                                lambda e: fb(GoToPose.Feedback.PHASE_ROTATE_FINAL, 0.0, e))
            return self._finish_gotopose(goal_handle, result, r)
        finally:
            self._leave()

    def _finish_gotopose(self, goal_handle, result, r):
        x, y, th = self._get_pose()
        result.final_pose = Pose2D(x=x, y=y, theta=th)
        if r == "ok":
            goal_handle.succeed()
            result.success = True
            result.outcome = GoToPose.Result.OUTCOME_SUCCEEDED
        elif r == "canceled":
            goal_handle.canceled()
            result.success = False
            result.outcome = GoToPose.Result.OUTCOME_ABORTED
        else:  # timeout / blocage
            goal_handle.abort()
            result.success = False
            result.outcome = GoToPose.Result.OUTCOME_BLOCKED
        return result

    def _exec_rotate(self, goal_handle):
        self._enter()
        result = Rotate.Result()
        try:
            if not self._wait_for_pose(goal_handle):
                goal_handle.abort()
                result.success = False
                return result
            _, _, th0 = self._get_pose()
            target = normalize_angle(th0 + goal_handle.request.angle)

            def fb(err):
                f = Rotate.Feedback()
                f.angle_remaining = float(err)
                goal_handle.publish_feedback(f)

            r = self._rotate_to(target, goal_handle, fb)
            _, _, th = self._get_pose()
            result.final_angle_error = float(normalize_angle(target - th))
            if r == "ok":
                goal_handle.succeed()
                result.success = True
            elif r == "canceled":
                goal_handle.canceled()
                result.success = False
            else:
                goal_handle.abort()
                result.success = False
            return result
        finally:
            self._leave()

    def _exec_translate(self, goal_handle):
        self._enter()
        result = Translate.Result()
        try:
            if not self._wait_for_pose(goal_handle):
                goal_handle.abort()
                result.success = False
                return result
            x0, y0, th0 = self._get_pose()
            d = goal_handle.request.distance
            tx = x0 + d * math.cos(th0)
            ty = y0 + d * math.sin(th0)

            def fb(dist, _head):
                f = Translate.Feedback()
                f.distance_remaining = float(dist)
                goal_handle.publish_feedback(f)

            r = self._translate_to(tx, ty, goal_handle, fb)
            x, y, _ = self._get_pose()
            result.final_distance_error = float(math.hypot(tx - x, ty - y))
            if r == "ok":
                goal_handle.succeed()
                result.success = True
            elif r == "canceled":
                goal_handle.canceled()
                result.success = False
            else:
                goal_handle.abort()
                result.success = False
            return result
        finally:
            self._leave()

    def _exec_recalibrate(self, goal_handle):
        """Version sim minimale : avance lentement jusqu'à blocage (contact mur),
        détecté par absence de progression, puis renvoie la pose courante."""
        self._enter()
        result = Recalibrate.Result()
        try:
            if not self._wait_for_pose(goal_handle):
                goal_handle.abort()
                result.contact_detected = False
                return result
            speed = abs(goal_handle.request.approach_speed) or 0.05
            start = self.get_clock().now()
            x_prev, y_prev, _ = self._get_pose()
            stalled = 0
            contact = False
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.contact_detected = False
                    break
                if (self.get_clock().now() - start).nanoseconds * 1e-9 > self.timeout:
                    goal_handle.abort()
                    break
                x, y, th = self._get_pose()
                moved = math.hypot(x - x_prev, y - y_prev)
                x_prev, y_prev = x, y
                if moved < 0.0005:           # quasi immobile alors qu'on pousse
                    stalled += 1
                else:
                    stalled = 0
                if stalled >= 10:            # ~0.5 s de blocage = contact
                    contact = True
                    goal_handle.succeed()
                    break
                self._publish(speed, 0.0)
                f = Recalibrate.Feedback()
                f.elapsed = float((self.get_clock().now() - start).nanoseconds * 1e-9)
                goal_handle.publish_feedback(f)
                self._sleep()
            x, y, th = self._get_pose()
            result.contact_detected = contact
            result.corrected_pose = Pose2D(x=x, y=y, theta=th)
            return result
        finally:
            self._leave()


def main():
    rclpy.init()
    node = HalSim()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
