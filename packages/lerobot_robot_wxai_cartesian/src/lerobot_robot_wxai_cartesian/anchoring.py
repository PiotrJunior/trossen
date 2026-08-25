"""Turning motion-since-a-press into an absolute pose.

Split out of the robot so the teleoperator plugin can import it: the same
arithmetic is needed in two places, depending on where the *recorded* action
is supposed to become absolute.

  - ``action_space="delta"``: the robot resolves it in ``send_action``, and the
    dataset records deltas. No processor needed, so this works under the stock
    ``lerobot-record``.
  - ``action_space="absolute"``: a ``teleop_action_processor`` resolves it, and
    the dataset records absolute targets. Needs a custom entry point, because
    processors are not reachable from the CLI.

Like ``kinematics``, this imports neither ``lerobot`` nor ``trossen_arm``, so
it is testable without hardware.
"""

from __future__ import annotations

import numpy as np

from .kinematics import compose_cartesian


class EngagementAnchor:
    """Resolves ``delta`` against the pose held at the last rising edge.

    A leader device reports motion accumulated **since the operator engaged**,
    not motion since the previous frame. Those need opposite handling and
    confusing them is the classic teleop bug:

        target = compose(frozen_origin, delta)      # correct
        target = compose(current_pose, delta)       # compounds every tick

    The second form re-applies the whole engagement's motion on top of a pose
    that already contains it, so a steady hand produces an accelerating arm.
    Hence the origin is captured once and frozen for the engagement's duration.

    Re-anchoring on each press -- rather than on a fixed startup reference --
    is what absorbs anything that moved the arm in between: a hand in Free
    Drive, an external policy, a fault recovery. Whatever happened, the first
    command of a new engagement is exactly where the arm already is.
    """

    def __init__(self) -> None:
        self._origin: np.ndarray | None = None

    @property
    def engaged(self) -> bool:
        return self._origin is not None

    def release(self) -> None:
        """Drop the engagement, so the next press re-anchors.

        Call on anything that invalidates the origin -- the operator letting
        go, a stale leader frame, a driver fault. Cheaper to release too often
        than too rarely: the cost is one extra re-anchor, and the cost of not
        releasing is commanding toward a pose captured before the gap.
        """
        self._origin = None

    def resolve(self, *, delta, sync: bool, current) -> np.ndarray | None:
        """Absolute target for this frame, or None if not engaged.

        ``delta`` is interpreted in the frame of the pose captured at the
        press, not the base frame -- ``compose_cartesian`` right-multiplies.
        With the leader aligned to the tool at calibration time, that is what
        makes "push the leader forward" move the tool along its own forward
        rather than along the robot's +x.

        None means "command nothing", which is not the same as "command the
        current pose": re-sending a position target every tick while idle
        fights the arm against its own holding error.
        """
        if not sync:
            self.release()
            return None

        current = np.asarray(current, dtype=float)
        if self._origin is None:
            self._origin = current.copy()

        return compose_cartesian(self._origin, np.asarray(delta, dtype=float))
