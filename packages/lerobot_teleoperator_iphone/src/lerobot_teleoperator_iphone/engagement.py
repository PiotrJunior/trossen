"""Turning a stream of raw phone frames into motion since the operator engaged.

Kept out of ``iphone.py`` so it is testable without lerobot installed -- the
same split as ``transforms.py``. Between them these two modules hold everything
that can be wrong about the teleoperation math, and neither needs hardware, a
robot, or a LeRobot install to exercise.
"""

from __future__ import annotations

import numpy as np

from . import transforms


class LeaderEngagement:
    """Tracks one Sync engagement and reports motion measured from its start.

    Protocol v6 sends a raw camera pose every frame, so *something* has to
    remember where the operator was when they engaged. That used to be the
    phone's job; this is where it went.

    The origin is captured on the rising edge and frozen for the engagement's
    duration. Measuring against the live pose instead would report only the
    motion since the previous frame, which is a different quantity entirely --
    integrating it would accumulate drift, and composing it as if it were
    since-engagement motion would compound.
    """

    def __init__(self) -> None:
        self._origin: tuple[tuple[float, ...], tuple[float, ...]] | None = None

    @property
    def engaged(self) -> bool:
        return self._origin is not None

    def release(self) -> None:
        """Drop the engagement so the next press re-anchors.

        Called on release, on a stale frame, and on losing calibration. Cheap
        to do too often -- the cost is one extra re-anchor -- and expensive to
        skip, because a resumed engagement measured from before a gap commands
        the arm to wherever the operator's hand wandered in the meantime.
        """
        self._origin = None

    def update(
        self,
        *,
        sync: bool,
        home_valid: bool,
        camera_position,
        camera_orientation,
        calibration_quat,
        translation_gains,
        rotation_gains,
    ) -> np.ndarray | None:
        """Motion since the press as ``[x, y, z, rx, ry, rz]``, or None.

        None means "the operator is not asking for motion" -- not engaged, or
        engaged with no calibration to interpret the motion in. Distinct from a
        zero delta, which means "engaged and holding still"; the caller may
        reasonably treat those differently.
        """
        if not sync or not home_valid:
            self.release()
            return None

        if self._origin is None:
            self._origin = (tuple(camera_position), tuple(camera_orientation))

        translation, rotvec = transforms.leader_motion(
            current_position=camera_position,
            current_quat=camera_orientation,
            home_position=self._origin[0],
            home_quat=self._origin[1],
            calibration_quat=calibration_quat,
            translation_gains=translation_gains,
            rotation_gains=rotation_gains,
        )
        return np.concatenate([translation, rotvec])


def compose(base, delta) -> np.ndarray:
    """``base`` then ``delta`` expressed in ``base``'s own frame.

    ``T_result = T_base @ T_delta`` -- right multiplication. With the phone
    aligned to the tool at calibration time, that is what makes "push the
    leader forward" move the tool along its own forward rather than along the
    robot's +x.

    Duplicates ``EngagementAnchor`` in the wxai_cartesian package. Deliberate:
    a leader plugin depending on one specific follower plugin would be a worse
    coupling than thirty lines of numpy appearing twice.
    """
    base = np.asarray(base, dtype=float)
    delta = np.asarray(delta, dtype=float)

    result = np.eye(4)
    result[:3, :3] = transforms.rotvec_to_matrix(base[3:]) @ transforms.rotvec_to_matrix(delta[3:])
    result[:3, 3] = base[:3] + transforms.rotvec_to_matrix(base[3:]) @ delta[:3]
    return np.concatenate([result[:3, 3], transforms.matrix_to_rotvec(result[:3, :3])])
