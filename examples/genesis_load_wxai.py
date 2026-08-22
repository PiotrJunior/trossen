# Purpose:
# Sanity check that Genesis can load the WidowX AI MJCF asset (vendored via the
# trossen_arm_mujoco submodule) without any conversion, and step the physics.

from pathlib import Path

import genesis as gs

MJCF_PATH = (
    Path(__file__).resolve().parents[1]
    / "third_party/trossen_arm_mujoco/trossen_arm_mujoco/assets/wxai/wxai_base.xml"
)

if __name__ == "__main__":
    gs.init(backend=gs.cpu)

    scene = gs.Scene(show_viewer=True)
    scene.add_entity(gs.morphs.Plane())
    arm = scene.add_entity(gs.morphs.MJCF(file=str(MJCF_PATH)))

    scene.build()

    for _ in range(5000):
        scene.step()

    print(f"Loaded and stepped successfully. DOFs: {arm.n_dofs}")
