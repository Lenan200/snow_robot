"""Step 1 sample: scene logic (empty for sub-step 1.1)."""

from isaacsim.examples.base.base_sample_experimental import BaseSample


class SnowRobotStep1(BaseSample):
    def __init__(self) -> None:
        super().__init__()

    def setup_scene(self) -> None:
        # Sub-step 1.1: empty scene, only used to validate hot reload.
        print("[snow_robot] setup_scene - v1.1-b")

    async def setup_post_load(self) -> None:
        print("[snow_robot] setup_post_load")
