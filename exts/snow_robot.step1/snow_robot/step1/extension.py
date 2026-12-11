"""Registers the Step 1 tile in Robotics Examples > General."""

import os

import omni.ext
from isaacsim.examples.base import BaseSampleUITemplate
from isaacsim.examples.browser import get_instance as get_browser_instance

from .sample import SnowRobotStep1


class SnowRobotStep1Extension(omni.ext.IExt):
    def on_startup(self, ext_id: str) -> None:
        self.example_name = "Snow Robot - Step 1"
        self.category = "General"

        ui_kwargs = {
            "ext_id": ext_id,
            "file_path": os.path.abspath(__file__),
            "title": "Snow Robot - Step 1",
            "doc_link": "https://docs.isaacsim.omniverse.nvidia.com/latest/index.html",
            "overview": "Snow-clearing robot arm - step 1: scene and arm reach visualisation.",
            "sample": SnowRobotStep1(),
        }

        ui_handle = BaseSampleUITemplate(**ui_kwargs)

        get_browser_instance().register_example(
            name=self.example_name,
            ui_hook=ui_handle.build_ui,
            category=self.category,
        )

    def on_shutdown(self) -> None:
        get_browser_instance().deregister_example(name=self.example_name, category=self.category)
