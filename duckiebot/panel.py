"""Isaac Sim control panel for the current Duckiebot session."""

from collections import deque

import numpy as np
import omni.ui as ui


class SimulationPanel:
    def __init__(self):
        self.actions = deque()
        self.scene_path = ui.SimpleStringModel("")
        self.speed = 1
        self.duckie_image = ui.ByteImageProvider()
        self.station_image = ui.ByteImageProvider()
        self.window = ui.Window("Duckiebot control", width=410, height=730)
        with self.window.frame:
            with ui.VStack(spacing=6):
                with ui.HStack(height=28, spacing=5):
                    ui.Button("Basic", clicked_fn=lambda: self.command("route", "basic"))
                    ui.Button("Slalom", clicked_fn=lambda: self.command("route", "slalom"))
                    ui.Button("Reset", clicked_fn=lambda: self.command("reset"))
                with ui.HStack(height=26, spacing=5):
                    ui.StringField(self.scene_path, tooltip="Path to a local USD scene")
                    ui.Button("Load USD", width=85, clicked_fn=self.load_path)
                with ui.HStack(height=28, spacing=5):
                    ui.Button("Play", clicked_fn=lambda: self.command("play"))
                    ui.Button("Pause", clicked_fn=lambda: self.command("pause"))
                    ui.Button("Step", clicked_fn=lambda: self.command("step"))
                with ui.HStack(height=26, spacing=5):
                    for speed in (1, 2, 4):
                        ui.Button(f"{speed}×", clicked_fn=lambda value=speed: self.set_speed(value))
                self.status = ui.Label("Starting Isaac Sim", height=26, word_wrap=True)
                self.details = ui.Label("", height=25, word_wrap=True)
                ui.Label("Duckiebot camera", height=18)
                ui.ImageWithProvider(self.duckie_image, height=205, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
                ui.Label("Handoff camera", height=18)
                ui.ImageWithProvider(self.station_image, height=205, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)

    def command(self, action, value=None):
        self.actions.append((action, value))

    def load_path(self):
        self.command("scene", self.scene_path.as_string)

    def set_speed(self, value):
        self.speed = value

    def show(self, title, details=""):
        self.status.text = title
        self.details.text = details

    def upload(self, frame, *, station=False):
        height, width = frame.shape[:2]
        rgba = np.full((height, width, 4), 255, dtype=np.uint8)
        rgba[:, :, :3] = frame[:, :, :3]
        provider = self.station_image if station else self.duckie_image
        provider.set_data_array(rgba.reshape(-1), [width, height])

    def clear_images(self):
        blank = np.array((18, 21, 26, 255), dtype=np.uint8)
        self.duckie_image.set_data_array(blank, [1, 1])
        self.station_image.set_data_array(blank, [1, 1])

    def close(self):
        self.window.destroy()
