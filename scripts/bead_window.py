"""Show the exact overhead observation that produced each stroke."""
import numpy as np
import omni.ui as ui
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items
from PIL import Image, ImageDraw
from sweep_policy import AXIS, HEIGHT, HALF_WIDTH, MARGIN

TITLE = "Bead Sweeping | Decisions"


def overlay(rgb, observation, stroke):
    center, radius, points, mask = observation
    outside = np.linalg.norm(points-center, axis=1) > radius-MARGIN
    frame = rgb[:, :, :3].copy()
    colors = frame[mask]
    colors[outside] = (247, 132, 40)
    if stroke is not None:
        colors[stroke.selected] = (172, 54, 233)
    frame[mask] = colors
    image = Image.fromarray(frame)
    draw = ImageDraw.Draw(image, "RGBA")
    scale = image.width * 1.2 / HEIGHT

    def pixel(xy):
        return tuple((np.array(image.size)-1)/2 + (xy-AXIS)[::-1]*scale)

    x, y = pixel(center)
    draw.line((x-9, y, x+9, y), "#152237", 4)
    draw.line((x, y-9, x, y+9), "#152237", 4)
    if stroke is not None:
        a, b = stroke.start, stroke.end
        d = (b-a)/np.linalg.norm(b-a)
        side = np.array([-d[1], d[0]])
        w = side*HALF_WIDTH
        draw.polygon([pixel(v) for v in (a+w, a-w, b-w, b+w)], (0, 155, 147, 38))
        for v, color in ((a, "#102843"), (b, "#008678")):
            draw.line([pixel(v-w), pixel(v+w)], color, 9)
        # Keep even a short finishing stroke legible.
        head = min(.014, np.linalg.norm(b-a)*.42)
        draw.line([pixel(a), pixel(b)], "#102843", 6)
        draw.polygon([pixel(b), pixel(b-head*d+head*.6*side), pixel(b-head*d-head*.6*side)], "#102843")
    return image.convert("RGBA"), outside.mean()


class DecisionWindow:
    def __init__(self):
        self.window = ui.Window(TITLE, width=475, height=540)
        self.window.frame.raster_policy = ui.RasterPolicy.NEVER
        self.provider = ui.ByteImageProvider()
        with self.window.frame:
            with ui.VStack(spacing=5, style={"margin": 6}):
                self.status = ui.Label("Press Play to start", height=28, word_wrap=True)
                self.image = ui.ImageWithProvider(self.provider, visible=False,
                    fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
                ui.Label("Orange: outside    Purple: selected    Navy: start    Teal: stop", height=20)
                self.details = ui.Label("", height=42, word_wrap=True)
                self.reason = ui.Label("", height=36, word_wrap=True)
                with ui.HStack(height=26, spacing=5):
                    ui.Button("Previous", clicked_fn=lambda: self.show(self.index-1))
                    ui.Button("Next", clicked_fn=lambda: self.show(self.index+1))
                    ui.Button("Follow latest", clicked_fn=lambda: self.show(-1, True))
        self.menu = [MenuItemDescription(name=TITLE, onclick_fn=self.open)]
        add_menu_items(self.menu, "Window")
        self.history = []
        self.index = 0

    def open(self):
        self.window.visible = True

    def reset(self):
        self.open()
        self.history.clear()
        self.index = 0
        self.follow = True
        self.image.visible = False
        self.details.text = self.reason.text = ""
        self.status.text = "Starting overhead camera"

    def record(self, rgb, obs, stroke):
        image, fraction = overlay(rgb, obs, stroke)
        info = f"Outside area {fraction:.1%}   |   Fine mode below {5/37:.1%}"
        if stroke is None:
            title = "Final observation"
            reason = "No blue pixels beyond the inset circle."
        else:
            vector = stroke.end-stroke.start
            angle = np.degrees(np.arctan2(vector[1], vector[0])) % 360
            mode = "Fine" if stroke.fine else "Coarse"
            title = (f"#{len(self.history)+1}   {mode}   |   {np.linalg.norm(vector)*1000:.0f} mm"
                     f"   |   {angle:.0f} deg from robot +X")
            reason = ("Push the outermost bead toward the circle center." if stroke.fine else
                      "Best of 24 directions by total excess distance of covered blue pixels.")
        self.history.append((image, title+"\n"+info, reason))
        if self.follow:
            self.show(-1, True)

    def show(self, index, follow=False):
        if not self.history:
            return
        self.follow = follow
        self.index = len(self.history)-1 if follow else max(0, min(index, len(self.history)-1))
        image, self.details.text, self.reason.text = self.history[self.index]
        self.provider.set_data_array(np.asarray(image), list(image.size), strict=True)
        self.image.visible = True

    def destroy(self):
        remove_menu_items(self.menu, "Window")
        self.window.destroy()
