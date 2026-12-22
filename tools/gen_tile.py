#!/usr/bin/env python3
"""assets/tile.svg -> assets/tile.rgba (NC01: "NC01", width, height, RGBA), the OPENOFDM picture in Select Aircraft.
Renders with a headless Chromium (pip install playwright pillow; playwright install chromium)."""
import io, pathlib, struct
from PIL import Image
from playwright.sync_api import sync_playwright

assets = pathlib.Path(__file__).resolve().parent.parent / "assets"
svg = (assets / "tile.svg").read_text()
with sync_playwright() as p:
    b = p.chromium.launch()
    page = b.new_page(viewport={"width": 200, "height": 120}, device_scale_factor=4)
    page.set_content(f'<html><body style="margin:0;background:transparent">{svg}</body></html>')
    png = page.locator("svg").screenshot(omit_background=True)
    b.close()
im = Image.open(io.BytesIO(png)).convert("RGBA")
# smaller with premultiplied colours, so that the transparent surroundings don't bleed into the edges
im = im.convert("RGBa").resize((200, 120), Image.LANCZOS).convert("RGBA")
(assets / "tile.rgba").write_bytes(b"NC01" + struct.pack("<II", *im.size) + im.tobytes())
print("assets/tile.rgba", im.size)
