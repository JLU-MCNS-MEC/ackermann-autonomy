import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

capture = Path(sys.argv[1])
metadata = json.loads((capture / "depth-capture.json").read_text())
shape = metadata["height"], metadata["width"]
raw = np.fromfile(capture / "depth-native.u16", dtype="<u2").reshape(shape)
valid = (raw > 0) & (raw != np.iinfo(raw.dtype).max)
if not valid.any():
    raise SystemExit("The camera frame contains no valid depth pixels.")
depth_mm = raw.astype(np.float64) * metadata["scale_mm"]
depth_mm[~valid] = 0
depth_png = np.rint(depth_mm).clip(0, 65535).astype(np.uint16)
Image.fromarray(depth_png).save(capture / "depth-mm.png")

depth = depth_mm / 1000.0
measured = depth[valid]
lo = np.floor(np.percentile(measured, 2) * 10) / 10
hi = np.ceil(np.percentile(measured, 98) * 10) / 10
hi = max(hi, lo + 0.1)
stops = np.array([[252, 238, 157], [248, 156, 70], [212, 73, 92], [127, 37, 125], [55, 29, 103], [20, 15, 45]])

def palette(values):
    position = np.linspace(0, 1, len(stops))
    return np.stack([np.interp(values, position, stops[:, component]) for component in range(3)], axis=-1).astype(np.uint8)

colors = palette(np.clip((depth - lo) / (hi - lo), 0, 1))
colors[~valid] = (9, 16, 24)
panel_width = 850
panel_height = round(panel_width * shape[0] / shape[1])
canvas = Image.new("RGB", (panel_width + 64, panel_height + 176), "#131d29")
canvas.paste(Image.fromarray(colors).resize((panel_width, panel_height), Image.Resampling.NEAREST), (32, 87))
draw = ImageDraw.Draw(canvas)
font = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
draw.text((32, 22), "Gemini Pro | Depth", fill="#f1f5f9", font=ImageFont.truetype(font, 31))
label_font = ImageFont.truetype(font, 14)
draw.text((32, 63), f"{shape[1]} × {shape[0]}  ·  Valid pixels {100 * valid.mean():.1f}%  ·  Median depth {np.median(measured):.2f} m",
          fill="#b9c9d9", font=label_font)
legend_width = 390
legend_y = panel_height + 113
legend = palette(np.repeat(np.linspace(0, 1, legend_width)[None, :], 15, axis=0))
canvas.paste(Image.fromarray(legend), (32, legend_y))
for fraction in np.linspace(0, 1, 5):
    x = 32 + round(fraction * (legend_width - 1))
    draw.line((x, legend_y + 16, x, legend_y + 22), fill="#b9c9d9", width=1)
    draw.text((x, legend_y + 26), f"{lo + fraction * (hi - lo):.1f} m", fill="#e2e8f0", font=label_font, anchor="mt")
draw.text((470, legend_y + 3), "Dark background: no depth return", fill="#b9c9d9", font=label_font)
canvas.save(capture / "Gemini-Pro-Depth.png")

metadata.update({
    "valid_fraction": float(valid.mean()), "median_depth_m": float(np.median(measured)),
    "visualization_range_m": [float(lo), float(hi)]
})
(capture / "depth-capture.json").write_text(json.dumps(metadata, indent=2) + "\n")
print(json.dumps(metadata, indent=2))
