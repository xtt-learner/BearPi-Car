"""Generate the small compass app icon; only needed when changing its artwork."""
from pathlib import Path
from PIL import Image, ImageDraw

image = Image.new("RGBA", (1024, 1024), (0, 0, 0, 0))
draw = ImageDraw.Draw(image)
draw.rounded_rectangle((32, 32, 992, 992), radius=220, fill="#0b1b2b", outline="#1b4256", width=24)
draw.ellipse((184, 184, 840, 840), outline="#234656", width=28)
draw.line((512, 138, 512, 205), fill="#7df2ec", width=24)
draw.line((512, 819, 512, 886), fill="#447083", width=24)
draw.line((138, 512, 205, 512), fill="#447083", width=24)
draw.line((819, 512, 886, 512), fill="#447083", width=24)
draw.polygon(((512, 246), (744, 758), (512, 644), (280, 758)), fill="#59e4dd")
draw.polygon(((512, 246), (512, 644), (280, 758)), fill="#a6fff2")
image = image.resize((256, 256), Image.Resampling.LANCZOS)
path = Path(__file__).resolve().parents[1] / "dashboard/navigation.ico"
image.save(path, format="ICO", sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
print(path)
