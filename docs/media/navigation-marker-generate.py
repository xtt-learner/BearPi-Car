"""Regenerate the exact 50 mm ArUco 0 printable SVG; requires OpenCV contrib."""
from pathlib import Path
import cv2


def generate(path):
    # One bit per cell (4 data bits + one black border bit on each side).
    bits = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 0, 6)
    cell = 50 / 6
    squares = []
    for row in range(6):
        for col in range(6):
            if bits[row, col] == 0:
                squares.append(f'<rect x="{20 + col * cell:.10f}" y="{27 + row * cell:.10f}" '
                               f'width="{cell:.10f}" height="{cell:.10f}"/>')
    svg = '''<svg xmlns="http://www.w3.org/2000/svg" width="90mm" height="112mm" viewBox="0 0 90 112">
<title>Navigation ArUco 0, DICT_4X4_50, 50 mm black-square side</title>
<desc>Print at actual size, 100 percent scale. White quiet border 6 mm. Top edge toward car front.
Marker center vertically over axle midpoint; keep parallel to driving surface. Calibration ruler 10 mm.</desc>
<rect width="90" height="112" fill="white"/>
<g fill="black" font-family="Arial,sans-serif" text-anchor="middle">
<text x="45" y="5" font-size="3.3">CAR FRONT</text>
<path d="M45 8 L39 15 H43 V19 H47 V15 H51 Z"/>
</g>
<!-- White quiet zone: x=14..76, y=21..83. Keep free of marks. -->
<g fill="black" shape-rendering="crispEdges">
SQUARES
</g>
<g fill="black" font-family="Arial,sans-serif" text-anchor="middle">
<text x="45" y="89" font-size="3.2">ID 0 / DICT_4X4_50</text>
<text x="45" y="94" font-size="3">BLACK SQUARE: 50 x 50 mm</text>
<text x="45" y="99" font-size="2.7">PRINT AT 100% / ACTUAL SIZE</text>
<text x="45" y="110" font-size="2.7">RULER: 10 mm</text>
</g>
<path d="M40 102 V106 M40 104 H50 M50 102 V106" stroke="black" stroke-width="0.25" fill="none"/>
</svg>
'''.replace("SQUARES", "\n".join(squares))
    path.write_text(svg, encoding="utf-8")


if __name__ == "__main__":
    generate(Path(__file__).with_name("navigation-marker-0-50mm.svg"))
