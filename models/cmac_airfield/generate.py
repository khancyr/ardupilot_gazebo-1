#!/usr/bin/env python3
"""Draw the CMAC airfield: write model.sdf, the meshes and the textures.

The field of the Canberra Model Aircraft Club is the default location of
ArduPilot SITL. Its layout was measured on the aerial picture that MAVProxy
shows by default (MicrosoftHyb, zoom 19, 0.24 m per pixel), so that a vehicle is
at the same place in Gazebo and on the map. Positions are in meters from the
CMAC home of ArduPilot's locations.txt, with ArduPilot's scale for latitude and
longitude.

Heights, and the outline of the hills, come from the panorama of the field in
ArduPilot/SITL_Models (RealFlight/Airports/CMAC8000x3500_PI.RFX). Neither
picture is used in the model. The ground is taken as flat.

Needs numpy, scipy and pillow.
"""

import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import gaussian_filter

HERE = os.path.dirname(os.path.abspath(__file__))
TEXTURES = os.path.join(HERE, "materials", "textures")
MESHES = os.path.join(HERE, "meshes")
GRASS = os.path.join(HERE, "..", "runway", "materials", "textures",
                     "Grass004_2K_Color.jpg")

# Everything below is measured from home, in meters: along this heading, close
# to the one of the runway, then to its right.
HEADING = 354.1

# The part of the ground that is drawn: south, north, west, east. The rest is
# only grass.
AREA = (-75.0, 150.0, -70.0, 116.0)
RESOLUTION = 225.0 / 4096
GRASS_TILE = 10.0

# Colours, close to those of the map
RED_WEST, RED_EAST = (168, 150, 145), (176, 151, 148)
PINK, FADED_PINK = (190, 168, 160), (200, 193, 186)
PURPLE = (150, 130, 127)
CONCRETE, ASPHALT = (146, 150, 142), (112, 116, 115)
GREY = (150, 144, 132)
CAR_PARK = (119, 125, 124)
TEAL = (126, 168, 170)
GRAVEL = (156, 138, 108)
SLAB = (182, 176, 158)
CLAY = (150, 118, 90)
DIRT = (134, 121, 100)
DRIVEWAY = (176, 166, 146)
WHITE = (228, 222, 212)
MOWN, WILD = (122, 112, 93), (102, 93, 77)

RUNWAY = [(-15.1, -9.7), (-14.2, 7.0), (123.5, 6.8), (125.4, 6.0),
          (125.2, -10.2)]
CENTRELINE = ((-9.0, -1.4), (122.0, -2.1))
CROSSES = [(-7.3, -1.5), (117.6, -2.1)]
TEAL_PITS = [(6.0, 40.3), (6.8, 49.0), (93.0, 45.7), (92.7, 36.5)]
NORTH_PATH = [(91.5, 14.0), (85.0, 18.2), (78.0, 23.2), (70.0, 28.8),
              (61.0, 34.7)]
MIDDLE_PATH = [(61.5, 34.6), (57.0, 35.2), (45.0, 35.8), (37.0, 35.4)]
SOUTH_PATH = [(37.6, 35.8), (30.0, 30.5), (22.0, 24.8)]
LAST_PATH = [(23.0, 25.3), (20.0, 23.6), (15.0, 20.2), (10.0, 16.8),
             (4.5, 12.4)]
CAR_PARK_EDGE = [(24.0, 54.2), (24.8, 74.6), (40.6, 75.3), (41.0, 69.0),
                 (46.0, 67.5), (54.5, 69.0), (55.5, 66.5), (49.0, 62.0),
                 (48.5, 54.0)]
ROAD_IN = [(42.0, 64.0), (43.5, 74.0), (42.3, 80.0), (38.0, 85.0),
           (30.0, 87.6), (15.0, 87.8), (4.0, 88.2), (-4.0, 90.8),
           (-10.0, 95.0), (-14.0, 101.0), (-15.8, 108.0), (-16.5, 117.0)]
FENCE = [(-61.0, -45.5), (20.0, -49.8), (75.0, -51.5), (138.5, -54.0),
         (143.0, 30.0), (143.5, 98.0), (60.0, 100.5), (-54.0, 104.5)]
# Pilots' box: south, north, west and east. CMAC_PILOTSBOX is 0.7 m inside.
BOX = (50.4, 65.4, 11.65, 21.7)
EYE = (57.7, 12.35)
# The Monaro Highway: its middle at home, and how much it turns from HEADING
ROAD, ROAD_TURN = 131.5, -2.9

# Outline of the hills from the box: degrees to the right of HEADING, and
# degrees above the horizon
HILLS = [(-135, 4.7), (-123, 4.0), (-105, 3.5), (-90, 3.8), (-80, 3.5),
         (-71, 4.2), (-60, 2.4), (-45, 1.9), (-35, 1.2), (-27, 1.4),
         (-10, 0.8), (2, 1.2), (4, 1.9), (8, 1.8), (12, 1.2), (29, 0.6),
         (55, 0.8), (79, 0.7), (115, 0.8), (141, 1.0), (151, 1.5),
         (160, 2.4), (169, 2.0), (180, 3.0), (195, 2.8), (210, 2.8),
         (220, 3.8)]
# Trees: along, right, height, width of the crown, and whether it has leaves
TREES = [(25.5, 25.6, 8, 4.5, False), (14.5, 54.0, 9, 10, True),
         (76.0, 50.5, 5, 2.5, False), (44.0, 51.2, 4, 2, False),
         (37.0, 51.4, 4.5, 2, False), (29.5, 52.0, 4, 2, False),
         (36.5, 76.0, 4.5, 2.5, False), (19.0, 78.0, 6.5, 3.5, False),
         (10.0, 77.5, 5.5, 3, False), (-4.0, 76.5, 5.5, 3, False),
         (62.5, 64.5, 4.5, 2.5, False), (87.0, 114.0, 6, 3.5, True),
         (134.0, 112.5, 7, 4, True), (58.0, 115.0, 4.5, 2.5, True)]
# Trees beyond the highway, from the panorama: along, right, height
FAR_TREES = [(178, 160, 9), (150, 158, 10), (124, 163, 9), (112, 156, 13),
             (104, 168, 11), (92, 160, 9), (64, 158, 12), (38, 156, 10),
             (16, 162, 9), (4, 157, 11), (-10, 160, 9), (-34, 158, 8),
             (-60, 164, 9), (-92, 160, 9), (-108, 166, 9), (230, 150, 8)]

RANDOM = np.random.default_rng(354)


def write(name, text):
    """Write a text file of the model."""
    with open(os.path.join(HERE, name), "w", encoding="utf-8") as f:
        f.write(text)


def model(along, across):
    """Go from the measures to the frame of the model: x north, y west."""
    return along, -across


def noise(shape, *scales):
    """Smooth noise with a deviation of one, mixing scales in pixels."""
    total = np.zeros(shape, np.float32)
    for scale in scales:
        small = max(1, int(scale / 4))
        size = [math.ceil(s / small) for s in shape]
        layer = gaussian_filter(
            RANDOM.standard_normal(size).astype(np.float32), scale / small)
        layer = np.asarray(Image.fromarray(layer).resize(
            (shape[1], shape[0]), Image.BICUBIC))
        total += layer / layer.std()
    return total / math.sqrt(len(scales))


def coloured_grass(size, colour):
    """The grass of the runway model, as dry as in Canberra."""
    picture = Image.open(GRASS).convert("L").resize((size, size),
                                                    Image.LANCZOS)
    light = np.asarray(picture, np.float32)
    light = (light - light.mean()) / light.std()
    return np.array(colour, np.float32) * (1 + 0.2 * light[..., None])


class Ground:
    """The picture of the ground, seen from above. Row 0 is the north."""

    def __init__(self):
        south, north, west, east = AREA
        self.shape = (round((north - south) / RESOLUTION),
                      round((east - west) / RESOLUTION))
        self.grain = RANDOM.standard_normal(self.shape).astype(np.float32)
        self.blotch = noise(self.shape, 30, 120)
        self.ragged = np.clip(noise(self.shape, 4, 16), -1.5, 1.5)
        along = north - (np.arange(self.shape[0]) + 0.5) * RESOLUTION
        across = west + (np.arange(self.shape[1]) + 0.5) * RESOLUTION
        self.along, self.across = np.meshgrid(along, across, indexing="ij")

        # The same grass as around, to the same place
        tile = round(GRASS_TILE / RESOLUTION)
        grass = coloured_grass(tile, WILD)
        x, y = model(self.along, self.across)
        self.picture = grass[
            np.floor(-x / GRASS_TILE * tile).astype(int) % tile,
            np.floor(-y / GRASS_TILE * tile).astype(int) % tile]

    def paint(self, outline, colour, grain=4.0, blotch=5.0, rough=0.1,
              cover=1.0):
        """
        Paint a shape.

        Its edge is as irregular as rough, in meters, and it hides cover of
        what is below.
        """
        points = [((c - AREA[2]) / RESOLUTION, (AREA[1] - a) / RESOLUTION)
                  for a, c in outline]
        margin = int(3 * max(rough, 0.05) / RESOLUTION) + 2
        left = max(0, int(min(p[0] for p in points)) - margin)
        top = max(0, int(min(p[1] for p in points)) - margin)
        right = min(self.shape[1], int(max(p[0] for p in points)) + margin)
        bottom = min(self.shape[0], int(max(p[1] for p in points)) + margin)
        if right <= left or bottom <= top:
            return
        # Drawn four times larger, for a smooth edge
        mask = Image.new("L", ((right - left) * 4, (bottom - top) * 4))
        ImageDraw.Draw(mask).polygon(
            [((x - left) * 4, (y - top) * 4) for x, y in points], fill=255)
        mask = np.asarray(mask.resize((right - left, bottom - top),
                                      Image.BOX), np.float32) / 255
        window = (slice(top, bottom), slice(left, right))
        if rough:
            soft = gaussian_filter(mask, rough / RESOLUTION)
            mask = np.clip((soft - 0.5 - 0.17 * self.ragged[window]) * 3 + 0.5,
                           0, 1)
        fill = np.array(colour, np.float32) + (
            self.grain[window] * grain + self.blotch[window] * blotch
        )[..., None]
        part = self.picture[window]
        part += (fill - part) * (mask * cover)[..., None]

    def line(self, points, width, colour, **how):
        """Paint a line."""
        points = np.array(points, float)
        steps = np.gradient(points, axis=0)
        steps /= np.linalg.norm(steps, axis=1)[:, None]
        side = np.stack([-steps[:, 1], steps[:, 0]], 1) * width / 2
        self.paint([*(points + side), *(points - side)[::-1]], colour, **how)

    def save(self, name):
        """Write the picture."""
        Image.fromarray(np.clip(self.picture, 0, 255).astype(np.uint8)).save(
            os.path.join(TEXTURES, name), quality=84)


def rectangle(south, north, west, east):
    """Outline of a rectangle."""
    return [(south, west), (south, east), (north, east), (north, west)]


def circle(along, across, radius):
    """Outline of a circle."""
    return [(along + radius * math.cos(a), across + radius * math.sin(a))
            for a in np.linspace(0, 2 * math.pi, 40, endpoint=False)]


def draw_grass(ground):
    """Draw the mown grass and the tracks around it."""
    ground.line([(-75, 111), (0, 108), (60, 104.5), (150, 101.5)], 5.5, CLAY,
                rough=0.8, blotch=10, cover=0.75)
    ground.line([(-66, -70), (-63.5, 20), (-59, 104)], 5, DIRT, rough=0.9,
                blotch=8, cover=0.6)
    ground.line([(-66, -49.5), (20, -54), (75, -56), (143, -59)], 5, DIRT,
                rough=0.9, blotch=8, cover=0.6)
    ground.line([(143.5, -59), (147, 30), (147.5, 98)], 4.5, DIRT, rough=0.9,
                blotch=8, cover=0.6)
    ground.paint(FENCE, MOWN, grain=6, blotch=3.5, rough=0.3, cover=0.82)
    # Mown along the runway, with worn lines beside it
    stripes = noise((1, ground.shape[1]), 8, 25) * 1.6
    stripes = np.broadcast_to(stripes, ground.shape)
    inside = ((ground.across > -49) & (ground.across < 98)
              & (ground.along > -54) & (ground.along < 138))
    ground.picture[inside] += stripes[inside][:, None]
    for c, width, cover in ((-21, 3, 0.45), (-16, 4, 0.4), (-12, 2, 0.4),
                            (8.2, 2, 0.25)):
        ground.line([(-40, c), (40, c), (135, c)], width, DIRT, rough=1.2,
                    cover=cover)
    for a, c, radius in ((-33, -15, 4.5), (-20, -16, 3), (-2, -18, 2),
                         (81, -17, 2), (129, -12, 3), (102, -50.5, 1.5)):
        ground.paint(circle(a, c, radius), (152, 136, 108), rough=1.2,
                     cover=0.6)


def draw_runway(ground):
    """Draw the runway and its marks."""
    south, north = RUNWAY[0][0], RUNWAY[3][0]
    ground.paint([(south - 0.5, -10.6), (south + 0.6, 7.7), (126, 7.4),
                  (126.2, -11)], DIRT, rough=0.4, cover=0.8)
    ground.paint(RUNWAY, RED_EAST, grain=5, blotch=6, rough=0.08)
    ground.paint(rectangle(south + 0.4, north, -9.9, -1.8), RED_WEST, grain=5,
                 blotch=7, rough=0.3)
    # Worn by wheels and weather, along the runway
    for _ in range(90):
        length, width = RANDOM.uniform(4, 22), RANDOM.uniform(0.3, 1.6)
        a = RANDOM.uniform(south + length / 2 + 2, north - length / 2 - 2)
        c = RANDOM.uniform(-8.8, 5.8)
        pale = RANDOM.random() < 0.55
        ground.line([(a - length / 2, c), (a, c), (a + length / 2, c)], width,
                    (190, 180, 171) if pale else (148, 134, 131), rough=0.5,
                    cover=RANDOM.uniform(0.15, 0.4))
    ground.line([(south, 4.5), (60, 4.3), (north, 3.5)], 1.2, (190, 180, 168),
                rough=0.6, cover=0.3)
    ground.paint(rectangle(122.6, north, -10, 6), (172, 156, 134), rough=0.6,
                 cover=0.7)

    (a, c), (end, c_end) = CENTRELINE
    for dash in np.arange(a, end, 1.95):
        at = c + (c_end - c) * (dash - a) / (end - a)
        ground.paint(rectangle(dash, dash + 1.05, at - 0.13, at + 0.13), WHITE,
                     rough=0.02, cover=0.85)
    for a, c in CROSSES:
        for way in (-1, 1):
            ground.line([(a - 1.35 * way, c - 1.75), (a, c),
                         (a + 1.35 * way, c + 1.75)], 0.33, WHITE, rough=0.03,
                        cover=0.95)
    # Threshold, fading to the west
    for i, c in enumerate(np.arange(-9.0, 6.6, 1.05)):
        ground.paint(rectangle(-14.0, -10.2, c - 0.24, c + 0.24), WHITE,
                     rough=0.05, cover=0.25 + 0.5 * min(1, i / 7))
    ground.line([(58.6, -10), (58.8, -6), (59.1, -1.8)], 0.2, WHITE,
                rough=0.03, cover=0.7)


def draw_taxiways(ground):
    """Draw what links the runway to the pits."""
    ground.paint([(77.8, 25.0), (84.8, 35.8), (75.7, 36.1), (71.5, 29.8)],
                 PURPLE, rough=0.08)
    ground.paint([(76.3, 6.8), (76.2, 22.5), (72.2, 26.5), (72.6, 6.9)],
                 FADED_PINK, rough=0.06)
    ground.paint([(95.1, 6.8), (94.8, 9.4), (88.2, 9.4), (88.2, 6.8)],
                 FADED_PINK, rough=0.05)
    ground.paint([(94.8, 9.2), (94.3, 13.6), (91, 16), (87.5, 14.3),
                  (88.2, 9.2)], CONCRETE, rough=0.1)
    ground.line(NORTH_PATH, 3.3, CONCRETE, blotch=9)
    ground.line(MIDDLE_PATH, 3.0, ASPHALT, blotch=7)
    ground.paint([(37.7, 7), (38.5, 33.5), (31.2, 28), (30.4, 22.7),
                  (33.6, 22.5), (33.1, 7)], PINK, rough=0.06)
    ground.paint([(31.8, 34.1), (24.3, 36.7), (24.0, 29.2)], PINK, rough=0.06)
    ground.line(SOUTH_PATH, 4.0, ASPHALT, blotch=7)
    ground.line(LAST_PATH, 3.0, CONCRETE, blotch=9)
    ground.paint([(7.8, 7.4), (7.5, 13.4), (4.6, 14.8), (1.8, 13.6),
                  (2.0, 7.4)], CONCRETE, blotch=9)
    for south, north, c in ((88.3, 95, 7.5), (2.1, 7.7, 7.8),
                            (33.3, 37.5, 7.7)):
        ground.paint(rectangle(south, north, c - 0.12, c + 0.12), WHITE,
                     rough=0.02, cover=0.9)
    ground.line([(77, 21.2), (78, 22.8), (79.1, 24.4)], 0.35, WHITE,
                rough=0.03)


def draw_pits(ground):
    """Draw the pits, the box, the car park and the road to it."""
    ground.line(ROAD_IN, 3.6, DRIVEWAY, rough=0.35, blotch=9)
    ground.line(ROAD_IN[4:], 0.9, (140, 128, 104), rough=0.4, cover=0.6)
    ground.paint([(21.5, 49.3), (23, 75), (26, 75), (48, 54), (48, 48.4)],
                 CLAY, rough=0.5, blotch=12, cover=0.85)
    ground.paint([(68.5, 47.6), (69, 53), (80, 52.5), (82.5, 47)], CLAY,
                 rough=0.7, blotch=12, cover=0.6)
    for a, c, radius in ((72, 65, 3.5), (77, 57, 2.5), (62, 64, 3)):
        ground.paint(circle(a, c, radius), CLAY, rough=1.2, cover=0.5)
    ground.paint(CAR_PARK_EDGE, CAR_PARK, grain=7, rough=0.3)
    ground.paint([(48, 48.5), (48.5, 53.5), (69, 62), (69.5, 52), (67, 47.8)],
                 GREY, rough=0.15)
    ground.paint([(5.2, 39.8), (6, 49.5), (93.5, 46.1), (93.2, 36.0)], DIRT,
                 rough=0.3, cover=0.7)
    ground.paint(TEAL_PITS, TEAL, grain=3, blotch=4, rough=0.06)
    ground.line([(57.8, 38.6), (58, 43), (58.1, 47.4)], 0.15, WHITE,
                rough=0.02, cover=0.5)
    # A mat and a landing circle, on the grass to the north
    ground.paint([(99.8, 54.3), (102, 55.7), (98.2, 63.4), (96, 62)], TEAL,
                 rough=0.05)
    ground.paint(circle(115.6, 68.3, 1.7), (196, 184, 160), rough=0.05)

    south, north, west, east = BOX
    ground.paint(rectangle(south - 0.8, north + 1.4, west - 0.4, east + 0.6),
                 DIRT, rough=0.5, cover=0.6)
    ground.paint(rectangle(south, north, west + 0.2, east), GRAVEL, grain=14,
                 rough=0.05)
    slabs = [(south + 0.6 * i, west + 0.3 + 0.6 * j)
             for i in range(25) for j in range(3)]
    slabs += [(end, west + 2.1 + 0.6 * i) for end in (south, north - 0.6)
              for i in range(13)]
    for a, c in slabs:
        shade = RANDOM.normal(0, 7)
        ground.paint(rectangle(a + 0.02, a + 0.58, c + 0.02, c + 0.58),
                     [v + shade for v in SLAB], blotch=2, rough=0)


def draw_ground():
    """Draw the field, seen from above, and the grass around it."""
    grass = coloured_grass(1024, WILD)
    Image.fromarray(np.clip(grass, 0, 255).astype(np.uint8)).save(
        os.path.join(TEXTURES, "grass.jpg"), quality=85)
    ground = Ground()
    draw_grass(ground)
    draw_runway(ground)
    draw_taxiways(ground)
    draw_pits(ground)
    ground.save("field.jpg")


def draw_sign():
    """Draw the sign in front of the pilots."""
    image = Image.new("RGB", (512, 384), (196, 30, 30))
    draw = ImageDraw.Draw(image)
    draw.rectangle((16, 16, 495, 367), fill=(240, 240, 238))
    for text, y, size in (("MAXIMUM", 84, 84), ("FLYING HEIGHT", 178, 56),
                          ("400 ft (122 m)", 280, 58)):
        draw.text((256, y), text, fill=(20, 20, 20), anchor="mm",
                  font=ImageFont.truetype("DejaVuSans-Bold.ttf", size))
    image.save(os.path.join(TEXTURES, "sign.png"), optimize=True)


def write_ground_mesh():
    """Write the grass around the part that is drawn."""
    near = [*model(AREA[0], AREA[3]), *model(AREA[1], AREA[2])]
    far = 5000.0
    xs = (-far, near[0], near[2], far)
    ys = (-far, near[1], near[3], far)
    lines = ["# The grass around the field. See generate.py", "o ground"]
    lines += [f"v {x:.3f} {y:.3f} 0" for x in xs for y in ys]
    # As in draw_ground(): up in the picture is x, left is y
    lines += [f"vt {-y / GRASS_TILE:.4f} {x / GRASS_TILE:.4f}"
              for x in xs for y in ys]
    lines += ["vn 0 0 1"]
    for i in range(3):
        for j in range(3):
            if (i, j) != (1, 1):
                a = 4 * i + j + 1
                corners = (a, a + 4, a + 5, a + 1)
                lines.append("f " + " ".join(f"{k}/{k}/1" for k in corners))
    write("meshes/ground.obj", "\n".join(lines) + "\n")


def write_hills_mesh(name, distance, scale, bumps):
    """Write a ring of hills with the outline seen from the box."""
    angles = np.arange(0, 360, 1.5)
    known = np.array(HILLS)
    heights = np.interp(angles, known[:, 0], known[:, 1], period=360) * scale
    heights += RANDOM.normal(0, bumps, len(angles))
    lines = ["# Hills around the field. See generate.py", f"o {name}"]
    normals = []
    for angle, height in zip(np.radians(angles), heights):
        for r, z in ((distance, -5.0),
                     (distance * 1.2, distance * 1.2
                      * math.tan(math.radians(max(height, 0.15))) + 1.6)):
            x, y = model(EYE[0] + r * math.cos(angle),
                         EYE[1] + r * math.sin(angle))
            lines.append(f"v {x:.1f} {y:.1f} {z:.1f}")
        normals.append(
            f"vn {-0.7 * math.cos(angle):.4f} {0.7 * math.sin(angle):.4f} 0.7")
    lines += normals
    count = len(angles)
    for i in range(count):
        j = (i + 1) % count
        a, b, c, d = 2 * i + 1, 2 * i + 2, 2 * j + 2, 2 * j + 1
        # Seen from inside
        lines.append(f"f {a}//{i + 1} {c}//{j + 1} {b}//{i + 1}")
        lines.append(f"f {a}//{i + 1} {d}//{j + 1} {c}//{j + 1}")
    write(f"meshes/{name}.obj", "\n".join(lines) + "\n")


class Sdf:
    """The visuals and collisions of model.sdf."""

    def __init__(self):
        self.parts = []

    def add(self, name, shape, position, colour, rotation=(0, 0, 0),
            solid=False, alpha=1.0, texture=None, shadow=True):
        """Add a shape at (along, across, up), turned by roll, pitch, yaw."""
        x, y = model(position[0], position[1])
        pose = (f"<pose degrees=\"true\">{x:.3f} {y:.3f} {position[2]:.3f} "
                f"{rotation[0]:g} {rotation[1]:g} {rotation[2]:g}</pose>")
        rgb = " ".join(f"{v:.3f}" for v in colour)
        look = (f"<ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>"
                "<specular>0.05 0.05 0.05 1</specular>")
        if texture:
            look += (f"<pbr><metal><albedo_map>materials/textures/{texture}"
                     "</albedo_map><roughness>0.9</roughness>"
                     "<metalness>0</metalness></metal></pbr>")
        see = f"<transparency>{1 - alpha:g}</transparency>" if alpha < 1 else ""
        cast = "" if shadow else "<cast_shadows>false</cast_shadows>"
        self.parts.append(
            f"<visual name=\"{name}\">{pose}{cast}{see}"
            f"<geometry>{shape}</geometry><material>{look}</material>"
            "</visual>")
        if solid:
            self.parts.append(f"<collision name=\"{name}\">{pose}"
                              f"<geometry>{shape}</geometry></collision>")

    def write(self):
        """Write model.sdf."""
        body = "\n      ".join(self.parts)
        write("model.sdf", f"""<?xml version="1.0"?>
<!-- Written by generate.py: change that, not this file. -->
<sdf version="1.9">
  <model name="cmac_airfield">
    <static>true</static>
    <link name="link">
      <collision name="ground">
        <geometry><plane><normal>0 0 1</normal></plane></geometry>
      </collision>
      {body}
    </link>
  </model>
</sdf>
""")


def box(x, y, z):
    """Geometry of a box."""
    return f"<box><size>{x:g} {y:g} {z:g}</size></box>"


def cylinder(radius, length):
    """Geometry of a cylinder."""
    return (f"<cylinder><radius>{radius:g}</radius>"
            f"<length>{length:g}</length></cylinder>")


def mesh(name):
    """Geometry of a mesh."""
    return f"<mesh><uri>meshes/{name}.obj</uri></mesh>"


def ellipsoid(x, y, z):
    """Geometry of an ellipsoid."""
    return f"<ellipsoid><radii>{x:g} {y:g} {z:g}</radii></ellipsoid>"


def add_road(sdf):
    """Add the Monaro Highway."""
    for i, (offset, width, height, colour) in enumerate((
            (-3, 15, 0.02, (0.4, 0.39, 0.36)), (0, 8.5, 0.04, (0.27, 0.27, 0.27)),
            (-3.9, 0.15, 0.05, (0.85, 0.85, 0.82)),
            (0, 0.12, 0.05, (0.85, 0.85, 0.82)),
            (3.9, 0.15, 0.05, (0.85, 0.85, 0.82)))):
        sdf.add(f"road_{i}", box(1700, width, height),
                (0, ROAD + offset, height / 2), colour, (0, 0, -ROAD_TURN),
                shadow=False)
    sdf.add("road_in", box(4.5, 12, 0.02), (-16.6, 120, 0.01),
            (0.66, 0.62, 0.54), shadow=False)


STEEL = (0.42, 0.44, 0.45)


def add_box(sdf):
    """Add the fence of the pilots' box, with a padded rail in front."""
    rail = (0.24, 0.3, 0.36)
    south, north, front, back = BOX
    middle = (south + north) / 2
    sdf.add("rail_front", cylinder(0.06, north - south),
            (middle, front, 1.14), rail, (0, 90, 0), solid=True)
    panels = [((south, front), (north, front), 1.1)]
    posts = [(a, front, 1.14) for a in np.linspace(south, north, 7)]
    for i, end in enumerate((south, north)):
        sdf.add(f"rail_side_{i}", cylinder(0.06, 1.5),
                (end, front + 0.75, 1.14), rail, (90, 0, 0), solid=True)
        panels += [((end, front), (end, front + 1.5), 1.1),
                   ((end, front + 3.3), (end, back), 1.2)]
        posts += [(end, front + c, 1.2) for c in (1.5, 3.3, 6.6)]
    panels.append(((south, back), (north, back), 1.2))
    posts += [(a, back, 1.2) for a in np.linspace(south, north, 8)]
    for i, (a, c, height) in enumerate(posts):
        sdf.add(f"post_{i}", cylinder(0.025, height), (a, c, height / 2),
                STEEL)
    for i, (start, end, height) in enumerate(panels):
        size = (abs(end[0] - start[0]) + 0.01, abs(end[1] - start[1]) + 0.01)
        sdf.add(f"mesh_{i}", box(*size, height - 0.05),
                ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2,
                 height / 2), STEEL, solid=True, alpha=0.22, shadow=False)
    # Facing the pilots, who look to the west
    sdf.add("sign", "<plane><normal>0 0 1</normal><size>0.6 0.45</size>"
            "</plane>", (middle, front - 0.09, 0.85), (1, 1, 1), (90, 0, 0),
            texture="sign.png", shadow=False)


def add_buildings(sdf):
    """Add the club house, the sheds, the shades and the benches."""
    wall, roof = (0.36, 0.3, 0.23), (0.9, 0.89, 0.85)
    sdf.add("house", box(11.4, 8.4, 2.8), (59, 57.1, 1.4), wall, solid=True)
    sdf.add("house_roof", box(12.4, 9.2, 0.15), (59, 57, 2.95), roof,
            (-2, 0, 0), solid=True)
    for i, a in enumerate((60.7, 63.3)):
        sdf.add(f"solar_{i}", box(1.9, 1.9, 0.05), (a, 54, 3.16),
                (0.05, 0.06, 0.1), (-2, 0, 0))
    sdf.add("shed", box(3.4, 6.6, 2.4), (43.8, 96, 1.2), wall, solid=True)
    sdf.add("shed_roof", box(3.8, 7.2, 0.12), (43.8, 96, 2.5),
            (0.72, 0.74, 0.74), solid=True)
    sdf.add("store", box(1.3, 2.6, 2.1), (68.2, 60.6, 1.05),
            (0.75, 0.76, 0.76), solid=True)

    # Shade sails over the pits
    sail = (0.1, 0.14, 0.18)
    for i, a in enumerate((45.3, 41.3, 37.1, 33.0, 28.2)):
        c = 46.3 + 0.35 * i
        sdf.add(f"sail_{i}", box(3.4, 3.2, 0.04), (a, c, 2.7), sail,
                (7, 5, 0), solid=True)
        for j, (da, dc) in enumerate(((1.8, 1.7), (-1.8, 1.7), (1.8, -1.7),
                                      (-1.8, -1.7))):
            sdf.add(f"sail_{i}_post_{j}", cylinder(0.04, 2.8),
                    (a + da, c + dc, 1.4), STEEL, solid=True)
    for i, (a, c) in enumerate(((42.7, 27.5), (41.5, 31.8), (69.6, 34.4),
                                (19.8, 34.5))):
        sdf.add(f"bench_{i}", box(1.7, 1.4, 0.08), (a, c, 0.85),
                (0.35, 0.36, 0.37), solid=True)
        for side in (-0.6, 0.6):
            sdf.add(f"bench_{i}_leg_{'ab'[side > 0]}", box(0.1, 1.2, 0.8),
                    (a + side, c, 0.4), (0.3, 0.31, 0.32))


def add_fence(sdf):
    """Add the posts and wires around the field."""
    wood = (0.45, 0.41, 0.34)
    for i, start in enumerate(FENCE):
        end = FENCE[(i + 1) % len(FENCE)]
        length = math.dist(start, end)
        turn = -math.degrees(math.atan2(end[1] - start[1], end[0] - start[0]))
        for j, height in enumerate((0.45, 0.8, 1.1)):
            sdf.add(f"wire_{i}_{j}", box(length, 0.012, 0.012),
                    ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2, height),
                    STEEL, (0, 0, turn), shadow=False)
        count = max(1, round(length / 10))
        for j in range(count):
            a, c = np.array(start) + (np.array(end) - start) * j / count
            sdf.add(f"fence_{i}_{j}", cylinder(0.05, 1.2), (a, c, 0.6), wood)


def add_trees(sdf):
    """Add the trees of the field and those beyond the highway."""
    bark = (0.27, 0.22, 0.17)
    for i, (a, c, height, width, leaves) in enumerate(TREES):
        sdf.add(f"tree_{i}_trunk", cylinder(0.04 + height / 70, height * 0.6),
                (a, c, height * 0.3), bark, solid=True)
        if leaves:
            for j in range(6):
                angle = j * math.pi / 3
                out = width * (0.24 if j else 0)
                size = width * RANDOM.uniform(0.27, 0.34)
                sdf.add(f"tree_{i}_{j}",
                        ellipsoid(size, size, height * 0.3),
                        (a + out * math.cos(angle), c + out * math.sin(angle),
                         height * (RANDOM.uniform(0.5, 0.6) if j else 0.7)),
                        [v * RANDOM.uniform(0.85, 1.15)
                         for v in (0.23, 0.27, 0.12)])
            continue
        # Bare in winter, as on the map: only branches
        for j in range(16):
            low = height * RANDOM.uniform(0.22, 0.55)
            length = height * RANDOM.uniform(0.3, 0.45)
            lean = math.asin(min(0.9, width / 2 * RANDOM.uniform(0.5, 1)
                                 / length))
            turn = j * 2.4
            out = math.sin(lean) * length / 2
            # Leans to the direction turn, in the frame of the model
            sdf.add(f"tree_{i}_{j}",
                    cylinder(0.012 + height / 400, length),
                    (a + out * math.cos(turn), c - out * math.sin(turn),
                     low + math.cos(lean) * length / 2), bark,
                    (0, round(math.degrees(lean), 1),
                     round(math.degrees(turn), 1)))
    for i, (a, c, height) in enumerate(FAR_TREES):
        shade = RANDOM.uniform(0.8, 1.15)
        green = [v * shade for v in (0.17, 0.21, 0.12)]
        sdf.add(f"far_tree_{i}_trunk", cylinder(0.18, height * 0.5),
                (a, c, height * 0.25), bark)
        for j in range(3):
            size = height * RANDOM.uniform(0.17, 0.26)
            sdf.add(f"far_tree_{i}_{j}",
                    ellipsoid(size, size, height * (0.32 - 0.05 * j)),
                    (a + RANDOM.normal(0, height * 0.12),
                     c + RANDOM.normal(0, height * 0.12),
                     height * (0.55 + 0.12 * j)), green)


def write_model():
    """Write model.sdf."""
    sdf = Sdf()
    middle = ((AREA[0] + AREA[1]) / 2, (AREA[2] + AREA[3]) / 2)
    white = (1, 1, 1)
    # The top of a texture is to the +y of a plane: turn it to the north
    sdf.add("field", "<plane><normal>0 0 1</normal><size>"
            f"{AREA[3] - AREA[2]:g} {AREA[1] - AREA[0]:g}</size></plane>",
            (*middle, 0), white, (0, 0, -90), texture="field.jpg",
            shadow=False)
    sdf.add("grass", mesh("ground"), (0, 0, 0), white, texture="grass.jpg",
            shadow=False)
    sdf.add("slopes", mesh("slopes"), (0, 0, 0), (0.42, 0.37, 0.25),
            shadow=False)
    sdf.add("hills", mesh("hills"), (0, 0, 0), (0.17, 0.21, 0.17),
            shadow=False)
    add_road(sdf)
    add_box(sdf)
    add_buildings(sdf)
    add_fence(sdf)
    add_trees(sdf)
    sdf.write()


def main():
    """Write every file of the model."""
    os.makedirs(TEXTURES, exist_ok=True)
    os.makedirs(MESHES, exist_ok=True)
    draw_ground()
    draw_sign()
    write_ground_mesh()
    # Closer than they are: the Gazebo window shows nothing beyond 1000 m
    write_hills_mesh("slopes", 700.0, 0.45, 0.03)
    write_hills_mesh("hills", 780.0, 1.0, 0.12)
    write_model()


if __name__ == "__main__":
    main()
