#!/usr/bin/env python3
"""Draw the CMAC airfield: write model.sdf, the meshes and the textures.

The field of the Canberra Model Aircraft Club is the default location of
ArduPilot SITL. Its layout was measured on the panorama of the field in
ArduPilot/SITL_Models (RealFlight/Airports/CMAC8000x3500_PI.RFX), projected on
the ground, which is taken as flat:

- the pilots' box is CMAC_PILOTSBOX of ArduPilot's locations.txt. The CMAC home
  position then falls on the centreline, 10 m from the south end;
- the runway points to 353 degrees, from the bearing of the Black Mountain
  tower, as the CMAC location says;
- sizes come from the paving slabs of the box, 0.6 m long. Expect about 5 %,
  and 10 m for the ends of the runway.

No part of the panorama is used. Needs numpy, scipy and pillow.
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

# Everything is measured from the pilots' box, in meters: along the runway to
# the north, then across it to the east. This is the origin of the model there.
HOME = (-57.3, -13.5)

# Runway: south and north ends, west and east edges, centreline
SOUTH, NORTH, WEST, EAST, CENTRE = -67.5, 54.0, -23.3, -4.6, -13.5

# The part of the ground that is drawn, the rest is only grass
AREA = (-88.0, 72.0, -42.0, 38.0)
RESOLUTION = 160.0 / 4096
GRASS_TILE = 10.0

RED = (208, 82, 86)
WORN_RED = (158, 108, 116)
ASPHALT = (84, 96, 104)
TEAL = (62, 134, 128)
GRAVEL = (142, 116, 76)
SLAB = (176, 170, 152)
WHITE = (226, 216, 212)
DIRT = (150, 122, 88)

TAXIWAY = [(30, -4.6), (24.3, 1.8), (17.5, 6), (10.5, 10), (5, 12.1),
           (0, 12.9), (-6, 12.9), (-12, 12.2), (-18, 10.4), (-24, 7.2),
           (-33, 3), (-40, -1.2), (-43.5, -4.6)]
LINK = [(-16.8, -4.6), (-15.4, 0), (-12.8, 6), (-10.3, 12), (-18.3, 14),
        (-20, 10.5), (-16.3, 7), (-19.5, -1), (-20.6, -4.6)]
PAD = [(14.5, 9), (18, 15.2), (11.5, 15.2), (9, 11.6)]
PITS = [(10.3, 15.5), (9.5, 19), (5, 18.1), (-5, 17.3), (-13.5, 17.2),
        (-14, 14.8), (-6, 14), (2, 14.3)]
BOX = (-7.0, 7.0, -0.5, 7.6)

# Outline of the hills: degrees to the right of the runway's heading, and
# degrees above the horizon
HILLS = [(-134, 4.7), (-122, 4.0), (-104, 3.5), (-89, 3.8), (-79, 3.5),
         (-70, 4.2), (-59, 2.4), (-44, 1.9), (-34, 1.2), (-26, 1.4),
         (-9, 0.8), (3, 1.2), (5, 1.9), (9, 1.8), (13, 1.2), (30, 0.6),
         (56, 0.8), (80, 0.7), (116, 0.8), (142, 1.0), (152, 1.5),
         (161, 2.4), (170, 2.0), (181, 3.0), (196, 2.8), (211, 2.8),
         (221, 3.8)]
# Trees behind the club house: degrees as above, distance and height
TREES = [(14, 230, 6), (19, 220, 7), (23, 240, 6), (31, 210, 7), (37, 200, 6),
         (42, 200, 8), (48, 190, 7), (56, 180, 8), (61, 170, 13), (65, 175, 11),
         (70, 170, 9), (87, 95, 10.5), (97, 100, 8.5), (106, 95, 8),
         (110, 98, 9.5), (114, 95, 8), (119, 105, 6), (128, 100, 7),
         (137, 90, 8), (143, 92, 8), (147, 110, 6)]

RANDOM = np.random.default_rng(353)


def write(name, text):
    """Write a text file of the model."""
    with open(os.path.join(HERE, name), "w", encoding="utf-8") as f:
        f.write(text)


def model(along, across):
    """Go from the measures to the frame of the model: x north, y west."""
    return along - HOME[0], HOME[1] - across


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


def draw_ground():
    """Draw the runway, the taxiways and the pits, seen from above."""
    rows = round((AREA[1] - AREA[0]) / RESOLUTION)
    columns = round((AREA[3] - AREA[2]) / RESOLUTION)
    shape = (rows, columns)
    # Row 0 is the north, column 0 the west
    along = AREA[1] - (np.arange(rows) + 0.5) * RESOLUTION
    across = AREA[2] + (np.arange(columns) + 0.5) * RESOLUTION
    along, across = np.meshgrid(along, across, indexing="ij")

    # The same grass as around, to the same place
    tile = round(GRASS_TILE / RESOLUTION)
    grass = np.asarray(Image.open(GRASS).convert("RGB").resize((tile, tile)))
    x, y = model(along, across)
    picture = grass[(np.floor(-x / RESOLUTION).astype(int)) % tile,
                    (np.floor(-y / RESOLUTION).astype(int)) % tile]
    picture = picture.astype(np.float32)
    # Drier in places, but not at the border
    border = np.minimum.reduce([along - AREA[0], AREA[1] - along,
                                across - AREA[2], AREA[3] - across])
    dry = np.clip(noise(shape, 60, 220) * 0.25 + 0.15, 0, 0.6)
    dry *= np.clip(border / 8, 0, 1)
    picture += (np.array((138, 122, 84)) - picture) * dry[..., None]

    def paint(outline, colour, grain=5, blotch=6, rough=0.12):
        """Paint a shape; its edge is as irregular as rough, in meters."""
        mask = Image.new("L", (columns, rows))
        ImageDraw.Draw(mask).polygon(
            [((c - AREA[2]) / RESOLUTION, (AREA[1] - a) / RESOLUTION)
             for a, c in outline], fill=255)
        soft = gaussian_filter(np.asarray(mask, np.float32) / 255,
                               max(rough, 0.03) / RESOLUTION)
        edge = 0.5 + 0.25 * np.clip(noise(shape, 5, 20), -1.5, 1.5) * (
            rough > 0)
        cover = np.clip((soft - edge) * 6 + 0.5, 0, 1)[..., None]
        fill = np.array(colour, np.float32) + (
            RANDOM.standard_normal(shape).astype(np.float32) * grain
            + noise(shape, 40, 160) * blotch)[..., None]
        picture[...] += (fill - picture) * cover

    def rectangle(south, north, west, east):
        return [(south, west), (south, east), (north, east), (north, west)]

    def path(points, width):
        """Outline of a line of some width."""
        points = np.array(points, float)
        steps = np.gradient(points, axis=0)
        steps /= np.linalg.norm(steps, axis=1)[:, None]
        side = np.stack([-steps[:, 1], steps[:, 0]], 1) * width / 2
        return [*(points + side), *(points - side)[::-1]]

    # Bare earth along the runway
    paint(rectangle(SOUTH - 0.6, NORTH + 0.6, WEST - 0.9, EAST + 0.35), DIRT,
          rough=0.35)
    paint(path(TAXIWAY, 2.0), ASPHALT)
    paint(LINK, RED)
    paint(path(TAXIWAY[6:11], 2.0), ASPHALT)
    paint(PAD, (206, 150, 150))
    paint(PITS, TEAL, blotch=9)
    paint([(33, EAST - 0.5), (31, -3), (27.5, -3), (27, EAST - 0.5)], RED)
    paint(rectangle(SOUTH, NORTH, WEST, EAST), RED, blotch=5, rough=0.1)
    paint(rectangle(SOUTH, -27, CENTRE + 0.8, EAST), WORN_RED, rough=0.06)

    # Where the wheels go
    runway = ((along > SOUTH) & (along < NORTH)
              & (across > WEST) & (across < EAST))
    wheels = sum(np.exp(-((across - c) / w) ** 2)
                 for c, w in ((-9.4, 0.9), (-11.2, 0.6), (-16.5, 1.2)))
    stretched = noise((rows // 24, columns), 6)
    stretched = np.asarray(Image.fromarray(stretched).resize(
        (columns, rows), Image.BICUBIC))
    picture[runway] -= (wheels * (13 + 7 * stretched))[runway][:, None]

    paint(rectangle(SOUTH + 1, NORTH - 6, CENTRE - 0.06, CENTRE + 0.06),
          WHITE, rough=0.03)
    paint(rectangle(-18.06, -17.94, WEST + 0.5, CENTRE), WHITE, rough=0.03)

    # The box: gravel, and slabs on three sides
    south, north, west, east = BOX
    paint(rectangle(south, north, west, east), GRAVEL, grain=16, rough=0.05)
    slabs = [(south + 0.6 * i, west + 0.55 * j)
             for i in range(round((north - south) / 0.6)) for j in range(3)]
    slabs += [(end, west + 1.65 + 0.6 * i) for end in (south, north - 0.6)
              for i in range(10)]
    for a, c in slabs:
        shade = RANDOM.normal(0, 7)
        paint(rectangle(a + 0.02, a + 0.58, c + 0.02, c + 0.55),
              [v + shade for v in SLAB], grain=4, blotch=2, rough=0)

    Image.fromarray(np.clip(picture, 0, 255).astype(np.uint8)).save(
        os.path.join(TEXTURES, "field.jpg"), quality=88)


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
                     (distance * 1.25, distance * 1.25
                      * math.tan(math.radians(max(height, 0.15))))):
            x, y = model(r * math.cos(angle), r * math.sin(angle))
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
    return f"<mesh><uri>model://cmac_airfield/meshes/{name}.obj</uri></mesh>"


def ellipsoid(x, y, z):
    """Geometry of an ellipsoid."""
    return f"<ellipsoid><radii>{x:g} {y:g} {z:g}</radii></ellipsoid>"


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
    sdf.add("grass", mesh("ground"), (*HOME, 0), white, shadow=False)
    sdf.parts[-1] = sdf.parts[-1].replace(
        "</material>", "<pbr><metal><albedo_map>model://runway/materials/"
        "textures/Grass004_2K_Color.jpg</albedo_map><roughness>0.9"
        "</roughness><metalness>0</metalness></metal></pbr></material>")
    sdf.add("slopes", mesh("slopes"), (*HOME, 0), (0.42, 0.38, 0.24),
            shadow=False)
    sdf.add("hills", mesh("hills"), (*HOME, 0), (0.16, 0.21, 0.17),
            shadow=False)

    # Fence of the pilots' box, with a padded rail in front
    steel, rail = (0.42, 0.44, 0.45), (0.24, 0.3, 0.36)
    front, back = -0.75, 7.75
    south, north = -7.2, 7.2
    sdf.add("rail_front", cylinder(0.06, north - south),
            (0, front, 1.14), rail, (0, 90, 0), solid=True)
    panels = [((south, front), (north, front), 1.1)]
    posts = [(a, front, 1.14) for a in np.linspace(south, north, 7)]
    for i, end in enumerate((south, north)):
        sdf.add(f"rail_side_{i}", cylinder(0.06, 1.5),
                (end, front + 0.75, 1.14), rail, (90, 0, 0), solid=True)
        panels += [((end, front), (end, front + 1.5), 1.1),
                   ((end, 2.6), (end, back), 1.2)]
        posts += [(end, c, 1.2) for c in (0.75, 2.6, 5.2)]
    panels.append(((south, back), (north, back), 1.2))
    posts += [(a, back, 1.2) for a in np.linspace(south, north, 8)]
    for i, (a, c, height) in enumerate(posts):
        sdf.add(f"post_{i}", cylinder(0.025, height), (a, c, height / 2),
                steel)
    for i, (start, end, height) in enumerate(panels):
        size = (abs(end[0] - start[0]) + 0.01, abs(end[1] - start[1]) + 0.01)
        sdf.add(f"mesh_{i}", box(*size, height - 0.05),
                ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2,
                 height / 2), steel, solid=True, alpha=0.22, shadow=False)
    # Facing the pilots, who look to the west
    sdf.add("sign", "<plane><normal>0 0 1</normal><size>0.6 0.45</size>"
            "</plane>", (0, front - 0.09, 0.85), white, (90, 0, 0),
            texture="sign.png", shadow=False)

    # Low fence behind the pits
    wood = (0.33, 0.29, 0.24)
    for i, a in enumerate(np.linspace(-17, 15, 13)):
        sdf.add(f"log_{i}", cylinder(0.06, 0.9), (a, 20.2, 0.45), wood)
    sdf.add("log_rail", box(32, 0.05, 0.1), (-1, 20.2, 0.8), wood)

    # Club house, open to the field
    wall, roof = (0.36, 0.3, 0.23), (0.8, 0.76, 0.66)
    sdf.add("house_back", box(13, 0.15, 2.6), (1, 49, 1.3), wall, solid=True)
    for i, a in enumerate((-5.4, 1, 7.4)):
        sdf.add(f"house_wall_{i}", box(0.15, 6, 2.6), (a, 46, 1.3), wall,
                solid=True)
    sdf.add("house_front", box(6.4, 0.15, 2.6), (4.2, 43, 1.3), wall,
            solid=True)
    sdf.add("house_roof", box(14, 7.6, 0.12), (1, 45.8, 2.75), roof,
            (-4, 0, 0), solid=True)

    # Windsock
    sdf.add("windsock_pole", cylinder(0.04, 5), (-21.5, 4, 2.5), steel,
            solid=True)
    sdf.add("windsock", cylinder(0.14, 1.2), (-20.9, 4, 4.8),
            (0.9, 0.35, 0.05), (0, 80, 0))

    # Trees: the lone one near the taxiway, then those behind the club house
    bark, leaves = (0.25, 0.19, 0.13), (0.27, 0.36, 0.12)
    sdf.add("tree_trunk", cylinder(0.12, 2.4), (-25.8, 10.1, 1.2), bark,
            solid=True)
    sdf.add("tree_low", ellipsoid(1.5, 1.5, 1.9), (-25.8, 10.1, 3.6), leaves)
    sdf.add("tree_high", ellipsoid(1.0, 1.0, 1.9), (-25.8, 10.2, 5.1), leaves)
    for i, (angle, distance, height) in enumerate(TREES):
        a = distance * math.cos(math.radians(angle))
        c = distance * math.sin(math.radians(angle))
        shade = RANDOM.uniform(0.8, 1.15)
        green = [v * shade for v in (0.17, 0.21, 0.12)]
        sdf.add(f"tree_{i}_trunk", cylinder(0.18, height * 0.5),
                (a, c, height * 0.25), bark)
        for j in range(3):
            size = height * RANDOM.uniform(0.17, 0.26)
            sdf.add(f"tree_{i}_{j}",
                    ellipsoid(size, size, height * (0.32 - 0.05 * j)),
                    (a + RANDOM.normal(0, height * 0.12),
                     c + RANDOM.normal(0, height * 0.12),
                     height * (0.55 + 0.12 * j)), green)
    sdf.write()


def main():
    """Write every file of the model."""
    os.makedirs(TEXTURES, exist_ok=True)
    os.makedirs(MESHES, exist_ok=True)
    draw_ground()
    draw_sign()
    write_ground_mesh()
    write_hills_mesh("slopes", 1800.0, 0.45, 0.03)
    write_hills_mesh("hills", 3000.0, 1.0, 0.12)
    write_model()


if __name__ == "__main__":
    main()
