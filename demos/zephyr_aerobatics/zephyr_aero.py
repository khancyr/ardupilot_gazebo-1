#!/usr/bin/env python3
"""
Work out the AdvancedLiftDrag coefficients of zephyr_with_advanced_lift_drag
from the LiftDrag surfaces of zephyr_with_ardupilot.

The two models are meant to be the same aircraft, so that flying them side by
side compares the two plugins and not two aircraft: around cruise, lift,
side force, moments, damping and elevon effect are those of the LiftDrag
surfaces, computed here by finite differences. What LiftDrag has no parameter
for is set by hand in HAND_SET.

  zephyr_aero.py                 print the plugin parameters
  zephyr_aero.py --plot aero.png plot both models against angle of attack

Axes are forward, right, down, and moments are about the centre of mass.
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

MODELS = os.path.join(os.path.dirname(__file__), "..", "..", "models")
CLASSIC = os.path.join(MODELS, "zephyr_with_ardupilot", "model.sdf")
RHO = 1.2041
G = 9.8

# Zephyr airframe (models/zephyr/model.sdf)
SPAN = 1.534
AREA = 0.50
MAC = AREA / SPAN
AR = SPAN**2 / AREA
MASSES = [  # mass, centre of mass in the wing link: x left, y back, z up
    (1.50, (0.0, -0.12, 0.0)),
    (0.05, (0.0, 0.07, 0.008)),
    (0.10, (0.453, 0.239, 0.007)),
    (0.10, (-0.453, 0.239, 0.007)),
    (0.15, (0.0, 0.0, 0.0)),
]
MASS = sum(m for m, _ in MASSES)
COM = sum(m * np.array(p) for m, p in MASSES) / MASS

# Wing link axes to forward, right, down.
TO_FRD = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]])

ALPHA_STALL = 0.3391428111
HAND_SET = {
    # Parasitic drag and span efficiency of a small flying wing. LiftDrag's
    # drag, cda * |alpha|, is almost zero at cruise and has no lift term.
    "CD0": 0.02,
    "eff": 0.90,
    # Same number as the LiftDrag wing, here from the chord line.
    "alpha_stall": ALPHA_STALL,
}


def load_surfaces(path=CLASSIC):
    """Return the LiftDrag surfaces fixed to the wing."""
    surfaces = []
    for plugin in ET.parse(path).getroot().iter("plugin"):
        if not plugin.get("name", "").endswith("::LiftDrag"):
            continue
        if not plugin.findtext("link_name").endswith("::wing"):
            continue

        def num(tag, plugin=plugin):
            return float(plugin.findtext(tag, "0"))

        def vec(tag, plugin=plugin):
            return np.array(plugin.findtext(tag).split(), float)

        surfaces.append(
            {
                "a0": num("a0"),
                "cla": num("cla"),
                "cda": num("cda"),
                "stall": num("alpha_stall"),
                "cla_stall": num("cla_stall"),
                "cda_stall": num("cda_stall"),
                "cp": vec("cp"),
                "area": num("area"),
                "forward": vec("forward"),
                "upward": vec("upward"),
                "joint": plugin.findtext("control_joint_name", ""),
                "rad_to_cl": num("control_joint_rad_to_cl"),
            }
        )
    return surfaces


def classic(surfaces, velocity, rates, left=0.0, right=0.0):
    """Force and moment of the LiftDrag surfaces, as LiftDrag.cc has them."""
    vel_link = TO_FRD.T @ velocity
    rates_link = TO_FRD.T @ rates
    force, moment = np.zeros(3), np.zeros(3)
    for s in surfaces:
        arm = s["cp"] - COM
        vel = vel_link + np.cross(rates_link, arm)
        if np.linalg.norm(vel) <= 0.01 or s["forward"] @ vel <= 0.0:
            continue
        span_dir = np.cross(s["forward"], s["upward"])
        cos2_sweep = 1.0 - (span_dir @ vel / np.linalg.norm(vel)) ** 2
        plane = vel - (vel @ span_dir) * span_dir
        speed = np.linalg.norm(plane)
        lift_dir = np.cross(span_dir, plane) / speed
        angle = math.acos(np.clip(lift_dir @ s["upward"], -1.0, 1.0))
        alpha = s["a0"] + (angle if lift_dir @ s["forward"] >= 0 else -angle)
        while abs(alpha) > math.pi / 2:
            alpha -= math.copysign(math.pi, alpha)
        stall = s["stall"]
        if abs(alpha) > stall:
            side = math.copysign(1.0, alpha)
            over = alpha - side * stall
            cl = side * s["cla"] * stall + s["cla_stall"] * over
            cl = side * max(0.0, side * cl)
            cd = side * s["cda"] * stall + s["cda_stall"] * over
        else:
            cl, cd = s["cla"] * alpha, s["cda"] * alpha
        cl *= cos2_sweep
        cd = abs(cd * cos2_sweep)
        if "left" in s["joint"]:
            cl += s["rad_to_cl"] * left
        elif "right" in s["joint"]:
            cl += s["rad_to_cl"] * right
        q = 0.5 * RHO * speed * speed
        f = q * s["area"] * (cl * lift_dir - cd * plane / speed)
        force += f
        moment += np.cross(arm, f)
    return TO_FRD @ force, TO_FRD @ moment


def advanced(c, velocity, rates, left=0.0, right=0.0):
    """Force and moment of AdvancedLiftDrag.cc with the parameters c."""
    speed = math.hypot(velocity[0], velocity[2])
    alpha = math.atan2(velocity[2], velocity[0])
    beta = math.atan2(velocity[1], velocity[0])
    p, q, r = rates * np.array([SPAN, MAC, SPAN]) / (2 * speed)
    m, stall = 15.0, c["alpha_stall"]
    e1 = math.exp(-m * (alpha - stall))
    e2 = math.exp(m * (alpha + stall))
    sigma = (1 + e1 + e2) / ((1 + e1) * (1 + e2))
    sa, ca = math.sin(alpha), math.cos(alpha)
    left, right = math.degrees(left), math.degrees(right)

    cl = (1 - sigma) * (c["CL0"] + c["CLa"] * alpha)
    cl += sigma * 2 * math.copysign(1.0, alpha) * sa * sa * ca
    cl += c["CL_ctrl"] * (left + right)
    cd_plate = 2 / (1 + math.exp(-0.224 - 0.115 * max(AR, 1 / AR)))
    cd = (1 - sigma) * (c["CD0"] + cl**2 / (math.pi * AR * c["eff"]))
    cd += sigma * abs(cd_plate * (0.5 - 0.5 * math.cos(2 * alpha)))
    cl += c["CLq"] * q
    cy = c["CYb"] * beta + c["CYp"] * p + c["CYr"] * r
    if abs(alpha) > stall:
        side = math.copysign(1.0, alpha)
        cm = side * c["Cema"] * stall
        cm += c["Cema_stall"] * (alpha - side * stall)
    else:
        cm = c["Cema"] * alpha
    cm += c["Cem0"] + c["Cem_ctrl"] * (left + right) + c["Cemq"] * q
    croll = c["Cellb"] * beta + c["Cellp"] * p + c["Cellr"] * r
    croll += c["Cell_ctrl"] * (left - right)
    cyaw = c["Cenb"] * beta + c["Cenp"] * p + c["Cenr"] * r
    cyaw += c["Cen_ctrl"] * (left - right)

    qs = 0.5 * RHO * speed**2 * AREA
    force = qs * np.array([cl * sa - cd * ca, cy, -cl * ca - cd * sa])
    return force, qs * np.array([croll * SPAN, cm * MAC, cyaw * SPAN])


def coefficients(fn, alpha, beta=0.0, rates=(0, 0, 0), speed=20.0, **ctrl):
    """CL, CD, CY, Croll, Cm, Cyaw of a force and moment function."""
    v = speed * np.array(
        [math.cos(alpha), math.tan(beta) * math.cos(alpha), math.sin(alpha)]
    )
    force, moment = fn(v, np.array(rates, float), **ctrl)
    qs = 0.5 * RHO * speed**2 * AREA
    sa, ca = math.sin(alpha), math.cos(alpha)
    return np.array(
        [
            (force[0] * sa - force[2] * ca) / qs,
            -(force[0] * ca + force[2] * sa) / qs,
            force[1] / qs,
            moment[0] / qs / SPAN,
            moment[1] / qs / MAC,
            moment[2] / qs / SPAN,
        ]
    )


def derive(surfaces, speed=20.0):
    """AdvancedLiftDrag parameters matching the surfaces at cruise."""
    def at(alpha, **kwargs):
        return coefficients(
            lambda *a, **k: classic(surfaces, *a, **k),
            alpha, speed=speed, **kwargs)

    h = 1e-4
    # Angle of attack that carries the weight at cruise.
    alpha = -0.1
    wanted = MASS * G / (0.5 * RHO * speed**2 * AREA)
    for _ in range(20):
        slope = (at(alpha + h)[0] - at(alpha - h)[0]) / (2 * h)
        alpha += (wanted - at(alpha)[0]) / slope

    def diff(scale=1.0, **step):
        plus = at(alpha, **step)
        minus = at(alpha, **{k: tuple(-x for x in v) if isinstance(v, tuple)
                             else -v for k, v in step.items()})
        return (plus - minus) / (2 * h) * scale

    d_alpha = (at(alpha + h) - at(alpha - h)) / (2 * h)
    d_beta = diff(beta=h)
    d_p = diff(2 * speed / SPAN, rates=(h, 0, 0))
    d_q = diff(2 * speed / MAC, rates=(0, h, 0))
    d_r = diff(2 * speed / SPAN, rates=(0, 0, h))
    d_left = diff(math.pi / 180, left=h)
    here = at(alpha)
    c = {
        "CL0": here[0] - d_alpha[0] * alpha,
        "CLa": d_alpha[0],
        "Cem0": here[4] - d_alpha[4] * alpha,
        "Cema": d_alpha[4],
        "CYb": d_beta[2], "Cellb": d_beta[3], "Cenb": d_beta[5],
        "CYp": d_p[2], "Cellp": d_p[3], "Cenp": d_p[5],
        "CLq": d_q[0], "Cemq": d_q[4],
        "CYr": d_r[2], "Cellr": d_r[3], "Cenr": d_r[5],
        "CL_ctrl": d_left[0], "Cell_ctrl": d_left[3],
        "Cem_ctrl": d_left[4], "Cen_ctrl": d_left[5],
    }
    c.update(HAND_SET)
    # Past the stall the pitching moment goes back to its zero lift value,
    # which it reaches flying backwards.
    c["Cema_stall"] = -c["Cema"] * ALPHA_STALL / (math.pi - ALPHA_STALL)
    return c, alpha


def print_sdf(c):
    """Print the plugin element's parameters."""
    order = [
        "CL0", "CLa", "CD0", "eff", "Cem0", "Cema", "Cema_stall",
        "alpha_stall", "CYb", "Cellb", "Cenb", "CYp", "Cellp", "Cenp",
        "CLq", "Cemq", "CYr", "Cellr", "Cenr",
    ]
    print(f"<area>{AREA:.2f}</area>")
    print(f"<AR>{AR:.4f}</AR>")
    print(f"<mac>{MAC:.4f}</mac>")
    # Centre of mass in the aero_link: x forward, y left, z up.
    print(f"<cp>{-COM[1]:.4f} {COM[0]:.4f} {COM[2]:.4f}</cp>")
    for key in order:
        print(f"<{key}>{c[key]:.5f}</{key}>")
    print("<num_ctrl_surfaces>2</num_ctrl_surfaces>")
    for side, sign in (("left", 1), ("right", -1)):
        print("<control_surface>")
        print(f"  <name>zephyr::flap_{side}_joint</name>")
        print(f"  <index>{0 if side == 'left' else 1}</index>")
        print("  <direction>1</direction>")
        print(f"  <CL_ctrl>{c['CL_ctrl']:.5f}</CL_ctrl>")
        print("  <CD_ctrl>0</CD_ctrl>")
        print("  <CY_ctrl>0</CY_ctrl>")
        print(f"  <Cell_ctrl>{sign * c['Cell_ctrl']:.5f}</Cell_ctrl>")
        print(f"  <Cem_ctrl>{c['Cem_ctrl']:.5f}</Cem_ctrl>")
        print(f"  <Cen_ctrl>{sign * c['Cen_ctrl']:.5f}</Cen_ctrl>")
        print("</control_surface>")


def plot(surfaces, c, trim, path):
    """Plot lift, drag and pitching moment over all angles of attack."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    alphas = np.radians(np.arange(-180, 180.5, 0.5))
    old = np.array([coefficients(
        lambda *a, **k: classic(surfaces, *a, **k), x) for x in alphas])
    new = np.array([coefficients(
        lambda *a, **k: advanced(c, *a, **k), x) for x in alphas])
    fig, axes = plt.subplots(1, 3, figsize=(13, 4), constrained_layout=True)
    for ax, i, name in zip(axes, (0, 1, 4), (
            "Lift coefficient", "Drag coefficient",
            "Pitching moment coefficient")):
        ax.plot(np.degrees(alphas), old[:, i], color="#D85A30", lw=1.8,
                label="LiftDrag")
        ax.plot(np.degrees(alphas), new[:, i], color="#185FA5", lw=1.8,
                ls="--", label="AdvancedLiftDrag")
        ax.axvline(math.degrees(trim), color="0.6", lw=1, ls=":")
        ax.set_title(name, fontsize=11)
        ax.set_xlabel("angle of attack [deg]")
        ax.set_xticks(range(-180, 181, 60))
        ax.grid(alpha=0.25)
    axes[0].legend(frameon=False)
    fig.savefig(path, dpi=130)


def main():
    """Print the parameters, and plot if asked to."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--plot", metavar="PNG", help="write a plot")
    args = parser.parse_args()
    surfaces = load_surfaces()
    c, trim = derive(surfaces)
    print_sdf(c)
    if args.plot:
        plot(surfaces, c, trim, args.plot)


if __name__ == "__main__":
    main()
