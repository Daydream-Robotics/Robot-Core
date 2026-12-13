"""Draws a field map YAML to a PNG, to check by eye against the game manual.

    python plot_field.py field_map_2026_2027.yaml field.png [--raw probe.yaml.raw.yaml] [--zoom x0 x1 y0 y1]
    python plot_field.py field_3d_2026_2027.yaml slices.png [--heights 1 4 8 12]

A 2D file (StaticLayer schema) is one plot. A 3D file gets one panel per slice, or only the slices
containing --heights. Walls are black, elements blue, raw probe loops (optional) light grey underneath.
Needs matplotlib and pyyaml.
"""

import argparse
import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402

WALL = {"color": "k", "lw": 1.0}
ELEMENT = {"color": "tab:blue", "lw": 0.9}
RAW = {"color": "0.8", "lw": 0.5}


def outline(e):
    if e["type"] == "circle":
        cx, cy = e["center"]
        ts = [2 * math.pi * i / 64 for i in range(65)]
        return [cx + e["radius"] * math.cos(t) for t in ts], [cy + e["radius"] * math.sin(t) for t in ts]
    pts = e["points"] + e["points"][:1]
    return [p[0] for p in pts], [p[1] for p in pts]


def draw(ax, data, element_style=ELEMENT, labels=False):
    for w in data.get("walls") or []:
        (x0, y0), (x1, y1) = w["from"], w["to"]
        ax.plot([x0, x1], [y0, y1], **WALL)
    for e in data.get("elements") or []:
        xs, ys = outline(e)
        ax.plot(xs, ys, **element_style)
        if labels:
            ax.annotate(e["name"], (sum(xs) / len(xs), sum(ys) / len(ys)), fontsize=5, ha="center")


def style(ax, zoom):
    ax.set_aspect("equal")
    ax.grid(True, lw=0.3)
    if zoom:
        ax.set_xlim(zoom[0], zoom[1])
        ax.set_ylim(zoom[2], zoom[3])
    else:
        ax.set_xlim(-75, 75)
        ax.set_ylim(-75, 75)


def plot_2d(args, data):
    fig, ax = plt.subplots(figsize=(10, 10), dpi=150)
    if args.raw:
        with open(args.raw, encoding="utf-8") as f:
            draw(ax, yaml.safe_load(f), RAW)
    draw(ax, data, labels=True)
    style(ax, args.zoom)
    ax.set_xlabel("x (in), away from red driver station")
    ax.set_ylabel("y (in)")
    ax.set_title(args.field)
    return fig


def plot_3d(args, data):
    slices = data["slices"]
    if args.heights:
        slices = [s for s in slices if any(s["z_min"] <= h < s["z_max"] for h in args.heights)]
    if not slices:
        what = f"contains --heights {' '.join(f'{h:g}' for h in args.heights)}" if args.heights else "is in the file"
        raise SystemExit(f"{args.field}: no slice {what}")
    cols = min(4, len(slices))
    rows = math.ceil(len(slices) / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(4.2 * cols, 4.8 * rows), dpi=130, squeeze=False)
    for ax, s in zip(axes.flat, slices):
        draw(ax, s)
        style(ax, args.zoom)
        ax.tick_params(labelsize=6)
        ax.set_title(f'z {s["z_min"]:g} – {s["z_max"]:g} in\n'
                     f'{len(s["walls"] or [])} wall segs, {len(s["elements"] or [])} elements', fontsize=9)
    for ax in list(axes.flat)[len(slices):]:
        ax.axis("off")
    fig.suptitle(f"{args.field}: field cross-section per height slice (x away from red, inches)", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.97), h_pad=2.0)
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("field")
    parser.add_argument("png")
    parser.add_argument("--raw", help="2D only: probe .raw.yaml drawn underneath")
    parser.add_argument("--zoom", nargs=4, type=float, metavar=("XMIN", "XMAX", "YMIN", "YMAX"))
    parser.add_argument("--heights", nargs="*", type=float, help="3D only: just the slices containing these")
    args = parser.parse_args()

    with open(args.field, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    fig = plot_3d(args, data) if "slices" in data else plot_2d(args, data)
    fig.savefig(args.png, bbox_inches="tight")


if __name__ == "__main__":
    main()
