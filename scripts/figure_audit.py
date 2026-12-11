#!/usr/bin/env python3
"""Layout and pixel checks for evidence figures, shared by figure renderers.

`audit(fig)` returns one message per layout defect in the texts matplotlib
draws. A tick label beyond the view limits is an object that is never drawn,
so it raises no finding. `use_bundled_mplot3d()` makes 3D axes available where
the apt `mpl_toolkits` package hides the `mplot3d` that ships beside matplotlib.
Mutation tests: `python3 scripts/figure_audit.py`.
"""
from __future__ import annotations

import importlib
import sys
import types
import warnings
from pathlib import Path

import matplotlib
import matplotlib.text
from PIL import Image

DPI = 140
EDGE_MARGIN_PX = 1.0
OVERLAP_MIN_PX = 2.0
TOUCH_GAP_PX = 3.0
LABEL_CHARS = 40


def use_bundled_mplot3d() -> None:
    """Bind `mpl_toolkits` to the copy beside the imported matplotlib. Call it before `matplotlib.pyplot`."""
    projections = sys.modules.get("matplotlib.projections")
    if projections is not None and getattr(projections, "Axes3D", 1) is None:
        raise RuntimeError(
            "use_bundled_mplot3d() came too late. matplotlib.projections was imported "
            "before it and found no working mplot3d, so the 3d projection stays "
            "unregistered. Import figure_audit and call it before matplotlib.pyplot."
        )
    tools = Path(matplotlib.__file__).parent / "mpl_toolkits"
    if not tools.is_dir():
        tools = tools.parent.parent / "mpl_toolkits"
    if tools.is_dir():
        bundled = types.ModuleType("mpl_toolkits")
        bundled.__path__ = [str(tools)]
        sys.modules["mpl_toolkits"] = bundled
    # the first import of projections is what registers the 3d projection
    importlib.import_module("matplotlib.projections")


def _label(text) -> str:
    return text.get_text().split("\n")[0][:LABEL_CHARS]


def drawn_texts(fig) -> list:
    """Every non-empty, visible text the figure draws, in draw order. Draws the figure once."""
    drawn, seen, original = [], set(), matplotlib.text.Text.draw

    def recording(text, renderer, *args, **kwargs):
        if id(text) not in seen:
            seen.add(id(text))
            drawn.append(text)
        return original(text, renderer, *args, **kwargs)

    matplotlib.text.Text.draw = recording
    try:
        fig.canvas.draw()
    finally:
        matplotlib.text.Text.draw = original
    return [text for text in drawn if text.get_visible() and text.get_text().strip()]


def _intrudes(box, frame) -> bool:
    inside_x = min(box.x1, frame.x1) - max(box.x0, frame.x0)
    inside_y = min(box.y1, frame.y1) - max(box.y0, frame.y0)
    return inside_x > OVERLAP_MIN_PX and inside_y > OVERLAP_MIN_PX


def _pair_finding(first, second) -> str:
    (label_a, a), (label_b, b) = first, second
    across = min(a.x1, b.x1) - max(a.x0, b.x0)
    down = min(a.y1, b.y1) - max(a.y0, b.y0)
    if _intrudes(a, b) and across * down > 0.10 * min(a.width * a.height, b.width * b.height):
        return "OVERLAP %r <-> %r" % (label_a, label_b)
    if across > -TOUCH_GAP_PX and down > 0.5 * min(a.height, b.height):
        return "TOUCH %r <-> %r, gap %.1f px" % (label_a, label_b, -across)
    return ""


def _clip_finding(label, box, figure_box) -> str:
    if (box.x0 < EDGE_MARGIN_PX or box.x1 > figure_box.x1 - EDGE_MARGIN_PX
            or box.y0 < EDGE_MARGIN_PX or box.y1 > figure_box.y1 - EDGE_MARGIN_PX):
        return "CLIP %r" % label
    return ""


def _outside_axes(fig, renderer) -> list:
    findings = []
    for index, ax in enumerate(fig.axes, start=1):
        frame = ax.get_window_extent(renderer)
        for text in ax.texts:
            if not text.get_text().strip():
                continue
            box = text.get_window_extent(renderer)
            over = max(box.x1 - frame.x1, frame.x0 - box.x0, box.y1 - frame.y1, frame.y0 - box.y0)
            if over > OVERLAP_MIN_PX:
                findings.append("OUTSIDE-AXES %r by %.0f px in axes %d" % (_label(text), over, index))
    return findings


def _can_cover_text(ax) -> bool:
    """An axis-off 3D view has empty margins by design."""
    axis_off_2d_with_text = not hasattr(ax, "elev") and any(t.get_text().strip() for t in ax.texts)
    return ax.axison or axis_off_2d_with_text


def _over_foreign_axes(fig, renderer, drawn_ids) -> list:
    findings = []
    axes = [ax for ax in fig.axes if ax.get_visible()]
    for index, ax in enumerate(axes, start=1):
        texts = list(ax.texts)
        if ax.axison:
            texts += [ax.title, ax.xaxis.label, ax.yaxis.label] + ax.get_xticklabels() + ax.get_yticklabels()
        others = [other.get_window_extent(renderer) for other in axes if other is not ax and _can_cover_text(other)]
        for text in texts:
            if id(text) not in drawn_ids:
                continue
            if any(_intrudes(text.get_window_extent(renderer), frame) for frame in others):
                findings.append("TEXT-OVER-OTHER-AXES %r in axes %d" % (_label(text), index))
    return findings


def audit(fig, contain: bool = True, savefig_dpi=None) -> list:
    """Messages for the layout defects of `fig`. `[]` means the figure passes.

    `contain` rejects a text that leaves its own axes. `savefig_dpi` rejects a figure
    that is drawn at another dpi than it is saved at.
    """
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        texts = drawn_texts(fig)
    renderer = fig.canvas.get_renderer()
    boxes = [(_label(t), t.get_window_extent(renderer)) for t in texts]
    findings = [_clip_finding(label, box, fig.bbox) for label, box in boxes]
    for i in range(len(boxes)):
        for j in range(i + 1, len(boxes)):
            findings.append(_pair_finding(boxes[i], boxes[j]))
    if contain:
        findings += _outside_axes(fig, renderer)
    findings += _over_foreign_axes(fig, renderer, set(map(id, texts)))
    findings += ["LAYOUT-WARNING %s" % w.message for w in caught if "layout" in str(w.message).lower()]
    if savefig_dpi is not None and savefig_dpi != fig.dpi:
        findings.append("DPI drawn at %s, saved at %s" % (fig.dpi, savefig_dpi))
    return [finding for finding in findings if finding]


def probe(png, fig, ax, points) -> list:
    """`((x, y), (r, g, b))` for each data point of `ax`, read from the saved `png`."""
    image = Image.open(png).convert("RGB")
    scale = image.size[0] / fig.bbox.x1
    sampled = []
    for x_data, y_data in points:
        x_px, y_px = ax.transData.transform((x_data, y_data))
        rgb = image.getpixel((int(x_px * scale), int(fig.bbox.y1 * scale - y_px * scale)))
        sampled.append(((round(x_data, 3), round(y_data, 3)), rgb))
    return sampled


def _grid(plt, laid_out=True):
    fig, axes = plt.subplots(2, 2)
    for index, ax in enumerate(axes.ravel(), start=1):
        ax.set_title("panel %d" % index)
    if laid_out:
        fig.tight_layout()
    return fig, axes


def _selfcheck() -> int:
    import os
    import shutil
    import subprocess
    import tempfile

    use_bundled_mplot3d()
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    def off_canvas(row, col):
        def build():
            fig, axes = _grid(plt)
            axes[row, col].text(1.03, 0.5, "NOTE runs past the right figure edge",
                                transform=axes[row, col].transAxes, clip_on=False)
            return fig, {}
        return build

    def clipped_prose():
        fig, axes = _grid(plt)
        axes[0, 0].text(0.5, 0.5, "PROSE " * 30, ha="center", clip_on=True)
        return fig, {}

    def touching_labels():
        fig, ax = plt.subplots()
        first = ax.text(0.3, 0.5, "12.5 mm release gap", transform=ax.transAxes)
        fig.canvas.draw()
        box = first.get_window_extent(fig.canvas.get_renderer())
        fig.text((box.x1 + 1.0) / fig.bbox.x1, box.y0 / fig.bbox.y1, "50.0 mm")
        return fig, {}

    def broken_layout():
        fig = plt.figure(layout="constrained")
        fig.add_axes([0.1, 0.1, 0.5, 0.5])
        return fig, {}

    def inset_axes():
        fig, ax = plt.subplots()
        ax.plot([0, 1], [0, 1])
        ax.set_title("inset")
        ax.inset_axes([0.6, 0.55, 0.3, 0.3]).plot([0, 1], [0, 1])
        fig.tight_layout()
        return fig, {}

    def one_3d_view():
        fig = plt.figure()
        ax = fig.add_subplot(projection="3d")
        ax.scatter([0, 1], [0, 1], [0, 1])
        ax.set_title("one 3D view")
        fig.tight_layout()
        return fig, {}

    cases = [
        ("control: 2x2 grid with tight_layout", None, lambda: (_grid(plt)[0], {})),
        ("control: inset axes in a titled panel", None, inset_axes),
        ("control: one 3D view with its axis on", None, one_3d_view),
        ("off-canvas text in the fourth panel", "CLIP", off_canvas(1, 1)),
        ("text of panel 1 drawn under panel 2", "TEXT-OVER-OTHER-AXES", off_canvas(0, 0)),
        ("prose clipped by its own panel", "OUTSIDE-AXES", clipped_prose),
        ("2x2 grid without a layout step", "OVERLAP", lambda: (_grid(plt, laid_out=False)[0], {})),
        ("two labels 1 px apart", "TOUCH", touching_labels),
        ("constrained layout that cannot apply", "LAYOUT-WARNING", broken_layout),
        ("figure drawn at 100 dpi, saved at 140", "DPI", lambda: (_grid(plt)[0], {"savefig_dpi": DPI})),
    ]
    met, total = 0, 0
    print("figure_audit mutation tests on matplotlib %s" % matplotlib.__version__)
    for name, expected, build in cases:
        fig, kwargs = build()
        findings = audit(fig, **kwargs)
        passed = not findings if expected is None else any(f.startswith(expected) for f in findings)
        met, total = met + passed, total + 1
        print("%-42s %s" % (name, ("pass, no finding" if expected is None else "caught as " + expected)
                            if passed else "NOT MET %s" % findings[:3]))
        plt.close(fig)

    fig, axes = _grid(plt)
    axes[0, 0].set_xticks([0.0, 0.5, 1.0, 1.5])
    axes[0, 0].set_xlim(0.0, 1.0)
    exists = any(t.get_text() == "1.5" for t in axes[0, 0].get_xticklabels())
    drawn = any(_label(t) == "1.5" for t in drawn_texts(fig))
    passed = exists and not drawn and not audit(fig)
    met, total = met + passed, total + 1
    print("%-42s %s" % ("tick label beyond the view limits", "pass, not drawn and no finding" if passed
                        else "NOT MET exists=%s drawn=%s" % (exists, drawn)))
    plt.close(fig)

    def probe_readout(log_scale, scratch):
        fig = plt.figure(dpi=DPI)
        ax = fig.add_axes([0.1, 0.1, 0.8, 0.8])
        if log_scale:
            ax.set_xscale("log")
            ax.set_yscale("log")
            ax.set_xlim(1e-3, 1e3)
            ax.set_ylim(1e-3, 1e3)
        else:
            ax.set_xlim(0, 10)
            ax.set_ylim(0, 10)
        ax.add_patch(Rectangle((2, 1), 4, 3, facecolor="#2a78d6"))
        png = os.path.join(scratch, "probe_%s.png" % log_scale)
        fig.savefig(png, dpi=DPI)
        inside, outside = probe(png, fig, ax, [(3.0, 1.5), (3.0, 900.0 if log_scale else 8.0)])
        plt.close(fig)
        return inside[1] == (42, 120, 214) and outside[1] == (255, 255, 255)

    scratch = tempfile.mkdtemp(prefix="figure_audit_")
    try:
        for log_scale in (False, True):
            passed = probe_readout(log_scale, scratch)
            met, total = met + passed, total + 1
            print("%-42s %s" % ("pixel probe on %s axes" % ("log" if log_scale else "linear"),
                                "pass, blue then white" if passed else "NOT MET"))
    finally:
        shutil.rmtree(scratch)

    here = str(Path(__file__).resolve().parent)
    env = dict(os.environ, MPLBACKEND="Agg")
    early = subprocess.run(
        [sys.executable, "-c", "import figure_audit\nfigure_audit.use_bundled_mplot3d()\n"
         "import matplotlib.pyplot as plt\nplt.figure().add_subplot(projection='3d')\n"],
        cwd=here, env=env, capture_output=True, text=True)
    late = subprocess.run(
        [sys.executable, "-c", "import matplotlib.pyplot\nimport figure_audit\n"
         "figure_audit.use_bundled_mplot3d()\n"],
        cwd=here, env=env, capture_output=True, text=True)
    passed = early.returncode == 0 and (late.returncode == 0 or "came too late" in late.stderr)
    met, total = met + passed, total + 1
    print("%-42s %s" % ("shim before pyplot, and after it", "pass, 3d axes made; late call named"
                        if passed else "NOT MET early=%s late=%s" % (early.stderr[-120:], late.stderr[-120:])))
    print("RESULT: %d of %d expectations met" % (met, total))
    return 0 if met == total else 1


if __name__ == "__main__":
    sys.exit(_selfcheck())
