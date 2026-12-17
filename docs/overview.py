"""Build the README figure with the standard library from shipped tables."""
from pathlib import Path
import csv
from html import escape
from statistics import mean

ROOT = Path(__file__).resolve().parents[1]
MODES = ("PD", "PD + FF", "CTC", "CTC + NDO")
LABELS = ("JOG + PD", "PD", "PD + FF", "CTC", "SuperServo")


def rows(path):
    with (ROOT / path).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def panels():
    jog = [float(r["load_rmse_mm"]) for r in
           rows("panda/experiments/jog-pd/2026-12-16-four-repeat/paired.csv")
           if r["task"] == "payload"]
    assert len(jog) == 2
    payload = rows("panda/experiments/payload-route/2026-12-16-end-to-end-3x/formal.csv")
    loaded = {r["mode"]: float(r["load_rmse_mm"]) for r in payload}
    assert len(payload) == len(loaded) == 4
    yield "01   Panda / 10 N load", "Tool tracking RMSE (mm)", [mean(jog)] + [
        loaded[k] for k in ("PD", "FF", "CTC", "NDO")], 3, "lower RMSE"

    trials = [r for r in rows("x5/Full_640a74/trials.csv") if r["batch"] == "640a74"]
    groups = [[r for r in trials if r["method"] == m] for m in ("Skydive JOG", *MODES)]
    for group in groups:
        assert len(group) == 4 and {r["task"] for r in group} == {"Eggs", "Tubes", "Bridge", "Pens"}
    yield "02   X5 / Task score", "Mean reviewed score (out of 100)", [
        mean(float(r["reviewed_score"]) for r in group) for group in groups], 1, "points"
    yield "03   X5 / Interaction", "Mean GUI submissions per trial", [
        mean(float(r["decisions_submitted"]) for r in group) for group in groups], 2, "fewer submissions"


def render():
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="356" viewBox="0 0 1200 356">',
           '<rect width="1200" height="356" rx="16" fill="#f5f8fe"/>',
           '<g font-family="Arial, Helvetica, sans-serif" fill="#152845">']
    for i, (title, subtitle, values, decimals, unit) in enumerate(panels()):
        svg.append(f'<g transform="translate({i*400+18},0)">')
        svg.append(f'<text y="35" font-weight="700" font-size="22">{escape(title)}</text>')
        svg.append(f'<text y="63" fill="#455d7c" font-size="17">{escape(subtitle)}</text>')
        peak = max(values)
        svg.append('<path d="M0 113H363" stroke="#d6deea"/>')
        for j, (label, val) in enumerate(zip(LABELS, values)):
            y = 97 + j*39
            color = {"JOG + PD": "#b64b21", "SuperServo": "#215cdf"}.get(label, "#8499b6")
            svg.append(f'<text y="{y}" font-size="17" font-weight="600">{label}</text>')
            width = val / peak * 181
            svg.append(f'<rect x="110" y="{y-13}" width="{width:.3f}" height="14" fill="{color}"/>')
            svg.append(f'<text x="363" y="{y}" text-anchor="end" font-size="17">{val:.{decimals}f}</text>')
        gain = (f"+{values[-1] - values[0]:.1f} points" if unit == "points"
                else f"{100*(1-values[-1]/values[0]):.1f}% {unit}")
        svg.append('<path d="M0 275H363" stroke="#d6deea"/>')
        svg.append(f'<text y="307" font-size="23" font-weight="700" fill="#215cdf">{gain}</text>')
        svg.append('<text y="333" font-size="16" fill="#455d7c">SuperServo vs. JOG + PD</text>')
        svg.append('</g>')
    svg.append('</g></svg>')
    return "\n".join(svg) + "\n"


if __name__ == "__main__":
    Path(__file__).with_suffix(".svg").write_text(render(), encoding="utf-8", newline="\n")
