"""Render median solve time separately from export and mesh validation."""

import json
from pathlib import Path
from statistics import median


def main():
    cases = json.loads(Path("evidence/scaling.json").read_text())["cases"]
    labels = {
        "coarse": "0.5 m grid",
        "control": "0.25 m grid",
        "fine": "0.125 m grid",
        "dense": "Wider obstacles",
        "systems 4": "Four pipes",
        "sealed": "Sealed room",
    }
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="920" height="352" viewBox="0 0 920 352">',
        '<rect width="100%" height="100%" fill="#f1f5f8"/>',
        '<g font-family="sans-serif" font-size="16" fill="#163249">',
        '<text x="26" y="34" font-weight="bold">Median solve time in ms</text>',
        '<text x="26" y="59" font-size="14">Three runs per case on Apple M5. Timings exclude IFC export. The sealed room has no feasible path.</text>',
        '<text x="772" y="91">States</text>',
    ]
    values = {k: median(r["solve_ms"] for r in cases[k]["runs"]) for k in labels}
    for i, (k, name) in enumerate(labels.items()):
        y = 102 + 40 * i
        width = 445 * values[k] / max(values.values())
        color = "#b3523f" if k == "sealed" else "#037a77"
        expanded = cases[k]["runs"][0]["expanded"]
        svg.extend(
            [
                f'<text x="26" y="{y + 17}">{name}</text>',
                f'<rect x="208" y="{y}" width="{width}" height="22" fill="{color}"/>',
                f'<text x="{219 + width}" y="{y + 17}">{values[k]:.2f}</text>',
                f'<text x="772" y="{y + 17}">{expanded:,}</text>',
            ]
        )
    Path("evidence/benchmark.svg").write_text("\n".join(svg + ["</g></svg>"]))


if __name__ == "__main__":
    main()
