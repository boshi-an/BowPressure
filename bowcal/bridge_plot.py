"""Plot measured bow bridge voltages against external force."""

import csv
from io import BytesIO
from math import isfinite
from pathlib import Path


_COLUMNS = ("force_N", "halfbridge_mv", "fullbridge_mv")


def plot_bridge_force(csv_path: Path) -> Path:
    """Save two response scatter plots next to a bridge-force recording."""
    samples = []
    with csv_path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle, strict=True)
        try:
            missing = set(_COLUMNS) - set(reader.fieldnames or ())
            if missing:
                raise ValueError(f"CSV is missing columns: {', '.join(sorted(missing))}")
            for row in reader:
                try:
                    values = tuple(float(row[column]) for column in _COLUMNS)
                except (TypeError, ValueError) as exc:
                    raise ValueError(
                        f"Invalid force or bridge voltage on CSV line {reader.line_num}"
                    ) from exc
                if None in row or not all(isfinite(value) for value in values):
                    raise ValueError(f"Invalid force or bridge voltage on CSV line {reader.line_num}")
                samples.append(values)
        except csv.Error as exc:
            raise ValueError(f"Malformed CSV at line {reader.line_num}: {exc}") from exc
    if not samples:
        raise ValueError("CSV contains no bridge-force measurements")

    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    force, half_bridge, full_bridge = zip(*samples)
    figure = Figure(figsize=(9, 4.4), layout="constrained", facecolor="white")
    FigureCanvasAgg(figure)
    figure.suptitle("Bow bridge response", fontsize=15)
    axes = figure.subplots(1, 2, sharex=True)
    for ax, voltage, name, color, marker in zip(
        axes,
        (half_bridge, full_bridge),
        ("Half bridge", "Full bridge"),
        ("#0072B2", "#A34200"),
        ("o", "^"),
    ):
        ax.set_title(name)
        ax.set_xlabel("External force (N)")
        ax.set_ylabel("Measured voltage (mV)")
        ax.set_axisbelow(True)
        ax.grid(color="#d7dce3", linewidth=0.7)
        ax.scatter(force, voltage, color=color, marker=marker, s=24, alpha=0.85)

    output = csv_path.with_name(f"{csv_path.stem}-response.png")
    with BytesIO() as png:
        figure.savefig(png, format="png", dpi=180)
        handle = output.open("xb")
        try:
            with handle:
                handle.write(png.getbuffer())
        except OSError:
            output.unlink(missing_ok=True)
            raise
    return output
