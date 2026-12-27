"""One figure for the tools that compare strategies (place_crossings.py strategies, ship_intent.py report): a row per
strategy, a panel per measure, each value with its 95 % interval. Saved as .png and .pdf, and as an interactive .html where
Plotly is installed (requirements-tools.txt)."""
INK, GRID, AXIS, TEXT = "#184f95", "#e1e0d9", "#c3c2b7", "#52514e"


def number(v, whole):
    return f"{v:.0f}" if v == 0 or whole and v >= 1 else f"{v:.1f}"


def save(out, name, rows, panels):
    """rows: [names]; panels: [(label, whole numbers?, [[value, low, high] or None per row])]."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 8, "font.family": "sans-serif", "axes.spines.top": False, "pdf.fonttype": 42,
                         "axes.spines.right": False, "axes.edgecolor": AXIS, "text.color": "#0b0b0b",
                         "axes.labelcolor": TEXT, "xtick.color": TEXT, "ytick.color": "#0b0b0b"})
    fig, axes = plt.subplots(1, len(panels), figsize=(7.0, 0.55 + 0.27 * len(rows)), sharey=True)
    for ax, (label, whole, values) in zip(axes, panels):
        for i, v in enumerate(values):
            if v is None or v[0] is None:
                continue
            m, lo, hi = v
            if lo is not None:
                ax.plot([lo, hi], [i, i], color=INK, lw=1.5, solid_capstyle="round", zorder=2)
            ax.plot(m, i, "o", ms=5, color=INK, mec="white", zorder=3)
            ax.annotate(number(m, whole), (m if hi is None else hi, i), xytext=(5, 0), textcoords="offset points",
                        va="center", fontsize=7)
        ax.set_xlabel(label)
        ax.set_xlim(0, ax.get_xlim()[1] * 1.12)
        ax.grid(axis="x", color=GRID, lw=0.6)
        ax.set_axisbelow(True)
        ax.tick_params(axis="y", length=0)
    axes[0].set_yticks(range(len(rows)), rows)
    axes[0].set_ylim(len(rows) - 0.4, -0.6)
    for ext in ("png", "pdf"):
        fig.savefig(out / f"{name}.{ext}", dpi=300, bbox_inches="tight")
    plt.close(fig)
    try:
        import plotly.graph_objects as go
        from plotly.subplots import make_subplots
    except ImportError:
        print(f"{name}.html not made: Plotly is not installed")
        return
    fig = make_subplots(1, len(panels), shared_yaxes=True, horizontal_spacing=0.05)
    for k, (label, whole, values) in enumerate(panels, 1):
        got = [(n, v) for n, v in zip(rows, values) if v is not None and v[0] is not None]
        fig.add_trace(go.Scatter(
            x=[v[0] for _, v in got], y=[n for n, _ in got], mode="markers", marker=dict(color=INK, size=9),
            error_x=dict(type="data", symmetric=False, array=[(v[2] or v[0]) - v[0] for _, v in got],
                         arrayminus=[v[0] - (v[0] if v[1] is None else v[1]) for _, v in got], color=INK, thickness=2, width=0),
            text=[f"{v[0]:.2f}" + ("" if v[1] is None else f" [{v[1]:.2f}, {v[2]:.2f}]") for _, v in got],
            hovertemplate=f"%{{y}}<br>{label}: %{{text}}<extra></extra>"), 1, k)
        fig.update_xaxes(title_text=label, rangemode="tozero", gridcolor=GRID, row=1, col=k)
    fig.update_yaxes(autorange="reversed", categoryorder="array", categoryarray=rows, showgrid=False)
    fig.update_layout(template="plotly_white", showlegend=False, height=140 + 34 * len(rows), width=1000,
                      margin=dict(l=10, r=20, t=20, b=50))
    fig.write_html(out / f"{name}.html", include_plotlyjs=True)
