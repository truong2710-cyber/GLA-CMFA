"""Plot a solved network."""
import matplotlib.pyplot as plt


def visualize(net, filename: str = "result.pdf", area: float = 1000, background=None, show: bool = False) -> None:
    """Save a figure of targets (with sensing disks), sensors, relays and the base station.

    Args:
        net: solved :class:`gla_cmfa.network.Net`.
        filename: output file; the format follows the extension.
        area: side length of the plotted square.
        background: optional image drawn under the network (e.g. a map).
        show: also open an interactive window.
    """
    fig, ax = plt.subplots(figsize=(20, 20))
    ax.set_xlim([0, area])
    ax.set_ylim([0, area])
    for t in net.targets:
        ax.add_patch(plt.Circle((t.x, t.y), net.r, color="r", alpha=0.2))
    ax.scatter([t.x for t in net.targets], [t.y for t in net.targets], marker="*", color="r", label="Target")
    ax.scatter([s.x for s in net.sList], [s.y for s in net.sList], marker="^", color="g", label="Sensor")
    ax.scatter([r.x for r in net.relay_nodes], [r.y for r in net.relay_nodes], marker="^", color="b", label="Relay")
    ax.plot([net.Base.x], [net.Base.y], "yv", markersize=12, label="Base station")
    ax.set_aspect(1)
    if background is not None:
        ax.imshow(background, extent=[0, area, 0, area])
    ax.legend()
    fig.savefig(filename)
    if show:
        plt.show()
    plt.close(fig)
