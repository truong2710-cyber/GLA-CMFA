"""Command-line interface."""
import argparse
import random
from typing import List, Optional

import numpy as np

from gla_cmfa.solver import Solver
from gla_cmfa.visualize import visualize


def str2bool(value: str) -> bool:
    """Parse ``true/false``-style command-line booleans."""
    if value.lower() in ("1", "true", "t", "yes", "y"):
        return True
    if value.lower() in ("0", "false", "f", "no", "n"):
        return False
    raise argparse.ArgumentTypeError(f"expected a boolean, got {value!r}")


def two_element_list(string: str) -> List[float]:
    """Parse ``"x,y"`` into ``[x, y]``."""
    elements = string.split(",")
    if len(elements) != 2:
        raise argparse.ArgumentTypeError("expected two comma-separated numbers, e.g. 10,10")
    return [float(e) for e in elements]


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Q-coverage and Q-connectivity node placement")
    p.add_argument("--N", dest="num_target", type=int, required=True, help="number of targets")
    p.add_argument("--qm", dest="q_max", type=int, default=5, help="maximum q of all targets")
    p.add_argument("--rs", dest="r_s", type=float, default=40, help="sensing radius")
    p.add_argument("--rc", dest="r_c", type=float, default=80, help="communication radius")
    p.add_argument("--rcl", dest="r_cl", type=float, default=80, help="cluster radius (>= 2 * rs)")
    p.add_argument("--ra", dest="rand_q", type=str2bool, default=True, help="random q per target (true/false)")
    p.add_argument("--a", dest="area", type=float, default=1000, help="area width (= height)")
    p.add_argument("--b", dest="base", type=two_element_list, default=[0, 0], help="base station location, e.g. 10,10")
    p.add_argument("--seed", type=int, default=None, help="random seed for reproducible instances")
    p.add_argument("--out", default="out.json", help="JSON output file")
    p.add_argument("--plot", default="result.pdf", help="figure output file ('' to skip)")
    p.add_argument("--show", action="store_true", help="open an interactive plot window")
    return p


def main(argv: Optional[List[str]] = None) -> None:
    args = build_parser().parse_args(argv)
    if args.seed is not None:
        random.seed(args.seed)
        np.random.seed(args.seed)
    solver = Solver(args.num_target, args.q_max, args.r_s, args.r_c, args.r_cl, args.area, args.rand_q, args.base)
    net = solver.solve()
    solver.save(args.out)
    print(f"{len(net.sList)} sensors, {len(net.relay_nodes)} relays -> {args.out}")
    if args.plot:
        visualize(net, args.plot, area=args.area, show=args.show)


if __name__ == "__main__":
    main()
