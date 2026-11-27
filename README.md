# GLA-CMFA — Q-Coverage and Q-Connectivity Node Placement

Official implementation of **"Node placement optimization under Q-Coverage and Q-Connectivity constraints in wireless sensor networks"** (*Journal of Network and Computer Applications*, 2023).

Given targets that each need to be monitored by **q** sensors, the solver places the fewest sensors that satisfy every target's Q-coverage, then adds relay nodes so the network has **q vertex-disjoint paths** from each target cluster to the base station (Q-connectivity).

## Algorithm

| Phase | Goal | Steps |
| --- | --- | --- |
| 1. Sensor placement | Q-coverage | candidate points from sensing-disk intersections → keep the best *k* per target → integer program (OR-Tools/SCIP) for sensors per region → place sensors inside each region |
| 2. Relay placement | Q-connectivity | cluster targets (radius `rcl`) → build a graph of cluster centres plus the base → add shortest edges until a max-flow check confirms q disjoint paths → chain relays along every edge (spacing `rc`) |

## Installation

Requires Python 3.9+.

```bash
git clone https://github.com/truong2710-cyber/GLA-CMFA.git
cd GLA-CMFA
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt      # or: pip install -e .
```

## Usage

```bash
python main.py --N 100 --qm 5 --rs 30 --rc 80 --rcl 80 --ra true --b 10,10 --seed 42
```

| Flag | Default | Description |
| --- | --- | --- |
| `--N` | *required* | number of targets |
| `--qm` | 5 | maximum q of all targets |
| `--rs` | 40 | sensing radius |
| `--rc` | 80 | communication radius |
| `--rcl` | 80 | cluster radius (must satisfy `rcl >= 2 * rs`) |
| `--ra` | true | draw q randomly in `1..qm` (`false`: every target gets `qm`) |
| `--a` | 1000 | area width (= height) |
| `--b` | `0,0` | base station location |
| `--seed` | none | random seed for reproducible instances |
| `--out` | `out.json` | JSON output path |
| `--plot` | `result.pdf` | figure path (`""` to skip) |
| `--show` | off | also open an interactive window |

**Output.** `out.json` holds `targets`, `base`, `sensors` and `relays` (lists of `[x, y]`); the figure shows targets with their sensing disks, sensors, relays and the base station. A sample of both is in [`examples/`](examples).

### As a library

```python
from gla_cmfa import Solver

solver = Solver(num_target=100, q_max=5, r_s=30, r_c=80, r_cl=80, area=1000)
net = solver.solve()
print(len(net.sList), "sensors,", len(net.relay_nodes), "relays")
solver.save("out.json")
```

## Repository layout

```
main.py               entry point (wraps gla_cmfa.cli)
gla_cmfa/
  cli.py              argument parsing
  solver.py           random instance generation + two-phase driver
  network.py          Net: sensor placement and relay placement
  geometry.py         geometry, set-cover IP, Q-connectivity check, relay chains
  max_flow.py         Ford-Fulkerson max flow
  entities.py         Target, Sensor, Relay
  visualize.py        plotting
examples/             sample output
```

## Known issues

Behaviours preserved from the original implementation:

- `get_random_point_inside_circle` uses one random number for both radius and angle, so points are not uniform in the disk and lie on a spiral.
- `Net.create_cluster` pads cluster centres with repeated references to a single `Relay` object when a centre disk has too few sensors.
- Randomised steps (sensor positions, relay anchors) mean results differ between runs unless `--seed` is set.

## Citation

```bibtex
@article{glacmfa2023,
  title   = {Node placement optimization under Q-Coverage and Q-Connectivity constraints in wireless sensor networks},
  journal = {Journal of Network and Computer Applications},
  year    = {2023}
}
```

Please replace this placeholder with the final bibliographic details from the publisher.
