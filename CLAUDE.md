# CLAUDE.md

Guidance for working in this repository (added with the Docker replication, not by the authors).

## What this is

Python code of "Shunted Collision Avoidance for Multi-UAV Motion Planning with Posture Constraints" (ICRA 2023):
decentralised 3D collision avoidance for UAVs modelled as spheres of radius 0.5 m that fly at up to 1 m/s with a 0.1 s step.

| Method (paper) | Policy | Script |
| --- | --- | --- |
| SCA = shunted strategy + 3D Dubins | `mamp/policies/sca/scaPolicy.py` | `run_example/run_sca.py` |
| RVO3D+Dubins | `mamp/policies/sca/rvo3dDubinsPolicy.py` | `run_example/run_rvo3dDubins.py` |
| S-RVO3D = shunted strategy only | `mamp/policies/srvo3dPolicy.py` | `run_example/run_srvo.py` |
| RVO3D | `mamp/policies/rvo3dPolicy.py` | `run_example/run_rvo.py` |
| ORCA3D, velocity sampling | `mamp/policies/orca3dPolicy.py` | `run_example/run_orca.py` |
| ORCA3D, linear program (RVO2-3D) | `mamp/policies/orca3dPolicyOfficial.py` | none (change the import) |

## Architecture

- `mamp/envs/mampenv.py`: the loop. Every agent computes its action from the same state, then all move; collisions are
  centre distance <= sum of radii. An agent that reaches 0.5 m from its goal stops there and stays as an obstacle.
- `mamp/agents/agent.py`: state and parameters (neighbour distance 10 m, 16 neighbours, turning radius 1.5 m, 45 deg).
- `mamp/policies/kdTree.py`: neighbour search. `mamp/read_map.py`: voxel map of the low-altitude search.
- A policy samples 256 directions at 0.5 and 1.0 m/s plus the preferred velocity, drops those inside a velocity obstacle or
  more than 45 deg from the current velocity, and takes the one nearest to the preferred velocity; the shunted strategy
  then prefers the rightmost of the nearly equivalent ones.
- Scenarios are chosen by commenting lines in `build_agents()` / `build_obstacles()`. `Agent.is_back2start = True` gives
  the return flight of the air-patrol simulation.
- Outputs of the scripts: `visualization/<method>/log/env_cfg.json` (metrics) and `trajs.xlsx`.

## Run without Docker

The scripts import `mamp` from the repository root, so set `PYTHONPATH`:
`cd run_example && PYTHONPATH=.. python run_sca.py` (needs `numpy<1.24`, `pandas<2`, `openpyxl`).

## Docker

- `Dockerfile`: Python 3.9 with pinned packages. `docker build -t osrr/wuuya1__sca:demo . && docker run --rm osrr/wuuya1__sca:demo`
- `docker/demo.py`: default demo with a PASS/FAIL line. `docker/sca_runner.py METHOD SCENARIO N [--seed S] [--out DIR]`: any
  method in any scenario of the paper, with an independent check of the trajectories.
- `docker/ideal_dubins.py`: ideal Dubins lengths of the simulations. `docker/check_order.py`: collision test in the order of the environment.
- `docker/timing.py`: computation time per method.
