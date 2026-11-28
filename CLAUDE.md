# CLAUDE.md

## Project overview

This repository is a Python/MuJoCo research simulator for **Vibrating Particle
Robots (VPRs)**, developed at Columbia University's Creative Machines
Laboratory. A VPR is a set of vibrating spherical or cylindrical particles
enclosed by a deformable capsule-link membrane. A bimodal frequency gradient
creates collective locomotion through particle, chain, floor, and environment
contacts.

The primary simulation entry point is `run.py`. Research-specific workflows
live under `compliance/`; manuscript material and generated figures may live in
`paper/`, `plot/`, `vector_images/`, and `results/`. Treat results and research
artifacts as user data: do not delete or regenerate them unless explicitly
asked.

Python 3.10+ is required (`int | None` syntax is used). 


Dependencies are listed in `requirements.txt`: NumPy, MuJoCo, ImageIO with
FFmpeg support, and pytest. Some analysis scripts additionally depend on
Matplotlib and Statsmodels.

## Common commands

Run all commands from the repository root.

```bash
# Install/update runtime and test dependencies in the active environment
python -m pip install -r requirements.txt

# One saved simulation
python run.py --config config/default.json

# Repeat a configuration; seeded runs increment the configured seed
python run.py --config config/default.json --runs 20 --label "baseline"

# One-dimensional parameter sweep
python run.py --config config/default.json \
  --sweep size --sweep-values 100 200 300 --runs 15

# Save every sweep trajectory immediately (preferred for long sweeps)
python run.py --config config/paper_experiments/speed_vs_size_sphere.json \
  --sweep size --sweep-values 100 200 300 --runs 15 --fast-save

# Use an XML environment, such as a pre-generated gap or corridor
python run.py --config config/paper_experiments/obstacle_course.json \
  --env config/env/zigzag_N64_gamma1.0.xml

# Disable result saving, record video, or inspect debug logs
python run.py --config config/fast_default.json --no-save
python run.py --config example_config.json --record --no-save
python run.py --config config/fast_default.json --log-level DEBUG --no-save

# GUI; on macOS, run the GUI through MuJoCo's Python launcher
mjpython run.py --config config/fast_default.json --gui

# Fast compliance / funnel-gap experiment
# The current chain implementation requires an odd links_per_side value.
# Update/fork the legacy gap_traversal config (which still uses 8) before use.
PYTHONPATH=. python compliance/run_compliance.py \
  --config config/paper_experiments/gap_traversal_64.json \
  --gammas 0.7 0.65 --runs 10 --label "gap-sweep"

# Generate a zigzag corridor and open a GUI run using the same config
./compliance/obstacle-courses/zigzag_corridor.sh \
  --config config/paper_experiments/obstacle_course.json \
  --width 0.45 --height 0.25 --count 5 --gamma 1.0

# Full tests, then fast unit-level tests only
python -m pytest tests/ -v
python -m pytest tests/ -v -m "not slow"
```

Use hyphenated CLI flags exactly as defined by `argparse`: for example,
`--sweep-values`, `--no-save`, `--log-level`, `--fast-save`, and
`--existing-runs`. 

For `run.py`, `--fast-save` applies only to sweeps. Ordinary multi-run mode
holds trajectories in memory and writes them after all runs finish.
`--existing-runs N` offsets output filenames and seeded-run indices to support
extending a prior batch.

## Repository layout and architecture

### Configuration and entry points

- `run.py` is the main CLI. It loads `SimulationConfig`, applies CLI overrides,
  dispatches either a single/multi-run experiment or a one-dimensional sweep,
  and saves output unless `--no-save` is set.
- `config/config.py` defines `SimulationConfig`, the single source of truth for
  all configuration fields. JSON configuration is loaded with
  `SimulationConfig.from_json()`. Values are SI units except:
  `record_com_every` and `render_every` (simulation steps), plus
  `run_control_every`, `noise_phase_every`, `log_sim_time_every`, and
  `check_stop_every` (simulation seconds).
- `config/default.json` and `config/fast_default.json` are lightweight starting
  configurations. `config/paper_experiments/` contains configurations for the
  paper experiments. `config/env/` contains generated gap/corridor XML files.
- `SimulationConfig.__post_init__` validates `geom_type`, MuJoCo `solver`, and
  `tau`; preserve that validation when adding configuration fields. It coerces
  `target_direction` to a tuple after JSON loading.

### Physics and model construction

- `simulator/simulation/engine.py` contains `Simulation.run()`, the core
  MuJoCo loop. It builds XML, constructs `MjModel`/`MjData`, applies forces,
  runs control, records center-of-mass (COM) samples, and optionally renders a
  viewer or video.
- At each `run_control_every` interval, the controller computes each particle's
  position relative to the COM. Particles with a positive dot product against
  `target_direction` receive `low_freq`; the others receive `high_freq`.
- Particle forces have magnitude `4π² R m f²`; clockwise/counterclockwise signs
  are assigned in balanced counts to avoid systematic torque. Phase noise is
  additive and sampled at `noise_phase_every` intervals.
- `simulator/model/xml_builder.py` creates the MuJoCo XML: particle grid, floor,
  top camera, particle bodies, deformable chain, and optional XML environment
  additions. Particle geom names follow `{geom_type}{index}` and are relied on
  by the simulation and compliance code.
- `simulator/model/chain.py` constructs the current membrane as four rooted,
  hinged link trees. Each side root has x/y/z slide joints and yaw; equality
  `connect` constraints join the four corners, while contact exclusions prevent
  corner-link self-collision. `links_per_side` **must be odd**. This replaced
  the earlier single free-jointed/tendon chain; do not reintroduce tendon or
  free-joint assumptions without updating the model and experiments together.
  Some older paper configurations still specify an even value and must be
  migrated before they can run with this topology.

### Experiments and output

- `simulator/experiments/single_run.py` handles repeated independent runs and
  provides `run_fast_save()` for immediate `.npy` output.
- `simulator/experiments/sweep.py` implements ordinary and fast-saving
  one-dimensional sweeps. Every sweep value gets a deep-copied configuration.
- `simulator/experiments/gap_traversal.py` generates funnel-gap XML,
  runs gamma sweeps, and supports early termination once all particle geoms have
  crossed the gap. Its gap geometry and stop condition assume travel along the
  x-axis; preserve or explicitly generalize that assumption.
- `simulator/io/save.py` creates timestamped directories under `results/` and
  writes trajectories, JSON configuration, and invocation metadata. COM output
  arrays have shape `[samples, 2]` and contain only actual samples taken.
- `compliance/run_compliance.py` is the compliance CLI. It fast-saves one
  trajectory per `(size, gamma, run)` and writes the generated environment,
  metadata, and base config. Invoke it with `PYTHONPATH=.` from the repo root.
- `compliance/plot_compliance.py` is a research analysis script for the current
  N=16/64/100 data. It fits binomial logistic regressions and writes figures and
  regression metadata; its paths and gamma grids are intentionally
  experiment-specific, not a general CLI.
- `compliance/obstacle-courses/zigzag_corridor.py` generates triangular zigzag
  corridor XML. Its `.sh` wrapper resolves the repo root, generates the XML,
  then launches `run.py` with the provided configuration.

## Data and reproducibility conventions

1. A supplied JSON config becomes a `SimulationConfig`.
2. The config becomes MuJoCo XML, then an `MjModel`/`MjData` pair.
3. The physics loop produces a COM trajectory.
4. Output is written under `results/<label>__<timestamp>/` when saving is
   enabled.

When `seed` is set, repeated runs use `seed + existing_runs + run - 1`. Keep
this behavior intact when adding batch execution paths. If `seed` is `null`,
runs are stochastic.

Standard single runs save `com_<run>.npy`, `config.json`, and `metadata.json`.
Sweeps save `<parameter>_<value>_<run>.npy`, `base_config.json`, and
`sweep_metadata.json`. Compliance runs use
`size<size>_gamma<gamma>_<run>.npy` alongside a generated environment file.

## Testing and implementation guidance

- Keep non-physics tests fast and deterministic. Tests marked `slow` perform
  real MuJoCo integration runs and are excluded by `-m "not slow"`.
- When changing model topology, add or update XML-validity tests and run the
  slow integration tests before treating the change as complete.
- Use `deepcopy(config)` before mutating a configuration for one run/sweep value
  so base configurations remain reusable.
- Preserve exact geom/body naming conventions unless every consumer is updated:
  the engine and gap stop condition look up particle geoms by name.
- Avoid silently changing paper-experiment JSON configs or historical result
  data. Add new configs/results for new experiments instead.
- Generated XML in `config/env/` is research data. Do not overwrite it during
  diagnostics unless regeneration is explicitly requested.
- Long experiments should use `--fast-save` where available; avoid keeping
  large sweep result dictionaries in memory unnecessarily.
