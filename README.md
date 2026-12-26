# Quadruped Terrain Navigation in PyBullet

A simulated Unitree Laikago quadruped learns to trot over uneven terrain. The project builds a diagonal trot gait from scratch, shows that it falls over on rough ground, and then adds a simple attitude-feedback ("leveling") controller that keeps it upright.

<!-- Add a short screen recording or GIF of the robot walking here, for example: ![demo](results/demo.gif) -->

## Key result

On 5 randomly generated rough terrains (maximum bump height 0.1 m), a 15 s trot:

| Controller | Fell on | Mean distance |
|---|---|---|
| Open-loop trot | **5 of 5** terrains | 2.52 m |
| Trot + leveling feedback (gain 0.8) | **0 of 5** terrains | 5.28 m |

On harder terrain (0.15 m) the baseline still fell on 5 of 5, and the leveling controller fell on 2 of 5. Full tables, method and caveats are in [RESULTS.md](RESULTS.md).

![Gain sweep](results/gain_sweep.png)

## What is in the notebook

`Quadruped_Terrain_Nav_Project.ipynb` follows nine sections:

1. **Environment setup:** PyBullet connection (GUI or headless), simulation settings
2. **Terrain generation:** seeded random height field with a flat start zone
3. **Robot loading:** z-up Laikago URDF, foot friction
4. **Joint identification:** 12 actuated joints (hip, thigh, knee per leg) and 4 fixed toe joints
5. **Standing controller:** thigh 0.6 rad / knee -1.2 rad (thigh about half the knee bend puts the foot under the hip)
6. **Gait generation:** phase-based walk and trot (duty factor + per-leg phase offsets), ease-in, speed logging and plots
7. **Adaptive (leveling) controller:** roll/pitch feedback on leg length
8. **Performance comparison:** 5 terrains, several gains, two roughness levels
9. **Conclusions and limitations**

### How the gait works

Each leg repeats one cycle. During **stance** the foot is on the ground and the thigh angle increases steadily (the foot slides backward and pushes the body forward). During **swing** the thigh angle decreases (the foot reaches forward) while the knee folds and unfolds to lift the foot. A gait is a choice of when each leg starts (phase offsets) and how long it stays on the ground (duty factor):

| Gait | Offsets | Duty | Period |
|---|---|---|---|
| Trot | FR and RL 0.0, FL and RR 0.5 | 0.55 | 0.5 s |
| Walk | RR 0.75, FR 0.5, RL 0.25, FL 0.0 | 0.75 | 0.8 s |

### How the leveling controller works

Every step, each knee is moved by a correction proportional to the body tilt, and the thigh by half as much the other way so the foot stays under the hip:

```python
dk = -level * left * roll + level * front * pitch     # clipped to +/-0.3 rad
knee  += dk
thigh -= dk / 2
```

`level` is the gain. `level = 0` is exactly the open-loop baseline, which makes the comparison fair. The controller uses only roll and pitch: no terrain map, no foot contact sensing and no derivative term.

## Getting started

Tested with Python 3.10, pybullet 3.2.7, numpy 2.2.6, scipy 1.15.3.

```bash
pip install -r requirements.txt
jupyter notebook Quadruped_Terrain_Nav_Project.ipynb
```

Run the cells from top to bottom. Notes:

- The notebook opens the PyBullet GUI. Use `p.connect(p.DIRECT)` instead for faster runs without a window.
- Pass `show=True` to `run_gait(...)` to watch a run in real time. Without it the simulation runs as fast as possible.
- Always rebuild the world before each trial with `robot = build_world_rough()`. Terrain is chosen by `TERRAIN_SEED` and `TERRAIN_AMPLITUDE`.
- Results are reproducible when the world is rebuilt before each run (seed 0 gave identical numbers on repeated runs).
- If something behaves strangely after editing code, restart the kernel. A leftover PyBullet connection is the usual cause.

To redraw the figures from the printed results: `python make_figures.py`.

## Repository layout

```
.
├── Quadruped_Terrain_Nav_Project.ipynb   # the simulation and experiments
├── README.md
├── RESULTS.md                            # results report
├── make_figures.py                       # redraws the figures in results/
├── requirements.txt
└── results/
    ├── gain_sweep.png
    └── per_terrain.png
```

## Limitations

- Simulation only: idealised position-controlled joints, noise-free tilt measurements, no motor dynamics.
- Small test set: five terrains per roughness level, one gait, one robot, 15 s runs.
- The controller is reactive and does not steer, so the heading drifts.
- The correction range is capped, and the 0.15 m terrain exposed failures that this controller does not handle yet.
- Gait and controller parameters were tuned by hand.

## Ideas for future work

- Raise or tune the correction limit and test higher gains on the harder terrain
- Add a derivative term and heading (yaw) feedback
- Add contact-based reactions: early touchdown and stumble recovery
- Plan foot placement with inverse kinematics instead of joint-angle gaits
- Try other terrains (slopes, steps) and other gaits

## Acknowledgements

- [PyBullet](https://pybullet.org) physics engine and the Laikago model from `pybullet_data`.
- Developed with AI assistance (Claude) for code scaffolding, debugging and explanations; all experiments were run by the author.

## Author

Kaashika Chopra

## License

Add a licence of your choice (for example MIT) before publishing.
