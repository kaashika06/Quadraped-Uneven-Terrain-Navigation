# Results Report: Attitude Leveling for a Trotting Quadruped on Uneven Terrain

**Platform:** PyBullet, Unitree Laikago model (12 actuated joints), 240 Hz physics
**Notebook:** `Quadruped_Terrain_Nav_Project.ipynb`

## 1. Summary

An open-loop diagonal trot walks stably on flat ground but fell on all 5 randomly generated rough terrains (max bump height 0.1 m). Adding a simple feedback loop that adjusts leg length from the body's roll and pitch (a "leveling controller") let the robot complete the 15 s run on all 5 of the same terrains. On harder terrain (max bump height 0.15 m) the baseline again fell on 5 of 5 terrains, while the leveling controller fell on 2 of 5. The effect depended on the controller gain: a low gain (0.4) failed on 4 of 5 terrains and gains of 0.8 and 1.2 failed on none.

| Terrain (max bump height) | Controller | Fell | Mean distance in 15 s |
|---|---|---|---|
| 0.10 m | open-loop trot (gain 0.0) | **5 of 5** | 2.52 m |
| 0.10 m | leveling, gain 0.4 | 4 of 5 | 4.34 m |
| 0.10 m | leveling, gain 0.8 | **0 of 5** | 5.28 m |
| 0.10 m | leveling, gain 1.2 | **0 of 5** | 5.43 m |
| 0.15 m | open-loop trot (gain 0.0) | **5 of 5** | 1.65 m |
| 0.15 m | leveling, gain 0.8 | **2 of 5** | 4.23 m |

Runs that never fall are limited by the 15 s time limit (about 5.3 to 5.5 m at roughly 0.35 to 0.4 m/s), so the fall count is the more meaningful number than distance.

![Gain sweep](results/gain_sweep.png)
![Per-terrain distance](results/per_terrain.png)

## 2. Method

**Robot and gait.** The z-up Laikago URDF from `pybullet_data`. Joints are position-controlled with a 40 N·m limit. The standing pose is thigh 0.6 rad, knee -1.2 rad (thigh about half the knee bend, which puts each foot under its hip). The trot uses a phase-based gait: diagonal pairs (FR+RL, FL+RR) half a cycle apart, period 0.5 s, stance fraction (duty) 0.55, thigh swing ±0.15 rad about the standing pose, extra knee fold of 0.5 rad during swing, and a 1.5 s ease-in of step size.

**Terrain.** A random height field (200 x 200 points, 0.06 m apart, 12 m square): Gaussian white noise smoothed with a Gaussian filter (sigma = 4 cells), scaled so that no bump exceeds the stated amplitude (typical bumps are smaller than the maximum). The first 0.5 m along the walking direction is flat and the bumps grow to full size by x = 2.5 m. Seeds 0 to 4 give five different terrains, and a given seed always gives the same terrain.

**Leveling controller.** At every simulation step, each leg's knee is moved by

```
dk = -gain * left * roll + gain * front * pitch      (clipped to +/-0.3 rad)
knee  += dk
thigh -= dk / 2
```

where `left` is +1 for the left legs and -1 for the right legs, `front` is +1 for the front legs and -1 for the rear legs, and a positive roll means the left side is up. A less negative knee straightens (lengthens) the leg, and moving the thigh by half as much in the opposite direction keeps the foot under the hip. With gain 0 this reduces exactly to the open-loop baseline. It is a proportional controller on body tilt, with no derivative term, no contact sensing and no terrain information.

**Protocol.** For every trial the world is rebuilt from scratch (same seed gives the same terrain), the robot stands for 1 s, then the gait runs for 15 s. A trial counts as a **fall** if the body height drops below 0.25 m or |roll| or |pitch| exceeds 1 rad (about 57 degrees). Both controllers see identical terrains. Repeating a run with the same seed and gain gave identical numbers (seed 0 reproduced 9.06 s and 3.06 m exactly).

## 3. Results

### 3.1 Flat ground (open loop, no leveling)

| Gait | Duration | Result |
|---|---|---|
| Trot (period 0.5 s) | 8 s | no fall, 2.65 m, roll swings up to about 19 degrees |
| Walk (period 0.8 s) | 8 s | no fall, 1.49 m, roll up to about 13 degrees |

For the trot, a plot of the logged signals showed a steady path speed of about 0.4 m/s after the ease-in, and the thigh tracking error stayed at roughly 2 to 3 degrees throughout, so the motors followed the commands and the legs did not drift out of step. The heading swung to about -34 degrees mid-run and recovered by the end, i.e. the open-loop gait does not hold a straight line even on flat ground. A walk with period 1.6 s (longer swing phases) tipped sideways, while period 0.8 s did not.

### 3.2 Rough terrain, maximum bump height 0.1 m (5 terrains)

| Seed | Baseline: fell at / distance | Gain 0.4 | Gain 0.8 | Gain 1.2 |
|---|---|---|---|---|
| 0 | 9.06 s / 3.06 m | no fall / 5.29 m | no fall / 5.40 m | no fall / 5.29 m |
| 1 | 5.41 s / 1.58 m | 8.82 s / 2.92 m | no fall / 5.04 m | no fall / 5.36 m |
| 2 | 12.88 s / 4.58 m | 14.36 s / 5.37 m | no fall / 5.24 m | no fall / 5.57 m |
| 3 | 5.28 s / 1.52 m | 13.95 s / 4.33 m | no fall / 5.43 m | no fall / 5.49 m |
| 4 | 6.16 s / 1.84 m | 10.33 s / 3.81 m | no fall / 5.28 m | no fall / 5.42 m |

- The baseline fell on every terrain, between 5.3 s and 12.9 s (mean 7.8 s).
- Fall time increased with gain: the four failures at gain 0.4 came later (mean 11.9 s) than the baseline falls. The failures disappeared at 0.8 and above.
- Gains 0.8 and 1.2 behaved similarly. The small difference in mean distance (5.28 m vs 5.43 m) should not be read as 1.2 being better.
- In the seed 0 comparison, the baseline's final roll reached about -30 degrees before falling (maximum 56.8 degrees), while with gain 0.8 the maximum roll over the whole 15 s was 10.0 degrees.

### 3.3 Harder terrain, maximum bump height 0.15 m (5 terrains)

| Seed | Baseline: fell at / distance | Gain 0.8 |
|---|---|---|
| 0 | 6.64 s / 2.10 m | no fall / 5.22 m |
| 1 | 5.16 s / 1.44 m | **7.87 s / 2.78 m** |
| 2 | 5.97 s / 1.63 m | no fall / 5.34 m |
| 3 | 5.60 s / 1.63 m | no fall / 5.34 m |
| 4 | 4.90 s / 1.45 m | **7.94 s / 2.48 m** |

The leveling controller still helped (3 of 5 completed against 0 of 5), but it no longer handled every terrain. The two failures happened at about x = 2.5 to 2.8 m, roughly where the terrain reaches full height. The cause was not investigated (see Section 5).

### 3.4 Other observations

- **Heading drift is not solved.** With gain 0.8 on seed 0, the heading ended at about +13.5 degrees and was still increasing. The controller acts on roll and pitch only, so it does not steer.
- **The foot-contact counts are unreliable.** The recorded number of foot touchdowns contains many repeated entries for the same foot, consistent with contact flicker as a foot lands, so it should not be used as a step count.

## 4. Discussion

The results support one claim: on these terrains, feeding body roll and pitch back into leg length is the difference between the trot falling and not falling, and the improvement grows with gain up to about 0.8. The baseline failed by tipping sideways (large roll), which is the motion the controller is designed to oppose.

They do not show that this controller is "good" in general. It was tested with one gait (trot), one terrain family (smoothed random bumps), one robot, two roughness levels and five terrains per level, so the sample is small, and no statistical tests were run. Gains above 1.2 were not tried, so the upper limit of useful gain is unknown.

## 5. Limitations

- **Simulation only.** Position-controlled joints with a 40 N·m limit, no motor dynamics or latency, perfect (noise-free) roll and pitch measurements, and idealised friction (1.0 on feet and ground). Nothing here transfers to hardware without re-tuning.
- **Narrow test set.** Five terrains per roughness level, one gait, flat-start terrain with bumps that ramp up along the walking direction, runs capped at 15 s.
- **Open-loop timing.** Gait phase advances with time, not with foot contact.
- **Fixed correction range.** The knee correction is clipped at +/-0.3 rad. A rough estimate (not measured) is that this is only a few centimetres of leg-length change, which may be too little for the 0.15 m terrain.
- **Reactive only.** The controller responds after the body starts tilting and has no terrain perception, foothold planning or contact-based reflexes.
- **No steering.** Heading drifts (up to -34 degrees on flat ground for the baseline, +13.5 degrees for the leveling run on seed 0).
- **Hand-tuned gait parameters** (swing, lift, period, duty) were chosen by trial and not optimised.

## 6. Suggested next steps

1. Make the correction clip a parameter and test larger values (for example 0.5 rad) on the two 0.15 terrains that failed (seeds 1 and 4). This tests one plausible explanation of those failures.
2. Run gain 1.2 and larger gains (1.6, 2.0) on the 0.15 terrains to find where too much gain starts to hurt.
3. Add a derivative term using the body's angular velocity to damp oscillation.
4. Add a heading (yaw) feedback loop to remove the drift.
5. Add contact-based reactions (early touchdown, stumble recovery).
6. Test the walk gait and other bump sizes or terrain types (slopes, steps).

## Appendix: reproducing the results

| Item | Value |
|---|---|
| Physics step | 1/240 s |
| Run length | 15 s after a 1 s settle |
| Gait | trot, period 0.5 s, duty 0.55, swing 0.15 rad, lift 0.5 rad, ease-in 1.5 s |
| Standing pose | thigh 0.6 rad, knee -1.2 rad, hip 0 rad |
| Terrain | 200 x 200 grid, 0.06 m spacing, smoothing sigma 4, flat for x < 0.5 m, full size from x = 2.5 m |
| Seeds | 0, 1, 2, 3, 4 |
| Tested with | Python 3.10, pybullet 3.2.7, numpy 2.2.6, scipy 1.15.3 |

`make_figures.py` redraws both figures from the numbers printed by the notebook.
