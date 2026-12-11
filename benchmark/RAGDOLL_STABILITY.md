# B012: articulated-body stability screening

Parent: B011 gameplay stability research. **Research outcome: no solver
candidate accepted.** The default solver, ABI, body state and hot path are
unmodified by B012. B011's hybrid flags remain opt-in and are not promoted.
The purpose is to obtain measurable holdouts rather than tune the falling-box
case further.

## Benchmark

`ragdoll_stability scene ratio copies workers steps speed [--timing] [--soft] [--substeps=N]`

At 60 Hz and four substeps (unless overridden), with sleeping disabled:

| Scene | Setup |
|---|---|
| 0 | Nine hanging capsules with spherical cone/twist limits, no shape collisions |
| 1 | Same chain, revolute joints and angular limits |
| 2 | Existing twelve-bone shared humanoid, fired into a wall above a floor; limbs are marked bullets |
| 3 | Free two-body spherical pair in zero gravity with a known axial impulse; no shape collisions |

Ratio sets the last link (right lower arm for the human) mass relative to
all other parts, preserving each shape's mass-normalized inertia. Ratio 0
means unmodified humanoid masses. Speed is the impulse per kg (m/s); for
the humanoid it also sets the initial approach velocity. At frame 60 and
180, the chain/humanoid is struck; the free pair is struck once at frame 60.
The soft control uses 5 Hz and 0.7 damping ratio for the chain/pair joints.
Peak/rms/final/last-quarter anchor separation is measured from public world
anchor positions, not a solver-internal residual. Peak body speed, nonfinite
state, escaped body-frames and wall-plane crossing body-frames are recorded.
Crossing is a coarse diagnostic, not proof of CCD failure (a part can travel
around or over a wall). The free pair additionally records linear momentum
relative to the known impulse and kinetic energy. The free pair does not
test general angular momentum conservation; it is an axial impulse control.

Timing records only World_Step in microseconds. In timing mode the expensive
accuracy reads run only after the final step; timing-mode accuracy fields
must not be interpreted as full trajectory observations.

## Baseline, four substeps

GCC 14.2, x86-64 AMD EPYC 9V45, Release, FP contraction disabled. One worker,
one copy, 360 frames, speed 18 m/s. Peak anchor separation in metres:

| Mass ratio | Spherical chain | Revolute chain | Humanoid |
|---|---:|---:|---:|
| Original | N/A | N/A | 0.1244 |
| 1:1 | 0.0372 | 0.0353 | 0.1304 |
| 10:1 | 0.1767 | 0.1189 | 0.2957 |
| 100:1 | 5.6920 | 1.2018 | 0.3398 |
| 1000:1 | 8.6388 | 8.9436 | 0.6935 |

The original humanoid settles to 0.00071 m late stretch after the 18 m/s
impact, but the transient exceeds 12 cm. At 40 and 100 m/s the peak reaches
0.210 and 0.422 m, respectively. The worst chain speed is over 400 m/s despite
18 m/s initial kicks. The non-colliding chains isolate joint propagation
from contact/CCD, so broad-phase or contact-chain optimizations cannot
explain those failures. The free-pair momentum error remains below 6.5e-7
relative across tested masses and speeds, and energy does not exceed the
known injected impulse energy beyond the specified tolerance.

## Rejected hypotheses

Each trial was built against native using the same compiler flags and two
modified joint translation units, with all contact solver code unchanged.
The screening data in `ragdoll_screening_results.json` retain all 17 cases
for all 16 candidate variants plus native; values are in SI units. These
are exploratory one-worker, one-copy tests; their timings are not used as
performance evidence. No trial was selected from these runs. Candidate
engine edits were reverted.

- **Hardening:** once per frame, if the anchor separation exceeds twice
  linear slop and default constraint tuning is in use, set prepared point
  softness to massScale=1, impulseScale=0 and biasRate=max(native,
  0.5*inv_h). This can greatly worsen load propagation and speed.
- **Bias cap:** cap only the separation-generated linear velocity bias to
  1, 2.5, 5, or 10 m/s, with native mass/impulse scales retained. Reduces
  runaway peak velocities in some severe cases but significantly worsens
  stretch at 1000:1. Not equivalent to capping actual velocity.
- **Position projection:** in the unbiased relaxation pass after position
  integration, move the two dynamic centres towards one another along the
  anchor error, weighted by inverse mass. Only excess beyond twice linear
  slop is corrected; the candidate uses 25%, 50%, or 80% of that excess,
  capped per pair to 0.03, 0.05, or 0.1 m as encoded in variant labels.
  This does not directly change linear/angular velocity, but changes poses
  and therefore is not proven contact-safe. Some human cases improve while
  others and chains regress.
- **Combined cap/projection:** four combinations as encoded in labels
  (projection fraction, displacement cap in metres, bias cap in m/s).
  Still fails severe chains and some humanoid holdouts.
- **Rotated inertia:** update the prepared world inverse inertia tensors by
  the substep delta rotations for the solve and point effective mass.
  No universal improvement, angular Jacobians still prepared separately.
- **Warm-start reduction:** when default constraints are stretched beyond
  four times linear slop, multiply only the accumulated linear warm-start
  impulse by zero or 0.5 before applying it. Some severe velocities fall,
  but other mass ratios stretch more.

All corrections except the rotated-inertia experiment were limited to
default point-constraint tuning (60 Hz, damping ratio 2). No global solver
iteration changes were made.

## B010 gate and diagnostics

`ragdoll_holdout_results.json` contains the full native versus existing
B011 hybrid comparison (all four flags). These are not results for any
rejected candidate. 52 accuracy configurations, one and four workers,
zero measured relative regressions; 26 absolute target failures. Six of
ten timing configurations pass all three strict median-pair ratios
(median, mean and p95). The remaining four do not pass. Every paired
timing sample is retained. Existing B011 box and general-solver performance
gates still apply; B012 does not relax them. Since no engine change is in
this commit, B012 itself cannot add step costs.

The diagnostic substep sweep uses the native engine only. At 100:1,
eight substeps reduce spherical peak stretch from 5.692 m to 0.478 m and
peak speed from 406 m/s to 38 m/s, but increase median step time from
11.2 to 18.8 microseconds. Sixteen substeps cost 33.9 microseconds and
still stretch 0.470 m. At 1000:1 and 16 substeps the spherical and hinge
chain peaks are still 1.822 and 2.211 m respectively. These are not
acceptable universal performance or stability solutions.

The assertion/UBSan build additionally ran five cases (including four
humanoids at 100 m/s, 100:1 mass contrast, four workers) without sanitizer
or assertion failure. This severe case still has substantial anchor
separation and escape/wall-plane crossings; sanitizer success is not a
physics pass.

## Reproduction

Build native and B011 hybrid as in GAMEPLAY_STABILITY.md. The new target
is included when BOX3D_BENCHMARKS is enabled and needs no graphics.

```sh
build/native/bin/ragdoll_stability 0 100 1 1 360 18
build/native/bin/ragdoll_stability 2 0 1 4 360 18
build/native/bin/ragdoll_stability 3 1000 1 1 360 100
python benchmark/compare_ragdoll_stability.py build/native/bin/ragdoll_stability build/candidate/bin/ragdoll_stability --output ragdoll.json
```

The runner intentionally exits 1 if the candidate fails either the absolute
research targets (6 cm chain, 5 cm humanoid) or the relative checks or any
timing ratio > 1.0. These target values are defined for this benchmark and
do not establish universal gameplay tolerances. Use the existing full
general/stack benchmark comparison in addition to this runner.

## Next approach

The isolated single link behaves well even at 1000:1, while the nine-link
chain fails. Together with the substep sweep, this motivates investigating
coupled articulated constraints, not another global stiffness adjustment.
Prototype a block/tree solve for acyclic supported joint islands, retaining
the native path for loops, motors and other unsupported constraints. Test
momentum, energy, angle limits and contacts, using unchanged four-substep
settings. Admit only cases where the complete physics and performance gates
pass. Any tree-based positional correction must also be tested for contact
penetration and wall safety before admission. No global extra substeps,
mass-ratio modification or production pose clamp is accepted.
