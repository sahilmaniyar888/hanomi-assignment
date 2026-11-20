# Auto-mating in an assembly

You pick some faces on a part. The tool finds every place in the assembly where
those faces would mate, says which part each match is on, and whether it's an
exact fit, a clearance fit or an interference fit.

```
python -m automate match data/WM290V_RedrawStart.stp --instance "Key.1" --faces 2 4 16 18 -o results/key
```
```
[1] CLEARANCE 0.400 mm, prismatic (1 DOF) on .../Pinion M1.8 10T.1
    selected [2] -> Pinion M1.8 10T.1 faces [4]: parallel planes, gap 0.000..0.400 mm
    ...
[3] CLEARANCE 0.400 mm, prismatic (1 DOF) on .../Pinion M1.8 10T.3
```

![chuck key on the lathe](results/lathe_chuck_key/render.png)

*Blue: the key faces I selected. Red: what they mate with. Translucent blue: the
key placed in each socket.*

## Setup

```
pip install -r requirements.txt      # cadquery-ocp (OpenCascade), numpy, scipy, matplotlib, trimesh
pytest                               # 13 tests (9 scenarios, 1 invariance, 3 unit), ~6 min
python examples/run_all.py           # regenerate everything in results/
```

The lathe from the brief isn't committed (22 MB, third-party). Put
`WM290V_RedrawStart.stp` in `data/` ([GrabCAD](https://grabcad.com/library/lathe-wm290-1)).
Without it the lathe cases are skipped. `build123d` is only needed to rebuild
the synthetic assemblies; their STEP files are committed.

## Usage

```
python -m automate parts  ASSEMBLY.stp                    # list part instances
python -m automate faces  ASSEMBLY.stp --instance "Key.1"  # face ids + what each face is
python -m automate faces  PART.stp
python -m automate extract ASSEMBLY.stp --instance "Key.1" -o key.step

# selection on a separate part file (as in the brief), or on a part already in the assembly
python -m automate match ASSEMBLY.stp --part key.step     --faces 2 4 16 18 -o out/
python -m automate match ASSEMBLY.stp --instance "Key.1"  --faces 2 4 16 18 -o out/
```

Face ids are 1-based, in OpenCascade `TopExp::MapShapes(FACE)` order, so they
match between the part file and its copies in the assembly. The part's own
copies in the assembly are skipped.

`-o` writes `report.txt`, `matches.json` (matched face ids, fit, gaps, joint,
pose), `render.png` and `scene.glb`. The fit window is set with `--clearance`
(default 0.5 mm, or 3% of diameter), `--interference` (0.05 mm) and
`--exact-tol` (0.01 mm).

## Results

**Lathe (65 parts, ~8,200 faces)**

| selected | found | fit | joint |
|---|---|---|---|
| chuck key, 4 square-drive faces | socket in **all 3 pinions** | clearance 0.40 (8.2 socket, 7.8 key) | prismatic |
| 1210 taper-lock bush, outer taper | 80 mm pulley's taper bore | exact | revolute |
| 1610 taper-lock bush, outer taper | 180 mm pulley's taper bore | exact | revolute |

Both bushes have the same 4° taper, and each still finds only its own pulley.
The key search also had to reject the engraved letters on the chuck label,
whose walls happen to be about the right distance apart.

**Synthetic assemblies.** I built these in `examples/make_test_assemblies.py`,
each with parts that should *not* match.

| case | selected | found | fit | joint | correctly rejected |
|---|---|---|---|---|---|
| 4-jaw chuck | key square drive | 4 sockets | exact | prismatic | square boss, 9.5 mm socket, round hole |
| keyed shaft | key sides + ends + bottom | 32 mm keyseat | exact | rigid | 17 mm keyseat, hub |
| keyed shaft | key sides only | keyseat, hub keyway | exact | planar | 17 mm keyseat (key would go through the shaft) |
| bench vice | jaw channel (3 faces) | vice rail; tight rail | clearance 0.40; exact | prismatic | 19 mm rail |
| pulley + motor | D-bore (cylinder + flat) | motor D-shaft | exact | prismatic | round shaft, flat too high, 16 mm shaft |
| idler | round 14 mm bore | 3 × 14 mm shafts | exact | cylindrical | 16 mm shaft |
| V-belt | 2 belt flanks | its 40° groove | exact | revolute | bigger 40° pulley, 34° SPZ pulley |
| ball joint | ball | r10; r10.2 socket | exact; clearance 0.20 | spherical | r12 socket |
| press fit | Ø10.03 pin | 2 × Ø10; Ø10.5 hole | interference 0.015; clearance 0.235 | cylindrical | Ø12 hole |

Everything is in `results/<case>/`. `pytest` checks the 9 synthetic scenarios,
plus 1 test that moving the whole assembly by a rigid motion gives the same
answer and 3 unit tests (face types, normals, joint names). The synthetic
assemblies are my own, so they show the method works on known cases; the lathe
is the only third-party model tested so far.

## How it works

I treated this like a CAD mate solver run backwards. Instead of dragging a face
onto a partner, I take the selected faces, flip them into their "mould" (the
same surfaces, material on the other side), and search the assembly for it.

1. **Describe every face.** Plane, cylinder, cone, sphere or torus, plus its
   numbers: normal, axis, radius, cone angle. I also record which side the
   material is on: a shaft is convex, a bore concave. B-splines that are
   really one of these get converted. Split faces (a bore exported as two
   halves) are merged.
2. **Filter by type and size.** A shaft only mates with a bore of the opposite
   convexity and nearly the same radius; a cone only with a cone of the same
   angle.
3. **Keep the group's shape.** Matching faces one at a time gives junk: every
   8 mm slot matches one side of a key. So the angles and distances *between*
   the selected faces must reappear in the partner faces. The sign matters: a
   7.8 mm key (a block) needs a 7.8–8.8 mm slot, never another block. I search
   this as an interpretation tree (Grimson & Lozano-Pérez) and keep every
   consistent assignment, which is how all instances get found. That holds
   within the tolerances and the supported face types, and up to a cap of
   20,000 assignments. If the cap is hit, the report says the search is
   incomplete.
4. **Solve the pose.** Rotation from the directions (Kabsch). Translation from
   the coaxial and concentric constraints, plus a small LP that puts every
   plane and cone gap inside the fit window.
5. **Check it physically:**
   - the faces really overlap (area-sampled, inside the face boundary, not
     just on the same infinite plane)
   - all the faces touch at one common position, so faces from two different
     sockets can't combine
   - the part doesn't go through metal: a Boolean intersection of the moved
     part with the matched part. This rejects the key going in from inside
     the pinion, and the long key in the short keyseat. Each match says how
     far it was checked: Boolean-checked against the matched part, or
     geometry only if the Boolean failed. The rest of the assembly is not
     checked.
6. **Classify.**
   - **Fit:** the LP gives the lowest and highest gap each face can have
     while no face overlaps. That range is the play *for that face*: zero is
     exact, positive is clearance, and a forced overlap is interference. It is
     not the part's total movement in every direction, and two faces' extremes
     can't always be reached at the same time. For the vice it means each jaw
     side can open from 0 to 0.4 mm.
   - **Joint:** each contact blocks motion along its normal. The motions that
     survive (a null space) give the degrees of freedom and the joint name.
     This is a local, small-motion classification from sampled contacts, not
     a full joint solver.

**What I compare, and why.**

| property | why |
|---|---|
| surface type, radius, cone angle | a 14 mm shaft can't go in a 16 mm bore; a 40° belt doesn't sit in a 34° groove |
| material side (normal, convex/concave) | shaft and bore are the same surface; only the metal side differs |
| angles between faces | the selection is rigid, so its angles must reappear |
| signed offsets and axis distances | slot vs block of the same width, key length, groove spacing |
| contact area | faces must actually touch, not just be coplanar |
| volume (Boolean) | no passing through metal |
| achievable gaps (LP) | exact vs clearance vs interference, with the number |
| kinematics (contact null space) | which way it can still move: rigid, prismatic, revolute… |

Only placement-invariant quantities are compared before solving the pose, so
position and orientation in the assembly don't matter.

**Why not something else.** ICP or mesh registration needs a starting pose and
finds one fit, not all of them. Shape descriptors can't tell a slot from a
block. A learned model has no training data here, and wouldn't tell you
*why* something matched.

## What breaks

- **Same-size features really do fit.** A 20.4 mm channel also fits over any
  20 mm plate edge. The tool reports it; it can't know intent. (I made the
  test vice's plate 25 mm to avoid this.)
- **Kinematics only labels the joint.** It doesn't check that you can
  actually slide the part in.
- **Round-only selections.** With just a bore selected, spin around the axis
  is free, so I sample it every 30° and keep the first that doesn't collide.
  It's also the slow case: up to ~3 min.
- **Collision is only checked against the matched part**, not the rest of
  the assembly.
- **Free-form faces are skipped.** Planes, cylinders, cones, spheres and tori
  are handled (B-splines that are really one of these get converted), but a
  truly free-form face is ignored with a message.
- **Nominal sizes only.** A press fit drawn line-to-line shows as exact.
  STEP doesn't carry H7/g6.
- **Speed.** The lathe takes ~40 s to index and ~40 s per search, mostly
  Python-side point classification and Booleans.
- **Contact thresholds are heuristics** (20% of the smaller face, 10% of the
  selected one).

## With another week

1. Use the free motions from the kinematics to slide the part back out, with
   collision checks, and only keep fits you can actually assemble.
2. Cache the assembly index so a search takes seconds, not a minute.
3. Check collision against every nearby part, and flag "fits, but blocked by
   the cover".
4. Solve the spin exactly for round-only selections instead of sampling.
5. Match free-form faces too: compare them by sampled shape (curvature and
   point-to-surface distance after the pose is solved) instead of by type.
6. Group repeats ("3 × pinion socket") and rank by distance from where the
   part is now.

## Code

```
automate/step_io.py     STEP -> part instances, face ids
automate/surfaces.py    face -> plane/cylinder/cone/sphere/torus + numbers, sampling
automate/matcher.py     search, pose, gaps, contact, collision, fit
automate/kinematics.py  joint type from contacts
automate/render.py      PNG + GLB
automate/cli.py         command line
examples/               test assembly builder, run-everything script
tests/                  scenarios, invariance, units
```
