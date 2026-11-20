# Auto-mating in an assembly

Given a STEP assembly and a set of faces selected on one part, find **every**
place in the assembly where those faces fit or mate, say which part(s) each
match is on, and tell an exact fit from a sliding/clearance fit.

```
python -m automate match data/synthetic/chuck4.step --instance chuck_key --faces 6 7 8 9 -o results/chuck4
```

```
[1] EXACT, prismatic (1 DOF) on chuck4/jaw_screw_1
    selected [6] -> chuck4/jaw_screw_1 faces [4]: coincident (plane on plane); contact 74.7 mm2 (93%)
    ...
[4] EXACT, prismatic (1 DOF) on chuck4/jaw_screw_4
```

## Write-up in short

**What is matched on, and why**

| property | used as | why |
|---|---|---|
| surface kind and its numbers: radius, cone half-angle, torus radii | unary filter | a 14 mm shaft cannot mate with a 16 mm bore; a 40° belt never sits in a 34° groove |
| material side: outward normal, convex/concave | unary filter + relations | a shaft and a bore share the surface; only the side the metal is on differs |
| angles between normals / axes / cone openings | pairwise invariant | the selected faces are a rigid group; their angles must reappear in the partner |
| signed offsets between parallel planes, flat to axis, plane to centre | pairwise invariant | the sign tells a slot (+w) from a block (-w) of the same width |
| axis-to-axis, axis-to-point, point-to-point distances | pairwise invariant | fix patterns: key end-to-end length, groove flank apex spacing, hole spacing |
| bounding-box reach | pairwise prune | partner faces cannot be further apart than the selected faces |
| gaps (linear program over the free translation) | fit verdict | lowest/highest achievable gap per face gives EXACT, CLEARANCE (play) or INTERFERENCE (depth) |
| overlap area of the faces at the solved pose | verification | the faces must really touch, all at one position, not just lie on the same infinite surface |
| **volume**: Boolean common of the moved part and the matched part | verification | the part must not pass through metal (key from inside the pinion, long key in a short keyseat) |
| volume + area + face count | part recognition | the selected part's own copies in the assembly are not matched against themselves |
| **kinematics**: twist null space of the contact constraints | joint type | each contact forbids motion along its normal; what survives names the pair: rigid, prismatic, revolute, helical, cylindrical, planar, spherical |

Only placement-invariant quantities are compared; the pose is then solved,
so matches are found anywhere, in any orientation, all of them.

**What breaks:** same-section features genuinely fit (a 20.4 mm channel fits
any 20 mm plate edge). Kinematics only labels the joint; it does not check
that the part can be slid in along its free direction (an assembly path).
Round-only selections sample the free spin. Threads, gear teeth and
free-form faces are not matched. Collision is checked only against the matched
parts. Sizes are nominal, with no tolerance classes. Round-only selections take
up to ~3 min. Details below.

**With another week:** use the free motion from the kinematics to sweep the
part out along its free directions and keep only fits that can be assembled;
collision against every nearby part; a cached assembly index (match in
seconds); gears and threads as higher pairs; group repeats ("3 × pinion
socket") and rank by distance from the current pose. Details below.

## Install

Python 3.10+.

```
pip install -r requirements.txt
```

`cadquery-ocp` provides the OpenCascade kernel (STEP reading, B-rep queries,
Booleans). `build123d` is only needed to regenerate the synthetic test
assemblies; the generated STEP files are committed in `data/synthetic/`.

The example lathe assembly from the brief (22 MB, third-party model) is not in
the repository. Download `WM290V_RedrawStart.stp` from the brief, or the model
from <https://grabcad.com/library/lathe-wm290-1>, and put it at
`data/WM290V_RedrawStart.stp`.

## Run

```
# what is in the assembly, and the face ids of a part
python -m automate parts data/WM290V_RedrawStart.stp
python -m automate faces data/WM290V_RedrawStart.stp --instance "Key.1"

# selection given as a separate part file (as in the brief) ...
python -m automate extract data/WM290V_RedrawStart.stp --instance "Key.1" -o key.step
python -m automate faces key.step
python -m automate match data/WM290V_RedrawStart.stp --part key.step --faces 2 4 16 18 -o results/key

# ... or as a part instance already in the assembly
python -m automate match data/WM290V_RedrawStart.stp --instance "Key.1" --faces 2 4 16 18 -o results/key

# every test case, with renders
python examples/run_all.py

# tests
pytest
```

Face ids are 1-based indices in OpenCascade's `TopExp::MapShapes(part, FACE)`
order. They are the same for every instance of a part and for the part written
out on its own, so ids picked on the part file mean the same faces in the
assembly. When the part comes as its own file, its copies in the assembly are
recognised (face count, area, volume) and not matched against themselves.

`match -o DIR` writes:

| file | content |
|---|---|
| `report.txt` | readable list of matches |
| `matches.json` | per match: parts, fit, clearance, joint, face-pair list with matched face ids, gaps, contact area, the pose that puts the selected part there |
| `render.png` | overview and one close-up per match; blue = selected faces, red = faces they mate with, translucent blue = the selected faces placed at each match |
| `scene.glb` | the same scene in 3D (any glTF viewer) |

Options: `--clearance` (largest gap still a fit, default 0.5 mm),
`--clearance-rel` (or this fraction of the feature diameter, default 3%),
`--interference` (largest overlap still a fit, default 0.05 mm),
`--exact-tol` (play below this is EXACT, default 0.01 mm), `--no-collision`.

## Results

Every case below is in `results/<case>/` (`report.txt`, `matches.json`,
`render.png`, `scene.glb`), produced by `python examples/run_all.py`. The
synthetic assemblies, and the selections with what must be found, are in
`data/synthetic/` (built by `examples/make_test_assemblies.py`). `pytest`
checks every synthetic case, plus that moving the whole assembly by a rigid
motion changes nothing.

### Example lathe (WM290V, 65 part instances, ~8,200 faces)

| selection | found | fit | joint |
|---|---|---|---|
| chuck key `Key.1`, square drive faces 2 4 16 18 | the square socket of each of the **3 pinions** `Pinion M1.8 10T.1/.2/.3`, faces 4 6 8 12 | CLEARANCE 0.40 mm (8.2 mm socket, 7.8 mm key) | prismatic (key slides in) |
| taper-lock bush `1210 TL 20 PILOT BORE`, outer 4° taper faces 3 8 | `80 x 1 SPZ 1210 TL` pulley taper bore, faces 1 3 | EXACT | revolute |
| taper-lock bush `1610x38mm`, outer 4° taper faces 5 6 | `180 x 1 SPZ 1610 TL` pulley taper bore, faces 1 3 | EXACT | revolute |

The two bushes have the same 4° taper, but each finds only its own pulley:
the 1210 bush's cone, slid to the 1610 pulley's apex, lands where that bore
has no surface, so there is no overlap. The key search starts from 1,691
candidate planes per key face. It rejects, among others, the engraved
letters on the chuck label, whose 0.2 mm walls happen to be the right
distance apart.

![lathe chuck key](results/lathe_chuck_key/render.png)

### Synthetic assemblies (each with distractors that must not match)

| case | selection | found | fit | joint | rejected distractors |
|---|---|---|---|---|---|
| 4-jaw chuck | key square drive (4 faces) | **4** jaw-screw sockets | EXACT | prismatic | square boss (a block, not a socket), 9.5 mm socket (0.75 mm/side), round socket; faces mixed from opposite sockets on the same planes |
| keyed shaft | key: 2 sides, 2 round ends, bottom | the 32 mm keyseat | EXACT | rigid | 17 mm keyseat (end-to-end axis distance 24 vs 9 mm), hub keyway |
| keyed shaft | key: 2 sides only | 32 mm keyseat, hub keyway | EXACT | planar | 17 mm keyseat: right width, but the 32 mm key would pass through the shaft to sit in it |
| bench vice | jaw channel: ceiling + 2 sides | vice body rail; tight rail | **CLEARANCE 0.40** (0.2 per side); EXACT | prismatic | 19 mm rail (0.7 mm per side, outside the window) |
| pulley on motor shaft | D-bore: cylinder + flat | the motor's D-shaft | EXACT | prismatic | round shaft, D-shaft with flat 0.5 mm too high (interference), 16 mm shaft |
| idler on shaft | round 14 mm bore only | motor D-shaft, round shaft, high-flat D-shaft | EXACT | cylindrical | 16 mm shaft |
| V-belt | belt's 2 flank cones | the 60 mm 40° pulley groove | EXACT | revolute | 80 mm 40° pulley (flank apexes 14.6 mm further apart), 60 mm 34° SPZ pulley (angle) |
| ball joint | ball stud sphere | r10 socket; r10.2 socket | EXACT; **CLEARANCE 0.20** | spherical | r12 socket (2 mm gap) |
| press fit | Ø10.03 pin | two Ø10 holes; Ø10.5 hole | **INTERFERENCE 0.015**; CLEARANCE 0.235 | cylindrical | Ø12 hole |

That covers the brief's scenarios: a keyed shaft, a chuck and key (real and
synthetic), a bench vice, a pulley on a motor shaft, a pulley on a belt's
inner faces, and a taper bush. Every instance is found when there are
several (3 pinions, 4 sockets, 2 holes, 3 shafts). Exact, clearance and
interference fits are told apart, and no distractor is reported.

![4-jaw chuck](results/chuck4__key_square_drive_4_faces/render.png)
![vice](results/vice__jaw_channel_ceiling_2_sides/render.png)

## Approach

CAD mating modules (SOLIDWORKS SmartMates, mate references) work on surface
types and their relations: concentric, coincident, parallel, at a distance.
That is the vocabulary used here, but run in reverse. Instead of the user
dragging a face onto a partner, the selected face group is turned into its
*complement* and the whole assembly is searched for it. The complement is the
mould of the group: the same surfaces with the material on the other side.

The method is model-based object recognition (an interpretation tree with
pairwise geometric constraints, Grimson and Lozano-Pérez 1987). That is, at
heart, what "find every place this shape fits" is. Each candidate it proposes
is then checked as a physical placement. Every step works on exact B-rep
geometry read from STEP, not on meshes, so radii, axes and angles are exact.

### 1. Reduce every face to a few numbers (`surfaces.py`)

Each face becomes one of five analytic surfaces with its parameters:

| kind | numbers kept |
|---|---|
| plane | point, **outward** normal |
| cylinder | axis (point, direction), radius, convex/concave |
| cone | apex, opening direction, half-angle, convex/concave |
| sphere | centre, radius, convex/concave |
| torus | centre, axis, major and minor radius, convex/concave |

The outward normal is taken from the face orientation (a face stored
REVERSED has its normal flipped). Convexity is whether the outward normal
points away from the axis or centre: a shaft is convex (+1), a bore concave
(-1). B-spline faces that are really one of the five kinds are converted
(`GeomConvert_SurfToAnaSurf`). Anything else is "other" and not matched.

Faces of one part that lie on the same surface and share an edge are merged
into one *surface group*, for example a bore exported as two half-cylinders.
Two keyseats whose sides happen to lie on the same planes stay separate,
because they do not touch.

### 2. What may mate with what (unary filter)

A selected group can only mate with a group of the same kind whose material
is on the other side:

* cylinder / sphere: opposite convexity, and the radius difference (hole minus
  shaft) inside the fit window: from -0.05 mm (interference) to
  max(0.5 mm, 3 % of the diameter) (clearance)
* cone: opposite convexity, same half-angle (±0.5°). A 40° V-belt never sits
  in a 34° SPZ groove.
* torus: same major radius, minor radius inside the fit window
* plane: any plane. The relations below do the filtering.

### 3. The group must keep its shape (interpretation tree, `matcher.py`)

Matching faces one by one gives false positives: every 8 mm slot "matches" one
side of a key. The selected faces are a rigid group, so their mutual relations
are invariant under rigid motion and must reappear in the complement:

| relation | how it changes in the complement |
|---|---|
| angle between directions (normals, axes, cone openings) | normals flip, axes and cone openings do not; the expected dot product follows |
| signed offset between parallel planes, `n1·(p2-p1)` | changes sign: a 7.8 mm block (-7.8) needs a slot (+7.8...+8.8), never another block |
| signed distance of an axis or point from a plane (D-shaft flat, sphere centre) | changes sign |
| distance between axes (parallel gap or skew common perpendicular), axis to point, point to point | unchanged |
| bounding-box reach: two partners cannot be further apart than the selected faces' farthest points | lower bound ≤ upper bound |

Each tolerance is the sum of the two faces' fit windows. Cone apexes move by
gap / sin(half-angle), so the cone tolerance is widened by that factor.

The groups are assigned one at a time, most selective first. The compatible
candidate pairs for every two selected groups are computed up front with
vectorised numpy, so the search itself is just set intersections. **Every**
complete assignment is kept, which is how all instances are found. On the
lathe this cuts 1,691 candidate planes per key face down to 3,672 consistent
4-face assignments in about 3 s. Symmetric assignments of the same partner
faces (the square key fits its socket 4 ways) are verified once.

### 4. Put the part there (pose)

* **Rotation:** plane normals must land on the partner's normal reversed, cone
  openings on the partner's opening, cylinder and torus axes on the
  partner's axis with either sign (both are tried). Best fit is Kabsch (SVD).
  If every direction is parallel, the spin about that axis is a real freedom
  of the joint and is sampled.
* **Translation:** cylinders, tori and cones must be coaxial and spheres
  concentric (linear equalities, least squares). Every plane pair and cone
  pair has a gap that is linear in the translation:
  `gap = m·(R p + t - q)` for planes, `±sin(α)·d·(R apex + t - apex')` for cones.
  A linear program (`scipy` HiGHS) finds a translation with every gap in
  [-0.05, window] and seats the part with the smallest total gap.

### 5. Check it really sits there

* **One common position:** a mate can leave a slide free (the key can slide
  in its socket). Along every free direction each face pair touches only over
  a range of positions, and the ranges must intersect. The 4 sockets of a
  4-jaw chuck share the same infinite planes, but the ranges of opposite
  sockets never overlap, so faces from two sockets are never mixed.
* **Real overlap:** faces are tessellated and sampled by area. Samples of
  each selected face (moved by the pose) are projected into the partner face's
  (u, v) domain and classified inside/outside its boundary, and the other way
  round. Faces on the same infinite plane but elsewhere do not count. Each
  pair must overlap ≥ 20 % of the smaller face and ≥ 10 % of the selected
  face. The second rule stops a key matching 0.2 mm-high engraved letters.
* **No passing through metal:** the whole selected part is moved to the
  pose and Boolean-intersected with the matched part(s). The common volume
  must be about zero (contact area × interference depth for an interference
  fit). This is what rejects a key placed from *inside* the pinion, and a
  32 mm key in a 17 mm keyseat.

### 6. Classify

* **Fit.** For every plane or cone gap, the LP is solved for its lowest and
  highest value with no face overlapping. The difference is the *play*: how
  far the part can move between its two extremes. Radial gaps of cylinders,
  spheres and tori are fixed by the radii.
  * **EXACT:** all play and radial gaps ≤ 0.01 mm (faces coincide)
  * **CLEARANCE:** play or radial gap > 0.01 mm (the reported value)
  * **INTERFERENCE:** the faces cannot all clear; the forced overlap depth is reported

  A face with nothing opposite it (a jaw resting on a rail) has no play limit:
  it can always be pushed into contact.
* **Joint.** A contact at point p with normal n forbids motion along n, so
  each contact sample gives one linear equation `(p×n)·ω + n·v = 0` on the
  twist (ω, v). The null space of the stacked equations is the set of
  motions that survive. Its size is the degrees of freedom, and its shape
  names the lower pair: rigid, prismatic, revolute, helical, cylindrical,
  planar, spherical.

### Why this approach

* **Any face selection, not hard-coded shapes.** Nothing knows what a key
  or a hole is. A selection is a set of typed surfaces plus their relations.
* **Placement-invariant.** Only invariants are compared, and the pose is
  solved, so a match anywhere, in any orientation, is found. `tests/test_invariance.py`
  moves the whole assembly by an arbitrary rigid motion and gets identical results.
* **All instances.** The tree keeps every consistent assignment; nothing
  stops at the first or the best.
* **Exact vs clearance** comes from the actual achievable gaps (an LP), not
  from a single distance threshold.
* **No false positives** comes from layering cheap invariant checks with the
  physical checks (overlap, one common position, no pass-through).

## What breaks

* **Same-section features really do fit.** A 20.4 mm channel also fits over
  any 20 mm plate edge, and the matcher reports it, because it cannot know
  intent. (The synthetic vice's base and fixed jaw were made 25 and 30 mm
  thick so the test does not hit this by accident.) A ranking by how close
  the match sits to the selected part's current position would help.
* **Free spin is sampled when everything is coaxial.** If only round faces are
  selected (a bore alone), the faces look the same at any spin about the axis
  and only the rest of the part (collision) can tell. The spin is tried every
  30° and the first that clears is kept, so a D-bore selected as its cylinder
  alone onto a D-shaft whose flat is at an odd angle could be missed. Select
  the flat too, as you would in CAD. Parallel offset axes (a two-pin pattern)
  fix the spin exactly.
* **Higher pairs are not handled.** Gear teeth, cams and threads touch along a
  line or a point, not over a surface. Thread flanks are B-splines in most
  exports and are skipped. Free-form faces that are not secretly analytic are
  ignored with a message.
* **Whole-part collision only against the matched parts.** A placement that
  clears the matched part but runs through a third part is still reported.
  Checking against everything nearby is easy but slow on big assemblies.
* **Nominal geometry only.** Fits are read from the modelled sizes. A press fit
  drawn line-to-line shows as EXACT, as in the CAD model. Tolerance classes
  (H7/g6) are not in a STEP AP203/214 file.
* **Speed.** The lathe (65 parts, ~8,200 faces) takes ~40 s to index and
  ~40 s to match the key. Selections made only of round faces are the
  slowest (spin sampling with Boolean checks, up to ~3 min on the press-fit
  test). Most time is Python-side point classification and the Boolean
  intersections.
* **Contact thresholds are heuristics** (20 % of the smaller face, 10 % of the
  selected face). A very long shaft selected against a very short bore could
  fall under 10 %.

## With another week

1. Assembly path from the kinematics: the joint's free motions (the
   null-space twists) say how the part can move once seated. Sweep the part
   back out along them with collision checks, and report a fit as
   *assemblable* only if some free motion takes it clear of the assembly.
   Today the kinematics only labels the joint.
2. Cache the assembly index (face descriptions, groups, samples) to disk;
   index once, match many times in seconds.
3. Collision with *every* part near the pose, using a BVH over part bounding
   boxes, and report blocked fits separately ("fits, but the cover is in the way").
4. Exact spin for coaxial selections: solve the spin from the nearest
   non-symmetric feature of the selected part instead of sampling.
5. Higher pairs: gears (pitch-circle and module match on coaxial tooth flank
   patterns), threads (helix pitch and diameter from the B-spline flanks).
6. Rank and group results: same-part repeats (the 3 pinions) collapsed into
   "3 × pinion socket", sorted by contact area and distance from the current pose.
7. An interactive viewer: click faces in the browser, see matches light up,
   using the GLB that is already written.
8. Read PMI/AP242 tolerances where present, to report H7/g6-style fits
   instead of drawn gaps.

The alternatives were weaker. Point-cloud or mesh registration (ICP)
needs a start pose and finds one local fit, not all instances. Global shape
descriptors cannot tell a slot from a block. A learned matcher would need
training data that does not exist and gives no reason for its answer.
