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

```bash
pip install -r requirements.txt

# Run the test suite (13 tests)
pytest

# Run the example assemblies and regenerate the results
python examples/run_all.py
```

The project uses OpenCascade through `cadquery-ocp` for CAD geometry operations, along with NumPy, SciPy, Matplotlib and Trimesh.

The lathe STEP file used in the assignment is not included in the repository because it is a 22 MB third-party file. To run the lathe examples, download `WM290V_RedrawStart.stp` from [GrabCAD](https://grabcad.com/library/lathe-wm290-1) and place it in the `data/` directory. `run_all.py` skips the lathe examples if this file is missing; the test suite does not need it.

`build123d` is only required if you want to regenerate the synthetic test assemblies. Their STEP files are already included in the repository.

## Usage

```bash
# List the components in an assembly
python -m automate parts ASSEMBLY.stp

# Inspect the faces of a particular component
python -m automate faces ASSEMBLY.stp --instance "Key.1"

# Inspect a standalone STEP part
python -m automate faces PART.stp

# Extract a component from an assembly into a separate STEP file
python -m automate extract ASSEMBLY.stp --instance "Key.1" -o key.step

# Find matching locations using a separate part file
python -m automate match ASSEMBLY.stp --part key.step --faces 2 4 16 18 -o out/

# Find matching locations using a component already in the assembly
python -m automate match ASSEMBLY.stp --instance "Key.1" --faces 2 4 16 18 -o out/
```

Face IDs start at 1 and follow OpenCascade's `TopExp::MapShapes(FACE)` ordering. This keeps the face references consistent between a standalone part and its copies in the assembly. The source component itself is excluded from the search.

The `-o` option specifies the output directory. The tool writes four files:

- `report.txt` – readable summary of the matches.
- `matches.json` – matched face IDs, fit classification, gaps, joint information and calculated pose.
- `render.png` – image showing the selected faces and their matching locations.
- `scene.glb` – 3D scene that can be opened in a compatible viewer.

The fit thresholds can be adjusted using `--clearance`, `--interference` and `--exact-tol`. By default, the clearance threshold is 0.5 mm or 3% of the relevant diameter, the interference threshold is 0.05 mm, and the exact-fit tolerance is 0.01 mm.

## Demo walkthrough

Run these in order from the repository root (Windows PowerShell). The lathe
searches take 1–4 minutes each, so those steps open the saved results in
`results/`. The synthetic searches take a few seconds and run live.

### 0. Environment and tests

```powershell
.\.venv\Scripts\Activate.ps1
pytest            # 13 passed (about 6 minutes)
```

### 1. Real lathe: chuck key → 3 pinion sockets

The lathe assembly has 65 component instances and about 8,200 faces.

```powershell
type results\lathe_chuck_key\report.txt
start results\lathe_chuck_key\render.png
```

To run it live (about 4 minutes):

```powershell
python -m automate match data\WM290V_RedrawStart.stp --instance "Key.1" --faces 2 4 16 18 -o results\live_lathe_key
```

| | Selected: chuck key `Key.1` | Matched: `Pinion M1.8 10T.1/.2/.3` |
|---|---|---|
| Faces | 2, 4, 16, 18 (square drive) | 4, 6, 8, 12 on each pinion |
| Size | 7.8 mm across flats | 8.2 mm socket |
| Feature relationships | 2 pairs of opposite planes (normals at 180°), pairs at 90° to each other, 7.8 mm apart, material inside (a key) | Same angles, walls facing inward (a socket), 8.2 mm apart |
| Result | 3 matches, CLEARANCE 0.40 mm, prismatic (1 DOF), 77% contact per face | |

All three pinion sockets are found. Engraved lettering on the chuck label has
walls at about the right spacing, but all four faces can't fit there at the same
position, so it is rejected.

### 2. Real lathe: two taper-lock bushes → two different pulleys

```powershell
type results\lathe_taper_bush_1210\report.txt
start results\lathe_taper_bush_1210\render.png
type results\lathe_taper_bush_1610\report.txt
start results\lathe_taper_bush_1610\render.png
```

| Bush (selected faces) | Bush outer taper | Matched pulley taper bore | Result |
|---|---|---|---|
| 1210 TL 20 (faces 3, 8) | cone, 4° half-angle, Ø44.04–47.40 mm, 24.0 mm long | 80 x 1 SPZ 1210 TL, faces 1, 3: Ø44.19–47.40 mm, 22.9 mm long | EXACT, revolute (1 DOF), 3,073.6 mm² contact (100%) |
| 1610 x 38 (faces 5, 6) | cone, 4° half-angle, Ø53.60–56.82 mm, 23.0 mm long | 180 x 1 SPZ 1610 TL, faces 1, 3: Ø53.73–56.90 mm, 22.6 mm long | EXACT, revolute (1 DOF), 4,398.5 mm² contact (100%) |

The relationships checked:

- **Same surface type and opposite material:** convex cone on the bush, concave cone in the pulley.
- **Same half-angle (4°, within 0.5°):** both bushes pass this check against both pulleys, because both are standard taper-lock tapers.
- **Coaxial, and the diameter ranges must overlap:** the two halves of each taper (faces 3 and 8, faces 5 and 6) lie on one cone, so they are merged and must sit on one common axis. The 1210 taper (Ø44–47.4) only reaches Ø53.7–56.9 of the 1610 pulley if it moves about 45 mm along the axis, outside the bore. At that position there is no contact area, so it is rejected. The same happens the other way round, so each bush finds only its own pulley.
- **No overlap with the pulley:** checked with a Boolean intersection.

### 3. Synthetic 4-jaw chuck: one key → all 4 sockets (live, about 8 s)

The synthetic assemblies test cases where the expected answer is known,
including look-alike candidates that must be rejected.

```powershell
python -m automate match data\synthetic\chuck4.step --instance "chuck4/chuck_key" --faces 6 7 8 9 -o results\live_chuck
type results\live_chuck\report.txt
start results\live_chuck\render.png
```

| | Selected: `chuck_key` faces 6–9 | Matched |
|---|---|---|
| Size | 8 mm square drive | 8 mm square socket in `jaw_screw_1/2/3/4`, faces 4–7 |
| Feature relationships | 4 planes, opposite normals at 180°, neighbours at 90°, 8 mm apart | Same, walls facing inward |
| Result | 4 matches, EXACT, prismatic (1 DOF), 93% contact | |
| Rejected | `square_boss` 8 mm (a block, material on the wrong side), `loose_square_socket` 9.5 mm (gap 1.5 mm is above the 0.5 mm limit), `round_socket` (cylinder, not planes) | |

### 4. Synthetic bench vice: exact fit vs sliding fit (live, about 5 s)

```powershell
python -m automate match data\synthetic\vice.step --instance "vice/sliding_jaw" --faces 5 6 7 -o results\live_vice
type results\live_vice\report.txt
start results\live_vice\render.png
```

| | Selected: `sliding_jaw` faces 5, 6, 7 | `tight_rail` | `vice_body` |
|---|---|---|---|
| Size | channel 20.4 mm wide (two sides) + ceiling | rail 20.4 mm wide | rail 20.0 mm wide |
| Feature relationships | 2 parallel side planes facing each other 20.4 mm apart, ceiling at 90° to both | sides 8, 10 and top 11 | sides 9, 11 and top 12 |
| Fit | | EXACT, faces coincide, 100% contact | CLEARANCE 0.40 mm: each side gap 0.000–0.400 mm, faces stay parallel and never need to touch |
| Joint | | prismatic (1 DOF): slides along the rail | prismatic (1 DOF): slides along the rail |
| Rejected | `narrow_rail` 19.0 mm (gap 1.4 mm is above the 0.5 mm limit) | | |

The same three faces give an exact fit on one rail and a sliding clearance fit
on the other. The fit comes from the linear-programming gap ranges, and the
sliding direction comes from the null space of the contact constraints.

### 5. Other fit types (saved results)

```powershell
type results\press_fit__pin_cylinder\report.txt     # Ø10.03 pin: INTERFERENCE 0.015 mm in 2 × Ø10 holes, CLEARANCE 0.235 mm in Ø10.5
type results\ball_joint__ball\report.txt            # R10 ball: EXACT in R10, CLEARANCE 0.20 mm in R10.2, R12 rejected
type results\vbelt__belt_flanks_2_cones\report.txt  # 40° belt flanks: 40° groove only, 34° SPZ groove rejected
type results\pulley_shaft__d_bore_cylinder_flat\report.txt  # D-bore: motor D-shaft only
```

### 6. 3D view

Open any `results\<case>\scene.glb` in a glTF viewer, for example by dragging it
into https://gltf-viewer.donmccurdy.com.

## Results

### Lathe assembly (65 component instances, approximately 8,200 faces)

| Selected faces | Matching location | Fit | Joint |
|---|---|---|---|
| Chuck key – 4 square-drive faces | Socket in all 3 pinions | Clearance: 0.40 mm (8.2 mm socket, 7.8 mm key) | Prismatic |
| 1210 taper-lock bush – outer taper | 80 mm pulley taper bore | Exact | Revolute |
| 1610 taper-lock bush – outer taper | 180 mm pulley taper bore | Exact | Revolute |

Both taper-lock bushes have the same 4° taper, but the search finds the corresponding pulley for each one.

The chuck key example also produced an interesting false candidate: some engraved lettering on the chuck label had walls at roughly the right spacing. The full face-group matching rejected it.

### Synthetic assemblies

I created the synthetic assemblies using `examples/make_test_assemblies.py`. Each scenario includes other geometrically similar features to check whether the matcher can distinguish the intended location from potential false matches.

| Case | Selected faces | Matches found | Fit | Joint | Rejected candidates |
|---|---|---|---|---|---|
| 4-jaw chuck | Key square drive | 4 sockets | Exact | Prismatic | Square boss, 9.5 mm socket, round hole |
| Keyed shaft | Key sides, ends and bottom | 32 mm keyseat | Exact | Rigid | 17 mm keyseat, hub |
| Keyed shaft | Key sides only | Keyseat, hub keyway | Exact | Planar | 17 mm keyseat (the key would pass through the shaft) |
| Bench vice | Jaw channel (3 faces) | Vice rail, tight rail | Clearance 0.40 mm; exact | Prismatic | 19 mm rail |
| Pulley + motor | D-bore (cylinder + flat) | Motor D-shaft | Exact | Prismatic | Round shaft, incorrectly positioned flat, 16 mm shaft |
| Idler | Round 14 mm bore | 3 × 14 mm shafts | Exact | Cylindrical | 16 mm shaft |
| V-belt | 2 belt flanks | 40° groove | Exact | Revolute | Larger 40° pulley, 34° SPZ pulley |
| Ball joint | Ball | R10 and R10.2 sockets | Exact; clearance 0.20 mm | Spherical | R12 socket |
| Press fit | Ø10.03 mm pin | 2 × Ø10 mm holes; Ø10.5 mm hole | Interference 0.015 mm; clearance 0.235 mm | Cylindrical | Ø12 mm hole |

The output files for each case are in `results/<case>/`.

The test suite covers the 9 synthetic scenarios, an invariance test that checks whether moving the entire assembly by a rigid transformation changes the result, and 3 unit tests covering face types, normals and joint classification.

The synthetic assemblies were generated specifically for these tests, so they let me check the expected matches and rejected candidates. The lathe is the only third-party assembly I've tested so far.

## How it works

I approached this as a CAD mate-finding problem. Normally, a user selects two components and defines how their faces should align. Here, I work backwards: I start with a group of faces on one component and search the assembly for other groups of faces that could form the same mating arrangement.

### 1. Extract the face geometry

I use OpenCascade to inspect the faces of each component. For every face, I identify its surface type (plane, cylinder, cone, sphere or torus) and extract the relevant geometric properties, such as its normal, axis, radius and cone angle.

I also record the material orientation of the surface. This helps distinguish complementary geometry, such as a convex shaft and a concave bore.

Some STEP files split a single cylindrical surface into multiple faces, so I also handle split faces. B-spline surfaces that represent standard analytic geometry are converted where possible.

### 2. Narrow down the candidates

Before trying to match complete face groups, I filter the possible candidates using surface type, dimensions and orientation.

For example, a cylindrical shaft should match a cylindrical bore of a similar radius, with the material on the opposite side. Similarly, two conical faces should have compatible cone angles.

This removes many unlikely candidates before the more expensive matching stage.

### 3. Match the selected faces as a group

Matching each face independently creates too many false positives. For example, one side of a key could match several unrelated slots.

To avoid this, I compare the relationships between the selected faces, including their relative angles, signed offsets and distances between axes. These relationships should also exist between the candidate faces.

I use an interpretation-tree search to build and check possible face assignments. This allows the search to find multiple valid locations instead of stopping at the first match.

The search is limited to 20,000 assignments. If that limit is reached, the tool reports that the search may be incomplete. Results are also limited to the supported surface types and configured tolerances.

### 4. Calculate the matching position

Once a candidate face group is found, I calculate the rigid transformation needed to align the selected component with it.

I use the Kabsch algorithm to estimate the rotation from corresponding geometric directions. I then solve for the translation using constraints such as coaxial and concentric alignment.

For planar and conical contacts, I use linear programming (LP) to find positions where the face gaps remain within the configured fit limits.

### 5. Verify the match

A geometrically similar surface is not necessarily a valid match, so I run additional checks:

- **Surface contact:** Check that the faces overlap within their actual boundaries, using sampled points rather than relying only on infinite surface alignment.
- **Consistent placement:** Check that all selected faces can match at the same component position. This prevents faces from different sockets being combined into one result.
- **Material interference:** Use a Boolean intersection to check whether the moved component overlaps the matched component.

The collision check helps reject cases such as a key passing through the material of a pinion or a key that is too long for its keyseat.

Each result also records whether the Boolean check succeeded. If the Boolean operation fails, the result is marked as geometry-only rather than being treated as collision-verified. Currently, collision checking is limited to the matched component, not the entire assembly.

### 6. Determine the fit and joint type

After finding and checking a match, I calculate two things.

**Fit classification**

I use linear programming to estimate the minimum and maximum gap possible for each contact while satisfying the other geometric constraints and avoiding overlap.

- **Exact:** The gap is approximately zero.
- **Clearance:** There is a positive gap between the mating surfaces.
- **Interference:** The geometry requires overlap within the configured fit model.

These values describe the gap at individual contacts. They should not be interpreted as the total movement or mechanical play of the component in every direction. The maximum and minimum gaps at different contacts may not be achievable simultaneously.

**Joint classification**

I use the contact normals and contact positions to build a set of motion constraints. A null-space calculation then identifies the small rigid-body motions that remain possible.

Based on the remaining degrees of freedom, the tool assigns a joint type such as rigid, prismatic, revolute, cylindrical or spherical.

This is a local kinematic classification based on the sampled contacts. It does not yet simulate the complete movement or insertion path of the component.

### Geometry used during matching

| Property | Why it matters |
|---|---|
| Surface type and dimensions | Filters candidates with incompatible geometry, such as a 14 mm shaft and a 16 mm bore |
| Material orientation | Distinguishes complementary surfaces, such as a shaft and a bore |
| Relative angles | Checks whether the selected faces maintain the same orientation as a group |
| Signed offsets and axis distances | Helps distinguish slots from blocks and checks feature spacing |
| Contact area | Confirms that surfaces actually meet within their boundaries |
| Boolean intersection | Checks for material overlap |
| Achievable gaps | Helps classify exact, clearance and interference fits |
| Contact constraints | Determines the remaining degrees of freedom |

The initial matching stage uses geometric relationships that do not depend on the component's global position or orientation. The actual position is calculated later when solving the candidate match.

### Why I chose this approach

I considered approaches such as ICP and mesh registration, but they are not a good fit for this particular problem. They generally need an initial alignment and are more suited to finding a registration between two shapes than searching an entire assembly for multiple possible mating locations.

Shape descriptors can help identify similar geometry, but they don't necessarily capture whether a group of faces forms a valid mechanical fit.

A learned model was also not my first choice here. I didn't have a sufficiently large labelled dataset of mating and non-mating face groups, and I wanted the result to be explainable through geometric constraints rather than just a similarity score.

For this problem, working directly with the CAD geometry and solving the constraints gave me a more interpretable approach.

## Current limitations

There are still cases where the geometric match does not necessarily represent a usable mechanical assembly.

- **Geometrically valid but unintended matches:** Two features with compatible dimensions can match even if they were not designed to work together. For example, a 20 mm plate edge can fit inside a 20.4 mm channel. The tool cannot infer design intent from geometry alone.
- **No insertion-path validation:** The joint classification describes the remaining local degrees of freedom. It does not verify whether the component can physically slide into position.
- **Round-only selections are slower:** When only a cylindrical face is selected, rotation around its axis is unconstrained. I currently sample this rotation in 30° increments and retain the first non-colliding candidate. This is the slowest case and can take up to approximately 3 minutes.
- **Collision checking is limited:** The Boolean check is performed against the matched component, not every other component in the assembly.
- **Free-form geometry is not supported:** Standard analytic surfaces are handled, including B-splines that can be converted to them. Truly free-form B-spline faces are skipped with a message.
- **Nominal dimensions only:** The tool works with the geometry stored in the STEP file. It does not interpret manufacturing tolerance classes such as H7/g6. A nominal line-to-line fit may therefore be classified as exact.
- **Performance:** The lathe example takes approximately 40 seconds to index and another 40 seconds per search in the reported run. Much of the time is spent in Python-side point classification and Boolean operations.
- **Contact thresholds are heuristic:** The current checks use thresholds of 20% of the smaller face area and 10% of the selected face area.

## What I would work on next

Given another week, these would be my priorities:

1. **Check the insertion path:** Use the remaining degrees of freedom to move the component into position and check for collisions along the way.
2. **Cache the assembly geometry:** Build the face index once and reuse it across searches instead of repeating the indexing work.
3. **Check the whole assembly:** Include nearby components in collision checking and identify cases where a component fits its target but is blocked by another part.
4. **Improve round-only matching:** Solve the remaining rotational freedom more directly instead of relying on fixed 30° increments.
5. **Support free-form surfaces:** Add shape-based comparison using curvature and point-to-surface distances for faces that cannot be represented as standard analytic surfaces.
6. **Improve result presentation:** Group repeated matches, such as three identical pinion sockets, and rank locations by factors such as their distance from the component's current position.

## Code structure

```text
automate/
    step_io.py       STEP import and component extraction
    surfaces.py      Surface identification, geometry and sampling
    matcher.py       Candidate search, pose solving, fit and collision checks
    kinematics.py    Joint classification from contact constraints
    render.py        PNG and GLB output
    cli.py           Command-line interface

examples/
    make_test_assemblies.py
    run_all.py

tests/
    test_scenarios.py
    test_invariance.py
    test_units.py
```
