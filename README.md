# Fiducial-Framed Datum Mirror for Camera-Agnostic Fingertip and Fixture Re-Registration

> **Note:** This README is an ultra-condensed summary of the research reports published by Unpatentable.org. To view the full innovation documentation and explore the complete research, use the links at the bottom of this document.

**Domain:** [Manufacturing & Robotics](https://unpatentable.org/innovation/?domain=manufacturing-robotics)
**Subdomain:** [Robotic Manipulation](https://unpatentable.org/innovation/?domain=manufacturing-robotics&subdomain=robotic-manipulation)

---

### Why We Invented This Technology
After a minor crash, a gripper swap, a replaced fingertip or a nudged fixture, a robot arm's taught positions end up off by a millimetre or two. A technician then has to jog the arm point by point with the teach pendant and 'touch up' each position by eye. This affects operators and maintenance staff on the roughly 4+ million industrial robots and fast-growing cobot fleet worldwide, and it hits small shops hardest because they have no metrology gear or robot specialist. Each event typically costs 10-60 minutes of stopped production, by my estimate, and unnoticed drift causes dropped parts, mis-insertions and scrap. If nothing changes, this hidden re-teaching tax keeps making automation fragile and expensive for the small manufacturers who most need it.

### The Innovation
## Abstract
A coin-cheap passive coupon, a first-surface mirror with fiducials marked in the same plane, is fixed to each fixture. Any uncalibrated camera that sees the coupon also sees the gripper's fingertips twice: directly and reflected. Because every point and its reflection straddle the mirror plane symmetrically, a plane homography plus a harmonic-mean construction gives each fingertip's metric position in the fixture's own frame. No camera intrinsics, hand-eye calibration, finger model or finger markers are needed. Pick points are stored as annotations on the coupon's coordinate "canvas", so a roughly 20-second automatic routine (estimate) replaces manual re-teaching after a bump, finger swap or fixture shift.

## Background & Prior Work
Fixture shift is handled today by wrist-camera fiducials (e.g., Techman TM Landmark), which need a calibrated, rigidly mounted camera and never observe the fingertips. Tool shift is handled by light-barrier or camera TCP stations (ABB BullsEye, Leoni advintec TCP), designed for rotationally symmetric tools and referenced to the station, not the fixture.

Mirrors have been used in robot calibration. ["The narcissistic robot"](https://www.researchgate.net/publication/221145633_The_narcissistic_robot_Robot_calibration_using_a_mirror) solves hand-eye and hand-tool calibration with an eye-in-hand camera and a mirror. A [single-camera, flat-mirror positioning paper](https://www.tandfonline.com/doi/pdf/10.1080/15599610802301243) servoes an end-effector landmark and its reflection using an online-estimated image Jacobian. In both, as far as the search summaries show, the mirror is an auxiliary reference. Here the mirror is the fixture datum, and the measurement is metric, marker-free and independent of the camera.

## Competitive Landscape & Strategic Edge
Vision vendors (Cognex, Keyence, Pickit, Robotiq, Techman) sell calibrated cameras, and their accuracy depends on calibration persistence. That calibration is exactly what a collision destroys. Calibration-station vendors measure the tool but not the workpiece. The blind spot is that everyone calibrates the instrument, when the two things that matter (fingertips and fixture) could be measured directly against each other in one image.

Museum digitisation solved the analogous problem long ago. Imaging guidelines such as FADGI require a metric and colour target inside every frame, so no capture device needs to be trusted. Display mirrors under objects reveal hidden undersides. A datum mirror with in-plane fiducials brings both habits to the fixture, and all cost and fragility leave the camera.

## Core Concept
**Coupon.** A flat plate of 80 × 80 mm with a 60 × 60 mm specular window and a 10 mm border of AprilTag/ChArUco fiducials lying in the reflecting plane. Two existing manufacturing routes:
- Lapped, mirror-polished stainless steel with laser-annealed dark fiducials.
- Chrome-on-glass, where the chrome is the mirror and the etched pattern is the fiducial.

It must be first-surface, because second-surface mirrors create ghost offsets. It is dowelled or bonded anywhere on the fixture or pallet, and its location need not be known. Tag IDs encode a coupon identifier.

**Camera.** Any ≥2 MP camera viewing the coupon obliquely (30–60° from the mirror normal), on a magnetic gooseneck, a cell post, or the wrist. In the primary embodiment it only needs to stay still for the seconds of one routine. It may be bumped or replaced between routines.

**Geometry (central mechanism).** Detect the fiducials and compute homography H from image to coupon plane, with a radial-distortion term fitted from ≥24 corners. For a fingertip point P at height h above the mirror with foot point f, map its direct image p and reflected image p′ through H to get plane points a = H(p) and b = H(p′). Let c be the foot of the camera centre and H_c its height. By similar triangles:

- a = c + (f − c)·H_c/(H_c − h)
- b = c + (f − c)·H_c/(H_c + h)

So a, b, f and c are collinear, and all lines a_i b_i intersect at c (the mirror-normal vanishing point). Hence c is found from ≥2 point pairs with no intrinsics. With r_a = |a − c| and r_b = |b − c|:

- **Foot point:** f = c + û·2 r_a r_b/(r_a + r_b), a harmonic mean, where û is the unit vector from c toward a.
- **Height ratio:** ρ = h/H_c = (r_a − r_b)/(r_a + r_b).
- **Scale:** one known robot translation d fixes H_c = √(|d|² − |Δf|²)/|Δρ|.

Each tracked point thus yields metric (x, y, z) in coupon coordinates. As h → 0, a and b converge on f. The point "kisses" its reflection, so the errors that scale with height (H_c, mirror slope, the distortion difference between a and b) fall to zero at the datum plane. Contact height can be extrapolated from ρ versus commanded z without touching.

**Marker-free correspondence.** The fingers are unknown and unmarked. The robot steps 5 mm along its approach axis. Frame differencing isolates moving pixels. In plane coordinates the direct silhouette and its reflection move in opposite directions along lines through c, and that opposed flow labels them. Corresponding points are:
- Epipolar tangencies: lines through c's image tangent to both silhouettes touch the same physical point.
- The nearest-approach "kiss" points at each fingertip end.
- Edge corners on the camera-facing finger face, visible in both views.

**VISIT routine (about 10–20 s, estimate).**
1. Move to the stored hover pose, with tips about 15 mm above the window.
2. Capture at three heights (15, 10, 5 mm) and after two lateral ±5 mm steps.
3. Open and close the gripper by about 5 mm at one pose.
4. Compute 3D tip points m_jk in coupon coordinates for every pose k.
5. Fit the coupon rotation R_T by Kabsch/SVD between commanded base-frame steps and measured coupon-frame displacements (Δm = R_Tᵀ Δd).
6. Take the closing axis from the open/close displacement of the tip points. Define the grasp point g as the midpoint between the two fingers' tip features, at tip-end height.
7. Verify by hovering the tips 1 mm above an etched crosshair. Accept if the residual is under tolerance (e.g., 0.1 mm), otherwise repeat or flag.

**Annotation storage.** At first teach, VISIT runs once at flange pose F₀, giving R_T and g₀. Each taught flange pose F_P is converted to a coupon-frame annotation: grasp position g_P = g₀ + R_Tᵀ(t_P − t₀) and relative orientation R_Tᵀ R_P. It is stored in a W3C Web-Annotation/IIIF-style manifest keyed by coupon ID, so the fixture carries its own catalogue record as a museum object does.

After any disturbance, VISIT returns R_T′ and g₀′ at F₀′. Targets regenerate as R_P′ = R_T′(R_Tᵀ R_P) and t_P′ = t₀′ + R_T′(g_P − g₀′). This composite is exact to first order whenever picks use the calibration orientation relative to the coupon, because the measured quantity is the fingertip-to-fixture relation itself. Bent fingers, flange slip and fixture shift are never separated and so cannot be mis-attributed. Each additional pick orientation class (e.g., yaw 90°) gets its own VISIT.

**Optional embodiments.**
- A ±45° yaw sweep with circle fitting recovers the full flange-to-tip transform for arbitrary orientations. Risk: noise is amplified about 3.4× (1/(1 − cos 45°)), and silhouette features on rounded fingers slide.
- A wrist-mounted camera, where each image solves c from its own point pairs.
- A second, vertical mirror face for measuring the inner jaw faces.
- Every VISIT is logged as a "condition report", giving drift trends for finger wear.

## Physics & Logical Feasibility
The method uses only planar specular reflection and projective geometry. The virtual image lies at equal distance behind the mirror, and a plane-to-plane homography is exact for a pinhole camera after distortion correction.

Resolution (estimate): an 80 mm coupon spanning 800 px gives 0.1 mm/px. Sub-pixel edge localisation of about 0.2 px gives about 0.02 mm in a and b. At 45° viewing, the separation |a − b| ≈ 2h, so height sensitivity is about twice the in-plane sensitivity. A realistic total of 0.05–0.15 mm is expected, to be validated experimentally.

A mirror slope error ε displaces the reflection by about 2εh: 0.04 mm at 1 mrad and h = 20 mm, vanishing toward contact.

Assumptions:
- Fiducials are coplanar with the reflecting surface.
- The camera is stationary during one routine (primary embodiment).
- The robot's incremental moves of 5–10 mm are accurate, which holds to robot repeatability over short steps.
- Both the tip and its reflection are in view.

## Implementation Readiness & Key Constraints
Everything is off-the-shelf: polished or lapped stainless, or chrome-on-glass targets; laser marking; USB or industrial cameras; AprilTag/ChArUco detection and homography in OpenCV; robot APIs (URScript, RAPID, KRL, ROS 2).

Roadmap (estimates):
- Months 0–3: prototype on a cobot and benchmark against a dial-indicator or laser-tracker reference.
- Months 3–9: harden segmentation under factory lighting, write controller plug-ins, define the manifest schema.
- Months 9–18: pilot on multi-fixture cells and pallets.

Constraints:
- The mirror must be kept clean. Use a hinged or sliding cover, vertical mounting, or an air wipe.
- Capture range is limited to the window, about ±20 mm, with a coarse search beyond it.
- Specular glare from luminaires is handled by exposure control or a hooded camera.
- A grasp-depth offset must be entered when the finger design changes.

## Utility & Purpose
Re-teaching after gripper bumps, finger changes and fixture shifts consumes skilled technician time and stops production. The problem statement puts it at 10–60 minutes per event. This concept reduces it to an unattended routine triggered by a tool change, a collision flag, shift start or a cycle count.

Beneficiaries:
- High-mix manufacturers and small shops without vision engineers.
- Integrators commissioning duplicate cells.
- Maintenance crews.
- Operators in lower-resource settings, where a calibrated 3D vision system is unaffordable but a webcam and a polished plate are not.

Open publication keeps a simple, broadly useful calibration primitive free for every robot vendor and user.

## Potential Applications & Impact
Immediate uses:
- Machine tending, palletising and kitting stations.
- Tool-changer cells, where each gripper self-registers after docking.
- Mobile manipulators arriving at stations with centimetre docking error.
- Rapid cloning of taught programs across "identical" cells, since annotations are anchored to coupons, not robot bases.
- Laboratory automation decks and pipetting grippers.
- Teaching and research labs, as a low-cost ground-truth gauge.

Ripple effects: fixture-anchored, robot-agnostic manifests could become an interchange format for pick points, decoupling task data from individual robots much as IIIF decoupled images from viewers. Logged visits form a longitudinal health record of grippers and fixtures, enabling predictive maintenance without extra sensors. The camera-agnostic principle could extend to dispensing needles, screwdrivers and probe tips.

## Market/Adoption Feasibility (If Applicable)
Estimated bill of materials: a coupon at a few dollars in volume, a camera at $10–50 per cell, and no change to the robot.

Adoption barriers:
- Controller integration. This is mitigated by running on an external PC that only writes frame offsets, which mainstream controllers support through user-frame registers.
- Factory cleanliness.
- Conservative validation practice in regulated industries.

Enablers are ubiquitous fiducial libraries, cheap high-resolution sensors and existing user-frame workflows. Because the coupon is passive and the mathematics is published openly, fixture makers can laser-mark coupons directly into the tooling plates they already produce.

## Risk & Counterarguments
- **Contamination.** Oil mist, chips or scratches degrade the reflection. Silhouette-based differencing tolerates partial soiling, but the reliability threshold is unknown.
- **Finger appearance.** Polished or dark fingers may segment poorly. Motion differencing helps, but it is untested here.
- **Rounded fingers.** Their silhouette features depend on viewpoint. The primary embodiment avoids this by calibrating at the working orientation, at the cost of one VISIT per orientation class.
- **Compliant fingers.** The method measures the unloaded fingertips, so deflection under grip force is not captured.
- **Coverage.** It registers the fixture, not loose workpieces. Parts not located by fixtures still need vision.
- **Safety.** Automatic frame updates must be bounded (e.g., reject corrections above 15 mm or 3°) and logged for safety review.

## Open Questions & Future Research Directions
- Experimental accuracy and repeatability against metrology references, across lens qualities and viewing angles.
- The minimum mirror quality and cleanliness that still meets 0.1 mm.
- Robust correspondence for soft, transparent or highly specular fingers.
- Optimal pose sets that minimise routine time.
- Whether a single wrist-camera image suffices when H_c is recovered by single-view metrology.
- Extension to vacuum cups, multi-finger hands and dispensing tips.
- Curved (convex) datum mirrors for a wider capture range.
- Standardising the coupon-ID-to-manifest schema using Web Annotation selectors.
- Using visit logs for automatic wear compensation.
- Formal uncertainty propagation suitable for quality-system validation.

## Novelty Threshold Justification
**Medium Novelty.** Planar-mirror robot calibration exists. The closest items found are ["The narcissistic robot"](https://www.researchgate.net/publication/221145633_The_narcissistic_robot_Robot_calibration_using_a_mirror) and a single-camera, flat-mirror [uncalibrated servoing paper](https://www.tandfonline.com/doi/pdf/10.1080/15599610802301243). A third paper, "Low-Cost Mirror-Based Self-Calibration With Kinematic Error Compensation for Vision-Guided Composite Mobile Robots", was seen only as a snippet. I compared only search summaries, not full texts, so the differences below are provisional.

What is new relative to those summaries:
1. The mirror is itself the fixture datum, with fiducials marked in the reflecting plane.
2. Metric fingertip coordinates come in closed form from homography and a harmonic mean, with any uncalibrated, relocatable camera.
3. Marker-free correspondence uses opposed-flow labelling and epipolar tangency on unknown fingers.
4. Composite re-registration never separates the tool error from the fixture error.
5. Pick points are stored as fixture-anchored annotations.

## References & Prior Art Checks
Found by search:
- [The narcissistic robot: Robot calibration using a mirror](https://www.researchgate.net/publication/221145633_The_narcissistic_robot_Robot_calibration_using_a_mirror)
- [Precise 3D Positioning of a Robotic Arm Using a Single… (title truncated in results)](https://www.tandfonline.com/doi/pdf/10.1080/15599610802301243)
- [Mirror-Based Extrinsic Camera Calibration (WAFR 2008)](https://www-users.cse.umn.edu/~stergios/papers/WAFR-08-BookChapter.pdf)
- [Calibration of robot tool centre point using camera-based system](https://www.researchgate.net/publication/299380769_Calibration_of_robot_tool_centre_point_using_camera-based_system)
- [High precise and zero-cost solution for fully automatic industrial robot TCP calibration](https://www.researchgate.net/publication/334514052_High_precise_and_zero-cost_solution_for_fully_automatic_industrial_robot_TCP_calibration)

From recall (not searched):
- Gluckman & Nayar, "Catadioptric Stereo Using Planar Mirrors", IJCV 2001.
- Forbes et al., "Shape-from-Silhouette with Two Mirrors and an Uncalibrated Camera", ECCV 2006.
- Criminisi, Reid & Zisserman, "Single View Metrology", IJCV 2000.
- FADGI Technical Guidelines for Digitizing Cultural Heritage Materials.
- IIIF Presentation API 3.0.
- W3C Web Annotation Data Model.
- Techman TM Landmark, ABB BullsEye and Leoni advintec TCP (products).

**Prior art searched:**
1. Query: "robot tool center point calibration using planar mirror reflection of tool tip camera fiducial marker on mirror". Used: the WAFR 2008 chapter, the camera-based TCP paper with 45° mirrors, and the ResearchGate TCP page carrying the mirror self-calibration snippet.
2. Query: "tool tip and its mirror reflection convergence height estimation uncalibrated camera robot touch-off reflective surface". Used: the Taylor & Francis single-camera, flat-mirror positioning paper.
3. Query: "single planar mirror self-calibration TCP hand-eye mobile manipulator reflections "mirror" tool center point calibration without external measurement equipment paper". Used: "The narcissistic robot", and the snippet identifying "Low-Cost Mirror-Based Self-Calibration…".

---

### About the Reports
Each innovation on Unpatentable.org is published as a three-part open documentation set:
- **Innovation Report** – the master blueprint describing the first principals concept, mechanism, and rationale behind the invention.
- **Implementation Guide** – a step-by-step, practical manual detailing how to build or prototype the innovation. Includes estimated cost breakdown.
- **Industry Impact Report** – an analytical overview exploring the potential economic, industrial, and societal effects of the innovation.

Together, these documents form a complete public disclosure package — enabling researchers, developers, and policymakers to understand, replicate, and build upon each invention.

---

### Explore this Innovation
- [Innovation Report](https://unpatentable.org/innovation/fiducial-framed-datum-mirror-for-camera-agnostic-fingertip-and-fixture-re-registration)
- [Implementation Guide](https://unpatentable.org/innovation/implementation-guide-fiducial-framed-datum-mirror-for-camera-agnostic-fingertip-and-fixture-re-registration)
- [Industry Impact Report](https://unpatentable.org/innovation/industry-impact-report-fiducial-framed-datum-mirror-for-camera-agnostic-fingertip-and-fixture-re-registration)

### Download PDFs
- [Innovation Report (PDF)](https://unpatentable.org/wp-content/uploads/2026/12/Fiducial-Framed-Datum-Mirror-for-Camera-Agnostic-Fingertip-and-Fixture-Re-Registration.pdf)
- [Implementation Guide (PDF)](https://unpatentable.org/wp-content/uploads/2026/12/Implementation-Guide-Fiducial-Framed-Datum-Mirror-for-Camera-Agnostic-Fingertip-and-Fixture.pdf)
- [Industry Impact Report (PDF)](https://unpatentable.org/wp-content/uploads/2026/12/Industry-Impact-Report-Fiducial-Framed-Datum-Mirror-for-Camera-Agnostic-Fingertip-and-Fixtu.pdf)

---

**Timestamps:**
- [View Main Innovation Report on Arweave](https://arweave.net/zkX1rTue6KUoIbdbdG-YheZ9uCBR33kc2xjrlLrD5zY)
- [View Implementation Guide on Arweave](https://arweave.net/goAWMU2jvgAnRn-vyOAaEpm_teDgm1RUBXM7I7fVElI)

**Suggested Citation:**
> Unpatentable.org (2026). *Fiducial-Framed Datum Mirror for Camera-Agnostic Fingertip and Fixture Re-Registration.* Defensive Publication Series.
> https://unpatentable.org/innovation/fiducial-framed-datum-mirror-for-camera-agnostic-fingertip-and-fixture-re-registration

---

```json
{
  "domain": "Manufacturing & Robotics",
  "subdomain": "Robotic Manipulation",
  "published": "2026-12-11",
  "arweave_main_tx": "zkX1rTue6KUoIbdbdG-YheZ9uCBR33kc2xjrlLrD5zY",
  "license": "CC BY 4.0",
  "arweave_implementation_tx": "goAWMU2jvgAnRn-vyOAaEpm_teDgm1RUBXM7I7fVElI",
  "value_unlocked": "$9.4B"
}
```

Unpatentable.org is a public library of timestamped defensive publications —
open innovations released into the commons to prevent monopolization, democratize knowledge, and accelerate human progress.

License: CC BY 4.0
