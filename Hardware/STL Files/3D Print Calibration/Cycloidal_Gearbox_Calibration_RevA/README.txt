CYCLOIDAL GEARBOX — PRINT FIT CALIBRATION REV A
=============================================
Purpose: select as-printed diameters for the next 26:1 gearbox CAD revision.
These files are calibration coupons only, not operational gearbox parts.
All dimensions are in millimetres. Import STL at 100% scale.

HARDWARE
- Uxcell 6802-2RS bearings: nominal 15 mm ID x 24 mm OD x 5 mm wide.
- PATIKIL stainless steel sleeve: 4.1 mm ID x 6 mm OD x 12 mm long.
- Besitu M3/M4/M5 socket-head screws.
- Besitu M4 x H8 heat-set inserts: 6 mm OD x 8 mm long, pitch 0.7 mm.
- Besitu M5 x H8 heat-set inserts: 7 mm OD x 8 mm long, pitch 0.8 mm.
- NEMA 17 motor shaft: provisional 5 mm diameter, 4.50 mm across the D flat.
- NEMA 23 motor shaft: provisional 6.35 mm diameter, 5.85 mm across the D flat.
  Measure actual motor shafts and both flat-to-opposite-edge dimensions before
  choosing a result. NEMA frames alone do not define shaft diameter or flat.

PRINT SETUP — CREALITY K1C
1. Print with the exact material, nozzle, extrusion profile, wall count,
   layer height (0.20 mm is a useful starting point), cooling, temperatures
   and 100% infill you intend to use for the gearbox.
2. Keep all coupons flat, with raised labels up. All cylindrical axes are
   vertical. No supports should be needed. Do not scale the STL.
3. Leave XY/hole size or horizontal expansion compensation at zero for an
   uncompensated baseline. If you already use a calibrated compensation,
   record it and use the identical setting for the final gearbox. Do not
   apply both a CAD correction and a duplicate slicer correction.
4. Let prints cool fully before measuring. Record the filament and profile.
   If a bore is oval, measure in two perpendicular directions.
5. Clear strings or loose debris only. Do not drill, ream, grind or sand a
   test hole or pin before evaluating it. A small lead-in bevel is already
   modeled. Measure at the straight section, not the chamfer.
6. Do not force a bearing or motor shaft into an undersized coupon; it can
   damage the bearing, plastic or motor. Test the motor unpowered.
   Test hardware fit using hand pressure and a suitable bearing removal tool
   on the relevant race. Never press through the bearing balls.
7. Use a suitable heat-set tip, heat-resistant work surface and ventilation
   for insert installation. Follow the insert and filament manufacturer
   guidance. Do not install inserts in a motor or operational gearbox yet.

FILE GUIDE
----------
01_Bearing_Seat_24mm.stl
  6 through seats in a 5 mm thick plate (matches the disc thickness).
  Top row, left to right: 24.0 / 24.1 / 24.2.
  Bottom row, left to right: 24.3 / 24.4 / 24.5.
  Start at 24.5, then try smaller seats. Select the smallest seat into which
  the 24 mm bearing can be seated squarely without excessive force and
  removed without damage. Check lateral play. Prefer a snug transition or
  slip fit for assembly, secured by the final axial retention feature; no
  unverified interference-fit assumption. Contact/push on the OUTER race
  when inserting/removing the bearing in a seat. This coupon measures radial
  fit only; housing support shoulders and retention still need verification.
  Record best diameter and actual printed ID.

02_Screw_Clearance_M3_M4_M5.stl
  Top (M3): 3.2 / 3.4 / 3.6 / 3.8 / 4.0.
  Middle (M4): 4.2 / 4.4 / 4.6 / 4.8 / 5.0.
  Bottom (M5): 5.2 / 5.4 / 5.6 / 5.8 / 6.0.
  Pass the actual screws through; they should slide, not thread into plastic.
  Choose the smallest reliably free clearance, allowing reasonable assembly
  misalignment. Holes are only shank-clearance tests, not head recess tests.
  Check that the eventual clearance hole is smaller than its mating insert
  face/pilot where applicable.

03_Output_Pin_Orbital_Holes.stl
  Left to right: 7.5 / 7.6 / 7.7 / 7.8 / 7.9 / 8.0 (5 mm thick plate).
  A nominal 6 mm OD sleeve and 0.75 mm eccentricity require at least
  6 + 2*0.75 = 7.50 mm true hole diameter just for the nominal orbit.
  Target approximately 7.70 mm as-printed (0.20 mm extra diametrically);
  this is a starting point, not a guaranteed running clearance. Measure the
  actual sleeve OD and straight bore ID, not just whether the sleeve enters.
  Check both axes; select the CAD size yielding the desired physical hole.
  Excessively large holes can introduce backlash. The actual cycloidal disc
  still needs interference/kinematic checks across a full revolution.

04_M4_H8_Heat_Set_Inserts.stl
  Left to right: 5.2 / 5.4 / 5.5 / 5.6 / 5.8 CAD pilot diameter.
05_M5_H8_Heat_Set_Inserts.stl
  Left to right: 6.2 / 6.4 / 6.5 / 6.6 / 6.8 CAD pilot diameter.
  Both have 10 mm blind depth, 2.5 mm floor, 0.4 mm x 45 degree entrance
  chamfer and approximately 2 mm extra depth beneath the 8 mm insert.
  Start near 5.5 or 6.5 respectively; other holes bracket the fit. The brass
  is larger than the straight pocket by design, and plastic must flow into
  the knurl. Test only a couple of candidates per size initially to save
  inserts. Actual appropriate pocket diameter depends on the specific
  insert's measured lead-in OD, knurl and printed material. Ensure the insert
  is straight, flush and surrounded by plastic, with no cracking or large
  flash. After cooling, hand-thread the matching screw and check that it
  does not bottom out; do not use excessive tightening torque. A successful
  installation is not a validated pullout or torque rating.
  The chamfer is a short alignment lead-in, not a full cylindrical counterbore.
  Note: the coupons have relatively generous surrounding plastic; smaller
  production bosses may behave differently.

06_Motor_D_Shaft_Bores_NEMA17_NEMA23.stl
  Top row marked 17: 5.00 / 5.10 / 5.20 / 5.30 / 5.40 / 5.50.
  Bottom row marked 23: 6.35 / 6.45 / 6.55 / 6.65 / 6.75 / 6.85.
  Each D flat is offset along with the circular wall: across-flat dimension
  = labeled outer diameter - 0.50 mm. 7 mm thickness; 0.25 mm lead-ins.
  Unpowered, start with the largest bore and work down until the shaft
  slides in without forcing, with minimal rotational play. This checks
  cross-sectional fit only; no axial retention or torque capacity claim.
  If none fit, measure the diameter AND across-flat size; the D geometry
  may differ, regardless of its NEMA frame. Use the two actual motors.

07_Bearing_Journal_15mm.stl
  Left to right: 14.7 / 14.8 / 14.9 / 15.0 / 15.1 CAD post OD.
  The 5.5 mm high journal has a top lead-in and a shoulder intended to
  support the inner race. Start with the smallest post; measure straight
  OD and try the bearing ID. Select a fit that slides on without rocking
  and can be removed without damaging it. Apply insertion/removal force
  to the INNER race when fitting onto a journal. A tight printed journal
  is not required if the finalized design has positive retention.
  Record actual post OD and observed looseness.

08_Journal_Adapter_12mm_Bores.stl and 09_Journal_Adapter_12mm_Posts.stl
  Optional if retaining the preview's printed 12-to-15 mm journal adapters.
  Bores left to right: 12.0 / 12.1 / 12.2 / 12.3 / 12.4.
  Posts left to right: 11.8 / 11.9 / 12.0 / 12.1 / 12.2.
  Measure both and choose the combination with low play and easy assembly.
  These are fit coupons only; actual adapter wall thickness and retention
  may have to change after load and assembly analysis.

RECORD AND SEND THESE RESULTS
-----------------------------
Filament / brand / type:
Nozzle diameter (mm):
Layer height (mm):
Wall count / infill:
Slicer and XY / hole compensation:
Bearing OD and ID measured:
Sleeve OD measured:
NEMA 17 shaft OD / across-flat:
NEMA 23 shaft OD / across-flat:

Feature                  Best CAD size   Measured diameter   Notes (fit)
24 mm bearing seat       _____________   _________________   ___________
M3 screw clearance       _____________   _________________   ___________
M4 screw clearance       _____________   _________________   ___________
M5 screw clearance       _____________   _________________   ___________
Output pin hole          _____________   _________________   ___________
M4 insert pilot          _____________   _________________   ___________
M5 insert pilot          _____________   _________________   ___________
NEMA17 D bore            _____________   _________________   ___________
NEMA23 D bore            _____________   _________________   ___________
Bearing journal OD       _____________   _________________   ___________
12 mm adapter bore       _____________   _________________   ___________
12 mm core post          _____________   _________________   ___________

For round bores: measured short axis and long axis are useful if different.
For D bores: report shaft diameter and across-flat fit, not just round ID.
For inserts: record whether straight, flush and secure after cooling.
We will use the measured physical error (actual minus CAD) per feature,
not a universal +1 mm compensation. The resulting gearbox must still be
checked for assembly, motion, retention and torque before use on the arm.

All labels are CAD dimensions. Mesh_Validation.json lists geometry checks;
these do not prove a physical fit or print strength. No gearbox STL is
included in this calibration pack.
