import math, pathlib, json
import numpy as np
import cadquery as cq
from shapely.geometry import Polygon, Point
from shapely.affinity import rotate, translate
from shapely.ops import unary_union
import trimesh
P=pathlib.Path(__file__).resolve().parent
S=P/'STL'; S.mkdir(exist_ok=True)
T=P/'STEP'; T.mkdir(exist_ok=True)
N=27; L=26; R=32.; E=.75; RP=2.; CLEAR=.12; OUT_R=19.5; OUT_PIN=2.5; OUT_HOLE=3.45
OD=86.; BOLT_R=39.; BOLT_D=4.4

def pts(n,r,phase=0): return [(r*math.cos(phase+2*math.pi*i/n),r*math.sin(phase+2*math.pi*i/n)) for i in range(n)]
def cyl(d,h,z=0,x=0,y=0): return cq.Workplane('XY',origin=(x,y,z)).circle(d/2).extrude(h)
def ring(od,id,h,z=0): return cq.Workplane('XY',origin=(0,0,z)).circle(od/2).circle(id/2).extrude(h)
def cut_holes(w,xy,d,z,h):
    tool=cq.Workplane('XY',origin=(0,0,z)).pushPoints(xy).circle(d/2).extrude(h,combine=False)
    return w.cut(tool)
def hexcut(w,xy,d,z,h):
    tool=cq.Workplane('XY',origin=(0,0,z)).pushPoints(xy).polygon(6,d).extrude(h,combine=False)
    return w.cut(tool)
bolts=pts(8,BOLT_R,math.pi/8); pins=pts(N,R); out=pts(6,OUT_R); capbolts=pts(6,15,math.pi/6)
parts={}
def save(name,w,qty=1,material='PA-CF',note=''):
    sh=w.val(); assert sh.isValid(),name
    bb=sh.BoundingBox(); w=w.translate((0,0,-bb.zmin))
    path=S/(name+'.stl'); cq.exporters.export(w,str(path),tolerance=.025,angularTolerance=.12)
    cq.exporters.export(w,str(T/(name+'.step')))
    m=trimesh.load_mesh(path,process=True); assert m.is_watertight and m.is_winding_consistent and m.volume>0,(name,m.is_watertight,m.volume)
    parts[name]={'qty':qty,'material':material,'dimensions_mm':[round(float(x),3) for x in m.extents],'volume_cm3':round(m.volume/1000,3),'triangles':len(m.faces),'watertight':bool(m.is_watertight),'note':note}
    print(name,parts[name]['dimensions_mm'],flush=True)
    return w

def profile(phase=0,clear=CLEAR):
    t=np.arange(N*0+L*100)*2*np.pi/(L*100)
    p=R*np.exp(1j*t)-E*np.exp(1j*N*t)
    dp=1j*R*np.exp(1j*t)-1j*N*E*np.exp(1j*N*t)
    # CCW tangent; inward is +90 degrees.
    q=(p+1j*dp/np.abs(dp)*(RP+clear))*np.exp(1j*phase)
    return list(zip(q.real.tolist(),q.imag.tolist()))

def disk(phase):
    w=cq.Workplane('XY').polyline(profile(phase)).close().extrude(5.5)
    w=w.cut(cyl(19.5,6,-.2)).cut(cyl(21.15,5.2,.5)); return cut_holes(w,out,2*OUT_HOLE,-.2,6)
# rear plate z 0..10. 608 seat opens rear; pin sockets open forward.
w=cyl(OD,10).cut(cyl(22.15,7.15)).cut(cyl(12,10)); w=cut_holes(w,pins,4.10,5,5.2); w=cut_holes(w,bolts,BOLT_D,-.2,10.4)
rear_ret=pts(4,14.5,math.pi/4); front_ret=pts(3,13.5,math.pi/6)
w=cut_holes(w,rear_ret,4.1,-.2,5.2)
save('01_rear_plate',w,note='608 bearing pocket opens toward motor; 27 blind pin holes face chamber.')
# ring chamber z10..32. access for disc insertion; external tie rods.
w=cut_holes(ring(OD,70,22),bolts,BOLT_D,-.2,22.4)
save('02_ring_chamber',w)
save('03_disc_A',disk(0),material='unfilled engineering nylon',note='26 lobes, cam +X phase at assembly zero.')
save('04_disc_B',disk(-math.pi/L),material='unfilled engineering nylon',note='Profile indexed -180/26 degrees relative to A; output holes remain aligned.')
# front bridge z32..39. pin sockets open rear, central passage clears output flange.
w=ring(OD,56.2,7); w=cut_holes(w,pins,4.10,-.2,5.2); w=cut_holes(w,bolts,BOLT_D,-.2,7.4)
save('05_front_pin_bridge',w)
# output bearings, external support sleeve z39..58.2, two 6810 bearings separated by 4 mm.
w=cut_holes(ring(OD,65.2,19.2),bolts,BOLT_D,-.2,19.6); save('06_output_bearing_housing',w)
# outer race spacers z39..40 and z47..51; confirm race contact on selected bearing.
save('07_outer_race_rear_spacer',ring(64.8,62,1),note='Trial spacer; replace with steel shim, check outer race contact.')
save('08_outer_race_middle_spacer',ring(64.8,62,4),note='Trial spacer; replace with steel shim, check outer race contact.')
save('09_inner_race_rear_spacer',ring(52.5,50.15,1),note='Trial spacer; replace with steel shim, check inner race contact.')
save('10_inner_race_middle_spacer',ring(52.5,50.15,4),note='Trial spacer; replace with steel shim, check inner race contact.')
# output carrier z31..58.2. shoulder bolts from rear, nuts in axial hex channels.
w=cyl(55,7).union(cyl(52.5,1,7)).union(cyl(49.85,19.2,8)); w=w.cut(cyl(22.15,7.15)).cut(cyl(12,27.2)); w=cut_holes(w,out,4.3,-.2,27.6)
# M4 nut across flats 7, channel across flats 7.3; pocket starts 3.2 above base, opens front.
w=hexcut(w,out,7.3/math.cos(math.pi/6),3.2,24.2)
# 6 M4 axial inserts from front, 5.6 dia x 7; separate output cap mounting.
w=cut_holes(w,capbolts,5.5,20.2,7.2)
w=cut_holes(w,front_ret,3.5,-.2,4.2)
save('11_output_carrier',w,note='Six M4 nuts down hex channels; front 6 holes for M4 heat-set inserts (verify supplier size). 608 pocket opens rear.')
# fixed front retainer z58.2..62.2; inner edge contacts only outer bearing race (verify).
w=cut_holes(ring(OD,62,4),bolts,BOLT_D,-.2,4.4); save('12_fixed_front_retainer',w)
# rotating cap z58.2..64.2, annular nose reaches down 0.2 to inner race; mount link on face via 6 through-bolts.
w=cyl(58,6).union(ring(52.5,50.15,.2,-.2)); w=w.cut(cyl(12,7,-.3)); w=cut_holes(w,capbolts,4.4,-.3,7)
save('13_rotating_output_cap',w,note='Link mounts via six M4 through bolts into carrier inserts; avoid covering center if shaft protrudes.')
# rear motor standoffs separate metal threaded rods/sleeves, 30 mm clear; motor plates z=-38..-30.
for nema,pitch,pilot,d,shaft in [(17,31,22,3.4,5),(23,47.14,38.1,5.5,6.35)]:
    mp=[(i*pitch/2,j*pitch/2) for i in [-1,1] for j in [-1,1]]
    w=cyl(OD,8).cut(cyl(pilot+.25,2.5)).cut(cyl(16,8)); w=cut_holes(w,mp,d,-.2,8.4); w=cut_holes(w,bolts,BOLT_D,-.2,8.4)
    # For access and seating, NEMA23 motor bolts can use nuts on coupling side; pilot recess motor side (bottom).
    save(f'14_motor_plate_NEMA{nema}',w,note=f'{pitch} mm square pattern, {pilot} mm pilot recess; metal flexible coupling {shaft} to 8 mm, motor shaft projection must be checked.')
# trial eccentric cam slides on 8 mm D shaft flat y=3.5, journal 12 nominal. two opposite orientations by rotating both cam+shaft profile 180? D flat fixed, offset + / - X.
def d_bore(z,h,diam=8.15,flat=3.55):
    return cyl(diam,h,z).intersect(cq.Workplane('XY',origin=(0,(flat-10)/2,z)).box(20,flat+10,h,centered=(True,True,False)))
for label,dx in [('A',E),('B',-E)]:
    w=cyl(11.9,5,0,dx,0).cut(d_bore(-.2,5.4)); save('15_trial_cam_'+label,w,material='PA-CF, fit test ONLY',note='Not rated for powered operation; use steel machined shaft for load.')
# Input bearing outer race retainers. Use metal shims or machine plates for loaded build.
w=cut_holes(ring(36,19.5,3),rear_ret,3.4,-.2,3.4); save('18_rear_input_bearing_retainer',w,note='M3 inserts in rear plate; verify race contact.')
w=cut_holes(ring(33,19.5,3),front_ret,2.8,-.2,3.4)
for x,y in front_ret:
    w=w.cut(cq.Workplane('XY').newObject([cq.Solid.makeCone(2.55,1.4,1.15,cq.Vector(x,y,0),cq.Vector(0,0,1))]))
save('19_front_input_bearing_retainer',w,note='Flush M2.5 countersunk heads facing discs; verify race contact. Install before disc stack.')
# Steel shaft design envelope, nominal only; finish fits by bearing data and machinist.
shaft=cyl(8,54,-14).union(cyl(12,5,15.9,E,0)).union(cyl(14,.75,20.9,E,0)).union(cyl(14,.75,21.65,-E,0)).union(cyl(12,5,22.4,-E,0))
assert shaft.val().isValid(); cq.exporters.export(shaft,str(T/'STEEL_input_shaft_nominal.step'))
for label,dx in [('A',E),('B',-E)]:
    washer=cyl(14,1,0,dx,0).cut(cyl(8.1,1.4,-.2)); cq.exporters.export(washer,str(T/('STEEL_eccentric_washer_'+label+'.step')))
# dimensional fit coupons 608, 6801 and output journal sample; flat plate with different bore allowances.
w=cq.Workplane('XY').box(76,40,5,centered=(True,True,False));
for x,d in [(-25,20.95),(0,21.15),(25,21.35)]: w=cut_holes(w,[(x,0)],d,-.2,5.4)
save('16_disc_bore_coupon',w,material='same as discs',note='From X negative to positive: 20.95, 21.15, 21.35 mm. Adjust slicer hole compensation.')
w=cq.Workplane('XY').box(40,25,5,centered=(True,True,False));
for x,d in [(-13,3.95),(0,4.1),(13,4.25)]: w=cut_holes(w,[(x,0)],d,-.2,5.4)
save('17_pin_fit_coupon',w,note='From X negative to positive: 3.95, 4.10, 4.25 mm.')
w=cq.Workplane('XY').box(76,40,5,centered=(True,True,False));
for x,d in [(-25,21.95),(0,22.15),(25,22.35)]: w=cut_holes(w,[(x,0)],d,-.2,5.4)
save('20_608_bore_coupon',w,note='From X negative to positive: 21.95, 22.15, 22.35 mm.')
save('21_output_bearing_seat_coupon',ring(75,65.2,5),note='Verify OD housing fit; adjust CAD or slicer.')
save('22_output_journal_coupon',ring(49.85,43,5),note='Verify 50 mm bearing ID fit; adjust CAD or slicer.')
(P/'mesh_validation.json').write_text(json.dumps(parts,indent=2))
# kinematic check at 181 angles; ring pins in disk-local coords; distance from pin centers to disc polygon.
polys=[Polygon(profile(0)),Polygon(profile(-math.pi/L))]; assert all(p.is_valid for p in polys)
min_gap=1e9; max_nearest=0; min_output=1e9
for phi in np.linspace(0,2*np.pi,181):
    rot=-phi/L
    for j,poly in enumerate(polys):
        center=E*np.exp(1j*(phi+j*math.pi))
        inv=np.exp(-1j*rot)
        pg=[]
        for x,y in pins:
            pp=(complex(x,y)-center)*inv
            gap=poly.distance(Point(pp.real,pp.imag))-RP
            pg.append(gap)
        min_gap=min(min_gap,min(pg)); max_nearest=max(max_nearest,min(pg))
        for x,y in out:
            pp=(complex(x,y)*np.exp(1j*rot)-center)*inv
            min_output=min(min_output,OUT_HOLE-OUT_PIN-abs(pp-complex(x,y)))
# min web estimate radial and from bore to hole, actual edge to hole.
min_outer=min(polys[0].exterior.distance(Point(x,y))-OUT_HOLE for x,y in out)
min_outer=min(min_outer,min(polys[1].exterior.distance(Point(x,y))-OUT_HOLE for x,y in out))
res={'ring_min_gap_mm':min_gap,'ring_max_nearest_gap_mm':max_nearest,'output_min_radial_gap_mm':min_output,'disc_min_outer_web_mm':min_outer,'disc_inner_web_mm':OUT_R-OUT_HOLE-21.15/2,'samples_input_angles':181,'profile_samples':L*100,'K':N*E/R,'ring_pin_pitch_mm':2*R*math.sin(math.pi/N)}
(P/'kinematic_validation.json').write_text(json.dumps(res,indent=2)); print(res,flush=True)
