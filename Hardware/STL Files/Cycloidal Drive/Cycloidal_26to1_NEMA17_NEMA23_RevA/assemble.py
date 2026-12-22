from pathlib import Path
import math, cadquery as cq
P=Path(__file__).resolve().parent; T=P/'STEP'
colors={'fixed':cq.Color(.28,.36,.44),'rotor':cq.Color(.90,.55,.19),'output':cq.Color(.18,.60,.55),'steel':cq.Color(.68,.71,.75),'adapter':cq.Color(.40,.45,.50)}
def add(a,name,z=0,x=0,y=0,kind='fixed'):
    w=cq.importers.importStep(str(T/(name+'.step'))); a.add(w,name=name,loc=cq.Location(cq.Vector(x,y,z)),color=colors[kind])
def cylinder(d,h,z,x=0,y=0): return cq.Workplane('XY',origin=(x,y,z)).circle(d/2).extrude(h)
def bearing(id,od,h,z,x=0,y=0): return cq.Workplane('XY',origin=(x,y,z)).circle(od/2).circle(id/2).extrude(h)
for motor in (17,23):
    a=cq.Assembly(name=f'26to1_NEMA{motor}_nominal');
    for name,z,x,y,k in [('01_rear_plate',0,0,0,'fixed'),('02_ring_chamber',10,0,0,'fixed'),('03_disc_A',15.4,.75,0,'rotor'),('04_disc_B',21.9,-.75,0,'rotor'),('05_front_pin_bridge',32,0,0,'fixed'),('06_output_bearing_housing',39,0,0,'fixed'),('07_outer_race_rear_spacer',39,0,0,'steel'),('08_outer_race_middle_spacer',47,0,0,'steel'),('09_inner_race_rear_spacer',39,0,0,'steel'),('10_inner_race_middle_spacer',47,0,0,'steel'),('11_output_carrier',31,0,0,'output'),('12_fixed_front_retainer',58.2,0,0,'fixed'),('13_rotating_output_cap',58,0,0,'output'),(f'14_motor_plate_NEMA{motor}',-38,0,0,'adapter'),('18_rear_input_bearing_retainer',-3,0,0,'fixed'),('19_front_input_bearing_retainer',28,0,0,'output'),('STEEL_input_shaft_nominal',0,0,0,'steel'),('STEEL_eccentric_washer_A',14.9,0,0,'steel'),('STEEL_eccentric_washer_B',27.4,0,0,'steel')]: add(a,name,z,x,y,k)
    for i,(id,od,h,z,x,y) in enumerate([(8,22,7,0,0,0),(8,22,7,31,0,0),(12,21,5,15.9,.75,0),(12,21,5,22.4,-.75,0),(50,65,7,40,0,0),(50,65,7,51,0,0)]): a.add(bearing(id,od,h,z,x,y),name=f'bearing_envelope_{i+1}',color=colors['steel'])
    for i in range(27):
        t=2*math.pi*i/27; a.add(cylinder(4,30,6,32*math.cos(t),32*math.sin(t)),name=f'ring_pin_{i+1}',color=colors['steel'])
    for i in range(6):
        t=2*math.pi*i/6; x=19.5*math.cos(t); y=19.5*math.sin(t); w=cylinder(9,4,11,x,y).union(cylinder(5,16,15,x,y)).union(cylinder(4,8,31,x,y)); a.add(w,name=f'output_shoulder_screw_{i+1}',color=colors['steel'])
    for i in range(8):
        t=math.pi/8+2*math.pi*i/8;x=39*math.cos(t);y=39*math.sin(t);a.add(bearing(4.4,7,30,-30,x,y),name=f'metal_standoff_{i+1}',color=colors['steel'])
    a.save(str(P/f'ASSEMBLY_NEMA{motor}_reference.step'))
