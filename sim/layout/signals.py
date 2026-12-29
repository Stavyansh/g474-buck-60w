# signals.py BOARD : length, vias and distance to the switch node of the sensitive tracks
from board import *
import subprocess
SW=unary_union([i[4] for i in items if i[2]=='/Power stage/SW' and i[3]=='F.Cu']); print('  switch node copper',round(SW.area),'mm2')
pos=lambda r:Point(T(b.FindFootprintByReference(r).GetPosition().x,100),T(b.FindFootprintByReference(r).GetPosition().y,60))
print('  edge of switch node to:',{r:round(SW.distance(pos(r)),1) for r in('J1','J2','J3','J4','U6','U2','Y1','C14')})
for n in('/Power stage/ISNS','/Power stage/ISNS_REF','/Controller/ISENSE','/Controller/TEMP','/Controller/VOUT_SNS','/Controller/VIN_SNS','+3V3A','/Controller/OSC_IN','/Controller/OSC_OUT','/Power stage/PWM_H','/Power stage/PWM_L','/Power stage/DRV_EN','/Power stage/GATE_L','Net-(Q1-G)'):
    t=[i for i in items if i[2]==n and i[0]=='trk']; ln=sum(i[5].GetLength()/1e6 for i in t); v=len({i[1] for i in items if i[2]==n and i[0]=='via'})
    top=[i[4] for i in t if i[3]=='F.Cu']; oth=[i[4] for i in t if i[3]!='F.Cu']; f=lambda q:round(min(g.distance(SW) for g in q),1) if q else '-'
    print(f'  {n.split("/")[-1]:12s} {ln:6.1f} mm, {v} vias, gap to switch node: same layer {f(top)}, other layers (seen from above) {f(oth)}')
g=unary_union([i[4] for i in items if i[2]=='GND' and i[3]=='In1.Cu']); bb=b.GetBoardEdgesBoundingBox(); A=bb.GetWidth()*bb.GetHeight()/1e12; print('  ground plane fill',round(100*g.area/A),'% of',round(A),'mm2, pieces',len(getattr(g,'geoms',[g])),'| vias',len({(i[1],i[2]) for i in items if i[0]=='via'}))
