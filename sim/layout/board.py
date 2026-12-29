# Loads a KiCad board as shapes: items = (kind, name, net, layer, outline, object). First argument: the .kicad_pcb file
import pcbnew,collections,math
from shapely.geometry import Polygon,Point,LineString,box
from shapely.ops import unary_union
import sys
b=pcbnew.LoadBoard(sys.argv[1])
LAY={'F.Cu':pcbnew.F_Cu,'In1.Cu':pcbnew.In1_Cu,'In2.Cu':pcbnew.In2_Cu,'B.Cu':pcbnew.B_Cu}
def T(v,o): return v/1e6-o
def sps(ps):
    out=[]
    for i in range(ps.OutlineCount()):
        o=ps.COutline(i); pts=[(T(o.CPoint(j).x,100),T(o.CPoint(j).y,60)) for j in range(o.PointCount())]
        h=[]
        for k in range(ps.HoleCount(i)):
            c=ps.CHole(i,k); h.append([(T(c.CPoint(j).x,100),T(c.CPoint(j).y,60)) for j in range(c.PointCount())])
        p=Polygon(pts,h)
        if not p.is_valid:p=p.buffer(0)
        out.append(p)
    return out
def shape(it,l):
    ps=pcbnew.SHAPE_POLY_SET(); it.TransformShapeToPolygon(ps,l,0,5000,pcbnew.ERROR_INSIDE); return unary_union(sps(ps))
items=[] # (kind,name,net,layer,geom,obj)
for t in b.GetTracks():
    via=t.Type()==pcbnew.PCB_VIA_T
    for n,l in LAY.items():
        if via or t.GetLayer()==l:
            items.append(('via' if via else 'trk',(round(T(t.GetPosition().x,100),2),round(T(t.GetPosition().y,60),2)),t.GetNetname(),n,shape(t,l),t))
for f in b.GetFootprints():
    for p in f.Pads():
        for n,l in LAY.items():
            if p.IsOnLayer(l) and (p.GetAttribute()!=pcbnew.PAD_ATTRIB_NPTH):
                items.append(('pad',f.GetReference()+'.'+p.GetNumber(),p.GetNetname(),n,shape(p,l),p))
for z in b.Zones():
    for l in z.GetLayerSet().Seq():
        for i,g in enumerate(sps(z.GetFilledPolysList(l))):
            items.append(('zone',z.GetZoneName()+f'#{i}',z.GetNetname(),b.GetLayerName(l),g,z))
