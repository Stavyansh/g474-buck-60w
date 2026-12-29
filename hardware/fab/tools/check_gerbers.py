"""Netlist rebuilt from the Gerber copper and drill files only, compared with the schematic netlist."""
import sys, io, re, warnings, xml.etree.ElementTree as T
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
warnings.simplefilter('ignore')
import numpy as np, cairosvg
from PIL import Image
from scipy import ndimage as nd
from gerbonara import GerberFile
Image.MAX_IMAGE_PIXELS=None
G=Path(sys.argv[1]); X0,Y0,X1,Y1=99.9,-118.1,190.1,-59.9; R=50   # 0.02 mm per pixel
def layer(n):
    f=GerberFile.open(G/f'g474-buck-60w-mini-{n}.gbr')
    svg=str(f.to_svg(fg='black',bg='white',force_bounds=((X0,Y0),(X1,Y1)),arg_unit='mm'))
    png=cairosvg.svg2png(bytestring=svg.encode(),output_width=round((X1-X0)*R),output_height=round((Y1-Y0)*R),background_color='white')
    a=np.array(Image.open(io.BytesIO(png)).convert('L'))<100
    lab,k=nd.label(a)
    return lab.astype(np.int32),k,a.mean()
def holes(f):
    d={};cur=None;out=[]
    for l in open(f):
        l=l.strip()
        m=re.match(r'^T(\d+)C([\d.]+)',l)
        if m: d[m[1]]=float(m[2]); continue
        m=re.match(r'^T(\d+)$',l)
        if m: cur=m[1]; continue
        xy=re.findall(r'X(-?[\d.]+)Y(-?[\d.]+)',l)
        for x,y in xy[:1]: out.append((float(x),float(y),d[cur]))
    return out
if __name__=='__main__':
    names=['F_Cu','In1_Cu','In2_Cu','B_Cu']
    with ProcessPoolExecutor(4) as ex: L=list(ex.map(layer,names))
    off=np.cumsum([0]+[k+1 for _,k,_ in L]); par=list(range(off[-1]))
    def find(a):
        while par[a]!=a: par[a]=par[par[a]]; a=par[a]
        return a
    px=lambda x,y:(int(round((Y1-y)*R)),int(round((x-X0)*R)))
    def at(i,x,y,r=0):
        yy,xx=px(x,y); 
        if r==0: v=L[i][0][yy,xx]; return {v+off[i]} if v else set()
        t=np.linspace(0,2*np.pi,48,endpoint=False); vs=L[i][0][(yy+r*R*np.sin(t)).round().astype(int),(xx+r*R*np.cos(t)).round().astype(int)]
        return {v+off[i] for v in set(vs.tolist()) if v}
    pth=holes(G/'g474-buck-60w-mini-PTH.drl')
    for x,y,d in pth:
        s=set()
        for i in range(4): s|=at(i,x,y,d/2-0.03)      # copper touching the wall of the hole
        s=sorted(s)
        for a in s[1:]: par[find(a)]=find(s[0])
    pads=[l.split() for l in open(sys.argv[3])]        # ref pin x y side  (positions only)
    net={(k.get('ref'),k.get('pin')):n.get('name') for n in T.parse(sys.argv[2]).getroot().iter('net') for k in n.iter('node')}
    byc={};byn={};miss=[]
    for ref,pin,x,y,i in pads:
        if (ref,pin) not in net: continue
        c=at(int(i),float(x),float(y))
        if not c:
            c=at(int(i),float(x),float(y),0.5)
        if not c: miss.append((ref,pin)); continue
        c=find(min(c)); n=net[ref,pin]; byc.setdefault(c,{}).setdefault(n,[]).append(ref+'.'+pin); byn.setdefault(n,set()).add(c)
    print('copper share per layer',[round(float(s),2) for *_,s in L],'plated holes',len(pth),'pins compared',sum(len(v) for c in byc.values() for v in c.values()),'nets',len(byn))
    sh=[{n:p[:3] for n,p in v.items()} for v in byc.values() if len(v)>1]; op=[n for n,c in byn.items() if len(c)>1]
    print('pads with no copper:',miss,'shorts:',sh,'opens:',op); sys.exit(bool(miss or sh or op))
