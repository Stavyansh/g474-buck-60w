"""Order list from the schematic parts list: python3 order_list.py bom.csv order-list.csv. Prices were read by hand; check them again before ordering."""
import csv,sys,collections
src,out=sys.argv[1:]
# code: (maker, min order, price in rupees excluding GST at the quantity bought, extra pieces)
K={'2611323':('Multicomp Pro',1,67.14,0),'4539182':('Samsung',10,65.99,2),'1650862':('KEMET',10,11.95,0),'3369241':('Yageo',10,17.50,0),'4749383':('Murata',10,1.94,4),
'4791719':('Murata',10,4.02,0),'8819866':('Murata',10,2.86,0),'4855606':('Kyocera AVX',1,92.96,0),'1735530':('Murata',10,29.88,0),'1457447':('KEMET',10,37.21,0),'1414609':('KEMET',10,7.17,0),
'1414612':('KEMET',10,5.31,0),'1414615':('KEMET',10,6.42,0),'1414634':('KEMET',10,4.02,0),'2536776':('Wurth Elektronik',1,32.28,1),'1467537':('onsemi',5,26.16,0),'2290331':('Kingbright',5,20.23,0),
'1318245':('Kingbright',5,17.97,0),'1829469':('Schurter',1,73.45,2),'1515679':('Murata',10,9.78,0),'2396251':('Multicomp Pro',1,81.95,0),'3588205':('GCT',1,83.57,0),'1593415':('Multicomp Pro',1,None,0),
'4242151':('Bourns',1,87.90,0),'2434081':('Bourns',1,132.80,0),'2061671':('Bourns',1,49.43,0),'3677852':('Vishay',1,81.36,2),'1865268':('Bourns',10,25.55,0),'9238239':('Yageo',10,1.63,0),
'9238603':('Yageo',10,1.93,0),'3254897':('ROHM',10,10.90,0),'2421849':('Yageo',10,1.48,0),'3782897':('TE Connectivity',1,80.77,0),'9238360':('Yageo',10,1.93,0),'9238450':('Yageo',10,1.93,0),
'9238751':('Yageo',10,1.93,0),'3495765':('Yageo',10,1.63,0),'3495881':('Yageo',10,1.63,0),'1577620':('Panasonic',10,12.25,0),'1670182':('Panasonic',10,19.07,0),'9238662':('Yageo',10,1.93,0),
'3495834':('Yageo',10,1.34,0),'1555982':('TE Connectivity',10,11.27,0),'2614207':('Murata',10,13.10,0),'3360086':('Monolithic Power Systems',1,217.34,1),'3577225':('STMicroelectronics',1,188.83,0),
'4697582':('Nexperia',1,100.61,0),'1269406':('STMicroelectronics',5,33.10,0),'2853961':('Multicomp Pro',1,25.22,0)}
OTHER={'AMS1117-3.3':('Quartz Components','AMS',1,8.0,1),'STM32G474RBT3':('Evelta','STMicroelectronics',1,421.94,0)}
def expand(r):
    o=[]
    for x in r.split(','):
        if '-' in x:
            a,b=x.split('-'); p=a.rstrip('0123456789'); o+=[f'{p}{i}' for i in range(int(a[len(p):]),int(b[len(p):])+1)]
        else: o.append(x)
    return o
g=collections.OrderedDict()
for r in csv.DictReader(open(src)):
    k=(r['MPN'],r['element14']); e=g.setdefault(k,[[],r['Value'],r['Footprint'].split(':')[1]]); e[0]+=expand(r['Reference'])
    if len(r['Value'])>len(e[1]): e[1]=r['Value']
rows=[];tot=one=0;nop=[]
NAMES={'MC24366':'screw terminal 5.08 mm','2211S-06G':'pin header 1x6','FSM4JH':'push button 6 mm','CL32B106KBJNNNE':'10uF 50V'}
for (mpn,code),(refs,val,fp) in g.items():
    val=NAMES.get(mpn,val); refs.sort(key=lambda r:(r.rstrip('0123456789'),int(r.lstrip('ABCDEFGHIJKLMNOPQRSTUVWXYZ'))))
    if code: mk,mn,pr,ex=K[code]; shop='element14 India'
    else: shop,mk,mn,pr,ex=OTHER[mpn]
    n=len(refs); buy=max(mn,n+ex)
    if pr is None: nop.append(mpn)
    else: tot+=buy*pr; one+=n*pr
    rows.append([' '.join(refs),n,val,fp,mpn,mk,shop,code,buy,'' if pr is None else f'{pr:.2f}','' if pr is None else f'{buy*pr:.2f}'])
rows.sort(key=lambda r:(r[6]!='element14 India',r[0]))
with open(out,'w',newline='') as f:
    w=csv.writer(f); w.writerow(['References','Needed per board','Value','Package','Maker part number','Maker','Shop','Shop order code','Buy','Price each, INR excl. GST, read 2026-12-28/29','Line total, INR'])
    w.writerows(rows)
print(len(rows),'lines',sum(r[1] for r in rows),'parts; parts used',round(one),'; to buy',round(tot),'; no price:',nop)
