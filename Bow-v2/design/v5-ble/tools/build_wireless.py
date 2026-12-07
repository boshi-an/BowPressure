#!/usr/bin/env python3
"""Build a schematic-only EasyEDA Pro project from an explicit pin-level circuit.
The v3.5 archive is read-only. No PCB, firmware image or manufacturing output is implied.
Run with Python 3; reportlab is needed only by render_review.py.
"""
from pathlib import Path
import sys,json,zipfile,hashlib,copy,re,math
from collections import defaultdict
ROOT=Path(__file__).resolve().parents[1]
BOW=ROOT.parents[1]
sys.path.insert(0,str(BOW/'tools'))
from epro_model import parse_text,attrs,meta,model,key
BASE=BOW/'design/v3.5.epro2'
z=zipfile.ZipFile(BASE)
base_docs=parse_text(z.read(next(n for n in z.namelist() if n.endswith('.epru'))).decode())
lk={d['head']['uuid']:d for d in base_docs}
baseline,oldpcb,oldpage=model('v3.5','PCB3'); pa=attrs(oldpcb)
alias={'$1N32':'H_MID','$1N38':'ADC_REFOUT','$1N42':'IMU_CS','$1N47':'NRST',
 '$1N45':'SWDIO','$1N46':'SWCLK','$1N49':'F_ADC_P','$1N50':'H_ADC_N',
 '$1N51':'H_ADC_P','$1N52':'F_ADC_N','$1N81':'LED_A','$1N82':'LED_STATUS_N','5V':'3V6'}
parts={}; libs=[]; fpdocs={}; symbols={}; visuals={}; nc={}
def uid(s):return hashlib.sha256(('bow-v5-ble:'+s).encode()).hexdigest()[:16]
def doc(typ,name,metadata):
 h={'docType':typ,'client':uid('client'),'uuid':uid(typ+name),'updateTime':1793836800000,'version':'1','editVersion':'4.1.93','user':{'uuid':uid('local-user')}}
 d={'head':h,'rows':[]};add(d,'DOCHEAD',h);add(d,'META',metadata,'META');return d
def add(d,typ,b,id=None):
 h={'type':typ,'ticket':len(d['rows'])+1}
 if id is not None:h['id']=id
 d['rows'].append((h,b));return h.get('id')
def attr(d,parent,k,v,x=None,y=None,visible=False,align='LEFT_BOTTOM',size=10,part=None):
 b=dict(parentId=parent,key=k,value=v,keyVisible=False,valueVisible=visible,x=x,y=y,rotation=0,
  color=None,fillColor=None,fontFamily=None,fontSize=size,fontWeight=False,italic=False,
  underline=False,strikeout=False,align=align,zIndex=len(d['rows']),locked=False)
 if part is not None:b.update(partId=part,groupId='',version='2.0')
 add(d,'ATTR',b,uid(str(len(d['rows']))+d['head']['uuid']+k))
def use_fp(fpid):
 if fpid not in fpdocs:fpdocs[fpid]=copy.deepcopy(lk[fpid])
 return fpid
keep=['U1','U2','U4','J2','J3','LED1','D2']+[f'R{i}' for i in [1,2,3,4,5,6,7,8,11,20]]+[f'C{i}' for i in [1,2,3,4,5,6,8,9,10,12,13,14,15,16,17,18]]
for ref in keep:
 p=copy.deepcopy(baseline['parts'][ref]);p.pop('xy');p.pop('id');p['origin']='v3.5 / PCB3';p['fit']=True;p['notes']=''
 p['footprint_uuid']=use_fp(pa[baseline['parts'][ref]['id']]['Footprint'])
 for n,b in p['pins'].items():b['net']=alias.get(b['net'],b['net'])
 parts[ref]=p
# Input TVS is now on the switched battery rail; its 6 V rating is ESD only.
parts['D2']['pins']['1']['net']='VBAT_SW';parts['D2']['notes']='Battery-input ESD only; not reverse-polarity or overcharge protection.'
parts['C1']['notes']='LDO input bypass on 3V6.'
parts['C3']['notes']='Local nRF VDD bypass at AD23.'
parts['C4']['notes']='nRF VDD bulk at W1.'
parts['C18']['notes']='nRF reset filter; enable P0.18 nRESET in UICR.'
# Footprint document helper. Dimensions are millimetres here; EPRO storage is mil.
F=1000/25.4
def footprint(name,pads,body=None,note='',kicad_file=None):
 d=doc('FOOTPRINT',name,{'title':name,'description':note,'tags':['Bow v5 local'],'source':''})
 for h,b in next(iter(fpdocs.values()))['rows']:
  if h['type'] in ('LAYER','CANVAS','ACTIVE_LAYER'):add(d,h['type'],copy.deepcopy(b),h['id'])
 for i,p in enumerate(pads):
  num,x,y,w,ht,*extra=p;shape=extra[0] if extra else 'RECT';hole=extra[1] if len(extra)>1 else None
  dp={'padType':'ELLIPSE' if shape=='CIRCLE' else 'RECT','width':w*F,'height':ht*F,'radius':0}
  add(d,'PAD',dict(groupId=0,netName='',layerId=12 if hole else 1,num=str(num),centerX=x*F,centerY=y*F,padAngle=0,hole=hole,defaultPad=dp,specialPad=[],padOffsetX=0,padOffsetY=0,relativeAngle=0,plated=True,padType='NORMAL',topSolderExpansion=0,bottomSolderExpansion=0,topPasteExpansion=-3937 if hole else 0,bottomPasteExpansion=-3937,locked=False,zIndex=i,connectMode=None,spokeSpace=None,spokeWidth=None,spokeAngle=None,padLen=0),'pad'+str(i))
 if body:
  w,h=body
  for i,(a,b,c,e) in enumerate([(-w/2,-h/2,w/2,-h/2),(w/2,-h/2,w/2,h/2),(w/2,h/2,-w/2,h/2),(-w/2,h/2,-w/2,-h/2)]):
   add(d,'LINE',dict(groupId=0,netName='',layerId=13,startX=a*F,startY=b*F,endX=c*F,endY=e*F,width=.1*F,locked=False,zIndex=0),'body'+str(i))
 fpdocs[d['head']['uuid']]=d;return d['head']['uuid']
def kicad_fp(file,name):
 t=(ROOT/'sources'/file).read_text();pads=[]
 # The downloaded legacy KiCad files use one-line pad records. Ignore paste-only/NPTH.
 for m in re.finditer(r'\(pad\s+("[^"]*"|\S+)\s+smd\s+(\w+)\s+\(at\s+([\d.-]+)\s+([\d.-]+)(?:\s+[\d.-]+)?\)\s+\(size\s+([\d.-]+)\s+([\d.-]+)\)\s+\(layers\s+([^)]*)\)',t):
  n,shape,x,y,w,h,layers=m.groups();n=n.strip('"')
  if 'F.Cu' not in layers:continue
  pads.append((n,float(x),float(y),float(w),float(h),'CIRCLE' if shape=='circle' else 'RECT'))
 assert pads,file
 return footprint(name,pads,(7,7) if 'Nordic' in file else ((5.75,4.05) if 'JST' in file else (8.5,3.5)),note='Pad geometry imported from KiCad official library; inspect solder mask, paste and courtyard before PCB release. '+file)
fp_nrf=kicad_fp('Nordic_AQFN-73-1EP_7x7mm_P0.5mm.kicad_mod','Nordic_AQFN73_7x7_LOCAL')
fp_sw=kicad_fp('SW_SPDT_CK-JS102011SAQN.kicad_mod','CK_JS102011SAQN_LOCAL')
fp_c0603=footprint('C0603_LOCAL',[(1,-.8,0,.9,.95),(2,.8,0,.9,.95)],(1.6,.8),'Generic IPC-style 0603; verify selected MPN.')
fp_lpower=footprint('LPS3015_LOCAL',[(1,-1.1,0,.9,2.6),(2,1.1,0,.9,2.6)],(3,3),'Provisional power-inductor land pattern; replace with selected manufacturer recommendation before PCB release.')
fp_tps=footprint('TI_DSK0010A_WSON10_2.5x2.5',[(str(i+1),-1.15,-1+i*.5,.6,.25) for i in range(5)]+[(str(10-i),1.15,-1+i*.5,.6,.25) for i in range(5)]+[('11',0,0,1.2,2)],(2.5,2.5),'TI TPS63030 datasheet DSK0010A example land pattern; EP=11. Stencil windowing/thermal vias require PCB review.')
fp_bat=kicad_fp('JST_GH_SM02B-GHS-TB_1x02-1MP_P1.25mm_Horizontal.kicad_mod','JST_GH_SM02B_BATTERY')
fp_xtal=footprint('ABRACON_ABM11W_2016',[(1,-.6375,.4875,.875,.775),(2,.6375,.4875,.875,.775),(3,.6375,-.4875,.875,.775),(4,-.6375,-.4875,.875,.775)],(2,1.6),'Abracon ABM11W datasheet p5 recommended land pattern, top view. Pins 2 and 4 ground.')
fp_lf=footprint('ABRACON_ABS07_3215',[(1,-1.25,0,1.1,1.9),(2,1.25,0,1.1,1.9)],(3.2,1.5),'Abracon ABS07 datasheet p4 recommended land pattern.')
# ANT1 intentionally has no generic 2-pad footprint: its distributed copper network
# and R43..R50 locations must be imported together from 1001312-01 reference Gerbers.
fp_r=parts['R3']['footprint_uuid'];fp_c=parts['C3']['footprint_uuid']
def new(ref,mpn,pins,footprint_id,value='',names=None,notes='',fit=True,origin='New v5 circuit'):
 parts[ref]={'model':mpn,'value':value,'supplier':'','footprint':meta(fpdocs[footprint_id])['title'] if footprint_id else '1001312-01 integrated copper layout REQUIRED',
  'footprint_uuid':footprint_id,'pins':{str(n):{'name':(names or {}).get(str(n),str(n)),'net':net} for n,net in pins.items()},'fit':fit,'notes':notes,'origin':origin}
def passive(ref,val,a,b,fp=None,mpn=None,notes='',fit=True):
 new(ref,mpn or ('SPEC '+val),{'1':a,'2':b},fp or (fp_c if ref.startswith('C') else fp_r),val,notes=notes,fit=fit)
new('J4','SM02B-GHS-TB(LF)(SN)',{'1':'VBAT','2':'GND','MP':''},fp_bat,names={'1':'BAT+','2':'BAT-','MP':'MOUNT'},notes='Protected 1S Li-ion, nominal 3.7 V, 4.2 V maximum. External charger only.')
new('SW1','JS102011SAQN',{'1':'VBAT','2':'VBAT_SW','3':'','MP1':'','MP2':''},fp_sw,names={'1':'ON','2':'COMMON','3':'OFF','MP1':'MOUNT','MP2':'MOUNT'},notes='SPDT common pin 2. Pin 3 open. Metal mounting pads remain isolated.')
# Reconcile switch mechanical pad numbering to the exact library, without guessing.
swpads=[b['num'] for h,b in fpdocs[fp_sw]['rows'] if h['type']=='PAD' and b['num']]
parts['SW1']['pins']={n:{'name':{'1':'ON','2':'COMMON','3':'OFF'}.get(n,'MOUNT'),'net':{'1':'VBAT','2':'VBAT_SW'}.get(n,'')} for n in dict.fromkeys(swpads)}
new('U6','TPS63030DSKR',{'1':'3V6','2':'SW_L2','3':'GND','4':'SW_L1','5':'VBAT_SW','6':'VBAT_SW','7':'VBAT_SW','8':'VBAT_SW','9':'GND','10':'BUCK_FB','11':'GND'},fp_tps,names=dict(zip(map(str,range(1,12)),['VOUT','L2','PGND','L1','VIN','EN','PS/SYNC','VINA','GND','FB','EP'])),notes='PS/SYNC high: forced PWM. EP/PGND/GND common ground; compact switching loop.')
passive('L1','1.5uH','SW_L1','SW_L2',fp_lpower,'LPS3015-152MRC',notes='Verify exact land pattern; Isat must exceed worst-case peak current including startup, target >=1.5 A.')
for r,a in [('C30','VBAT_SW'),('C31','3V6'),('C32','3V6')]:passive(r,'10uF 10V X7R',a,'GND',fp_c0603,notes='Check DC-bias effective capacitance; C31+C32 >=10uF effective at 3.6 V.')
passive('C33','100nF','VBAT_SW','GND',notes='Place directly at U6 VINA pin 8.')
passive('R30','620k 0.1%','3V6','BUCK_FB');passive('R31','100k 0.1%','BUCK_FB','GND')
passive('R32','1M 1%','VBAT_SW','VBAT_SENSE');passive('R33','1M 1%','VBAT_SENSE','GND');passive('C34','100nF','VBAT_SENSE','GND',notes='SAADC long acquisition time, >=0.5 s settling after power-on; 4.2 V battery -> 2.1 V.')
# Physical QIAA pin names, including all unused pins, from Nordic pin assignments.
raw='''A8 P0.31/AIN7
A10 P0.29/AIN5
A12 P0.02/AIN0
A14 P1.15
A16 P1.13
A18 DEC2
A20 P1.10
A22 VDD
A23 XC2
B1 VDD
B3 DCC
B5 DEC4
B7 VSS
B9 P0.30/AIN6
B11 P0.28/AIN4
B13 P0.03/AIN1
B15 P1.14
B17 P1.12
B19 P1.11
B24 XC1
C1 DEC1
D2 P0.00/XL1
D23 DEC3
E24 DEC6
F2 P0.01/XL2
F23 VSS_PA
G1 P0.26
H2 P0.27
H23 ANT
J1 P0.04/AIN2
J24 P0.10/NFC2
K2 P0.05/AIN3
L1 P0.06
L24 P0.09/NFC1
M2 P0.07
N1 P0.08
N24 DEC5
P2 P1.08
P23 P1.07
R1 P1.09
R24 P1.06
T2 P0.11
T23 P1.05
U1 P0.12
U24 P1.04
V23 P1.03
W1 VDD
W24 P1.02
Y2 VDDH
Y23 P1.01
AA24 SWDCLK
AB2 DCCH
AC5 DECUSB
AC9 P0.14
AC11 P0.16
AC13 P0.18/nRESET
AC15 P0.19
AC17 P0.21
AC19 P0.23
AC21 P0.25
AC24 SWDIO
AD2 VBUS
AD4 D-
AD6 D+
AD8 P0.13
AD10 P0.15
AD12 P0.17
AD14 VDD
AD16 P0.20
AD18 P0.22
AD20 P0.24
AD22 P1.00
AD23 VDD
EP VSS'''
nrf_names=dict(s.split() for s in raw.splitlines())
assigned={'A12':'VBAT_SENSE','A22':'3V3','A23':'HF_XC2','B1':'3V3','B5':'DEC4_6','B7':'GND','B24':'HF_XC1','C1':'DEC1','D2':'LF_XL1','D23':'DEC3','E24':'DEC4_6','F2':'LF_XL2','F23':'GND','H23':'RF_RAW','L1':'LED_STATUS_N','N24':'DEC5','T2':'ADC_DRDY','U1':'IMU_DRDY','W1':'3V3','Y2':'3V3','AA24':'SWCLK','AC9':'SPI_MOSI','AC11':'ADC_CS','AC13':'NRST','AC24':'SWDIO','AD2':'GND','AD8':'SPI_SCK','AD10':'SPI_MISO','AD12':'IMU_CS','AD14':'3V3','AD23':'3V3','EP':'GND'}
new('U3','nRF52840-QIAA-R',{n:assigned.get(n,'') for n in nrf_names},fp_nrf,names=nrf_names,notes='Normal VDD LDO mode (reference configuration 6); DCDCEN=0 and DCDCEN0=0. VBUS=GND, VDDH=VDD. Build F or later preferred.')
assert set(nrf_names)=={b['num'] for h,b in fpdocs[fp_nrf]['rows'] if h['type']=='PAD'}
for r,v,n,fp,note in [('C40','100nF','DEC1',fp_c,'Local DEC1 bypass'),('C41','1uF','DEC4_6',fp_c0603,'B5 DEC4 and E24 DEC6 must be joined'),('C42','100pF C0G','DEC3',fp_c,'Local DEC3 bypass'),('C43','820pF C0G','DEC5',fp_c,'Fit for older Dxx builds; DNP for Fxx or later. Confirm silicon build before assembly.'),('C44','1uF','3V3',fp_c0603,'At B1'),('C45','100nF','3V3',fp_c,'At A22'),('C46','100nF','3V3',fp_c,'At AD14'),('C47','100nF','3V3',fp_c,'At W1, beside C4')]:
 passive(r,v,n,'GND',fp,notes=note,fit=r!='C43')
new('Y1','ABM11W-32.0000MHZ-8-B1U-T3',{'1':'HF_XC1','2':'GND','3':'HF_XC2','4':'GND'},fp_xtal,names={'1':'X1','2':'CASE','3':'X2','4':'CASE'},notes='32 MHz CL8pF, ESR<=50 ohm; +/-10ppm initial, +/-10ppm stability (-20..+70 C). Include aging/load error in 40ppm RF budget.')
new('Y2','ABS07-32.768KHZ-9-1-T',{'1':'LF_XL1','2':'LF_XL2'},fp_lf,notes='CL9pF, ESR<=70kohm, +/-10ppm at 25 C. Temperature drift is additional; advertise conservative LF SCA=500ppm until characterized.')
for r,n in [('C60','HF_XC1'),('C61','HF_XC2'),('C62','LF_XL1'),('C63','LF_XL2')]:passive(r,'12pF C0G',n,'GND',notes='Nordic reference start value; verify effective CL with final crystal and PCB parasitics.')
passive('C50','1.0pF C0G','RF_RAW','GND',notes='Nordic 4-element RF match, position C3.')
passive('L40','4.7nH RF','RF_RAW','RF_MID',notes='Nordic position L1; high-Q RF inductor, 0402.')
passive('C51','1.2pF C0G','RF_MID','GND',notes='Nordic position C4.')
passive('L41','2.2nH RF','RF_MID','RF_50',notes='Nordic position L5; output is 50-ohm reference plane.')
passive('L42','4.7nH RF +/-0.1nH','RF_50','GND',notes='AVX P1, initial demo-board matching value only.')
passive('C53','DNP tuning','RF_50','GND',fit=False,notes='AVX P2. Same INPUT side of R42 as P1, per AVX drawing.')
passive('R42','0R','RF_50','ANT_FEED',notes='AVX S1. Antenna-side tuning, not Nordic radio matching.')
new('ANT1','1001312',{'1':'ANT_FEED','2':'GND'},None,names={'1':'FEED','2':'GROUND'},notes='2.0x1.2x0.55 mm. MUST use 1001312-01 2.4 GHz copper/keepout pattern; no generic footprint assigned.')
for i in range(8):passive('R'+str(43+i),'0R' if i==0 else 'DNP tuning','ANT_FEED','GND',fit=i==0,notes=f'AVX distributed shorting position R{i+1}; NOT a lumped shunt next to feed. Fixed copper path length is part of antenna.')
# Every unused physical pin is accounted for separately from an electrical net.
for r,p in parts.items():
 for n,b in p['pins'].items():
  if not b['net']:nc[r+'.'+n]='Intentionally unused / mechanical / reserved; do not connect.'
# Explicit sheets and readable placements. Four columns of net-labelled components.
sheets=[('01 Power','Battery -> 3.6 V buck-boost -> 3.3 V low-noise LDO'),('02 Pressure','Original bridge excitation, completion resistors and ADC filters'),('03 Motion and service','Original IMU, sensor interrupts, SWD and status LED'),('04 BLE controller','nRF52840-QIAA / physical pad names / all pins accounted for'),('05 Clocks and bypass','Normal VDD LDO mode; external HF and LF crystals'),('06 RF and antenna','Nordic 4-element match + AVX 1001312-01 reference topology')]
placements={}
def place(r,s,x,y):placements[r]=(s,x,y)
def grid(rs,s,start=530,step=100):
 for i,r in enumerate(rs):place(r,s,[230,575,920,1265][i%4],start+(i//4)*step)
place('J4',0,230,230);place('SW1',0,570,230);place('U6',0,920,260);place('U4',0,1265,395)
grid(['D2','L1','R30','R31','C30','C31','C32','C33','C1','C2','R32','R33','C34'],0)
place('J2',1,270,245);place('U1',1,1040,280)
grid(['R1','R2','R5','R6','R3','R4','C13','C12','C16','C17','C14','C15','R7','C5','C6','C8'],1,start=520)
place('U2',2,410,260);place('J3',2,1130,260)
grid(['R8','C9','C10','R11','C18','R20','LED1'],2,start=570,step=120)
place('U3',3,750,510)
grid(['C3','C4','C40','C41','C42','C43','C44','C45','C46','C47'],4,start=250,step=100)
place('Y1',4,410,655);place('Y2',4,1110,655)
grid(['C60','C61','C62','C63'],4,start=835)
place('ANT1',5,1130,230)
grid(['C50','L40','C51','L41','L42','C53','R42','R43','R44','R45','R46','R47','R48','R49','R50'],5,start=460,step=110)
assert set(placements)==set(parts),(set(parts)-set(placements),set(placements)-set(parts))
# Symbols use standard EPRO PIN + Pin Number/Name/Type attributes, not pictures.
def symbol(r,p):
 d=doc('SYMBOL',r,{'title':'Bow_v5_'+r,'description':p['notes'],'tags':['Bow v5'],'docType':2,'source':''});part='Bow_v5_'+r+'.1'
 add(d,'CANVAS',{'originX':0,'originY':0},'CANVAS')
 simple=len(p['pins'])==2 and r[0] in 'RCL'
 width=160 if r=='U3' else (130 if r in ('U1','U2') else 88)
 pinlist=list(p['pins']);left=pinlist[:math.ceil(len(pinlist)/2)];right=pinlist[len(left):]
 # Left all power and RF at U3? Keep physical table order; names explicit.
 height=max(len(left),len(right))*20+20 if not simple else 10
 if simple:width=14
 add(d,'PART',{'BBOX':[-width,-height/2,width,height/2],'title':part},part)
 attr(d,'','Symbol','Bow_v5_'+r,part=part);attr(d,'','Designator',re.sub(r'\d+','?',r),part=part)
 if simple and r.startswith('C'):
  for i,x in enumerate([-4,4]):add(d,'LINE',dict(partId=part,groupId='',locked=False,zIndex=0,startX=x,startY=-10,endX=x,endY=10,strokeColor=None,strokeStyle=None,strokeWidth=1),f'plate{i}')
  for i,(x1,x2) in enumerate([(-14,-4),(4,14)]):add(d,'LINE',dict(partId=part,groupId='',locked=False,zIndex=0,startX=x1,startY=0,endX=x2,endY=0,strokeColor=None,strokeStyle=None,strokeWidth=1),f'lead{i}')
 else:add(d,'RECT',dict(partId=part,groupId='',locked=False,zIndex=0,dotX1=-width,dotY1=-height/2,dotX2=width,dotY2=height/2,radiusX=0,radiusY=0,rotation=0,strokeColor=None,strokeStyle=None,fillColor=None,strokeWidth=1,fillStyle=None),'outline')
 coords={}
 for side,ns in [(-1,left),(1,right)]:
  for i,n in enumerate(ns):
   x=side*(width+20);y=0 if simple else -height/2+20+i*20;pid='pin_'+n
   add(d,'PIN',dict(partId=part,groupId='',locked=False,zIndex=1,display=True,x=x,y=y,length=20,rotation=0 if side==-1 else 180,color=None,pinShape='NONE'),pid)
   # Drawing name includes no network: names/numbers are authoritative physical pins.
   name=p['pins'][n]['name']; name=name.replace('RESV/','') if len(name)>26 else name
   if r=='U1' and n=='8':name='AIN7 / DRDY'
   if r=='U2':name={'1':'AP_SDO','2':'RESV/AUX1_SDI','3':'RESV/AUX1_SCLK','4':'INT1','5':'VDDIO','6':'GND','7':'RESV','8':'VDD','9':'INT2/FSYNC','10':'RESV/AUX1_CS','11':'RESV/AUX1_SDO','12':'AP_CS','13':'AP_SCLK','14':'AP_SDI'}.get(n,name)
   attr(d,pid,'Pin Name',name,-side*(0)+side*(width-5),y+3,not simple,'RIGHT_MIDDLE' if side==1 else 'LEFT_MIDDLE',9,part)
   attr(d,pid,'Pin Number',n,side*(width+9),y-4,True,'CENTER_BOTTOM',7,part)
   # Undefined is the known valid native enum; separate verification handles roles.
   attr(d,pid,'Pin Type','Undefined',part=part)
   coords[n]=(x,y,side)
 libs.append(d);symbols[r]=(d['head']['uuid'],part);visuals[r]={'width':width,'height':height,'simple':simple,'pins':coords}
 return d['head']['uuid']
for r,p in parts.items():
 sy=symbol(r,p);dv=doc('DEVICE',r,{'title':p['model'],'tags':['Bow v5'],'source':'','images':[],'attributes':{'Symbol':sy,'Footprint':p['footprint_uuid'],'Designator':re.sub(r'\d+','?',r),'Manufacturer Part':p['model'],'Value':p['value'],'Supplier Part':p['supplier'],'Add into BOM':'yes' if p['fit'] else 'no','Convert to PCB':'yes','Name':'={Value}' if p['value'] else '={Manufacturer Part}','Description':p['notes'],'SymbolName':json.dumps({'name':'Bow_v5_'+r,'uuid':sy,'source':''}),'FootprintName':json.dumps({'name':p['footprint'],'uuid':p['footprint_uuid'],'source':''}) if p['footprint_uuid'] else None}})
 p['device_uuid']=dv['head']['uuid'];p['symbol_uuid']=sy;libs.append(dv)
board=doc('BOARD','Wireless',{'title':'Bow-v5-BLE','zIndex':1});sch=doc('SCH','Wireless',{'title':'Bow-v5-BLE','source':'','board':board['head']['uuid'],'zIndex':1})
pages=[]
notes={0:['J4: protected 1S Li-ion, 4.2 V maximum. Unplug battery for external charging.','SW1.2 = COMMON; pin 3 open. No charger or cell protection is included on this board.','3V6 = 0.5 x (1 + 620k/100k). PS/SYNC high selects forced PWM.','VBAT_SENSE = VBAT_SW / 2. Allow 0.5 s settling; long SAADC acquisition.'],1:['Topology, values, 3V3 excitation and pin polarities retained from v3.5 / PCB3.','AIN1 - AIN0: half bridge. AIN2 - AIN3: full bridge. REFOUT only bypassed by C8.','Target: OSR256, PGA32, AVDD reference, alternating 500 us slots, 1000 SPS per bridge.'],2:['IMU: 1600 Hz, 20-bit HiRes FIFO, original range/filter configuration.','J3.2 = VTref sense ONLY. No debugger power injection while battery supply is present.','No LTC input. Bluetooth synchronization requires new firmware and accuracy validation.'],3:['Normal VDD LDO: VDDH=3V3, VBUS=GND; DCC/DCCH/DEC2/DECUSB left open.','All unconnected pin ends have an NC mark. EP, B7 and F23 are ground.','SPI mode 3 at 4 MHz; enable P0.18 nRESET in UICR. Keep both DC/DC regulators disabled.'],4:['C43: DNP for silicon build Fxx and later; fit 820 pF for older Dxx builds.','Y1: 32 MHz CL8pF, -20..+70 C. Y2: 32.768 kHz CL9pF; LF SCA=500ppm initially.','12 pF loads are reference starting values; verify effective CL on final PCB.'],5:['RF_RAW -> L40 -> RF_MID -> L41 -> RF_50 -> R42 -> ANT_FEED.','Nordic: C50=1pF, L40=4.7nH, C51=1.2pF, L41=2.2nH. Copy reference placement.','AVX: L42=P1, C53=P2(DNP), R42=S1, R43..R50=R1..R8. Values require VNA tuning.','R43 is a DISTRIBUTED shorting strap at AVX R1 position. Do not place it at the feed.','ANT1 footprint intentionally unassigned: import the full 1001312-01 copper pattern.']}
# Annotation device carries visible attributes, using the same mechanism as drawing frames.
an_sym=doc('SYMBOL','Annotation',{'title':'Bow_annotation','description':'','tags':[],'docType':2,'source':''});add(an_sym,'PART',{'BBOX':[0,0,0,0],'title':'Bow_annotation.1'},'Bow_annotation.1');libs.append(an_sym)
an_dev=doc('DEVICE','Annotation',{'title':'Bow_annotation','source':'','tags':[],'attributes':{'Symbol':an_sym['head']['uuid'],'Add into BOM':'no','Convert to PCB':'no','Designator':'','Name':'Bow annotation'}});libs.append(an_dev)
def note(d,text,x,y,size=12,align='LEFT_BOTTOM'):
 cid=uid(d['head']['uuid']+text+str(x)+str(y));add(d,'COMPONENT',dict(partId='Bow_annotation.1',x=x,y=y,rotation=0,isMirror=False,attrs={'Footprints':'[]','Devices':'[]','Symbols':'[]'},zIndex=0),cid)
 attr(d,cid,'Symbol',an_sym['head']['uuid']);attr(d,cid,'Device',an_dev['head']['uuid']);attr(d,cid,'Name',text,x,y,True,align=align,size=size)
for si,(title,subtitle) in enumerate(sheets):
 d=doc('SCH_PAGE',title,{'title':title,'schematic':sch['head']['uuid'],'source':'','zIndex':si+1});pages.append(d)
 note(d,'BOW v5 BLE | '+title,40,35,24);note(d,subtitle,40,68,14)
 note(d,'SCHEMATIC REVIEW / NOT A ROUTED PCB / 2026-11-05',40,95,11)
 for j,t in enumerate(notes[si]):note(d,t,40,945+j*20,11)
 for r,(ps,x,y) in placements.items():
  if ps!=si:continue
  p=parts[r];v=visuals[r];sy,part=symbols[r];cid=uid('component'+r)
  add(d,'COMPONENT',dict(partId=part,x=x,y=y,rotation=0,isMirror=False,attrs={'Footprints':'[]','Devices':'[]','Symbols':'[]','DeviceName':json.dumps({'name':p['model'],'uuid':p['device_uuid'],'source':''}),'FootprintName':None,'pinClass':{},'differentialPairClass':{}},zIndex=1),cid)
  for k,val in [('Symbol',sy),('Device',p['device_uuid']),('Footprint',p['footprint_uuid']),('Unique ID','bow-v5-'+r)]:attr(d,cid,k,val)
  attr(d,cid,'Designator',r,x,y-v['height']/2-20,True,'CENTER_BOTTOM',12)
  # Short display label; full MPN and notes remain in device / BOM.
  label=p['value'] or p['model'];label=label.replace('SPEC ','')
  if r=='Y1':label='32 MHz / CL8pF / ABM11W'
  if r=='Y2':label='32.768 kHz / CL9pF / ABS07'
  if r=='J2':label='Sensor header 1x5 / 2.54 mm'
  attr(d,cid,'Name',label+(' [DNP]' if not p['fit'] else ''),x,y+v['height']/2+20,True,'CENTER_TOP',10)
  for n,(dx,dy,side) in v['pins'].items():
   X,Y=x+dx,y+dy;net=p['pins'][n]['net']
   if not net:
    # Standard graphics mark, separately audited by nc_pin manifest; not an ERC flag.
    note(d,'x NC',X+side*6,Y,8,'RIGHT_MIDDLE' if side==-1 else 'LEFT_MIDDLE');continue
   wid=uid('wire'+r+'.'+n);end=X+side*35
   add(d,'WIRE',{'zIndex':1},wid)
   add(d,'LINE',dict(startX=X,startY=Y,endX=end,endY=Y,lineGroup=wid,fillColor=None,fillStyle=None,strokeColor=None,strokeStyle=None,strokeWidth=1),uid('line'+r+'.'+n))
   attr(d,wid,'NET',net,end+side*3,Y+3,True,'RIGHT_MIDDLE' if side==-1 else 'LEFT_MIDDLE',10)
   attr(d,wid,'Relevance','[]')
# Archive includes only the new schematic, its board container and required libraries.
docs=libs+list(fpdocs.values())+[board,sch]+pages
lines=[json.dumps(h,ensure_ascii=False,separators=(',',':'))+'||'+json.dumps(b,ensure_ascii=False,separators=(',',':')) for d in docs for h,b in d['rows']]
with zipfile.ZipFile(ROOT/'Bow-v5-BLE.epro2','w',zipfile.ZIP_DEFLATED) as out:
 out.writestr('project2.json',json.dumps({'title':'Bow-v5-BLE','cbb_project':False,'editorVersion':'4.1.93','introduction':'Battery/BLE schematic derived from v3.5','description':'Schematic review; PCB layout, RF tuning and firmware port required.','custom_tags':'[]'},ensure_ascii=False,indent=2))
 out.writestr('Bow-v5-BLE.epru','\n'.join(lines)+'\n')
networks=defaultdict(list)
for r,p in parts.items():
 for n,b in p['pins'].items():
  if b['net']:networks[b['net']].append(r+'.'+n)
manifest={'revision':'v5-ble schematic 0.1','status':'schematic_review_not_manufacturing_release','baseline':'v3.5.epro2 / PCB3','baseline_sha256':hashlib.sha256(BASE.read_bytes()).hexdigest(),'decisions':{'ltc':'removed; BLE clock sync','sampling':'unchanged rate/resolution targets; firmware port required','battery':'protected 1S Li-ion / external charge','radio':'nRF52840 BLE2M / AVX1001312'},'parts':parts,'nets':dict(networks),'nc_pins':nc,'placements':placements,'visuals':visuals,'sheets':sheets,'sheet_notes':notes,'retained_refs':keep,'net_aliases':alias,'unassigned_footprints':['ANT1'],'provisional_footprints':['L1']}
(ROOT/'circuit.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
(ROOT/'bom.json').write_text(json.dumps([{'reference':r,**{k:p[k] for k in ['model','value','supplier','footprint','fit','notes','origin']}} for r,p in sorted(parts.items(),key=lambda i:key(i[0]))],ensure_ascii=False,indent=2)+'\n')
print(f'Built {len(parts)} components, {len(networks)} nets, {len(pages)} schematic sheets, {len(nc)} explicit unused pins.')
print(ROOT/'Bow-v5-BLE.epro2')
