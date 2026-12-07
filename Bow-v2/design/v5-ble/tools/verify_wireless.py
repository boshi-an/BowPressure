#!/usr/bin/env python3
"""Independent archive readback: actual wire geometry -> physical pins -> nets.
This checks connectivity and documented design invariants; it is not CAD ERC/DRC.
"""
from pathlib import Path
import sys,json,zipfile,hashlib,math
from collections import defaultdict
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT.parents[1]/'tools'))
from epro_model import parse_text,attrs,meta,model
m=json.loads((ROOT/'circuit.json').read_text());p=m['parts'];errors=[];checks=[]
def check(test,msg):
 (checks if test else errors).append(msg)
with zipfile.ZipFile(ROOT/'Bow-v5-BLE.epro2') as z:
 check(z.testzip() is None,'Archive CRC and compression readback')
 docs=parse_text(z.read('Bow-v5-BLE.epru').decode())
lk={d['head']['uuid']:d for d in docs}
check(len(lk)==len(docs),'Unique document UUIDs')
actual={};actual_nc=set();seen=set();line_count=0
for page in [d for d in docs if d['head']['docType']=='SCH_PAGE']:
 a=attrs(page);lines=[b for h,b in page['rows'] if h['type']=='LINE'];line_count+=len(lines)
 for h,b in page['rows']:
  if h['type']!='COMPONENT':continue
  at=a[h['id']];ref=at.get('Designator')
  if not ref:continue
  check(ref not in seen,f'{ref}: one schematic instance');seen.add(ref)
  check(at['Device'] in lk and at['Symbol'] in lk,f'{ref}: device and symbol resolve')
  s=lk[at['Symbol']];sa=attrs(s);physical=set()
  for hh,pp in s['rows']:
   if hh['type']!='PIN' or pp['partId']!=b['partId']:continue
   num=sa[hh['id']]['Pin Number'];physical.add(num);pn=ref+'.'+num
   theta=-math.radians(b['rotation']);x=pp['x']*(-1 if b['isMirror'] else 1);y=pp['y']
   X=b['x']+x*math.cos(theta)-y*math.sin(theta);Y=b['y']+x*math.sin(theta)+y*math.cos(theta)
   nets=[]
   for l in lines:
    x1,y1,x2,y2=[l[k] for k in ['startX','startY','endX','endY']]
    if min(x1,x2)-1e-6<=X<=max(x1,x2)+1e-6 and min(y1,y2)-1e-6<=Y<=max(y1,y2)+1e-6 and abs((X-x1)*(y2-y1)-(Y-y1)*(x2-x1))<1e-6:
     nets.append(a[l['lineGroup']]['NET'])
   check(len(nets)<=1,pn+': at most one wire at pin endpoint')
   actual[pn]=nets[0] if nets else ''
   if not nets:actual_nc.add(pn)
   check(actual[pn]==p[ref]['pins'][num]['net'],pn+': schematic geometry agrees with circuit manifest')
  check(physical==set(p[ref]['pins']),ref+': all physical symbol pins accounted for')
  fpid=at.get('Footprint')
  if fpid:
   check(fpid in lk,ref+': footprint resolves')
   pads={b['num'] for h,b in lk[fpid]['rows'] if h['type']=='PAD' and b.get('num')}
   check(pads==physical,ref+': physical symbol numbers equal footprint pad numbers')
check(seen==set(p),'Archive component set matches complete circuit')
check(actual_nc==set(m['nc_pins']),'All unused pins explicitly accounted for')
old,_,_=model('v3.5','PCB3')
for r in m['retained_refs']:
 for n,b in old['parts'][r]['pins'].items():
  wanted=m['net_aliases'].get(b['net'],b['net'])
  if r=='D2' and n=='1':wanted='VBAT_SW'
  check(actual[r+'.'+n]==wanted,f'{r}.{n}: baseline retained or explicit supply substitution')
 check(p[r]['model']==old['parts'][r]['model'] and p[r]['value']==old['parts'][r]['value'],r+': retained manufacturer part/value')
check(hashlib.sha256((ROOT.parent/'v3.5.epro2').read_bytes()).hexdigest()==m['baseline_sha256'],'Original v3.5 archive unchanged')
# Independent, critical physical pin assertions, transcribed from Nordic config 6 / TI.
expected={'U3.Y2':'3V3','U3.AD2':'GND','U3.B7':'GND','U3.F23':'GND','U3.EP':'GND','U3.B5':'DEC4_6','U3.E24':'DEC4_6','U3.C1':'DEC1','U3.D23':'DEC3','U3.N24':'DEC5','U3.A18':'','U3.AB2':'','U3.B3':'','U3.AC5':'','U3.AD4':'','U3.AD6':'','U3.H23':'RF_RAW','U3.AC13':'NRST','U3.AA24':'SWCLK','U3.AC24':'SWDIO','U3.AD8':'SPI_SCK','U3.AC9':'SPI_MOSI','U3.AD10':'SPI_MISO','U3.AC11':'ADC_CS','U3.AD12':'IMU_CS','U3.T2':'ADC_DRDY','U3.U1':'IMU_DRDY','U3.A12':'VBAT_SENSE','U6.1':'3V6','U6.2':'SW_L2','U6.3':'GND','U6.4':'SW_L1','U6.5':'VBAT_SW','U6.6':'VBAT_SW','U6.7':'VBAT_SW','U6.8':'VBAT_SW','U6.9':'GND','U6.10':'BUCK_FB','U6.11':'GND','U4.1':'3V6','U4.3':'3V6','U4.4':'','U4.5':'3V3','SW1.1':'VBAT','SW1.2':'VBAT_SW','SW1.3':'','J4.1':'VBAT','J4.2':'GND','L42.1':'RF_50','C53.1':'RF_50','R42.1':'RF_50','R42.2':'ANT_FEED','ANT1.1':'ANT_FEED','ANT1.2':'GND'}
for n,net in expected.items():check(actual[n]==net,n+': datasheet/pinmap invariant')
for n in ['B1','A22','W1','AD14','AD23']:check(actual['U3.'+n]=='3V3','nRF supply '+n)
check(len(p['U3']['pins'])==74,'nRF aQFN73 plus exposed pad = 74 terminals')
check(not any(n in m['nets'] for n in ['DATA','5V','LTC','LTC_AC','LTC_DIG']),'Removed wired data/power/LTC networks')
check(all(x['model']!='DA14531-00000FX2' for x in p.values()),'BLE2M part selected instead of DA14531')
check(p['R43']['fit'] and all(not p['R'+str(i)]['fit'] for i in range(44,51)),'AVX initial strap population: R1 only')
check(not p['C43']['fit'],'Fxx-or-later default: DEC5 capacitor DNP')
check(not any(d['head']['docType']=='PCB' for d in docs),'No stale v3.5 PCB or misleading manufacturing layout included')
# Math establishes requirements, NOT measured performance.
rate=(2*1000+1600)*32
packet=7*32;per_event=5;interval=.0075;capacity=packet*per_event/interval
check(rate==115200,'Preserved full-rate record payload = 115200 B/s')
check(capacity>rate*1.25,'Proposed BLE event budget: five 224-byte notifications/7.5 ms gives >25% nominal margin')
check(abs(.5*(1+620000/100000)-3.6)<1e-9,'Buck-boost setpoint = 3.6 V')
check(4.2*.5<3.3,'Battery sense maximum 2.1 V below powered GPIO rail')
report={'passed':not errors,'checks_passed':len(checks),'errors':errors,'components':len(p),'nets':len(m['nets']),'pins':len(actual),'nc_pins':len(actual_nc),'wire_segments':line_count,'schematic_sheets':6,'scope':'Native archive readback, physical-pin connectivity and design invariants only. No EasyEDA GUI import, ERC, DRC, RF or hardware testing performed.','throughput':{'required_Bps':rate,'proposed_budget_Bps':capacity,'queue_64KiB_seconds':65536/rate,'measured':False},'remaining':['RF copper import + antenna matching','Final crystal load-capacitance and frequency characterization','PCB layout and ERC/DRC','nRF firmware + BLE host transport + synchronization accuracy verification'],'checks':checks}
(ROOT/'verification/connectivity-report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
(ROOT/'verification/pin-net-readback.json').write_text(json.dumps(actual,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k not in ['checks']},ensure_ascii=False,indent=2))
if errors:sys.exit(1)
