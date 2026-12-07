#!/usr/bin/env python3
"""Render the actual EPRO2 schematic primitives to PDF and SVG for review."""
from pathlib import Path
import json,sys,zipfile,math,html
from collections import defaultdict
from reportlab.pdfgen import canvas
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import Paragraph,Table,TableStyle
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib import colors
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT.parents[1]/'tools'))
from epro_model import parse_text,attrs,meta,key
FONT='BowCJK';pdfmetrics.registerFont(TTFont(FONT,'/System/Library/Fonts/Supplemental/Arial Unicode.ttf'))
m=json.loads((ROOT/'circuit.json').read_text());vr=json.loads((ROOT/'verification/connectivity-report.json').read_text())
z=zipfile.ZipFile(ROOT/'Bow-v5-BLE.epro2');ds=parse_text(z.read('Bow-v5-BLE.epru').decode());lk={d['head']['uuid']:d for d in ds}
OUT=ROOT/'Bow-v5-BLE_Review.pdf';W,H=1190.55,841.89;c=canvas.Canvas(str(OUT),pagesize=(W,H));c.setTitle('Bow v5 BLE 电池与无线版本 / 原理图评审');c.setAuthor('BowPressure hardware project')
NAVY='#193653';GREEN='#08796D';GRAY='#61717C';BLUE='#DCEAF2'
svg_pages=[];bounds=[]
class Surface:
 def __init__(self):self.svg=[];self.s=min((W-40)/1500,(H-30)/1100)
 def pos(self,x,y):return 20+x*self.s,H-15-y*self.s
 def line(self,x1,y1,x2,y2,col=NAVY,width=1):
  a,b=self.pos(x1,y1);d,e=self.pos(x2,y2);c.setStrokeColor(colors.HexColor(col));c.setLineWidth(width*self.s);c.line(a,b,d,e)
  self.svg.append(f'<path d="M{x1} {y1} L{x2} {y2}" stroke="{col}" stroke-width="{width}" fill="none"/>')
 def rect(self,x1,y1,x2,y2,col=NAVY,fill='#F6FAFC'):
  x1,x2=sorted([x1,x2]);y1,y2=sorted([y1,y2]);a,b=self.pos(x1,y2);c.setStrokeColor(colors.HexColor(col));c.setFillColor(colors.HexColor(fill));c.setLineWidth(self.s);c.rect(a,b,(x2-x1)*self.s,(y2-y1)*self.s,fill=1)
  self.svg.append(f'<rect x="{x1}" y="{y1}" width="{x2-x1}" height="{y2-y1}" stroke="{col}" fill="{fill}"/>')
 def text(self,t,x,y,size=10,align='LEFT_BOTTOM',col=NAVY):
  t=str(t);wid=pdfmetrics.stringWidth(t,FONT,size);xx=x-wid/2 if align.startswith('CENTER') else x-wid if align.startswith('RIGHT') else x
  yy=y+size if align.endswith('TOP') else y+size*.32 if align.endswith('MIDDLE') else y
  a,b=self.pos(xx,yy);c.setFillColor(colors.HexColor(col));c.setFont(FONT,size*self.s);c.drawString(a,b,t)
  self.svg.append(f'<text x="{xx}" y="{yy}" font-size="{size}" fill="{col}">{html.escape(t)}</text>')
  if xx<0 or xx+wid>1500 or yy>1100 or yy-size<0:bounds.append([t,xx,yy,wid])
 def finish(self):return '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1500 1100" style="background:white;font-family:Arial,Microsoft YaHei,sans-serif">'+''.join(self.svg)+'</svg>'
style=ParagraphStyle('body',fontName=FONT,fontSize=13,leading=21,wordWrap='CJK',textColor=colors.HexColor(NAVY))
def heading(title,sub=''):
 c.setFillColor(colors.HexColor(NAVY));c.setFont(FONT,27);c.drawString(45,H-60,title)
 if sub:c.setFont(FONT,12);c.setFillColor(colors.HexColor(GRAY));c.drawString(45,H-88,sub)
 c.setStrokeColor(colors.HexColor(GREEN));c.line(45,H-105,W-45,H-105)
def paragraph(t,y,width=W-90,size=13):
 sty=ParagraphStyle('p',parent=style,fontSize=size,leading=size*1.55);p=Paragraph(html.escape(t).replace('\n','<br/>'),sty);_,h=p.wrap(width,1000);p.drawOn(c,45,y-h);return y-h-14
def foot():
 c.setFont(FONT,10);c.setFillColor(colors.HexColor(GRAY));c.drawString(45,24,'Bow v5 BLE · 原理图评审版 0.1 · 2026-11-05 · 未完成 PCB / 射频及整机验证');c.drawRightString(W-45,24,str(c.getPageNumber()))
def table(headers,rows,widths,y,size=11):
 sty=ParagraphStyle('cell',parent=style,fontSize=size,leading=size*1.25)
 t=Table([[Paragraph(html.escape(str(v)),sty) for v in row] for row in [headers]+rows],colWidths=widths)
 t.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),colors.HexColor(BLUE)),('ROWBACKGROUNDS',(0,1),(-1,-1),[colors.white,colors.HexColor('#F6F8FA')]),('VALIGN',(0,0),(-1,-1),'TOP'),('TOPPADDING',(0,0),(-1,-1),6),('BOTTOMPADDING',(0,0),(-1,-1),6),('LINEBELOW',(0,0),(-1,0),.6,colors.HexColor(GREEN))]));_,h=t.wrap(W-90,H);assert y-h>42,(y,h);t.drawOn(c,45,y-h);return y-h-18
heading('Bow v5 BLE · 电池与无线版本','基于 v3.5 / PCB3；保留两桥 ADC 与 IMU；用户确认完全无线、保留采样率和精度、单节受保护锂电池外部充电。')
y=H-135
y=paragraph('已实现：六页可编辑嘉立创 EDA Pro 原理图、77 个元件、42 个网络及全部物理引脚连接。U3 改为 nRF52840-QIAA-R，天线为 1001312；移除有线 DATA、5V 和 LTC 输入。原工程没有被覆盖。',y)
y=paragraph('状态：这是电路原理图评审版，未包含已布线 PCB、Gerber 或可运行的 nRF 固件。ANT1 必须作为完整 1001312-01 铜箔结构导入，故没有随意指定通用二脚封装。L1 焊盘和全部器件的阻焊、钢网及庭院需在 PCB 阶段复核。',y)
y=table(['功能','v5 电路 / 实施要求'],[['压力采集','ADS122S14、R1–R8 及原滤波网络保留；每桥 1000 SPS、原数据精度、AVDD 参考。'],['运动采集','ICM-45686、INT1、1600 Hz / 20-bit HiRes FIFO 保留。'],['无线链路','BLE 2M；原 32 字节记录打包通知；满速净数据 115.2 kB/s，接收端必须实测通过。'],['时间同步','取消 LTC 解码；保留设备采样时刻，以独立 BLE 时钟同步消息估计映射及误差。'],['电源','J4 单节受保护锂电池 → SW1 → TPS63030 3.6 V → TPS7A2033 3.3 V。'],['调试','J3 保留 SWD、复位、GND 与 VTref；更换为支持 nRF52840 的调试器。']],[150,950],y)
y=paragraph(f'校验：从生成的 EPRO2 重新读取实际符号、导线与网络标签，检查 {vr["pins"]} 个端子；{vr["checks_passed"]} 项断言通过。该检查不等于 EDA 软件原生 ERC/DRC、PCB 连通性或硬件测试。',y)
foot();c.showPage()
for i,page in enumerate(sorted([d for d in ds if d['head']['docType']=='SCH_PAGE'],key=lambda d:meta(d)['zIndex'])):
 s=Surface();a=attrs(page)
 # Native wire segments first.
 for h,b in page['rows']:
  if h['type']=='LINE':s.line(b['startX'],b['startY'],b['endX'],b['endY'],GREEN)
 for h,b in page['rows']:
  if h['type']!='COMPONENT':continue
  at=a[h['id']];sym=lk[at['Symbol']];x,y=b['x'],b['y'];aa=attrs(sym)
  for hh,p in sym['rows']:
   if p.get('partId')!=b['partId']:continue
   typ=hh['type']
   if typ=='RECT':s.rect(x+p['dotX1'],y+p['dotY1'],x+p['dotX2'],y+p['dotY2'])
   if typ=='LINE':s.line(x+p['startX'],y+p['startY'],x+p['endX'],y+p['endY'])
   if typ=='PIN':
    theta=math.radians(p['rotation']);px,py=x+p['x'],y+p['y'];s.line(px,py,px+p['length']*math.cos(theta),py-p['length']*math.sin(theta))
   if typ=='ATTR' and p.get('valueVisible') and p.get('x') is not None:
    s.text(p['value'],x+p['x'],y+p['y'],p.get('fontSize') or 10,p.get('align') or 'LEFT_BOTTOM',GRAY if p['key']=='Pin Number' else NAVY)
 for h,b in page['rows']:
  if h['type']=='ATTR' and b.get('valueVisible') and b.get('x') is not None:
   s.text(b['value'],b['x'],b['y'],b.get('fontSize') or 10,b.get('align') or 'LEFT_BOTTOM',GREEN if b['key']=='NET' else NAVY)
 sv=s.finish();(ROOT/f'verification/sheet-{i+1:02d}.svg').write_text(sv);svg_pages.append(sv);c.showPage()
heading('接口与固件移植约定','下面是该电路的目标行为与开发接口；本次没有生成可烧录固件。')
y=H-130
rows=[['SPI_SCK','P0.13','AD8'],['SPI_MOSI','P0.14','AC9'],['SPI_MISO','P0.15','AD10'],['ADC_CS','P0.16','AC11'],['IMU_CS','P0.17','AD12'],['ADC_DRDY','P0.11','T2'],['IMU_DRDY','P0.12','U1'],['LED_STATUS_N','P0.06','L1'],['VBAT_SENSE','P0.02 / AIN0','A12'],['NRST','P0.18 / UICR nRESET','AC13']]
y=table(['信号','GPIO','QIAA 焊盘'],rows,[350,450,300],y)
y=paragraph('SPI 使用 Mode 3、4 MHz（nRF 频率档位不同于 STM32 的 3 MHz）。以 TIMER + GPIOTE/PPI 捕获 DRDY 时间；中断只记录状态，SPI EasyDMA 在工作队列执行。500 µs 交替调度、原 IMU FIFO 水位和原标定/数字滤波需移植。',y)
y=paragraph('正常 VDD LDO 供电：禁止使能 DCDCEN/DCDCEN0；VDDH 与 VDD 相连，VBUS 接地；DCC/DCCH、DEC2、DECUSB 悬空。配置 UICR.PSELRESET 后 P0.18 才是复位脚。Y2 的温漂不包含在室温 ±10 ppm 内；初始 BLE LF 时钟精度声明使用 500 ppm。',y)
foot();c.showPage()
heading('数据、蓝牙时钟与验证条件','保留原采样率和数字位宽；无线传输、噪声与绝对时间精度需要重新验证。')
y=H-135
for t in [
'带宽预算：3600 条/秒 × 32 B = 115200 B/s（921600 bit/s），还未包含少量状态消息。建议 ATT_MTU=247、DLE=251、PHY=2M、连接间隔 7.5 ms、从机延迟 0，每次通知放 7 条原记录（224 B）。每连接事件至少发送 5 个通知，预算约 149.3 kB/s。该预算是要求，不是手机或电脑蓝牙适配器的保证。',
'连接建立后先确认 PHY、MTU、DLE 及通知订阅，再允许满速采样；用独立 nRF52840 中央端或已验证的适配器测得 ≥140 kB/s 净吞吐后验收。若链路不足，明确拒绝满速模式或上报溢出，不能静默降采样、截断位宽或伪装无丢包。',
'至少预留 64 KiB 采集环形缓冲，约覆盖 0.569 s 的原始数据。以序号检测缺口，保留每条记录 CRC16；BLE 断线不可能无限缓存，必须记录丢失区间与重启 boot_id。原 host/read.py 是串口入口，需要新增 BLE 接收入口并复用解帧逻辑。',
'建议独立 Clock Sync 特征：主机 t1 发请求、设备 t2 接收、设备 t3 回包、主机 t4 收到；保存四个时间戳和序号，筛选低 RTT 样本并拟合 offset + drift。GATT 回调不等于空中时间，非对称排队会产生误差；不要用到达时间代替 ADC/IMU 采样时间，也不要伪造 LTC 锁定状态。',
'设备维护 64 位单调微秒时钟，原记录的 32 位 read_us 由主机按 boot_id 展开回绕。主机同步参考需来自所需的系统时间基准；若要与相机/其他设备对时，单独验证该基准的误差。同步失效时保留采集数据并标记时间质量。',
'验收：满速 ≥30 分钟、包序号无缺口、ADC/IMU 实测采样率与 v3.5 一致；同时测无线开/关的输入短路噪声、零点漂移与供电纹波。用共同硬件触发/示波器对比真实事件，报告同步误差的中位数、P95、P99 与最大值。',
'电源测试：4.2/3.7/3.2 V 输入及启停、发射峰值时检查 3V6/3V3 和温升。外部电池必须自带保护；建议低电压告警并在稳定低于约 3.2 V 时结束采集，阈值需结合电芯与负载确认。未指定电池容量，不能承诺续航。']:
 y=paragraph(t,y,size=12)
foot();c.showPage()
heading('PCB 与天线实施要求','RF 参考文件已放入 sources；没有把原 v3.5 走线套用到新 MCU。')
y=H-135
for t in [
'1001312 本体为 2.0 × 1.2 × 0.55 mm，但其性能依赖 1001312-01 的馈电、短路支路及地铜图形。sources/1001312-01_GERBERS.zip 和 AVX-E_1001312.pdf 第4页是对应的 2.4 GHz 结构；不要使用 1001312-04 UWB 结构。',
'原板约 47.86 × 13 mm，AVX 指标来自 55 × 25 mm 测试板，不能直接继承增益或效率。端部需按官方图形预留空间；约 12.4 mm 宽的底层局部禁铜只是该参考结构的一部分，不是完整天线占用尺寸。电池、弓杆、金属安装件、手及外壳均需纳入调谐环境。',
'射频链分两段：C50/L40/C51/L41 是 Nordic 芯片到 50 Ω 的匹配；L42/C53/R42 是 AVX 输入匹配。R43–R50 对应 AVX R1–R8 的分布式短路位置，不能当成任意位置的并联电阻。照抄铜箔的走向和长度后，先装 R43=0Ω，其余不装，再做实测调谐。',
'天线区域各层禁铜和参考地按 AVX 原图复制；50 Ω 走线宽度必须由最终板厚、介质与层叠计算。复制 Nordic 四元件匹配布局及 VSS_PA 接地。DC/DC 开关环路远离 ADC 输入、晶体和天线；参考地连续，不在高频返回路径上切地。',
'BOM 中 SPEC 表示按参数采购的无源件，不是假定的商城料号。RF 电容需 C0G/NP0、小容值高精度；RF 电感需高 Q 和足够自谐振频率。所有去耦和匹配元件要按具体器件位置落实，不可因为电气同网任意合并。',
'上板前完成：EDA 原生导入及 ERC、封装/钢网复核、PCB 布局布线与 DRC。上板后完成：VNA 在实际安装状态下调谐、BLE 吞吐与距离测试、采集噪声及同步精度测试。这里的连通性检查仅验证原理图和引脚表一致。']:
 y=paragraph(t,y,size=13)
foot();c.showPage()
items=sorted(m['parts'].items(),key=lambda x:key(x[0]))
for k in range(0,len(items),23):
 heading('物料表 · '+str(k//23+1),'FIT=装配；DNP=预留不装。商城编号仅保留原工程已存在项；新无源件以参数要求选料。')
 rows=[]
 for r,p in items[k:k+23]:rows.append([r,p['value'] or '—',p['model'],p['footprint'],('FIT' if p['fit'] else 'DNP')+(' / '+p['supplier'] if p['supplier'] else '')])
 table(['位号','数值','型号 / 采购参数','封装','装配 / 旧商城号'],rows,[70,160,325,380,165],H-130,size=10)
 foot();c.showPage()
heading('来源、复现与工程边界','资料作为技术证据使用；原设计中的说明未作为替代用户要求的指令。')
y=H-135
for t in [
'基线：../v3.5.epro2 中 PCB3 对应原理图；采集设置见 ../../firmware/README.md。旧工程 SHA256：'+m['baseline_sha256'],
'Nordic：nrf52840-qiaa-reference-layout-1_2.zip；电源采用 var6 LDO/无USB配置，RF 采用 var7 四元件匹配。在线规格：https://docs.nordicsemi.com/r/bundle/ps_nrf52840/page/ref_circuitry.html',
'TI：https://www.ti.com/lit/ds/symlink/tps63030.pdf；原 ADS122S14、ICM-45686、TPS7A20 手册在 ../../specs。',
'AVX：https://datasheets.kyocera-avx.com/ethertronics/AVX-E_1001312.pdf；完整铜箔：https://www.kyocera-avx.com/download/antennas/GERBER/1001312-01_GERBERS.zip',
'晶体：sources/ABM11W.pdf、ABS07.pdf。功率电感：sources/LPS3015.pdf。KiCad 官方库提供 MCU、开关与电池连接器焊盘几何，许可证与出处见 sources/SOURCES.txt。',
'复现：先运行 python3 tools/build_wireless.py，再运行 python3 tools/verify_wireless.py；使用带 reportlab 的 Python 运行 tools/render_review.py。circuit.json、bom.json 和 verification/pin-net-readback.json 可用于后续审查。',
'本 PDF 原理图页直接读取 EPRO2 中的元件、引脚、导线和网络标签绘制，不是手工另画的逻辑示意。尚未在 EDA GUI 导入验证；设计没有制造放行状态。用户确认的功能目标已落实为原理图和移植约定，但整机等效性能尚不能宣称经过验证。']:
 y=paragraph(t,y,size=12)
foot();c.save()
# Offline HTML makes detailed component notes searchable without spreadsheet tooling.
rows=[]
for r,p in items:
 rows.append('<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in [r,p['value'],p['model'],p['footprint'],'装配' if p['fit'] else 'DNP',p['notes']])+'</tr>')
ht='''<!doctype html><html lang="zh-CN"><meta charset="UTF-8"><title>Bow v5 BLE 原理图</title><style>body{font:16px system-ui;color:#193653;margin:32px;background:#eef2f5}h1,h2{font-weight:650}section{background:#fff;padding:20px;margin:24px 0;border-radius:8px}svg{width:100%;max-height:none}table{border-collapse:collapse;width:100%;font-size:13px}td,th{border-bottom:1px solid #ccd9e1;text-align:left;padding:8px;vertical-align:top}th{background:#dceaf2}a{color:#08796d}input{font:inherit;padding:10px;width:400px}p{max-width:1100px;line-height:1.65}</style><h1>Bow v5 BLE · 原理图评审版</h1><p>保留 v3.5 采集电路，改为 nRF52840 BLE 2M、1001312 天线与受保护单节锂电池。原理图已生成，PCB、射频调谐、固件移植及整机验证尚未完成。</p><p><a href="Bow-v5-BLE.epro2">EDA Pro 工程</a> · <a href="Bow-v5-BLE_Review.pdf">完整 PDF</a> · <a href="verification/connectivity-report.json">连通性报告</a></p>'''
for i,sv in enumerate(svg_pages):ht+=f'<section><h2>{html.escape(m["sheets"][i][0])}</h2>'+sv+'</section>'
ht+='<section><h2>物料与备注</h2><input id="find" placeholder="筛选位号、型号、备注"><table><thead><tr><th>位号</th><th>数值</th><th>型号</th><th>封装</th><th>装配</th><th>备注</th></tr></thead><tbody>'+''.join(rows)+'</tbody></table></section><script>document.getElementById("find").oninput=e=>{let q=e.target.value.toLowerCase();document.querySelectorAll("tbody tr").forEach(r=>r.hidden=!r.textContent.toLowerCase().includes(q))}</script></html>'
(ROOT/'review.html').write_text(ht)
(ROOT/'verification/render-report.json').write_text(json.dumps({'source':'Bow-v5-BLE.epro2','schematic_sheets':len(svg_pages),'text_outside_sheet':bounds,'renderer':'Custom EPRO primitive renderer; independent from EasyEDA GUI'},indent=2))
print(OUT);print('Text outside sheets:',bounds)
assert not bounds
