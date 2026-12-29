"""Offline COM10 checker. One boot per file. No serial/device access."""
import re,argparse,sys
from pathlib import Path
modes=[('S5KJN1','4080x3060',5104,15618240,2,112,113,'0000','38e1'),
       ('IMX596','2592x1952',3248,6340096,3,110,111,'0016','0596')]
def require(flag,msg):
 if not flag: raise ValueError(msg)
def check(raw,cam,slot=2,frames=60,reopen=False):
 require(not re.search(r'panic\(cpu|Kernel data abort',raw,re.I),'kernel panic/abort')
 lines=[l.split('cam8475: ',1)[1].strip() for l in raw.splitlines() if 'cam8475: ' in l]
 t='\n'.join(lines)
 require(not re.search(r'FAIL|double SOF|timeout|quarantine|fault bus|invalid |abort|NACK|BUS_ERROR|ID_MISMATCH|script error|bad WM0',t),'driver error')
 starts=re.findall(r'^cam=(\d+) capture slot=(\d+) after=(\d+) count=(\d+)$',t,re.M)
 require(len(starts)==1 and int(starts[0][0])==cam,'expected one capture boot')
 if cam==4:
  require((int(starts[0][1]),int(starts[0][3]))==(slot,frames),'slot or count differs')
  require(lines[-1]=='cam=4 complete PASS','no final PASS')
 else:
  require('/dev/hakios-camera ready ring=3 mode=1 back=0 front=1' in lines,'missing node')
 require(not re.search(r'RPMh (smpc1|smpb12|ldoc10|ldob5) .*data=0\b',t),'shared vote removed')
 sessions=t.split('map sid=0x800 mask=0x460 ')[1:]
 require(bool(sessions),'no live mapping')
 require(t.count('DMA detach ')==len(sessions),'mapping count mismatch')
 plans=re.findall(r'^SMMU plan CB=7 slot=\d+ stage=3 cut=0$',t,re.M)
 states=re.findall(r'^CB state CB=7 SCTLR=(\S+) FSR=(\S+) TLBSTATUS=(\S+) ',t,re.M)
 require(len(plans)==len(states)==t.count('CB tables CB=7 TTBR0=0:0 TTBR1=0:0 ')==len(sessions),'incomplete CB7 setup')
 for ctl,fsr,tlb in states:
  require(not (int(ctl,0)&1 or int(fsr,0)&0xc00001fe or int(tlb,0)&1),'unsafe CB state')
 require(t.count(' cleanup=')==len(sessions) and t.count(' DMA frames=')==len(sessions),'extra or missing session')
 accepted=[]
 reasons=[]
 for section in sessions:
  fields=re.search(r'^(S5KJN1|IMX596) DMA frames=(\d+) changed=([01]) errors=0 crc=0 ecc=0 slots=(\d+)$',section,re.M)
  require(fields,'missing clean DMA summary (close Camera and wait for cleanup)')
  i=int(fields[1]=='IMX596')
  s,dim,stride,size,bayer,sda,scl,reg,chip=modes[i]
  n,changed,mask=map(int,fields.groups()[1:])
  pos=0
  def need(expr):
   nonlocal pos
   m=re.search('^'+expr+'$',section[pos:],re.M)
   require(m,'missing or out of order '+expr)
   pos+=m.end()
   return m
  need(fr'CB=7 slot=\d+ bytes={ [47677440,19808256][i] }')
  need(f'{s} A SDA={sda} SCL={scl} addr=0x10 reg=0x{reg} id=0x{chip} expected=0x{chip} MATCH')
  need(f'{s} mode1={dim} RAW10 VC0 DT2b')
  need(fr'{s} exposure init lines=\d+ gain=\d+ code=\d+ frame=\d+')
  need(f'{s} WM0 {dim} stride={stride} words={stride//16} incr={size} bayer={bayer} iova=0x40000000')
  if n: need(r'WM0 first csid_done=0x2 bus0=\S+ consumed_addr=0x40000000')
  if n: need(fr'{s} done=1 addr=0x40000000 hash=\S+ changed=0')
  if cam==5:
   reasons.append(need(r'live stop reason=(close|switch|idle) stopped=1')[1])
  sample=need(fr'WM0 samples=(\d+) frames={n} max_poll_gap_ms=(\d+)')
  if cam==4:
   expected=len({k for k in (1,2,3,n,*range(15,n+1,15)) if 0<k<=n})
   require(int(sample[1])==expected,'sample count differs')
  need(re.escape(fields[0]))
  need(f'{s} stream-off=1')
  need('WM0 drained=1 disabled=1 idle=1')
  need(f'{s} RX OK')
  need(f'{s} power-down OK shared retained')
  need('RB retire dirty=10 keep_attrs=1')
  need('RB POST SCTLR=0 PRE S2CR')
  rb=need(r'RB POST FSR=(\S+) verified=1')
  require(not int(rb[1],0)&0xc00001fe,'retire fault')
  fsr=need(r'DMA detach fsr=(\S+) restored=1')
  require(not int(fsr[1],0)&0xc00001fe,'CB fault')
  need(f'cam={cam} {s} cleanup=OK PASS')
  if cam==4:
   require(n==frames and (n==1 or changed) and mask==((1<<min(n,3))-1),'count, repeated frame, or ring rotation')
   accepted.append(i)
  else:
   reads=re.findall(fr'^delivered sensor={i} reads=(\d+) seq=(\d+) bytes={size}$',section,re.M)
   if not reads:continue # a header-only session before the app switches cameras
   require(all(int(seq)<=n for _,seq in reads),'sequence beyond completed frames')
   if max(int(r) for r,_ in reads)>=30 and n>=60 and changed and mask==7:
    require(re.search(fr'^{s} exposure update lines=\d+ gain=\d+ code=\d+ frame=\d+$',section,re.M),'missing AE update '+s)
    accepted.append(i)
 if cam==4:
  require(accepted==([0,1] if slot==2 else [slot]),'sensor sequence')
 else:
  if reopen:require('close' in reasons[:-1],'need close and another session')
  require('switch sensor=1 mode=1' in lines and 'switch sensor=0 mode=1' in lines,'missing switch command')
  require('010' in ''.join(str(k) for j,k in enumerate(accepted) if j==0 or k!=accepted[j-1]),'need rear/front/rear, >=60 frames and >=30 full reads each')
 return accepted
if __name__=='__main__':
 p=argparse.ArgumentParser()
 p.add_argument('--require-reopen',action='store_true')
 p.add_argument('log',type=Path)
 p.add_argument('--cam',type=int,choices=[4,5],required=True)
 p.add_argument('--slot',type=int,choices=[0,1,2],default=2)
 p.add_argument('--frames',type=int,default=60)
 a=p.parse_args()
 try:
  raw=a.log.read_text(encoding='utf8',errors='replace')
  for report in re.findall(r'cam8475: WM0 (?:samples=|double SOF|timeout)[^\r\n]*',raw):print(report)
  verified=check(raw,a.cam,a.slot,a.frames,a.require_reopen)
 except ValueError as e:sys.exit('FAIL '+str(e))
 print('PASS cam=%d sessions=%s'%(a.cam,verified))
