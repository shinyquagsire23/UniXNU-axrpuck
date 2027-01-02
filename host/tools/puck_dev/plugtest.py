# plugtest.py LOG…: each display start with its times: pin report, HPD, start, trained, left; and the replug test's variant
import re,sys
from collections import defaultdict
var='boot'; fresh=True; rows=[]; cur=None; pin=hpd=None
for f in sys.argv[1:]:
    for l in re.sub(r'[^\n\x20-\x7e]','',open(f,'rb').read().decode('latin1')).split('\n'):
        if m:=re.search(r'replug test: (\d+), (.*)',l): var=m[2]; fresh=True
        elif m:=re.search(r'altmode: port 0 dp (\S+), event \d+, drops \d+, at (\d+) ms',l):
            v,t=int(m[1],0),int(m[2])
            if v&0x40: hpd=t
            elif v: pin=t
            elif cur: cur['left']=t; cur=None
        elif m:=re.search(r'dp: start (\d+) at (\d+) ms, the port (.*)',l):
            cur={'n':int(m[1]),'var':var if fresh else var+' RETRY','pin':pin,'hpd':hpd,'start':int(m[2]),'port':m[3],'ok':0,'left':None,'cc':'','usb':''}; rows.append(cur); fresh=False
        elif cur and 'scanning out' in l: cur['ok']=1
        elif cur and 'enumerated 0x3318' in l: cur['usb']=1
        elif cur and (m:=re.search(r'DPCD read rc (\S+) intr \S+ at (\d+) ms',l)): cur['aux']=m[1]; cur['taux']=int(m[2])
        elif cur and (m:=re.search(r'stage 3 from (\d+) ms, link clocks (\d+) ms later, training (\S+) (\d+)',l)): cur['t3']=int(m[1]); cur['tl']=f'clocks +{m[2]} training {m[3]} +{m[4]}'
        elif cur and (m:=re.search(r'orientation (CC\d)',l)): cur['cc']=m[1]
        elif cur and 'DPCD read rc' in l: cur['aux']=l.split('rc ')[1].split()[0]
S=defaultdict(lambda:[0,0,0])
for r in rows:
    d=lambda a,b: '-' if r.get(a) is None or r.get(b) is None else r[a]-r[b]
    print(f"{r['n']:3} {r['var']:28} {r['cc']} {r['port'][:11]:11} aux {r.get('aux','-'):3} pin->hpd {d('hpd','pin')} hpd->start {d('start','hpd')} dpcd {d('taux','hpd')} st3 {d('t3','hpd')} {r.get('tl','')} {'picture' if r['ok'] else 'NO PICTURE'}, {'usb' if r['usb'] else 'NO USB'}; left {d('left','hpd')} ms after hpd")
    S[r['var']][2 if r['ok'] and r['usb'] else 0 if r['ok'] else 1]+=1
for k,v in S.items(): print(f'{k:36} all there {v[2]}, picture without usb {v[0]}, no picture {v[1]}')
