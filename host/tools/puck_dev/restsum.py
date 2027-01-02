# restsum.py LOG…: load, clocks, GPU and the charging current, per state of the display
import re,sys
from collections import defaultdict
state='start'; D=defaultdict(lambda: defaultdict(list)); T=defaultdict(lambda: defaultdict(int)); order=[]
for f in sys.argv[1:]:
    for l in re.sub(r'[^\n\x20-\x7e]','',open(f,'rb').read().decode('latin1')).split('\n'):
        new=None
        if 'glasses are idle, black' in l: new='idle'
        elif 'glasses are in use' in l or 'dp: stage 3' in l or 'no display, in use' in l: new='use'
        elif 'resting for long' in l: new='long'
        elif 'no display, resting' in l: new='alone'
        if new and new!=state: state=new; D[state]['n'].append(0)
        if state not in order: order.append(state)
        m=re.search(r'niobe top: .*busy (\d+) ms \((\d+)%\)',l)
        if m: D[state]['busy'].append(int(m[2]))
        m=re.search(r'niobe top: (\S+)\[\d+\] t\d+ (\d+) ms',l)
        if m: T[state][m[1]]+=int(m[2])
        m=re.search(r'GPU RUN (\d+)M b(\d+)',l)
        if m: D[state]['gpu'].append(int(m[2])); D[state]['gpuMHz'].append(int(m[1]))
        m=re.search(r'cpufreq: d0 run (\d+).*?l3 vote \S+@(\d+).*?cpu max ([\d.]+)',l)
        if m: D[state]['cpuMHz'].append(int(m[1])); D[state]['C'].append(float(m[3]))
        m=re.search(r'axrpuck battery: ([\d.]+) % state (\d).*?(\d+) mV (-?\d+) mA',l)
        if m: D[state]['battery'].append(f'{m[1]}%/{m[2]}/{m[4]}mA')
for s in order:
    d=D[s]; n=max(len(d['busy']),1); print(f"{s}: busy {d['busy'][-8:]} % | cpu {d['cpuMHz'][-3:]} gpu {d['gpu'][-3:]}%@{d['gpuMHz'][-1:]} {d['C'][-1:]} C | {d['battery'][-4:]}"); print('    ',', '.join(f'{k} {v//n}' for k,v in sorted(T[s].items(),key=lambda x:-x[1])[:9]),'(ms per report of 31 s)')
