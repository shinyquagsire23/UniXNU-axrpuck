"""kplaces.py LOG SYMS [N]: names for the last N "niobe kernel" reports; SYMS is the unstripped kernel of the same build,
with SYMS.segments.json beside it (checkkernel.py): the drivers' segments are elsewhere in the running kernel than in SYMS"""
import sys,subprocess,re,bisect,os,json
log,sym=sys.argv[1:3]; n=int(sys.argv[3]) if len(sys.argv)>3 else 1
s=[]
moved=json.load(open(sym+'.segments.json')) if os.path.exists(sym+'.segments.json') else []
def placed(a): return a+next((d for b,e,d in moved if b<=a<e),0)
for l in subprocess.run(['nm','-n',sym],capture_output=True,text=True).stdout.splitlines():
    p=l.split(None,2)
    if len(p)==3 and p[1] in 'tTsS' and 'startup_' not in p[2]: s.append((placed(int(p[0],16)),p[2]))
s.sort()
a=[x[0] for x in s]; base=dict((m,v) for v,m in s)['_niobe_top_report']
def name(d):
    if d==0: return '-'
    i=bisect.bisect_right(a,base+d)-1
    return '%s+%d'%(s[i][1][1:60],base+d-a[i]) if i>=0 and base+d-a[i]<0x40000 else '?%d'%d
rep=[];cur=None
for l in open(log,'rb'):
    l=l.decode('latin1')
    if 'niobe kernel:' not in l: continue
    if 'samples' in l: cur=[l.strip()]; rep.append(cur)
    elif cur is not None:
        m=re.search(r'(\d+) at ((?:-?\d+ ?)+)',l)
        if m: cur.append('  %4s %s %s'%(m[1],(re.search(r'pid \d+',l) or [''])[0],' < '.join(name(int(x)) for x in m[2].split())))
for r in rep[-n:]: print('\n'.join(r))
# "niobe masked": who kept interrupts off for long, all of them
for l in open(log,'rb'):
    l=l.decode('latin1').strip()
    m=re.search(r'(niobe masked: .*?) handler (-?\d+) at((?: -?\d+)+)',l)
    if m: print(m[1]+(' handler '+name(int(m[2])) if m[2]!='0' else ''),'at',' < '.join(name(int(x)) for x in m[3].split()))
    elif 'niobe masked:' in l: print(l)
