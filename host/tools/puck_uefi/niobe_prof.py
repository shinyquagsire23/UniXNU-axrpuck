"""The kernel's niobe-prof lines, summed per thread and with names: niobe_prof.py LOG DYLD_SHARED_CACHE [A2S_INDEX [STACKS]]"""
import re, subprocess, sys, collections
from importlib.util import spec_from_file_location, module_from_spec
from pathlib import Path
spec=spec_from_file_location('a2s',Path(__file__).with_name('a2s.py')); a2s=module_from_spec(spec); spec.loader.exec_module(a2s)
index=a2s.Index(sys.argv[3]) if len(sys.argv)>3 else None       # with the index the cache is not needed: any word for it
log=open(sys.argv[1],'rb').read().decode('latin1'); cache=sys.argv[2]
names={}
for m in re.finditer(r'niobe top: (\S+)\[(\d+)\] t(\d+) ',log): names[m[3]]=m[1]
slide={m[1]:int(m[2],16) for m in re.finditer(r'niobe prof: t(\d+) \d+ different stacks slide (0x[0-9a-f]+)',log)}
agg=collections.defaultdict(collections.Counter); runs=collections.defaultdict(collections.Counter)
for m in re.finditer(r'niobe prof: t(\d+) (\d+)/100 \((\d+)\):((?: 0x[0-9a-f]+)+)',log):
    k=tuple(int(x,16) for x in m[4].split()); agg[m[1]][k]+=int(m[2]); runs[m[1]][k]+=int(m[3])
memo={}
def sym(a,s):
    u=a-s
    if not 0x180000000<=u<0x300000000: return hex(a)
    if u not in memo and index: memo[u]=index.name(u)[:110]
    if u not in memo:
        o=subprocess.run(['ipsw','dyld','a2s',cache,hex(u)]+(['--cache',sys.argv[3]] if len(sys.argv)>3 else []),capture_output=True,text=True)
        named=[l for l in re.sub(r'\x1b\[[0-9;]*m','',o.stdout+o.stderr).splitlines() if l.startswith('0x')]
        memo[u]=named[-1].split(': ',1)[-1][:90] if named else hex(u)
    return memo[u]
for t,c in agg.items():
    print('==',names.get(t,'?'),'t'+t,'samples',sum(c.values()))
    for k,n in c.most_common(int(sys.argv[4]) if len(sys.argv)>4 else 5):
        print('  %d (%d running)'%(n,runs[t][k]))
        for a in k[:9]: print('      ',sym(a,slide.get(t,0)))
