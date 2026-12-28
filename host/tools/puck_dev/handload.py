"""handload.py LOG...: for the time the glasses were worn, the hand and head trackers' time per picture, by hands in view and pictures a second"""
import re,sys,glob,os
# for worn stretches: head tracker's ms and lost results, next to how many hand pictures there were in the same 10 s
for f in sys.argv[1:]:
    t=open(f,'rb').read().decode('latin1')
    rows=[];track=None;prev=None;worn=False;load=None
    for l in t.split('\n'):
        if 'GLS worn' in l: worn=True
        elif 'GLS not worn' in l: worn=False
        m=re.search(r'GLS tracking: (\d+) pictures, (\d+) results.*?([\d.]+) ms a picture',l)
        if m:
            a=(int(m[1]),int(m[2]),float(m[3]))
            if prev and a[0]>prev[0]: track=(a[2],(a[0]-prev[0])-(a[1]-prev[1]))
            prev=a
        m=re.search(r'niobe top: \d+ ms of 5 cpus.*?\((\d+)%\)',l)
        if m: load=int(m[1])
        m=re.search(r'GLS hands: (\d+) pictures, ([\d.]+) ms each.*?left in (\d+) .*?right in (\d+) ',l)
        if m and worn and track and float(m[2])>1:
            n,ms,L,R=int(m[1]),float(m[2]),int(m[3]),int(m[4])
            both=min(L,R)>n/2; one=max(L,R)>n/2
            rows.append(('two' if both else 'one' if one else 'none', '30' if n>180 else '15',ms,track[0],track[1],n,load or 0))
    if not rows: continue
    print(os.path.basename(os.path.dirname(f)) if 'xnu-usb' in f else os.path.basename(f))
    for k in sorted(set(r[:2] for r in rows)):
        s=[r for r in rows if r[:2]==k]; n=len(s); avg=lambda i:sum(r[i] for r in s)/n
        print('   hands %-4s at %s/s: %3d x 10 s, hand %.1f ms, head tracker %.1f ms (most %.1f), results lost %.1f, pictures %.0f, load %.0f %%'%(k[0],k[1],n,avg(2),avg(3),max(r[3] for r in s),avg(4),avg(5),avg(6)))
