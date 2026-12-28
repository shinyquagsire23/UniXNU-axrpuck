"""Does the content sit where the stamped yaw says? sway.py DIR: per picture the stamped yaw and the shift of the lit content (left eye),
by horizontal bands so a picture torn by the copy shows."""
import struct, sys, zlib, math
from pathlib import Path
import numpy as np
from PIL import Image
rows=[]
for f in sorted(Path(sys.argv[1]).glob('*.png')):
    a=np.asarray(Image.open(f).convert('RGB')); bits=(a[0,:320,1]>=128).astype(np.uint8); raw=np.packbits(bits).tobytes()
    if struct.unpack('<I',raw[36:40])[0]!=zlib.crc32(raw[:36]): print(f.name,'BAD stamp'); continue
    x,y,z,w=struct.unpack('<4f',raw[16:32])
    rows.append((f.name,math.degrees(math.atan2(2*(w*y+x*z),1-2*(x*x+y*y))),a[4:,:1920].max(2).astype(np.float32),a[4:,1920:].max(2).astype(np.float32)))
ref=min(rows,key=lambda r:abs(r[1]))
def shift(p,q):  # columns q is moved right against p
    P=np.fft.rfft(p.sum(0)-p.sum(0).mean(),4096); Q=np.fft.rfft(q.sum(0)-q.sum(0).mean(),4096)
    c=np.fft.irfft(Q*np.conj(P)); k=int(c.argmax()); return k-4096 if k>2048 else k
out=[(n,yaw,shift(ref[2],l),shift(ref[3],r)) for n,yaw,l,r in rows]
Y=np.array([o[1] for o in out]); 
for eye in (2,3):
    S=np.array([o[eye] for o in out]); A=np.vstack([Y,np.ones_like(Y)]).T; k=np.linalg.lstsq(A,S,rcond=None)[0]; res=S-A@k
    print('eye',eye-2,'%.1f px/deg, residual px: rms %.1f max %.1f'%(k[0],res.std(),abs(res).max()))
for o in out: print(o[0],'yaw %.2f shift L %d R %d'%o[1:])
