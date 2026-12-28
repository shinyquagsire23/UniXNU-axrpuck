"""blur.py [x0,y0,x1,y1 ...]: tmp/dev/nav.png blurred so that names cannot be read, but for the given parts, into tmp/dev/blurred.png"""
import os,sys; os.chdir(os.path.join(os.path.dirname(os.path.abspath(__file__)),'../..'))
from PIL import Image,ImageFilter
i=Image.open('tmp/dev/nav.png').convert('RGB'); o=i.filter(ImageFilter.GaussianBlur(4.5))
for a in sys.argv[1:]:
    b=tuple(int(v) for v in a.split(',')); o.paste(i.crop(b),b[:2])
o.save('tmp/dev/blurred.png')
