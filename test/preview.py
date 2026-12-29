import numpy as np; from PIL import Image,ImageDraw
def rd(n,w,h): return Image.fromarray(np.fromfile(f'test/out/{n}.bgr','u1').reshape(h,w,4)[:,:,2::-1].copy())
BG=(90,94,100); o=Image.new('RGB',(1652,884),BG); x=16
for n in('parked','turn','direct','diag'):
    im=rd(n,1179,2556); d=ImageDraw.Draw(im); d.rounded_rectangle((400,33,779,144),55,fill=(0,0,0))
    m=Image.new('L',(1179,2556)); ImageDraw.Draw(m).rounded_rectangle((0,0,1178,2555),165,fill=255)
    o.paste(im.resize((393,852),3),(x,16),m.resize((393,852),3)); x+=409
o.save('test/out/c.png'); o.crop((0,0,1243,884)).save('iPhone-EFIS-screens.png')
rd('se',750,1334).resize((375,667),3).save('test/out/se.png')
