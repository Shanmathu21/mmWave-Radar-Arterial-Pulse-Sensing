import olefile,struct,sys,re,json
f=sys.argv[1]
o=olefile.OleFileIO(f)
def txtrecs(name):
    d=o.openstream(name).read(); out=[];i=0
    while i<len(d):
        n=struct.unpack_from('<I',d,i)[0]; i+=4
        s=d[i:i+n].decode('latin1').strip('\x00'); i+=n
        out.append(dict(kv.split('=',1) for kv in s.split('|') if '=' in kv))
    return out
comps=txtrecs('Components6/Data'); nets=txtrecs('Nets6/Data')
U=1/10000*0.0254  # internal unit -> mm
d=o.openstream('Pads6/Data').read(); i=0; pads=[]
while i<len(d):
    i+=1
    def sub():
        global i
        n=struct.unpack_from('<I',d,i)[0]; i+=4; s=i; i+=n; return s,n
    s,n=sub(); name=d[s+1:s+1+d[s]].decode('latin1')
    sub();sub();sub()
    s,n=sub()
    layer,f1,f2,net=struct.unpack_from('<BBBH',d,s); comp=struct.unpack_from('<H',d,s+7)[0]
    x,y,tx,ty,mx,my,bx,by,hole=struct.unpack_from('<9i',d,s+13)
    sh=d[s+49]; rot=struct.unpack_from('<d',d,s+52)[0]
    pads.append(dict(name=name,layer=layer,net=nets[net]['NAME'] if net<len(nets) else None,comp=comps[comp]['SOURCEDESIGNATOR'] if comp<len(comps) else None,x=x*U,y=y*U,sx=tx*U,sy=ty*U,hole=hole*U,shape=sh,rot=rot))
    if i<len(d) and d[i]!=2:
        s,n=sub()
json.dump(dict(pads=pads,nets=[n['NAME'] for n in nets]),open(sys.argv[2],'w'),indent=0)
from collections import defaultdict
g=defaultdict(list)
for p in pads: g[p['comp']].append(p)
for c,ps in g.items():
    xs=[p['x'] for p in ps]; ys=[p['y'] for p in ps]
    print(c,len(ps),'bbox %.2f x %.2f'%(max(xs)-min(xs),max(ys)-min(ys)),'ctr %.2f %.2f'%((max(xs)+min(xs))/2,(max(ys)+min(ys))/2))
    for p in ps: print('   %s %-12s %.3f %.3f  %.2fx%.2f sh%d rot%.0f L%d h%.2f'%(p['name'],p['net'],p['x'],p['y'],p['sx'],p['sy'],p['shape'],p['rot'],p['layer'],p['hole']))
print(nets and [n['NAME'] for n in nets])
