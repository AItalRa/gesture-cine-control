import struct,sys,collections
sys.path.insert(0,sys.argv[0].rsplit('/',1)[0]); from pbdump import parse
def walk(b,path,acc):
    for fn,t,v in parse(b):
        p=f'{path}.{fn}'
        if t=='b':
            try:
                sub=parse(v)
                if sub and len(v)>1: walk(v,p,acc); continue
            except Exception: pass
            txt=v.decode('ascii','replace') if v and all(32<=c<127 for c in v) else v[:12].hex()
            acc[p].append(txt)
        else:
            if t=='v' and v>2**63: v-=2**64
            acc[p].append(round(v,5) if t in 'fd' else v)
data=open(sys.argv[1],'rb').read(); i=0; S=[]
while i<len(data):
    idx,l=struct.unpack('>II',data[i:i+8]); S.append((idx,data[i+8:i+8+l])); i+=8+l
for idx,s in S:
    acc=collections.OrderedDict(); acc=collections.defaultdict(list); walk(s,'',acc)
    print(f'#### sample {idx}')
    for p,v in acc.items():
        print(f'{p:22s} n={len(v):4d}  {v[:4]}')
