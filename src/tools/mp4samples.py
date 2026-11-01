import struct,sys,os
path=sys.argv[1]; want=sys.argv[2].encode(); N=int(sys.argv[3]); outp=sys.argv[4]
f=open(path,'rb'); size=os.path.getsize(path)
def boxes(off,end):
    while off<end:
        f.seek(off); h=f.read(8)
        if len(h)<8: return
        sz,typ=struct.unpack('>I4s',h); hdr=8
        if sz==1: sz=struct.unpack('>Q',f.read(8))[0]; hdr=16
        elif sz==0: sz=end-off
        yield off,sz,typ,hdr; off+=sz
def find(off,end,path_):
    for o,sz,t,h in boxes(off,end):
        if t==path_[0]:
            if len(path_)==1: yield o,sz,h
            else: yield from find(o+h,o+sz,path_[1:])
moov=next(find(0,size,[b'moov']))
for to,tsz,th in find(moov[0]+moov[2],moov[0]+moov[1],[b'trak']):
    stsd=next(find(to+th,to+tsz,[b'mdia',b'minf',b'stbl',b'stsd']))
    f.seek(stsd[0]+stsd[2]+12); codec=f.read(4)
    if codec!=want: continue
    stbl=next(find(to+th,to+tsz,[b'mdia',b'minf',b'stbl']))
    def get(t):
        r=list(find(stbl[0]+stbl[2],stbl[0]+stbl[1],[t])); 
        if not r: return None
        o,sz,h=r[0]; f.seek(o+h); return f.read(sz-h)
    z=get(b'stsz'); ss,cnt=struct.unpack('>II',z[4:12]); sizes=[ss]*cnt if ss else list(struct.unpack('>%dI'%cnt,z[12:12+4*cnt]))
    c=get(b'stco'); 
    if c: n=struct.unpack('>I',c[4:8])[0]; offs=list(struct.unpack('>%dI'%n,c[8:8+4*n]))
    else:
        c=get(b'co64'); n=struct.unpack('>I',c[4:8])[0]; offs=list(struct.unpack('>%dQ'%n,c[8:8+8*n]))
    sc=get(b'stsc'); n=struct.unpack('>I',sc[4:8])[0]; ent=[struct.unpack('>III',sc[8+12*i:20+12*i]) for i in range(n)]
    # sample offsets
    so=[]; si=0
    for ci,co in enumerate(offs):
        fc=ci+1; spc=[e[1] for e in ent if e[0]<=fc][-1]
        o=co
        for _ in range(spc):
            if si>=cnt: break
            so.append(o); o+=sizes[si]; si+=1
    idxs=[int(x) for x in sys.argv[5].split(',')] if len(sys.argv)>5 else range(N)
    with open(outp,'wb') as w:
        for i in idxs:
            f.seek(so[i]); d=f.read(sizes[i]); w.write(struct.pack('>II',i,len(d))+d)
    print(codec, 'samples',cnt,'size min/avg/max',min(sizes),sum(sizes)//cnt,max(sizes))
