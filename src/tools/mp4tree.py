import struct,sys
f=open(sys.argv[1],'rb'); import os; size=os.path.getsize(sys.argv[1])
CONT={b'moov',b'trak',b'mdia',b'minf',b'stbl',b'udta',b'edts',b'dinf',b'meta_'}
def boxes(off,end,depth):
    while off<end:
        f.seek(off); h=f.read(8)
        if len(h)<8: break
        sz,typ=struct.unpack('>I4s',h); hdr=8
        if sz==1: sz=struct.unpack('>Q',f.read(8))[0]; hdr=16
        elif sz==0: sz=end-off
        yield off,sz,typ,hdr,depth
        off+=sz
def walk(off,end,depth=0,out=None):
    for o,sz,typ,hdr,d in boxes(off,end,depth):
        info=''
        if typ==b'hdlr':
            f.seek(o+hdr+8); info=f.read(4).decode('latin1'); f.seek(o+hdr+24); nm=f.read(min(sz-hdr-24,40)); info+=' '+nm.split(b'\0')[0].decode('latin1','replace')
        if typ==b'stsd':
            f.seek(o+hdr+8+4); info=f.read(4).decode('latin1')
        if typ==b'mdhd':
            f.seek(o+hdr); v=f.read(1)[0]
            if v==1: f.seek(o+hdr+20); ts,du=struct.unpack('>IQ',f.read(12))
            else: f.seek(o+hdr+12); ts,du=struct.unpack('>II',f.read(8))
            info=f'timescale={ts} dur={du/ts:.1f}s'
        if typ==b'stsz':
            f.seek(o+hdr+4); ss,cnt=struct.unpack('>II',f.read(8)); info=f'samples={cnt} fixed={ss}'
        print('  '*depth+typ.decode('latin1'),sz,info)
        if typ in CONT: walk(o+hdr,o+sz,depth+1)
walk(0,size)
