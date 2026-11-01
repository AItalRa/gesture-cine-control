import struct,sys
def varint(b,i):
    r=s=0
    while True:
        c=b[i]; i+=1; r|=(c&0x7f)<<s; s+=7
        if c<0x80: return r,i
def parse(b):
    i=0; out=[]
    while i<len(b):
        key,i=varint(b,i); fn,wt=key>>3,key&7
        if fn==0: raise ValueError
        if wt==0: v,i=varint(b,i); out.append((fn,'v',v))
        elif wt==1: out.append((fn,'d',struct.unpack('<d',b[i:i+8])[0])); i+=8
        elif wt==5: out.append((fn,'f',struct.unpack('<f',b[i:i+4])[0])); i+=4
        elif wt==2:
            l,i=varint(b,i); s=b[i:i+l]; i+=l
            if i>len(b): raise ValueError
            out.append((fn,'b',s))
        else: raise ValueError
    return out
def show(b,depth=0,path='',maxl=400,lines=[0]):
    for fn,t,v in parse(b):
        p=f'{path}.{fn}'
        if lines[0]>maxl: return
        if t=='b':
            try:
                sub=parse(v)
                if sub and len(v)>1:
                    print('  '*depth+f'{p} {{'); lines[0]+=1; show(v,depth+1,p,maxl,lines); continue
            except Exception: pass
            txt=v.decode('ascii','replace') if all(32<=c<127 for c in v) else v[:24].hex()+('…' if len(v)>24 else '')
            print('  '*depth+f'{p} = "{txt}"'); lines[0]+=1
        else:
            if t=='v' and v>2**63: v-=2**64
            print('  '*depth+f'{p} = {v:.6g}' if t in 'fd' else '  '*depth+f'{p} = {v}'); lines[0]+=1
if __name__=="__main__":
    data=open(sys.argv[1],"rb").read(); i=0; which=int(sys.argv[2]); n=0
    while i<len(data):
        idx,l=struct.unpack(">II",data[i:i+8]); s=data[i+8:i+8+l]; i+=8+l
        if n==which: print("#### sample",idx,"len",l); show(s,maxl=int(sys.argv[3]))
        n+=1
