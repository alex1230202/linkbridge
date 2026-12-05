"""Integer DDC oracle: dense causal convolutions, no RTL pipeline assumptions."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MASK = (1 << 32) - 1
ROM = [((int(s,16)+32768)%65536)-32768 for s in (ROOT/'rtl/sine_q15.hex').read_text().split()]
PAIRS = [(-1 if minus else 1)*int(value)
         for minus,value in re.findall(r"= (-?)18'sd(\d+);",(ROOT/'rtl/hb_coeff.svh').read_text())]
assert len(ROM)==1024 and len(PAIRS)==8
H = [0]*31
H[15] = 1 << 16
for k,v in enumerate(PAIRS):
    H[2*k] = H[30-2*k] = v


def qround(x, shift):
    m = (abs(x)+(1<<(shift-1)))//(1<<shift)
    return m if x >= 0 else -m


def clip(x, width):
    h=1<<(width-1)
    return min(h-1,max(-h,x))


def mix(data):
    phase=0
    out=[]
    for step,i,q in data:
        a=phase//(1<<22)
        s,c=ROM[a],ROM[(a+256)%1024]
        out.append((clip(qround(i*c+q*s,15),18),clip(qround(q*c-i*s,15),18)))
        phase=(phase+step)&MASK
    return out


def halfband(data):
    x=[(0,0)]*30+list(data)
    out=[]
    for n in range(31,len(x),2):
        acc=[0,0]
        for h,t in zip(H,x[n-30:n+1]):
            acc[0]+=h*t[0]
            acc[1]+=h*t[1]
        out.append(tuple(clip(qround(k,17),18) for k in acc))
    return out


def ddc(data):
    return [tuple(clip(x,16) for x in v) for v in halfband(halfband(mix(data)))]


def tuning_word(f):
    return round(f*(1<<32))&MASK
