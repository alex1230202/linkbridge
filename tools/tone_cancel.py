"""Offline single-tone cancellation. A known signal-free prefix is required."""
import argparse
import json
from pathlib import Path

import numpy as np


def _fft_peak(z):
    k=1<<int(np.ceil(np.log2(8*len(z))))
    energy=abs(np.fft.fft(z,k))**2
    freq=np.fft.fftfreq(k)
    return energy,freq,1/k


def _coherence(z,w):
    n=np.arange(len(z),dtype=float)
    q=np.exp(2j*np.pi*w*n)
    power=float(np.mean(abs(z)**2))
    a=np.vdot(q,z)/len(z)
    return (float(abs(a)**2/max(power,1e-24)),a)


def _refine(z,w,step):
    left,right=w-step,w+step
    ratio=(np.sqrt(5)-1)/2
    a=right-ratio*(right-left)
    b=left+ratio*(right-left)
    fa=_coherence(z,a)[0];fb=_coherence(z,b)[0]
    for _ in range(23):
        if fa>=fb:
            right,b,fb=b,a,fa
            a=right-ratio*(right-left);fa=_coherence(z,a)[0]
        else:
            left,a,fa=a,b,fb
            b=left+ratio*(right-left);fb=_coherence(z,b)[0]
    return (left+right)/2


def cancel_tone(samples, idle_start=32, idle_count=80):
    """Return corrected copy and quality metadata. Do not use packet truth."""
    z=np.asarray(samples,dtype=np.complex128)
    if (z.ndim!=1 or not 256<=len(z)<=262144 or not np.isfinite(z).all()
        or idle_start<0 or not 48<=idle_count<=4096 or idle_start+idle_count>len(z)//2):
        raise ValueError("unsupported capture or idle interval")
    probe=z[idle_start:idle_start+idle_count]
    p,f,g=_fft_peak(probe)
    k=int(p.argmax())
    seed=_refine(probe,float(f[k]),g)
    q0,_=_coherence(probe,seed)
    info=dict(applied=False,idle_coherence=q0,full_coherence=None,tone_cycles_per_sample=None,reason="no_dominant_tone_in_idle")
    if q0<.80:
        return z.copy(),info
    # Whole record after filter startup and before tail. Candidate search wraps at Nyquist.
    trim=24
    y=z[trim:-trim]
    p,f,g=_fft_peak(y)
    near=np.abs((f-seed+.5)%1-.5)<=.018
    k=int(np.argmax(np.where(near,p,-1)))
    w=_refine(y,float(f[k]),g)
    q1,_=_coherence(y,w)
    # Both halves must have a dominant tone, with comparable fitted complex amplitudes.
    # A frequency jump or phase flip is not a stationary sinusoid.
    n=np.arange(len(y));t=np.exp(2j*np.pi*w*n)
    h=len(y)//2
    a=np.vdot(t[:h],y[:h])/h
    b=np.vdot(t[h:],y[h:])/(len(y)-h)
    drift=float(abs(a-b)/max(abs(a),abs(b),1e-12))
    w=(w+.5)%1-.5
    info.update(full_coherence=q1,tone_cycles_per_sample=w,half_amplitude_difference=drift,reason="tone_not_stationary")
    if q1<.68 or drift>.16:
        return z.copy(),info
    fit=np.vdot(t,y)/len(y)
    corrected=z-fit*np.exp(2j*np.pi*w*(np.arange(len(z))-trim))
    info.update(applied=True,reason="cancelled")
    return corrected,info


def main():
    p=argparse.ArgumentParser(description="Offline stationary single-tone IQ cancellation")
    p.add_argument("input",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--idle-start",type=int,default=32);p.add_argument("--idle-count",type=int,default=80)
    a=p.parse_args()
    try:
        if a.input.resolve()==a.output.resolve() or a.input.stat().st_size%8:
            raise ValueError("use separate files and complete CF32 IQ pairs")
        if a.input.stat().st_size>8*262144:
            raise ValueError("capture exceeds supported sample limit")
        y,info=cancel_tone(np.fromfile(a.input,dtype="<c8"),a.idle_start,a.idle_count)
        np.asarray(y,dtype="<c8").tofile(a.output)
        print(json.dumps(info,allow_nan=False))
    except (OSError,ValueError) as e:
        p.exit(2,"tone_cancel: "+str(e)+"\n")

if __name__=="__main__":
    main()
