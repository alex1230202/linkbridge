"""AirLink TX -> synthetic IF -> StreamDDC RTL -> AirLink RX."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
DDC=ROOT/'vendor/streamddc'
sys.path.insert(0,str(DDC))
from tone_cancel import cancel_tone
from model.fixed import H, ddc  # independent integer oracle shipped with StreamDDC

IF=7/32
STEP=0x38000000
RATE_RATIO=4
SCENARIOS={
    'reference': (0.,None,None,24),
    'cfo_only': (2.9,None,None,24),
    'out_of_band': (0.,24.,3/16,24),
    'combined': (2.9,24.,3/16,24),
    'in_band_boundary': (0.,20.,.03137,24),
    'in_band_step': (0.,20.,.03137,24),
}


def command(args, cwd=ROOT, timeout=90):
    p=subprocess.run([str(a) for a in args],cwd=cwd,capture_output=True,text=True,timeout=timeout)
    if p.returncode:
        raise RuntimeError('command failed: '+str(args[0])+'\n'+p.stdout+'\n'+p.stderr)
    return p


def upsample(x):
    n=np.arange(-80,81)
    h=np.sinc(n/4)*np.kaiser(len(n),9.0)  # sinc interpolation with 20 baseband samples per side
    hi=np.zeros(4*len(x),complex)
    hi[::4]=x
    return np.convolve(hi,h,mode='same')


def impairment(hi, case, signal_rms):
    cfo,blocker_db,offset,snr=SCENARIOS[case]
    n=np.arange(len(hi))
    chans=[(0,1+0j),(6,.17+.11j),(15,-.09+.074j)]
    y=np.zeros_like(hi)
    for lag,g in chans:
        y[lag:]+=hi[:len(hi)-lag]*g
    rf=y*np.exp(2j*np.pi*(IF+cfo/256)*n)
    if blocker_db is not None:
        phase=2*np.pi*(IF+offset)*n+.31
        if case=='in_band_step':
            phase+=2*np.pi*.037*np.maximum(n-len(n)//2,0)
        rf+=signal_rms*10**(blocker_db/20)*np.exp(1j*phase)
    rng=np.random.default_rng(97123)
    rf+=signal_rms*10**(-snr/20)*(rng.normal(size=len(rf))+1j*rng.normal(size=len(rf)))/np.sqrt(2)
    peak=max(np.max(abs(rf.real)),np.max(abs(rf.imag)))
    # Controlled non-clipping gain is chosen offline. No AGC claim.
    scale=29000/peak
    q=np.rint(scale*np.stack((rf.real,rf.imag),axis=1)).astype(np.int16)
    return q, float(scale)


def floating_frontends(q, gain):
    z=(q[:,0].astype(float)+1j*q[:,1].astype(float))/gain
    n=np.arange(len(z))
    mixed=z*np.exp(-2j*np.pi*IF*n)
    k=np.array(H,dtype=float)/(1<<17)
    def half(x):
        return np.convolve(x,k,mode='full')[:len(x)][1::2]
    return mixed[3::4],half(half(mixed))


def save_cf32(path,z):
    np.asarray(z,dtype='<c8').tofile(path)


def decode(path, expected):
    p=command([ROOT/'build/airlink','decode',path,'197','--track-clock'])
    accepted={}; observed=set(); bad=0
    for ln in p.stdout.splitlines():
        data=json.loads(ln)
        seq=data['seq'];observed.add(seq)
        if not data['crc_ok']:continue
        if seq not in expected or data.get('payload_hex')!=expected[seq] or seq in accepted:
            bad+=1
        else:
            accepted[seq]=data
    stats=dict((k,int(v)) for k,v in re.findall(r'([a-z_]+)=(\d+)',p.stderr))
    return dict(ok=len(accepted),unknown_or_wrong_crc_ok=bad,seen=len(observed),
                missing=[k for k in expected if k not in accepted],stats=stats,
                mean_frame_evm=float(np.mean([x['evm_rms'] for x in accepted.values()])) if accepted else None)


def run_case(out,name,hi,rms,expected):
    current=out/name
    current.mkdir(parents=True,exist_ok=True)
    q,scale=impairment(hi,name,rms)
    # Export signed words exactly, I then Q; no simulator access to expected payload.
    src=current/'input-ci16.txt'
    np.savetxt(src,q,fmt='%d')
    args=shlex.split(os.environ.get('VVP','vvp'))
    dest=current/'rtl-iq.csv'
    p=command(args+[str(ROOT/'build/bridge.vvp'),f'+src={src}',f'+dst={dest}',f'+n={len(q)}',
                    f'+mode={int(name=="combined")}'],cwd=DDC)
    log=next(x for x in p.stdout.splitlines() if x.startswith('PASS'))
    stats=dict((k,int(v)) for k,v in re.findall(r'([a-z_]+)=\s*(\d+)',log))
    rtl=np.loadtxt(dest,delimiter=',',dtype=np.int16)
    gold=np.asarray(ddc((STEP,int(i),int(v)) for i,v in q),dtype=np.int16)
    if rtl.shape!=(len(q)//4,2) or not np.array_equal(rtl,gold):
        raise AssertionError(f"{name}: RTL differs from the fixed-point oracle")
    ref_bypass,ref_filtered=floating_frontends(q,scale)
    rtl_c=(rtl[:,0].astype(float)+1j*rtl[:,1].astype(float))/scale
    codes=np.abs((rtl_c-ref_filtered)*scale)
    row={'capture':name,'adc_samples':len(q),'rtl_output_samples':len(rtl),'rtl_oracle_exact':True,
         'rtl_sample_stats':stats,'headroom_peak_code':int(np.max(np.abs(q.astype(np.int32)))),
         'float_rtl_rms_complex_lsb':float(np.sqrt(np.mean(codes**2))),
         'float_rtl_max_complex_lsb':float(np.max(codes)),
         'modes':{}}
    restored,decision=cancel_tone(rtl_c)
    row['host_tone_cancellation']=decision
    for k,z in [('bypass',ref_bypass),('float',ref_filtered),('rtl',rtl_c),('rtl_host_cancel',restored)]:
        fn=current/(k+'.cf32');save_cf32(fn,z)
        row['modes'][k]=decode(fn,expected)
    print(name,[(m,v['ok'],v['stats']['header_valid'],v['stats']['crc_reject']) for m,v in row['modes'].items()],
          f"RTL-float {row['float_rtl_rms_complex_lsb']:.3f} complex LSB RMS", flush=True)
    return row


def run(out, verify):
    out.mkdir(parents=True,exist_ok=True);out=out.resolve()
    fixtures=out/'fixture'
    command([ROOT/'build/tx_fixture',fixtures])
    raw=np.fromfile(fixtures/'baseband.cf32',dtype='<c8').astype(complex)
    with (fixtures/'packets.tsv').open(encoding='utf-8',newline='') as f:
        records=list(csv.DictReader(f,delimiter='\t'))
    expected={int(r['seq']):r['expected_hex'] for r in records}
    baseline=decode(fixtures/'baseband.cf32',expected)
    if baseline['ok']!=len(expected) or baseline['unknown_or_wrong_crc_ok']:
        raise AssertionError("upstream TX/RX sanity check failed")
    hi=upsample(raw)
    active=np.concatenate([hi[int(r['start'])*4:4*(int(r['start'])+int(r['length']))] for r in records])
    rms=float(np.sqrt(np.mean(abs(active)**2)))
    rows=[run_case(out,name,hi,rms,expected) for name in SCENARIOS]
    result=dict(expected_packets=len(expected),baseband_baseline=baseline,tests=rows,
                setup={k:dict(zip(['cfo_bins','blocker_db_relative_active_rms','blocker_offset_over_input_fs','noise_reference_snr_db'],v)) for k,v in SCENARIOS.items()})
    (out/'results.json').write_text(json.dumps(result,allow_nan=False,indent=2)+'\n',encoding='utf-8')
    with (out/'results.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f);w.writerow(['case','frontend','correct','header_valid','crc_reject','unexpected_crc_ok','rtl_minus_float_rms_lsb'])
        for r in rows:
            for k,v in r['modes'].items():
                w.writerow([r['capture'],k,v['ok'],v['stats']['header_valid'],v['stats']['crc_reject'],
                            v['unknown_or_wrong_crc_ok'],r['float_rtl_rms_complex_lsb'] if k=='rtl' else ''])
    if verify:
        for r in rows:
            assert not any(q['unknown_or_wrong_crc_ok'] for q in r['modes'].values()),r['capture']
            assert r['float_rtl_max_complex_lsb']<6,r['capture']
            if not r['capture'].startswith('in_band_'):
                assert r['modes']['float']['ok']==r['modes']['rtl']['ok']==len(expected),r['capture']
            if r['capture'] in ('out_of_band','combined'):
                assert r['modes']['bypass']['ok']<len(expected),r['capture']
            if r['capture']=='in_band_boundary':
                assert r['modes']['rtl']['ok']<len(expected),'uncancelled tone should fail'
                assert r['host_tone_cancellation']['applied'] and r['modes']['rtl_host_cancel']['ok']==len(expected),'stationary tone was not successfully cancelled'
            else:
                assert not r['host_tone_cancellation']['applied'],r['capture']
                assert r['modes']['rtl_host_cancel']['ok']==r['modes']['rtl']['ok'],r['capture']
            if r['capture']=='combined':
                assert r['rtl_sample_stats']['out_stall']>0,'backpressure not exercised'
        print('PASS RTL/float packet recovery, independent bit-exact comparison, and negative controls')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--verify',action='store_true')
    p.add_argument('--out',type=Path,default=ROOT/'build')
    a=p.parse_args()
    run(a.out,a.verify)
