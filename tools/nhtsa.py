#!/usr/bin/env python3
"""Regenerate the optional US test overlay. Python 3 + NumPy, never run in game.

Sensor numbers, signs and units below refer to the US NHTSA Vehicle Crash
Test Database. We use body and barrier channels only. No restyling of the
test pulse, time warping or alignment to the simulation. See reports/references.md.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
import json
import time
import urllib.request
import numpy as np

API = 'https://nrd.api.nhtsa.dot.gov/nhtsa/vehicle/api/v1/vehicle-database-test-results/metadata/'
ROOT = Path(__file__).resolve().parents[1]
# First three signals are whole-vehicle comparisons. Remaining channels
# are local sensors, ordered like the station definitions in sensors.cpp.
CASES = {
    # Direction of reaction is positive. SI loading in kN, acceleration in g.
    15629: [('CG AY', [18], 1.), ('POLE FY', range(35,43), -.001), ('CG AX', [17], -1.),
            ('LOWER B-POST AY',[25],1.),('MID B-POST AY',[26],1.),
            ('LOWER A-POST AY',[22],1.),('MID A-POST AY',[23],1.),
            ('RIGHT SILL AY',[32],1.),('FLOORPAN AT REAR AXLE AY',[34],1.),('CG AZ',[19],1.),
            ('B-POST AT SILL AY',[24],1.),('A-POST AT SILL AY',[21],1.)],
    15620: [('SILL AX', [93,94], -.5), ('WALL FX', range(107,283), -.001), ('SILL AZ', [97,98], .5),
            ('ENGINE BOTTOM AX',[96],-1.)],
    # Cart CG accelerometer times the tested mass, not a barrier force sensor.
    15628: [('CG AY', [34], 1.), ('CART AX', [56], -1.367*9.80665), ('CG AX', [33], -1.),
            ('LOWER B-POST AY',[46],1.),('MID B-POST AY',[47],1.),
            ('LOWER A-POST AY',[44],1.),('MID A-POST AY',[45],1.),
            ('RIGHT SILL AY',[40],1.),('FLOORPAN AT REAR AXLE AY',[54],1.),('CG AZ',[35],1.)],
}

def get(url,path,offline):
    if not path.exists():
        if offline:
            raise FileNotFoundError(path)
        path.parent.mkdir(parents=True,exist_ok=True)
        for i in range(3):
            try:
                payload=urllib.request.urlopen(url,timeout=30).read()
                if len(payload)<5000:
                    raise ValueError(f'Truncated response for {path.name}')
                path.write_bytes(payload)
                break
            except OSError:
                if i==2:
                    raise
                time.sleep(i+1)
    return path.read_bytes()

def make_case(test,folder,offline,cells,pole):
    meta=get(API+str(test),folder/'metadata.json',offline)
    d=json.loads(meta)['results'][0]
    vehicle=d['VEHICLE'][test==15628]
    assert vehicle['MODELD']=='MODEL 3' and vehicle['YEAR']==2026
    digest=sha256()
    def sample(i):
        item=d['INSTRUMENTATION'][i-1]
        url=item['URL_TSV']
        assert item['CURNO']==i and item['CHSTATD']=='PRIMARY'
        assert (item['YUNITSD']=="G'S" or item['YUNITSD']=='NEWTONS')
        assert url.startswith(f'https://nrd-static.nhtsa.dot.gov/vehdb/{test}/export/ev/tsv/')
        p=folder/Path(url).name
        payload=get(url,p,offline)
        x,y=np.loadtxt(p).T
        rate=round(1e6/item['DELT'])
        assert np.isfinite(y).all() and rate in (10000,20000)
        assert np.max(np.abs(np.diff(x)*rate-1))<.00001
        # Pre-trigger bias estimated from [-50,-10) ms. Composite trapezoid
        # rule preserves each bin's signed impulse before downsampling.
        y-=y[(x>=-.05)&(x<-.01)].mean()
        start=int(np.argmin(abs(x+.020)))
        n=rate//500
        assert abs(x[start]+.020)<1e-8
        values=.5*(y[start:start+n*120]+y[start+1:start+n*120+1])
        return values.reshape(120,n).mean(axis=1), sha256(payload).digest()
    vectors=[]
    for label,channels,mul in CASES[test]:
        if len(vectors)>=3:
            assert label in d['INSTRUMENTATION'][channels[0]-1]['INSCOM']
        skipped=[i for i in channels if 'DATA' in d['INSTRUMENTATION'][i-1]['INSCOM']]
        if skipped:
            assert test==15620 and skipped==[119,140,170,251,252,*range(275,283)]
        take=[i for i in channels if i not in skipped]
        series=np.zeros(120)
        with ThreadPoolExecutor(max_workers=4) as pool:
            for i,(vec,h) in zip(take,pool.map(sample,take)):
                digest.update(h)
                series+=vec*mul
                if label=='POLE FY':
                    assert f'POLE #{i-34} FY' in d['INSTRUMENTATION'][i-1]['INSCOM']
                    pole[i]=np.rint(vec*mul*100000.).astype(np.int32)
                if label=='WALL FX':
                    row,col=divmod(i-107,16)
                    address=f'{chr(75-row)}-{1+col:02d}'
                    assert address in d['INSTRUMENTATION'][i-1]['INSCOM']
                    # Preserve the measured sign, including small negative
                    # returns. Store at 0.01 N resolution in the same bins.
                    cells[i]=np.rint(vec*mul*100000.).astype(np.int32)
        vectors.append(series)
        print(f'{test} {label} {len(take)} channels, integral = {series[10:110].sum()*.002:.6f}')
    out=f'// Test {test} at {vehicle["VEHTWT"]:.0f} kg. SHA-256 of ordered binary channel digests\n'
    out+='// '+digest.hexdigest()+'\n{\n'
    for q in zip(*vectors):
        out+='    {'+', '.join(f'{v:.5f}' for v in q[:3])+', {'+', '.join(f'{v:.5f}' for v in q[3:])+'}},\n'
    return out+'},\n'

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache',type=Path,default=ROOT/'scratch'/'nhtsa')
    parser.add_argument('--offline',action='store_true')
    parser.add_argument('--check',action='store_true')
    args=parser.parse_args()
    output='// Derived NHTSA vehicle channels. Generated by tools/nhtsa.py.\n'
    output+='// 120 two-millisecond means starting at -20 ms. Units in order are g, kN, g, then local g.\n'
    cells,pole={},{}
    for num in CASES:
        output+=make_case(num,args.cache/str(num),args.offline,cells,pole)
    grid='// NHTSA 15620 wall FX, 2 ms means in 0.01 N. Generated by tools/nhtsa.py.\n'
    assert len(cells)==163
    for ch in range(107,283):
        row,col=divmod(ch-107,16)
        grid+=f'// {chr(75-row)}-{1+col:02d}   {ch}\n'
        if ch not in cells:
            grid+='{},\n'
        else:
            grid+='{true,{'+','.join(map(str,cells[ch]))+'}},\n'
    pins='// NHTSA 15629 pole FY, 2 ms means in 0.01 N. Generated by tools/nhtsa.py.\n'
    assert len(pole)==8
    for ch in range(35,43):
        pins+=f'// Load cell {ch-34}   channel {ch}\n'
        pins+='{'+','.join(map(str,pole[ch]))+'},\n'
    for name,value in [('pulses.inc',output),('cells.inc',grid),('pins.inc',pins)]:
        p=ROOT/'sim'/name
        if args.check:
            if p.read_text()!=value:
                raise SystemExit(f'Instrument reference changed: {name}')
        else:
            p.write_text(value)
if __name__=='__main__':
    main()

