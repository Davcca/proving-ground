"""Repeatable off-centre and speed sweep. Uses only Python's standard library."""
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path
from statistics import median
import subprocess
import sys
import time

def cases():
    speeds=[2,6,12,25,32,50,60,78,95,120]
    for k in range(10):
        aims=[-.9,-.47,0,.47,.9]
        if k in (0,5,7):aims=[-1.7,-.85,0,.85,1.86]
        if k==2:aims=[0]
        if k==3:aims=[-.9,-.55,0,.3,.6]
        if k==6:aims=[-.9,-.4,0,.45,.75]
        if k>=8:aims=[-.30,-.0185,0,.0185,.30]
        for s in speeds+([64.4] if k>=8 else []):
            for a in aims:
                yield f'{k}_{s}_{a}'

def run():
    p=ArgumentParser(description=__doc__)
    p.add_argument('--exe',type=Path,default=Path('build/impact-range'))
    p.add_argument('--dir',type=Path,default=Path('build/results/range'))
    p.add_argument('--jobs',type=int,default=6)
    p.add_argument('cases',nargs='*')
    args=p.parse_args()
    args.dir.mkdir(exist_ok=True,parents=True)
    jobs=args.cases or list(cases())
    def worker(launches=()):
        return subprocess.check_output([str(args.exe),*launches],text=True)
    headers=worker()
    start=time.monotonic()
    with (args.dir/'sweep.csv').open('w') as f,ThreadPoolExecutor(max_workers=args.jobs) as pool:
        f.write(headers)
        for k,r in enumerate(pool.map(worker,[jobs[i:i+2] for i in range(0,len(jobs),2)])):
            f.write(r)
            if (k+1)%15==0:
                f.flush()
                print(f'{2*k+2}/{len(jobs)} in {time.monotonic()-start:.1f} s',flush=True)
    with (args.dir/'sweep.csv').open() as f:
        rows=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]
    for row in rows:
        row['work_error']=100*abs(row['residual_J'])/row['initial_J']
    def ident(r):
        return f"{r['kind']:g}_{r['kmh']:g}_{r['offset_m']:g}"
    failed=[r for r in rows if not r['finite'] or abs(r['clock']-.50)>1.e-5 or r['peak_speed']>=94.99 or r['delta_mechanical_J']-r['platform_work_J']>max(5.,.01*r['initial_J'])]
    with (args.dir/'report.md').open('w') as f:
        f.write('# Impact sweep\n\n')
        f.write(f"{len(rows)} launches, {len(failed)} failed the numerical guards. Each runs for 0.5 s. A glancing aim can miss. The [full table](../build/results/range/sweep.csv) includes those cases. The guards check finite state, non-decreasing accumulated plastic and interface losses, per-patch speed limiter and mechanical energy growth over max(5 J, 1%) after subtracting external work at the moving platform.\n\n")
        f.write('|Test|Count|Contact|Peak load kN|Max set mm|Max patch m/s|Median work error %|Max work error %|Worst launch|\n|---|---:|---:|---:|---:|---:|---:|---:|---|\n')
        names=['Side pole','Front pole','Full wall','Offset wall','Rear pole','Right pole','MPDB','AE-MDB','Right 25%','Left 25%']
        for k,name in enumerate(names):
            lines=sorted([row for row in rows if row['kind']==k],key=lambda r:r['work_error'])
            if not lines:continue
            worst=lines[-1]
            peak=lambda name:max(r[name] for r in lines)
            e=median(r['work_error'] for r in lines)
            f.write(f"|{name}|{len(lines)}|{sum(r['total_impulse_Ns']>0 for r in lines)}|{peak('peak_mean_kN'):.0f}|{peak('set_mm'):.0f}|{peak('peak_speed'):.2f}|{e:.3f}|{worst['work_error']:.3f}|{ident(worst)}|\n")
        f.write('\nPeak load is total normal force averaged over a simulation tick, including wheels touching a fixture. The impulse transferred to the wheelhouse is internal. It is not added to that force.\n')
        f.write('\nWork error compares body contact work with internal, dissipated, sliding and transferred work as a percentage of incoming kinetic energy including the cart. It excludes direct wheel contacts. The separate lab test compares step sizes for the eight nominal launches. The last column gives test, km/h and offset in metres. Only the documented instrument comparisons have physical reference traces.\n')
        f.write('\n|Speed km/h|Runs|Wheel loss|Mirror loss|Other skin loss|Median work error %|Max work error %|Max absolute residual J|\n|---|---:|---:|---:|---:|---:|---:|---:|\n')
        for v in sorted(set(r['kmh'] for r in rows)):
            part=[r for r in rows if r['kmh']==v]
            failures=[r['work_error'] for r in part]
            f.write(f"|{v:g}|{len(part)}|{sum(r['detached']>0 for r in part)}|{sum(r['housings']>0 for r in part)}|{sum(r['shed']>3*r['housings'] for r in part)}|{median(failures):.3f}|{max(failures):.3f}|{max(abs(r['residual_J']) for r in part):.0f}|\n")
        f.write('\nLoss counts are launches with one or more detachments. Patch speed is the fastest local mode relative to its support before numerical limiting, sampled on every substep. Set is the combined network maximum over time, including internal components. This sweep tests numerical behavior. It cannot verify crash performance at any speed.\n')
        if failed:f.write('\nFailed guards for '+', '.join(ident(r) for r in failed)+'.\n')
    print((args.dir/'report.md').read_text())
    return int(bool(failed))

if __name__=='__main__':
    sys.exit(run())

