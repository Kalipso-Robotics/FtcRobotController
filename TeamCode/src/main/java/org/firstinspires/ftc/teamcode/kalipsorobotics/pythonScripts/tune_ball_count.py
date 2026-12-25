"""Pick BallCountConfig.CLEAR_FLICKER_MS from real robot runs. Plain Python, nothing to install.

1. For each run: empty robot, start BallCountTest, intake / spit out as you like (no shooting, no A).
   Then count the balls by hand, set that number with dpad up / down. Stop. Do 20+ runs, include touching
   balls and regurgitating. Every run is its own file.
2. adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs
3. python tune_ball_count.py RobotLogs/BallCountTest_*.csv
   Saved logcat (KLog_BeamBreak_Raw) works too. file=3 says 3 balls were really held, instead of the last number set with the dpad.
"""
import re,sys
LINE=re.compile(r't=([\d.]+) gap=(-?[\d.]+) m=(\d+) f=(-?\d+) b=(-?\d+)')
def change(a,b,motor,last,gap):
    d=(b-a)&3
    if d==2: return 2*(motor or last)
    if gap>=25 and d==3 and motor>0: return 3
    if gap>=25 and d==1 and motor<0: return -3
    return -1 if d==3 else d
def count(events,flicker):
    """same rules as BeamBreakPairCounter.java"""
    S=[dict(st=0,ph=0,dr=1,t=-1e18,sb=0,pb=0,db=1) for _ in(0,1)];fix=0;c=0
    for t,gap,m,f,b in events:
        for s,o,i,h in((S[0],m&1,m&2,f),(S[1],m&4,m&8,b)):
            p=(2 if i else 1) if o else (3 if i else 0)
            if p==s['ph']: continue
            und=s['ph']==0 and t-s['t']<flicker
            if und:
                k=change(s['pb'],p,h,s['db'],0);s['st']=s['sb']+k;s['dr']=s['db'] if k==0 else (1 if k>0 else -1)
            else:
                s['sb'],s['pb'],s['db']=s['st'],s['ph'],s['dr'];k=change(s['ph'],p,h,s['dr'],gap);s['st']+=k;s['dr']=1 if k>0 else -1
            s['t']=-1e18 if und and p==s['pb'] else t;s['ph']=p
        n=sum((s['st']+2)//4 for s in S);fix=max(fix,-n);c=n+fix
    return c
def load(path):
    return [tuple(float(x) if i<2 else int(x) for i,x in enumerate(m.groups())) for m in map(LINE.search,open(path,errors='replace') if isinstance(path,str) else path) if m]
if __name__=='__main__':
    if len(sys.argv)<2: sys.exit(__doc__)
    runs=[]
    for a in sys.argv[1:]:
        path,_,held=a.partition('=')
        text=open(path,errors='replace').read();saved=list(re.finditer(r'event=real real=(\d+)',text))
        if not held and not saved: print('SKIPPED, no real count set with the dpad:',path);continue
        if 'event=setCount' in text or 'stopper=1' in text: print('SKIPPED, has a shot or a count change:',path);continue
        # only what happened before the balls were counted
        runs.append((load(path if held else text[:saved[-1].start()].splitlines()),int(held or saved[-1].group(1)),a))
    if not runs: sys.exit('No usable runs.')
    for e,_,a in runs:
        if not e: print('WARNING no BeamBreak_Raw lines in',a)
    G=[0,2,4,5,6,7,8,10,12,14,17,20,25,30];ok=[]
    print('CLEAR_FLICKER_MS  runs right  too high  too low')
    for g in G:
        d=[count(e,g)-n for e,n,_ in runs];ok.append(sum(x==0 for x in d));print(f'{g:16d}  {ok[-1]:4d}/{len(d):<4d}  {sum(x>0 for x in d):8d}  {sum(x<0 for x in d):7d}')
    best=[g for g,o in zip(G,ok) if o==max(ok)];pick=min(best,key=lambda g:abs(g-8))
    print(f'\nSet CLEAR_FLICKER_MS = {pick}'+(' (the default is as good as any)' if pick==8 else ''))
    if len(runs)<20: print('Fewer than 20 runs: treat this as a hint only.')
    wrong=[a for e,n,a in runs if count(e,pick)!=n]
    if wrong: print('Still wrong:',' '.join(wrong))
    long=sorted(e[1] for r,_,_ in runs for e in r)
    if long: print('Read gap at beam changes: typical %.1f ms, slowest 5%% over %.1f ms (want under ~5)'%(long[len(long)//2],long[int(len(long)*.95)]))
