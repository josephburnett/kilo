import subprocess,sys,re,collections
from concurrent.futures import ThreadPoolExecutor
W='/home/joe/kilo/.claude/worktrees/agent-aef89ae99ecec88a2/scratch/'
b=sys.argv[1]; what=sys.argv[2].split(',')
jobs=[]
def add(tag,*a): 
    lo,hi=a[1],a[2]
    for s in range(lo,hi+1,4): jobs.append((tag,[a[0],s,min(s+3,hi)]+list(a[3:])))
if 'slide' in what:
    for st in (0,65,90):
        for state in (1,0):
            for d in (30,50,75,100): add(f'slide {d:3d} steep {st:2d} state {state}','carry',5,24,state,st,d,0,1000,1,0,60)
if 'carry' in what:
    for st in (0,65,90):
        for state in (1,0):
            for felt in (1,0): add(f'carry 420/90 steep {st:2d} state {state} felt {felt}','carry',5,24,state,st,420,90,3000,felt,0,120)
if 'table' in what:
    for st in (0,65,90):
        for d in (0,40,60,80): add(f'table steep {st:2d} slide {d:2d}','table',1,40,st,d,0)
if 'rooms' in what:
    for st in (0,65,90):
        for k in (0,1,2): add(f'rooms kind {k} steep {st:2d}','rooms',1,20,st,k,1)
if 'far' in what:
    for st in (0,65,90): add(f'far steep {st:2d}','far',1,12,st)
def run(j):
    return j[0],[l for l in subprocess.run([W+b]+[str(x) for x in j[1]],capture_output=True,text=True,env=__import__("os").environ).stdout.splitlines() if re.match(r'[CTRF] \|',l)]
out=collections.OrderedDict()
with ThreadPoolExecutor(5) as ex:
    for t,l in ex.map(run,jobs): out.setdefault(t,[]).extend(l)
open(W+'out_'+b+'_'+sys.argv[2]+'.txt','w').write('\n'.join(t+' || '+x for t,l in out.items() for x in l))
med=lambda v: sorted(v)[len(v)//2] if v else -1
def g(l,p): return [float(m.group(1)) for x in l if (m:=re.search(p,x))]
for t,l in out.items():
    if t[0] in 'sc':
        f=g(l,r'first +(-?[\d.]+)'); o=g(l,r'OLD (\d+)')
        print(f"{t}: n {len(l)} held {sum(g(l,r'held (.)')):.0f} OLD runs {sum(x>0 for x in o)} | moved {sum(x>=0 for x in f)} median first {med([x for x in f if x>=0]):.0f} | median gone {med(g(l,r'gone (\d+)')):.0f} | bumps {sum(g(l,r'bumps (.+)')):.0f}")
    elif t[0]=='t':
        r=[x for x in l if 'ready 1' in x]
        print(f"{t}: ready {len(r)} | runs foot off {sum(x>0 for x in g(r,r'after (\d+) nearest'))} | OLD runs {sum(x>0 for x in g(r,r'OLD (\d+)'))} | median gone {med(g(r,r'gone (\d+)')):.0f}, moved {sum(x>0 for x in g(r,r'gone (\d+)'))}")
    elif t[0]=='r':
        f=g(l,r'first +(-?[\d.]+)'); fo=[(a,b) for a,b in zip(g(l,r'found +(-?[\d.]+)'),g(l,r'off +(\d+) \(key')) if a>=0]
        two=sum(1 for x in l if (m:=re.search(r'end: (\d+) keys before (\d+) after',x)) and int(m[1])>0 and int(m[2])>0)
        print(f"{t}: n {len(l)} no step {sum(x<0 for x in f)} median first {med([x for x in f if x>=0]):.0f} gone {med(g(l,r'gone +(\d+)')):.0f} | said {sum(g(l,r'said (.)')):.0f} adrift {sum(g(l,r'adrift (.),')):.0f} keys of the hand {sum(x>0 for x in g(l,r'(\d+) keyframes of'))} | found {len(fo)}, >150 off {sum(b>150 for a,b in fo)} | end: both in one map {two}, off>150 {sum(x>150 for x in g(l,r'after, off +(\d+)'))} | bumps {sum(g(l,r'bumps (.+)')):.0f}")
    else: print(f"{t}: gone {g(l,r'gone +(\d+)')} median {med(g(l,r'gone +(\d+)')):.0f} | lost s {med(g(l,r'lost +(\d+)')):.0f} let go {med(g(l,r'let go (\d+)')):.0f} first {med(g(l,r'first +(-?[\d.]+)')):.0f} bumps {sum(g(l,r'bumps (.+)')):.0f}")
