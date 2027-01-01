import sys; from pathlib import Path; from collections import Counter
from kilo import private; from kilo.logs import stages
from kilo.protocol import kilo_protocol as P
K=P.WalkRecord; F=P.WhereFlags; b=sys.argv[1]
s=private.load_room(Path(f'/home/joe/kilo/data/rec-card-b{b}.krec')); m=[]
for _ in stages.replay(stages.records(s.rec),{},mapped=m): pass
W=[(t/1e6,P.RecWhere.unpack(p)) for k,t,p in m if k==K.WHERE]
c=Counter((bool(w.flags&F.LOST),bool(w.flags&F.NO_VIEW)) for _,w in W); n=len(W)
print('boot',b,'pictures',n,*(f"{'lost' if l else 'found'}{' no view' if v else ' with view'} {100*x/n:.0f}%" for (l,v),x in c.items()))
print('thrown',sum(bool(w.flags&F.THROWN) for _,w in W),'let go',sum(bool(w.flags&F.LET_GO) for _,w in W),'found',sum(bool(w.flags&F.FOUND) for _,w in W))
seg=[];last=None
for t,w in W:
    st=(bool(w.flags&F.LOST),bool(w.flags&F.NO_VIEW))
    if st!=last: seg.append([st,t,t]); last=st
    seg[-1][2]=t
for st,a,z in seg:
    if z-a>6: print('  %6.1f-%6.1f'%(a,z),'lost' if st[0] else 'found','no view' if st[1] else 'view')
print([(round(t),) for t,w in W if w.flags&F.THROWN][:40])
