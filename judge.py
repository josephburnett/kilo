import sys; from pathlib import Path
from kilo import private; from kilo.logs import stages
from kilo.protocol import kilo_protocol as P
import numpy as np, os
K=P.WalkRecord; F=P.WhereFlags; b=sys.argv[1]; n={"loops.map.view_sd_deg":float(sys.argv[2]),"loops.map.view_apart_deg":float(sys.argv[3])}
s=private.load_room(Path(f'/home/joe/kilo/data/rec-card-b{b}.krec')); m=[]
for _ in stages.replay(stages.records(s.rec),n,mapped=m): pass
W=[(t,P.RecWhere.unpack(p)) for k,t,p in m if k==K.WHERE]
lost=np.array([bool(w.flags&F.LOST) for _,w in W]); held=np.array([w.held for _,w in W]); T=np.array([t/1e6 for t,_ in W])
I=P.MapItemFlags; live=set(); mx=0; tot=0
for k,t,p in m:
    if k==K.LANDMARK:
        l=P.RecLandmark.unpack(p)
        if l.flags&I.FORGOTTEN: live.discard(l.id)
        else:
            tot+=l.id not in live; live.add(l.id)
        mx=max(mx,len(live))
# boot 61: between being set down (20 s) and the angry trick (295 s) his feet never moved: how far place and heading wander within stretches
x=np.array([(w.x/10,w.y/10,w.heading/100) for _,w in W]); q=(T>20)&(T<295)
h=np.degrees(np.unwrap(np.radians(x[q,2]))); 
print('b',b,'seen',sys.argv[2],'lost %.0f%%'%(100*lost.mean()),'| placed ones held, mean %.1f'%held.mean(),'| told in all %d, most at once %d, at end %d'%(tot,mx,len(live)),'| stood still: place sd %.0f mm, heading sd %.1f deg'%(np.hypot(x[q,0].std(),x[q,1].std()),h.std()) if b=='61' else '')
