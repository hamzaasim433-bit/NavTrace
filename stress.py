"""Score a new set of trajectories without any fitting."""
import csv,json,sys
from pathlib import Path
import numpy as np
from collections import defaultdict,Counter
folder=Path(sys.argv[1])
def records(name):
    with (folder/name).open() as f:
        reader=csv.reader(f)
        next(reader)
        yield from reader
model=json.loads(Path('model.json').read_text())
proj={(int(k),int(t)):list(map(float,(a,b,c))) for k,t,a,b,c in records('projection.csv')}
runs=defaultdict(list)
outcomes={}
for k,t,*r,state in records('events.csv'):
    k=int(k)
    assert int(t)==len(runs[k])
    runs[k].append(list(map(float,r)))
    outcomes[k]=state
assert set(runs)==set(range(150,200))
features=[]
labels=[]
min_gap=10
for k,rows in runs.items():
    pos=np.array(rows)[:,:2]
    change=np.diff(pos,axis=0)
    lengths=np.maximum((change**2).sum(1),1e-12)
    disks=[list(map(float,d)) for run,*d in records('disks.csv') if int(run)==k]
    assert len(disks)==15
    for x,y,radius in disks:
        delta=np.array([x,y])-pos[:-1]
        u=np.clip((delta*change).sum(1)/lengths,0,1)
        min_gap=min(min_gap,np.linalg.norm(delta-u[:,None]*change,axis=1).min()-radius-.23)
    for i in range(3,len(rows)-10):
        x,y,h,v,w,r,f,d=rows[i]
        features.append([r,f,r-rows[i-3][5],v,abs(w),*proj[k,i]])
        labels.append(min(row[5] for row in rows[i+1:i+11])<.85)
x=np.array(features)
y=np.array(labels)
w=np.array(model['intercept_and_weights'])
flag=((x-model['mean'])/model['std'])@w[1:]+w[0]>=0
tp,fp,fn,tn=[int(v.sum()) for v in (flag&y,flag&~y,~flag&y,~flag&~y)]
print(json.dumps(dict(outcomes=Counter(outcomes.values()),min_gap_m=float(min_gap),examples=len(y),
    tp=tp,fp=fp,fn=fn,tn=tn,precision=tp/(tp+fp),recall=tp/(tp+fn),f1=2*tp/(2*tp+fp+fn)),indent=2))
