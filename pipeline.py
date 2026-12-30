"""Rebuild analytics and replay from the synthetic C++ event stream."""
import csv, json, sqlite3, math, os
from pathlib import Path
from collections import defaultdict, Counter
import numpy as np

def read_runs():
    runs=defaultdict(list)
    with open('events.csv',newline='') as f:
        reader=csv.reader(f)
        if next(reader)!='run,tick,x,y,yaw,v,w,range_m,front_m,remaining_m,status'.split(','):
            raise ValueError('Invalid header')
        for row in reader:
            k,t=map(int,row[:2])
            if len(row)!=11 or row[-1] not in {'moving','arrived','timeout','contact'} or t>500:
                raise ValueError('Invalid schema, status or duration')
            vals=list(map(float,row[2:-1]))
            if t!=len(runs[k]) or not all(map(math.isfinite,vals)):
                raise ValueError(f'Invalid or missing tick {k}/{t}')
            if runs[k] and runs[k][-1][-1]!='moving':
                raise ValueError('Events after terminal state')
            runs[k].append([k,t,*vals,row[-1]])
    if set(runs)!=set(range(100))|set(range(125,150)):
        raise ValueError('Unexpected scenario set')
    return runs

def warehouse(runs):
    db=sqlite3.connect(':memory:')
    db.executescript(Path('schema.sql').read_text())
    with db:
        for k,rows in runs.items():
            db.execute('insert into runs values(?,?,?)',(k,'train' if k<100 else 'test',rows[-1][-1]))
            db.executemany('insert into samples values(?,?,?,?,?,?,?,?,?,?)',(r[:-1] for r in rows))
        with open('projection.csv') as stream:
            src=csv.reader(stream)
            next(src)
            db.executemany('insert into projections values(?,?,?,?,?)',src)
        if db.execute('select count(*) from projections').fetchone()[0]!=sum(map(len,runs.values())):
            raise ValueError('Incomplete projections')
    with sqlite3.connect('navtrace.tmp') as target:
        db.backup(target)
    target.close()
    os.replace('navtrace.tmp','navtrace.sqlite')
    return db

def fit(db):
    def block(split):
        a=np.array(db.execute('select range_m,front_m,delta,v,turn,arc_m,straight_m,first_m,label from features where split=? order by run,tick',(split,)).fetchall())
        return a[:,:-1],a[:,-1]
    x,y=block('train')
    z,t=block('test')
    mu=x.mean(0)
    sd=np.maximum(x.std(0),1e-8)
    def design(a):
        return np.column_stack([np.ones(len(a)),(a-mu)/sd])
    def sigmoid(logit):
        return 1/(1+np.exp(-np.clip(logit,-40,40)))
    X=design(x)
    w=np.zeros(X.shape[1])
    # Newton steps with L2 regularization, excluding the intercept
    reg=np.diag([0.]+[.1]*x.shape[1])
    for _ in range(25):
        p=sigmoid(X@w)
        h=X.T@((p*(1-p))[:,None]*X)+reg
        step=np.linalg.solve(h,X.T@(p-y)+reg@w)
        w-=step
        if np.linalg.norm(step)<1e-7:break
    score=sigmoid(design(z)@w)
    def metrics(pred):
        tp=int(sum(pred & (t==1)))
        return dict(precision=tp/max(1,int(sum(pred))),recall=tp/max(1,int(sum(t))),
                    f1=2*tp/max(1,int(sum(pred)+sum(t))))
    model=dict(features=['range_m','front_m','delta','v','turn','arc_m','straight_m','first_m'],mean=mu.tolist(),std=sd.tolist(),
               intercept_and_weights=w.tolist(),threshold=.5)
    Path('model.json').write_text(json.dumps(model,indent=2))
    outside=(z[:,0]>=.85)&(t==1)
    return dict(early_total=int(outside.sum()),early_hits=int((outside&(score>=.5)).sum()),train=len(y),test=len(t),test_positive=int(sum(t)),model=metrics(score>=.5),
                persistence=metrics(z[:,0]<.85))

def main():
    runs=read_runs()
    db=warehouse(runs)
    stats=fit(db)
    stats.update(samples=sum(map(len,runs.values())),outcomes=dict(Counter(r[-1][-1] for r in runs.values())),
                 test_outcomes=dict(Counter(r[-1][-1] for k,r in runs.items() if k>=125)))
    print(json.dumps(stats,indent=2))
    Path('metrics.json').write_text(json.dumps(stats,indent=2))
    disks=defaultdict(list)
    with open('disks.csv') as f:
        reader=csv.reader(f)
        next(reader)
        for k,x,y,r in reader: disks[int(k)].append(list(map(float,(x,y,r))))
    data={k:[disks[k],[r[2:9] for r in rows],rows[-1][-1]] for k,rows in runs.items()}
    for k,t,a,b,c in db.execute('select * from projections'):
        data[k][1][t].extend([a,b,c])
    plans=defaultdict(list)
    with open('plans.csv') as f:
        for line in list(csv.reader(f))[1:]:
            k,t,c,g,n=map(int,line)
            if t!=5*len(plans[k]):
                raise ValueError('Planner cadence mismatch')
            plans[k].append([c,n])
    for k,rows in runs.items():
        if len(plans[k])!=(len(rows)+4)//5 or len(disks[k])!=15:
            raise ValueError('Incomplete replay inputs')
    html=Path('template.html').read_text(encoding='utf8')
    Path('NavTrace.html').write_text(html.replace('PLANS_HERE',json.dumps(plans)).replace('MODEL_HERE',Path('model.json').read_text()).replace('DATA_HERE',json.dumps(data)).replace('STATS_HERE',json.dumps(stats)),encoding='utf8')

if __name__=='__main__':
    main()
