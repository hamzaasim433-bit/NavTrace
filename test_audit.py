import csv
import io
import json
import math
import unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from pipeline import read_runs

class Audit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.runs=read_runs()
        cls.disks={k:[] for k in cls.runs}
        with open('disks.csv') as f:
            for k,x,y,r in list(csv.reader(f))[1:]:
                cls.disks[int(k)].append((float(x),float(y),float(r)))
        cls.report=json.loads(Path('metrics.json').read_text())

    def test_motion_and_outcomes(self):
        for rows in self.runs.values():
            for a,b in zip(rows,rows[1:]):
                x,y,h,v,w=a[2:7]
                npred=(x+.1*v*math.cos(h),y+.1*v*math.sin(h),h+.1*w)
                for p,q in zip(npred,b[2:5]):
                    self.assertAlmostEqual(p,q,delta=.00003)
            for row in rows:
                self.assertAlmostEqual(row[9],math.hypot(7-row[2],row[3]),delta=.00007)
                state='contact' if row[7]<=.23 else 'arrived' if row[9]<.18 else 'timeout' if row[1]==500 else 'moving'
                self.assertEqual(state,row[-1])

    def test_swept_clearance(self):
        # Closest point on each movement segment, including zero-length turns.
        minimum=float('inf')
        for k,rows in self.runs.items():
            self.assertEqual(len(self.disks[k]),15)
            for a,b in zip(rows,rows[1:]):
                x,y=a[2:4]
                u,v=b[2]-x,b[3]-y
                for cx,cy,r in self.disks[k]:
                    t=min(1,max(0,((cx-x)*u+(cy-y)*v)/(u*u+v*v or 1)))
                    gap=math.hypot(x+t*u-cx,y+t*v-cy)-r-.23
                    if gap<minimum:
                        minimum=gap
                        where=(k,a[1])
        print('Minimum swept gap in metres',minimum,'at',where)
        self.assertGreater(minimum,0)

    def test_forecast_from_raw_csv(self):
        model=json.loads(Path('model.json').read_text())
        with open('projection.csv') as f:
            proj={(int(k),int(t)):list(map(float,(a,b,c))) for k,t,a,b,c in list(csv.reader(f))[1:]}
        features=[]
        labels=[]
        for k,rows in self.runs.items():
            if k<125:continue
            for i in range(3,len(rows)-10):
                row=rows[i]
                features.append([row[7],row[8],row[7]-rows[i-3][7],row[5],abs(row[6]),*proj[k,i]])
                labels.append(any(r[7]<.85 for r in rows[i+1:i+11]))
        x=np.array(features)
        y=np.array(labels)
        z=(x-model['mean'])/model['std']
        w=np.array(model['intercept_and_weights'])
        pred=(z@w[1:]+w[0])>=0
        for name,flag in [('model',pred),('persistence',x[:,0]<.85)]:
            tp,fp,fn,tn=[int(np.sum(v)) for v in (flag&y,flag&~y,~flag&y,~flag&~y)]
            print(name,'TP FP FN TN',tp,fp,fn,tn)
            for key,value in [('precision',tp/(tp+fp)),('recall',tp/(tp+fn)),('f1',2*tp/(2*tp+fp+fn))]:
                self.assertAlmostEqual(self.report[name][key],value)
        new=x[:,0]>=.85
        print('Currently outside threshold: positive frames, detected',sum(new&y),sum(new&y&pred))

    def test_planner_schedule(self):
        with open('plans.csv') as f:
            plans=[list(map(int,row)) for row in list(csv.reader(f))[1:]]
        self.assertEqual([(r[0],r[1]) for r in plans],[(k,t) for k,rows in self.runs.items() for t in range(0,len(rows),5)])
        failed=[r for r in plans if r[-1]==0]
        print('Empty paths',len(failed),'first',failed[:1])
        for k,t,start,goal,n in failed:
            for row in self.runs[k][t:t+5]:
                self.assertEqual(row[5:7],[0,0])

    def test_reject_corruption(self):
        header=Path('events.csv').read_text().splitlines()[0]
        for bad in ['0,1,0,0,0,0,0,1,2,1,moving','0,0,nan,0,0,0,0,1,2,1,moving']:
            with patch('builtins.open',return_value=io.StringIO(header+'\n'+bad)):
                with self.assertRaisesRegex(ValueError,'Invalid or missing tick'):
                    read_runs()
