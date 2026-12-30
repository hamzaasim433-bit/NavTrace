import unittest,sqlite3
from pipeline import read_runs,fit

class Checks(unittest.TestCase):
    def setUp(self):
        self.db=sqlite3.connect('file:navtrace.sqlite?mode=ro',uri=True)
        self.addCleanup(self.db.close)
    def test_keys(self):
        self.assertEqual(self.db.execute('pragma integrity_check').fetchone(),('ok',))
        self.assertEqual(self.db.execute('pragma foreign_key_check').fetchall(),[])
        self.assertEqual(self.db.execute('select count(*) from runs').fetchone(),(125,))
    def test_windows(self):
        rows=read_runs()
        for k,t,label in self.db.execute('select run,tick,label from features'):
            self.assertGreaterEqual(t,3)
            self.assertLess(t+10,len(rows[k]))
            self.assertEqual(label,min(r[7] for r in rows[k][t+1:t+11])<.85)
        n=self.db.execute('select count(*) from features').fetchone()[0]
        self.assertEqual(n,sum(len(v)-13 for v in rows.values()))
    def test_split(self):
        self.assertEqual(self.db.execute("select count(*) from runs where split='test' and run>=125").fetchone(),(25,))
        self.assertEqual(self.db.execute("select max(run) from runs where split='train'").fetchone(),(99,))
