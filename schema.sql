PRAGMA foreign_keys=ON;
CREATE TABLE runs(
 run INTEGER PRIMARY KEY,
 split TEXT NOT NULL CHECK(split IN ('train','test')),
 outcome TEXT NOT NULL CHECK(outcome IN ('contact','timeout','arrived'))
);
CREATE TABLE samples(
 run INTEGER REFERENCES runs NOT NULL, tick INTEGER NOT NULL CHECK(tick>=0),
 x REAL NOT NULL,y REAL NOT NULL,yaw REAL NOT NULL,
 v REAL NOT NULL CHECK(v BETWEEN 0 AND 1),w REAL NOT NULL CHECK(abs(w)<=1.31),
 range_m REAL NOT NULL CHECK(range_m BETWEEN 0 AND 4),
 front_m REAL NOT NULL CHECK(front_m BETWEEN range_m AND 4),
 remaining_m REAL NOT NULL CHECK(remaining_m>=0),
 PRIMARY KEY(run,tick)
) WITHOUT ROWID;
CREATE TABLE projections(
 run INTEGER, tick INTEGER, arc_m REAL NOT NULL CHECK(arc_m BETWEEN 0 AND 4),
 straight_m REAL NOT NULL CHECK(straight_m BETWEEN 0 AND 4),
 first_m REAL NOT NULL CHECK(first_m BETWEEN 0 AND 4),
 PRIMARY KEY(run,tick), FOREIGN KEY(run,tick) REFERENCES samples(run,tick)
) WITHOUT ROWID;
CREATE VIEW features AS
WITH f AS (
 SELECT *,range_m-lag(range_m,3) OVER hist AS delta,
 min(range_m) OVER future AS low,count(*) OVER future AS horizon
 FROM samples
 WINDOW hist AS (PARTITION BY run ORDER BY tick),
 future AS (PARTITION BY run ORDER BY tick ROWS BETWEEN 1 FOLLOWING AND 10 FOLLOWING)
)
SELECT run,tick,split,range_m,front_m,delta,v,abs(w) AS turn,arc_m,straight_m,first_m,low<0.85 AS label
FROM f JOIN projections USING(run,tick) JOIN runs USING(run) WHERE horizon=10 AND delta IS NOT NULL;
CREATE VIEW summary AS
SELECT run,split,outcome,max(tick)*0.1 AS seconds,min(range_m) AS closest_m,
 sum(v)*0.1 AS length_m FROM samples JOIN runs USING(run) GROUP BY run;
