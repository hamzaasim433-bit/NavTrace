PRAGMA foreign_keys=ON;
PRAGMA user_version=3;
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

-- Snapshot provenance. SHA-256 for text uses LF-normalized line endings.
CREATE TABLE sources(
 name TEXT PRIMARY KEY, sha256 TEXT NOT NULL CHECK(length(sha256)=64),
 records INTEGER NOT NULL CHECK(records>0)
) WITHOUT ROWID;
CREATE TABLE models(
 name TEXT PRIMARY KEY, weights TEXT NOT NULL, report TEXT NOT NULL
) WITHOUT ROWID;
CREATE TABLE obstacles(
 run INTEGER NOT NULL REFERENCES runs, obstacle INTEGER NOT NULL,
 x REAL NOT NULL, y REAL NOT NULL, radius REAL NOT NULL CHECK(radius>0),
 PRIMARY KEY(run,obstacle)
) WITHOUT ROWID;
CREATE TABLE plans(
 run INTEGER, tick INTEGER CHECK(tick%5=0),
 start_cost INTEGER NOT NULL CHECK(start_cost BETWEEN -1 AND 100),
 goal_cost INTEGER NOT NULL CHECK(goal_cost BETWEEN -1 AND 100),
 waypoints INTEGER NOT NULL CHECK(waypoints>=0),
 PRIMARY KEY(run,tick), FOREIGN KEY(run,tick) REFERENCES samples(run,tick)
) WITHOUT ROWID;

-- Keep 180-beam payloads away from the analytical scan path.
CREATE TABLE lidar(
 run INTEGER, tick INTEGER, observed_mm BLOB NOT NULL CHECK(length(observed_mm)=360),
 PRIMARY KEY(run,tick), FOREIGN KEY(run,tick) REFERENCES samples(run,tick)
) WITHOUT ROWID;
CREATE TABLE instruments(
 run INTEGER, tick INTEGER, wheel_mps REAL NOT NULL, gyro_rps REAL NOT NULL,
 nearest_m REAL NOT NULL, projected_m REAL NOT NULL,
 dropped INTEGER NOT NULL CHECK(dropped BETWEEN 0 AND 180),
 PRIMARY KEY(run,tick), FOREIGN KEY(run,tick) REFERENCES lidar(run,tick)
) WITHOUT ROWID;
CREATE TABLE predictions(
 run INTEGER, tick INTEGER, model TEXT REFERENCES models NOT NULL,
 probability REAL NOT NULL CHECK(probability BETWEEN 0 AND 1),
 label INTEGER NOT NULL CHECK(label IN (0,1)),
 PRIMARY KEY(model,run,tick), FOREIGN KEY(run,tick) REFERENCES instruments(run,tick)
) WITHOUT ROWID;
CREATE INDEX by_frame ON predictions(run,tick);
CREATE VIEW sensor_quality AS
SELECT run,split,count(*) AS frames,sum(dropped) AS missing,
       avg(dropped)/180.0 AS loss_rate,avg(abs(gyro_rps-w)) AS gyro_mae,
       avg(abs(wheel_mps-v)) AS wheel_mae,avg(abs(nearest_m-range_m)) AS range_mae
FROM instruments JOIN samples USING(run,tick) JOIN runs USING(run)
GROUP BY run,split;
CREATE VIEW course_scores AS
SELECT run,split,model,count(*) AS frames,
 sum(probability>=0.5 AND label=1) AS tp,sum(probability>=0.5 AND label=0) AS fp,
 sum(probability<0.5 AND label=1) AS fn,sum(probability<0.5 AND label=0) AS tn,
 avg((probability-label)*(probability-label)) AS brier
FROM predictions JOIN runs USING(run) GROUP BY model,run,split;
CREATE VIEW prediction_errors AS
SELECT p.run,p.tick,p.model,p.probability,p.label,i.dropped,i.nearest_m,i.projected_m,
       s.x,s.y,s.v,s.w
FROM predictions p JOIN instruments i USING(run,tick)
JOIN samples s USING(run,tick) JOIN runs USING(run)
WHERE split='test' AND (probability>=0.5)<>label;
