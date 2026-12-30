-- sqlite3 -header -column navtrace.sqlite < analysis.sql
-- How much telemetry arrived? Where did beam loss concentrate?
SELECT split, count(*) AS courses, sum(frames) AS frames, sum(frames)*180 AS beams,
       round(100.0*sum(missing)/(180*sum(frames)),2) AS loss_pct
FROM sensor_quality GROUP BY split;

-- Pool counts before taking ratios, rather than averaging per-course scores.
SELECT model, sum(tp) AS tp, sum(fp) AS fp, sum(fn) AS fn,
       round(2.0*sum(tp)/nullif(2*sum(tp)+sum(fp)+sum(fn),0),4) AS f1,
       round(sum(brier*frames)/sum(frames),5) AS brier
FROM course_scores WHERE split='test' GROUP BY model;

-- Reconcile the scored population to history and label requirements.
SELECT run, count(*) AS scored, max(tick) AS last_score,
       (SELECT count(*)-13 FROM samples s WHERE s.run=p.run) AS expected
FROM predictions p WHERE model='fusion'
GROUP BY run HAVING scored<>expected;

-- Drill into a miss. Join the most recent 2 Hz plan to each 10 Hz frame.
SELECT e.run,e.tick,round(e.probability,3) AS score,e.dropped,
       round(e.nearest_m,3) AS nearest_m,p.start_cost,p.waypoints
FROM prediction_errors e JOIN plans p ON p.run=e.run AND p.tick=e.tick-e.tick%5
WHERE e.model='fusion' AND e.label=1
ORDER BY score, e.run, e.tick LIMIT 10;

-- Inspect how error rates change by observed scan loss. This is descriptive.
SELECT CASE WHEN i.dropped < 9 THEN 'under 5%'
            WHEN i.dropped < 18 THEN '5 to under 10%' ELSE '10% or more' END AS missing,
       count(*) AS windows, round(avg((probability >= 0.5) <> label),4) AS error_rate
FROM predictions JOIN instruments i USING(run,tick) JOIN runs USING(run)
WHERE split='test' AND model='fusion' GROUP BY missing ORDER BY avg(i.dropped);
