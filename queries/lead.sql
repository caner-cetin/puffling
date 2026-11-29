-- Plan A against plan B at the same arc: B's time minus A's (positive:
-- A is ahead), and for the segment from this mark to the next the time A
-- gained (positive) or lost there and both average speeds. Then the five
-- segments where A loses most.
--   tools/sql.sh lead a=A.csv b=B.csv [step=500]
CREATE TEMP TABLE seg AS
WITH r AS (
	SELECT CASE WHEN filename = getvariable('a') THEN 'a' ELSE 'b' END AS who, run, speed, finished,
		max(arc) OVER (PARTITION BY filename ORDER BY run) AS reach
	FROM read_csv([getvariable('a'), getvariable('b')], filename = true, union_by_name = true)
	WHERE started = 1 AND arc IS NOT NULL
),
m AS (
	SELECT who, (floor(reach / getvariable('step')) * getvariable('step'))::INT AS mark,
		min(run) AS run, avg(speed) AS speed
	FROM r GROUP BY ALL
)
SELECT a.mark, a.run AS a_ms, b.run AS b_ms, b.run - a.run AS lead,
	lead(b.run - a.run) OVER (ORDER BY a.mark) - (b.run - a.run) AS gained,
	round(a.speed) AS a_speed, round(b.speed) AS b_speed
FROM m a JOIN m b ON a.mark = b.mark AND a.who = 'a' AND b.who = 'b'
ORDER BY a.mark;
SELECT * FROM seg;
SELECT 'A loses most' AS segments, mark, gained, a_speed, b_speed FROM seg WHERE gained < 0 ORDER BY gained LIMIT 5;
