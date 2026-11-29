-- One plan's segments by average speed, slowest first: time spent, mean
-- and lowest speed, the share of grounded moves. Attack the slowest
-- segment by speed, not the longest.
--   tools/sql.sh slowest csv=P.csv [step=1000] [top=10]
WITH r AS (
	SELECT run, speed, grounded,
		max(arc) OVER (ORDER BY run) AS reach
	FROM read_csv(getvariable('csv'), union_by_name = true)
	WHERE started = 1 AND arc IS NOT NULL AND finished = 0
)
SELECT (floor(reach / getvariable('step')) * getvariable('step'))::INT AS mark,
	max(run) - min(run) + 8 AS ms, round(avg(speed)) AS avg_speed, round(min(speed)) AS min_speed,
	round(100 * avg(grounded)) AS ground_pct
FROM r GROUP BY ALL ORDER BY avg_speed LIMIT getvariable('top');
