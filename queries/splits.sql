-- Splits: ms from the start line at which each plan first reaches every
-- `step` units of arc along the ruler its CSV was made with, plus the
-- finish. Arc is the running maximum, so a projection that jumps back
-- does not move a split.
--   tools/sql.sh splits csv='build/plans/<map>/csv/*.csv' [step=1000]
WITH r AS (
	SELECT parse_filename(filename, true) AS plan, run, finished,
		max(arc) OVER (PARTITION BY filename ORDER BY run) AS reach
	FROM read_csv(getvariable('csv'), filename = true, union_by_name = true)
	WHERE started = 1 AND arc IS NOT NULL
),
marks AS (
	SELECT plan, (floor(reach / getvariable('step')) * getvariable('step'))::INT AS ord, min(run) AS run
	FROM r GROUP BY ALL
	UNION ALL
	SELECT plan, 2147483647 AS ord, min(run) FROM r WHERE finished = 1 GROUP BY ALL
)
SELECT * EXCLUDE ord FROM (
	PIVOT (SELECT plan, ord, CASE WHEN ord = 2147483647 THEN 'finish' ELSE ord::VARCHAR END AS arc, run FROM marks)
	ON plan USING first(run)
) ORDER BY ord;
