-- Where a profiled run spent its time: Tracy zones by total self time.
--   tools/sql.sh profile csv=build/profile/<name>.csv [top=25]
SELECT name, src_file || ':' || src_line AS source, counts AS calls,
	round(total_ns / 1e6, 1) AS total_ms, round(total_perc, 1) AS pct,
	round(mean_ns / 1e3, 2) AS mean_us
FROM read_csv(getvariable('csv'))
ORDER BY total_ns DESC LIMIT getvariable('top');
