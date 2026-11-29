-- A plan's wall and entity contacts after the start, worst loss first,
-- with the pm timer (pm > 0 is inside the landing window and free).
--   tools/sql.sh contacts csv=P.contacts.csv [top=20]
SELECT run, class, arc, round(loss) AS loss, round(pre) AS pre, round(post) AS post, pm,
	round(x) AS x, round(y) AS y, round(z) AS z, nx, ny, nz
FROM read_csv(getvariable('csv'))
WHERE started = 1 AND class IN ('wall', 'entity', 'graze')
ORDER BY loss DESC LIMIT getvariable('top');
