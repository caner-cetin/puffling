#!/usr/bin/env bash
# Run one of queries/*.sql with DuckDB, name=value pairs becoming its
# getvariable() values. Defaults: step=1000, top=10.
#
#   tools/sql.sh splits csv='build/plans/bull-highway/csv/*.csv' step=500
#   tools/sql.sh lead a=A.csv b=B.csv
#   tools/sql.sh 'SELECT ...' csv=...     (an inline query instead of a name)
set -euo pipefail
q=${1:?query name or SQL}; shift
dir=$(cd "$(dirname "$0")/.." && pwd)
sets="SET VARIABLE step = 1000; SET VARIABLE top = 10;"
for kv in "$@"; do
	k=${kv%%=*}; v=${kv#*=}
	if [[ $v =~ ^-?[0-9]+(\.[0-9]+)?$ ]]; then sets+=" SET VARIABLE $k = $v;"
	else sets+=" SET VARIABLE $k = '${v//\'/\'\'}';"; fi
done
if [ -f "$dir/queries/$q.sql" ]; then
	duckdb -c "$sets" -c ".read $dir/queries/$q.sql"
else
	duckdb -c "$sets" -c "$q"
fi
