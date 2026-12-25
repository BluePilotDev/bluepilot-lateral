"""BluePilot's database as a file (HOSTS.md, "The downloaded database"): CI exports core/module_tables.py's rows and
side tables to JSON on this repo's `database` branch, one file per bound count, and a host may hand the library a
downloaded one at car start. The library uses it in place of its own only when the file is whole, for this build's
format and bound count, passes the checks the build's own rows pass (rows_problem), and is newer than the build (the
build's own database is among the ones published before it). Otherwise the build's own.

The standard library, module_tables and host_types only, so CI runs the export from this repo alone, into a checkout
of the `database` branch (it adds to the history.json there):
  python3 -m bluepilot_lateral.core.database <out dir> --commit <sha> --date <iso date>
"""
import argparse
import hashlib
import json
import math
import os
import re
import types
from dataclasses import asdict, dataclass, fields, is_dataclass, replace
from datetime import datetime
from pathlib import Path
from typing import get_args, get_origin

from ..host_types import SupportLevel
from . import module_tables as M
from .module_tables import ModuleRow

FORMAT = 1  # the file's layout: bumped whenever ModuleRow's fields change (tests/test_database.py)
FIRST_BOUND_COUNT = 16  # the bound count of the first build that reads a downloaded database: files start here
BUILT_IN, DOWNLOADED = "built-in", "downloaded"  # Database.source

# Ford part number: prefix-base-suffix, e.g. ML3V-14D003-BD. Every letter but I and O, W included (Ford's own records
# hold N1WT-14H103-BBE and SL3T-13D061-HAW; none holds an I or an O in a part number). Here so the lookup
# (core/strategy.py part_number) and the check on a database's pairs read one pattern
PART_NUMBER = re.compile(rb"[A-HJ-NP-Z][0-9A-HJ-NP-Z]{3}-[0-9A-HJ-NP-Z]{5,6}-[A-HJ-NP-Z]{2,}")
# A row's data file '*': any data file, only where the row names the loan (ModuleRow.lent)
ANY_DATA_FILE = "*"


def is_part_number(text: str) -> bool:
  return PART_NUMBER.fullmatch(text.encode()) is not None


@dataclass(frozen=True)
class Database:
  """The rows one car start matches against, and where they came from."""
  rows: tuple[ModuleRow, ...]
  hash: str                # of the full database the rows come from (database_hash)
  source: str = BUILT_IN   # BUILT_IN or DOWNLOADED
  commit: str = ""         # a downloaded one's library commit
  date: str = ""           # and that commit's date
  reason: str = ""         # why a file given was not used; "" when none was given or it was used
  # the side tables keyed by strategy like the rows (module_tables.LIMIT_STATUS_ON_0X417, SUPERSEDED)
  limit_status_on_0x417: tuple[str, ...] = M.LIMIT_STATUS_ON_0X417
  superseded: tuple[tuple[str, str, str], ...] = M.SUPERSEDED


def rows_json(rows) -> list:
  """The rows as JSON values: every field of every row, nested tables in full."""
  return [asdict(r) for r in rows]


def json_hash(value) -> str:
  """SHA-256 of a JSON value's canonical text: the same value gives the same hash on every machine."""
  return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def database_hash(rows, limit_status_on_0x417=M.LIMIT_STATUS_ON_0X417, superseded=M.SUPERSEDED) -> str:
  """A database's hash: json_hash of every field of every row and both side tables."""
  return json_hash({"rows": rows_json(rows), "limit_status_on_0x417": limit_status_on_0x417, "superseded": superseded})


def file_name(bound_count: int = len(M.PANDA_BOUNDS)) -> str:
  """The file for a build with this many bounds, relative to the `database` branch's root."""
  return f"v{FORMAT}/{bound_count}.json"


HISTORY = "history.json"  # every database hash published, oldest first
# the largest file read: today's is about 60 KB, so 4 MB holds some sixty times today's table and still reads in a
# moment at car start; a larger file is refused before it is read
MAX_FILE_BYTES = 4 * 1024 * 1024

BUILT_IN_DATABASE = Database(M.ROWS, database_hash(M.ROWS))  # this build's own, hashed when the library loads


def _decode(tp, value):
  """value (parsed JSON) as type tp, exactly: a record needs every field and no other, numbers stay numbers."""
  if is_dataclass(tp):
    names = [f.name for f in fields(tp)]
    if not isinstance(value, dict) or set(value) != set(names):
      raise ValueError(f"{tp.__name__} fields")
    return tp(**{f.name: _decode(f.type, value[f.name]) for f in fields(tp)})
  origin, args = get_origin(tp), get_args(tp)
  if origin is types.UnionType:  # X | None
    return None if value is None else _decode(next(a for a in args if a is not type(None)), value)
  if origin is tuple:
    if not isinstance(value, list):
      raise ValueError("list expected")
    items = [args[0]] * len(value) if args[-1] is Ellipsis else args
    return tuple(_decode(t, v) for t, v in zip(items, value, strict=True))  # strict: a pair of two, never one or three
  if tp is float and type(value) in (int, float):
    if not math.isfinite(number := float(value)):  # NaN, Infinity, and 1e999 (which parses to inf)
      raise ValueError("a number too large")
    return number
  if type(value) is not tp:
    raise ValueError(f"{tp.__name__} expected")
  return value


@dataclass(frozen=True)
class _File:
  """A file's fields, exactly (export writes them)."""
  format: int
  bounds: int
  commit: str
  date: str
  hash: str
  earlier: tuple[str, ...]
  rows: tuple[ModuleRow, ...]
  rows_hash: str  # json_hash of the file's own rows, as written
  limit_status_on_0x417: tuple[str, ...]
  superseded: tuple[tuple[str, str, str], ...]


NOT_NEWER = "the downloaded database is not newer than the built-in one"


# the numbers of a row's preview the panda's gain curve holds too (core/limits.py GainCurve.from_module): a row on a
# curve made from another module's preview equals it in these (the Aviator's on the Explorer's)
PANDA_HELD = ("curvature_rate", "path_angle_rate", "t_min", "speeds_kph", "d_low", "d_high", "k2_distances", "k2")


def row_problem(r: ModuleRow) -> str:
  """Why a row can't be in a database ('' when it can). Every built-in row passes (tests/test_strategy.py
  test_rows_are_consistent), and a downloaded row must too:
    - its pairs are part numbers ('*' only with a loan);
    - it agrees with what this build's panda holds: the startup bits send its bound, the panda bounds the car by that
      bound's compiled curve and limit table, and the controller steers by the row, so the row's curve, limit table,
      preview and limit are the bound's, and it names nothing the panda doesn't hold already;
    - the controller-only ranges the built-in rows' tests hold: ramp type, the fallback's on a fallback row, a limit's
      points, path angle only on a full row. The preview's own time numbers the panda doesn't hold are not checked."""
  if not r.pairs:  # a row with no pair never matches
    return f"{r.vehicle}: no pairs"
  for strategy, data_file in r.pairs:
    if not is_part_number(strategy) or not (is_part_number(data_file) or (data_file == ANY_DATA_FILE and r.lent)):
      return f"{r.vehicle}: {(strategy, data_file)} is not two part numbers ('*' only with a loan)"
  if r.level not in SupportLevel.__members__:
    return f"{r.vehicle}: level {r.level!r} is not a support level"
  if not 0 <= r.ramp_type <= 3:  # two bits on the wire
    return f"{r.vehicle}: ramp type {r.ramp_type}"
  if not 0 <= r.panda_bound <= len(M.PANDA_BOUNDS):
    return f"{r.vehicle}: bound {r.panda_bound} is not in this build"
  if (r.panda_curve, r.panda_limit) != (M.PANDA_BOUNDS[r.panda_bound - 1] if r.panda_bound else (0, 0)):
    return f"{r.vehicle}: gain curve {r.panda_curve} and limit table {r.panda_limit} are not bound {r.panda_bound}'s"
  if SupportLevel[r.level] == SupportLevel.fallback and r.ramp_type != 0:  # strategy.FALLBACK_RAMP_TYPE
    return f"{r.vehicle}: a row kept on the fallback sends the fallback's ramp type"
  if r.limit is not None and (len(r.limit.lat_accel) != len(r.limit.speeds_kph) or not _rising(r.limit.speeds_kph)):
    return f"{r.vehicle}: its limit needs one value at each of its speeds, in order"
  if r.path_angle != bool(r.panda_curve) or (r.path_angle and (r.preview is None or r.t_start is None or not r.path_angle_run)):
    return f"{r.vehicle}: path angle needs a gain curve, a preview, its T at start and what was run, and only it has a curve"
  if r.path_angle:
    assert r.preview is not None and r.t_start is not None  # narrows the type for ty
    p, curve = r.preview, M.PANDA_CURVES[r.panda_curve - 1]
    if any(getattr(curve, k) != getattr(p, k) for k in PANDA_HELD) or r.t_start < M.PANDA_CURVES_T_START[r.panda_curve - 1]:
      return f"{r.vehicle}: its preview is not gain curve {r.panda_curve}'s"
    if r.level != "full":  # path angle only on a full row (test_rows_are_consistent: a row whose table has a preview)
      return f"{r.vehicle}: path angle needs a full row"
  if r.panda_limit:
    table = M.PANDA_LIMITS[r.panda_limit - 1]  # None: comma's cap, for a module with no limit of its own
    if (table is None) != (r.limit is None) or (table and r.limit and (table.speeds_kph, table.lat_accel) != (r.limit.speeds_kph, r.limit.lat_accel)):
      return f"{r.vehicle}: its limit is not limit table {r.panda_limit}'s"
  elif SupportLevel[r.level] in (SupportLevel.full, SupportLevel.curvature):
    return f"{r.vehicle}: a row BluePilot steers names a limit table"
  return ""


def rows_problem(rows, limit_status_on_0x417=M.LIMIT_STATUS_ON_0X417, superseded=M.SUPERSEDED) -> str:
  """Why these rows and side tables can't be a database ('' when they can): a row's own problem (row_problem), a pair
  in two rows (it would match the first only), a strategy with a '*' pair in another row too, a row for a replaced level
  (never matched: the level's reason is), or a side table naming something not a part number. The built-in ones pass (tests/test_strategy.py
  test_rows_are_consistent)."""
  if not all(is_part_number(s) for s in (*limit_status_on_0x417, *(s for s, _, _ in superseded))):
    return "a side table names something not a part number"
  # the 0x417 list sets a panda bit on every CAN Ford whatever steers it: it keeps every entry of this build's, and adds
  # one only for a module new to this build (no pair of its rows) that these rows bring. A removal or a correction of
  # an entry needs a release
  if not set(M.LIMIT_STATUS_ON_0X417) <= set(limit_status_on_0x417):
    return "the 0x417 list leaves out a module this build reads there"
  own = {s for r in M.ROWS for s, _ in r.pairs}
  brought = {s for r in rows for s, _ in r.pairs} - own
  if added := [s for s in limit_status_on_0x417 if s not in M.LIMIT_STATUS_ON_0X417 and s not in brought]:
    return f"the 0x417 list adds {added[0]}, not a module new to this build with its row here"
  if problem := next((p for r in rows if (p := row_problem(r))), ""):
    return problem
  replaced, seen = {s for s, _, _ in superseded}, set()
  for pair in (pair for r in rows for pair in r.pairs):
    if pair in seen or pair[0] in replaced:
      return f"{pair} is in two rows, or its strategy is a replaced level"
    seen.add(pair)
  # a '*' pair matches every data file of its strategy: that strategy in another row would be caught by whichever is first
  rows_of: dict[str, set[int]] = {}
  for i, r in enumerate(rows):
    for strategy, _ in r.pairs:
      rows_of.setdefault(strategy, set()).add(i)
  wild = {strategy for r in rows for strategy, data_file in r.pairs if data_file == ANY_DATA_FILE}
  return next((f"{strategy} has a '*' pair and is in another row" for strategy in wild if len(rows_of[strategy]) > 1), "")


def _rising(xs) -> bool:
  return all(a < b for a, b in zip(xs, xs[1:], strict=False))


_HEX40, _HEX64 = re.compile(r"[0-9a-f]{40}"), re.compile(r"[0-9a-f]{64}")
_DATE = re.compile(r"[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}[+-][0-9]{2}:[0-9]{2}")  # git log --format=%cI


def _problem(f: _File) -> str:
  """Why the build can't use this file ('' when it can)."""
  if not (_HEX40.fullmatch(f.commit) and all(_HEX64.fullmatch(h) for h in (f.hash, f.rows_hash, *f.earlier))):
    return "the downloaded database's commit or hashes are not hex"
  if not _DATE.fullmatch(f.date):
    return "the downloaded database's date is not a commit date"
  datetime.fromisoformat(f.date)  # raises on a day or time that doesn't exist
  if not f.rows:
    return "the downloaded database has no rows"
  if (f.format, f.bounds) != (FORMAT, len(M.PANDA_BOUNDS)):
    return f"the downloaded database is for format {f.format} with {f.bounds} bounds, not {FORMAT} with {len(M.PANDA_BOUNDS)}"
  if BUILT_IN_DATABASE.hash not in f.earlier:
    return NOT_NEWER
  return rows_problem(f.rows, f.limit_status_on_0x417, f.superseded)


def read_database(path) -> Database:
  """The database a car start uses: the file at path when it is usable, else the build's own, with the reason the
  file was not used. No path: the build's own. The file is used whole or not at all."""
  if not path:
    return BUILT_IN_DATABASE
  try:
    if (size := os.stat(path).st_size) > MAX_FILE_BYTES:
      raise ValueError(f"{size} bytes, over {MAX_FILE_BYTES}")
    data = json.loads(Path(path).read_text())  # NaN and Infinity parse, and are refused as numbers (_decode)
    f = _decode(_File, data)
    if json_hash(data["rows"]) != f.rows_hash:
      raise ValueError("its rows are not the ones it was written with")
    problem = _problem(f)
  # anything at all (missing, unreadable, not JSON, too deep, a number too large, not the fields and types export
  # writes): car start goes on with the build's own
  except Exception as e:
    return replace(BUILT_IN_DATABASE, reason=f"the downloaded database can't be read: {e!r}")
  if problem:
    return replace(BUILT_IN_DATABASE, reason=problem)
  return Database(f.rows, f.hash, DOWNLOADED, f.commit, f.date, limit_status_on_0x417=f.limit_status_on_0x417,
                  superseded=f.superseded)


def export(out_dir, commit: str, date: str, history: list[str], rows=M.ROWS, limit_status_on_0x417=M.LIMIT_STATUS_ON_0X417,
           superseded=M.SUPERSEDED) -> list[str]:
  """Write one file per bound count from FIRST_BOUND_COUNT to this build's, each with the rows that name a bound it
  has, a SHA-256 beside each, and the history with this database added. Returns that history. A database that is
  already the last one published writes nothing when this format's files are there, and only them when they are not;
  one that fails the checks a build's own rows pass (rows_problem) writes nothing."""
  if problem := rows_problem(rows, limit_status_on_0x417, superseded):
    raise ValueError(problem)
  out = Path(out_dir)
  new = database_hash(rows, limit_status_on_0x417, superseded)
  counts = range(FIRST_BOUND_COUNT, len(M.PANDA_BOUNDS) + 1)
  published = bool(history) and history[-1] == new
  if published and all((out / file_name(count)).exists() for count in counts):
    return history
  earlier = [h for h in history if h != new]
  for count in counts:
    kept = [r for r in rows if r.panda_bound <= count]
    # an entry for a module whose every row is left out goes too (a build with this count would refuse it without its
    # row); one with no row at all stays
    left_out = {s for r in rows for s, _ in r.pairs} - {s for r in kept for s, _ in r.pairs}
    status = [s for s in limit_status_on_0x417 if s not in left_out]
    text = json.dumps({"format": FORMAT, "bounds": count, "commit": commit, "date": date, "hash": new, "earlier": earlier,
                       "rows": rows_json(kept), "rows_hash": json_hash(rows_json(kept)),
                       "limit_status_on_0x417": status, "superseded": superseded}, indent=1, sort_keys=True) + "\n"
    path = out / file_name(count)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.with_name(path.name + ".sha256").write_text(f"{hashlib.sha256(text.encode()).hexdigest()}  {path.name}\n")
  if published:  # another format's files for a database already published: the history stays as it is
    return history
  history = [*history, new]
  (out / HISTORY).write_text(json.dumps(history, indent=1) + "\n")
  return history


def main(argv=None) -> None:
  """CI's export (.github/publish_database.sh, once per main commit), into a checkout of the `database` branch: adds to
  the history.json found there."""
  parser = argparse.ArgumentParser(description="Export BluePilot's database to one JSON file per bound count.")
  parser.add_argument("out", help="the folder to write into: a checkout of the database branch")
  parser.add_argument("--commit", required=True, help="the library commit the rows come from")
  parser.add_argument("--date", required=True, help="that commit's date")
  args = parser.parse_args(argv)
  history_path = Path(args.out) / HISTORY
  history = json.loads(history_path.read_text()) if history_path.exists() else []
  export(args.out, args.commit, args.date, history)


if __name__ == "__main__":
  main()
