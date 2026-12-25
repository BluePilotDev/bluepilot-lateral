"""The published database (core/database.py): exported from core/module_tables.py, read back at car start only when
it is whole, for this build and newer than it."""
import dataclasses
import hashlib
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

from ...can import CANPacker
from ...car import structs
from ...car.ford import fordcan
from ...car.ford.values import CAR
from ..core import database, module_tables as M, strategy
from ..hosts.sunnypilot.lateral import BluePilotLateral
from ..hosts.sunnypilot.safety_param import DATABASE_PARAM, init_ford_lateral_sp
from .harness import CLASSIC, DBC, F150_2021, FIRMWARE, UNKNOWN, car_params, firmware_bits

COMMIT, DATE = "0123456789abcdef0123456789abcdef01234567", "2026-12-22T12:00:00+00:00"  # as git log --format=%cI writes
EARLIER = "a" * 64  # a database published before this build's


def export(out: Path, history=(EARLIER,), rows=M.ROWS, bounds=M.PANDA_BOUNDS, limit_status_on_0x417=M.LIMIT_STATUS_ON_0X417):
  with mock.patch.object(M, "PANDA_BOUNDS", bounds):  # a later table, with more bounds
    return database.export(out, COMMIT, DATE, list(history), rows, limit_status_on_0x417)


class TestExport(unittest.TestCase):
  def setUp(self):
    self.out = Path(tempfile.mkdtemp())

  def test_a_file_reads_back_to_the_rows_it_was_built_from(self):
    export(self.out)
    # read by a build whose own database was published before (EARLIER): the file is newer than it
    with mock.patch.object(database, "BUILT_IN_DATABASE", dataclasses.replace(database.BUILT_IN_DATABASE, hash=EARLIER)):
      db = database.read_database(self.out / database.file_name())
    self.assertEqual(db.reason, "")
    self.assertEqual(db.rows, M.ROWS)
    self.assertEqual((db.source, db.commit, db.date), (database.DOWNLOADED, COMMIT, DATE))

  def test_one_file_per_bound_count_each_with_the_rows_that_build_can_bound(self):
    """From the first count that reads a file to the table's own: a row on a newer bound is left out of the older
    files; every file names the same database and every one published before it, with its SHA-256 beside it."""
    row17 = dataclasses.replace(M.ROWS[0], vehicle="on bound 17", pairs=(("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA"),), panda_bound=17)
    rows, bounds = (*M.ROWS, row17), (*M.PANDA_BOUNDS, (1, 1), (1, 1))
    history = export(self.out, ("1" * 64, "2" * 64), rows, bounds)
    new = database.database_hash(rows)
    self.assertEqual(history, ["1" * 64, "2" * 64, new])
    self.assertEqual(json.loads((self.out / "history.json").read_text()), history)
    self.assertEqual(sorted(p.name for p in (self.out / "v1").iterdir()),
                     ["16.json", "16.json.sha256", "17.json", "17.json.sha256", "18.json", "18.json.sha256"])
    for count in (16, 17, 18):
      path = self.out / f"v1/{count}.json"
      data = json.loads(path.read_text())
      self.assertEqual((data["format"], data["bounds"], data["commit"], data["date"], data["hash"], data["earlier"]),
                       (1, count, COMMIT, DATE, new, ["1" * 64, "2" * 64]))
      self.assertEqual("on bound 17" in [r["vehicle"] for r in data["rows"]], count >= 17)
      self.assertEqual(len(data["rows"]), len(M.ROWS) + (count >= 17))
      self.assertEqual((self.out / f"v1/{count}.json.sha256").read_text(), f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {count}.json\n")

  def test_an_older_builds_file_with_fewer_rows_is_used_by_that_build(self):
    """Each file's rows_hash is of its own rows: the 16-bound file of a 17-bound table reads back on a 16-bound build."""
    row17 = dataclasses.replace(M.ROWS[0], vehicle="on bound 17", pairs=(("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA"),), panda_bound=17)
    export(self.out, ("1" * 64,), (*M.ROWS, row17), (*M.PANDA_BOUNDS, (1, 1)))
    with mock.patch.object(database, "BUILT_IN_DATABASE", dataclasses.replace(database.BUILT_IN_DATABASE, hash="1" * 64)):
      db = database.read_database(self.out / "v1/16.json")
    self.assertEqual((db.source, db.reason, db.rows), (database.DOWNLOADED, "", M.ROWS))

  def test_a_database_published_before_and_back_again_is_published(self):
    """main went A, B, back to A: A is published again, newer than B, and its file never lists its own hash as earlier
    (a build on A still uses its own, the same rows)."""
    a, b = database.database_hash(M.ROWS), "2" * 64
    self.assertEqual(export(self.out, (a, b)), [a, b, a])
    self.assertEqual(json.loads((self.out / database.file_name()).read_text())["earlier"], [b])

  def test_a_later_main_with_a_new_module_on_0x417_loads_on_this_build(self):
    """The usual change: a module new to the table, with its row on a bound this build has and its strategy on the
    0x417 list. This build takes the file, the module's 0x417 entry with it."""
    new = dataclasses.replace(M.ROWS[0], vehicle="new", pairs=(("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA"),))
    export(self.out, ("1" * 64,), (*M.ROWS, new), limit_status_on_0x417=(*M.LIMIT_STATUS_ON_0X417, "ZZ9Z-14D003-AA"))
    with mock.patch.object(database, "BUILT_IN_DATABASE", dataclasses.replace(database.BUILT_IN_DATABASE, hash="1" * 64)):
      db = database.read_database(self.out / "v1/16.json")
    self.assertEqual((db.source, db.limit_status_on_0x417), (database.DOWNLOADED, (*M.LIMIT_STATUS_ON_0X417, "ZZ9Z-14D003-AA")))

  def test_an_older_builds_file_leaves_out_the_0x417_entries_of_modules_it_leaves_out(self):
    """A module on a bound the older build lacks is out of its file, and so is its 0x417 entry, which that build would
    refuse without the row; the 16-bound build takes the file."""
    row17 = dataclasses.replace(M.ROWS[0], vehicle="on bound 17", pairs=(("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA"),), panda_bound=17)
    export(self.out, ("1" * 64,), (*M.ROWS, row17), (*M.PANDA_BOUNDS, (1, 1)), (*M.LIMIT_STATUS_ON_0X417, "ZZ9Z-14D003-AA"))
    self.assertEqual(json.loads((self.out / "v1/16.json").read_text())["limit_status_on_0x417"], list(M.LIMIT_STATUS_ON_0X417))
    self.assertEqual(json.loads((self.out / "v1/17.json").read_text())["limit_status_on_0x417"], [*M.LIMIT_STATUS_ON_0X417, "ZZ9Z-14D003-AA"])
    with mock.patch.object(database, "BUILT_IN_DATABASE", dataclasses.replace(database.BUILT_IN_DATABASE, hash="1" * 64)):
      self.assertEqual(database.read_database(self.out / "v1/16.json").source, database.DOWNLOADED)

  def test_a_0x417_entry_with_no_row_stays_in_every_file(self):
    """An entry for a module with no row at all is not left out with a filtered row: a build that has it keeps it."""
    status = (*M.LIMIT_STATUS_ON_0X417, "ZZ9X-14D003-AA")
    row17 = dataclasses.replace(M.ROWS[0], vehicle="on bound 17", pairs=(("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA"),), panda_bound=17)
    with mock.patch.object(M, "LIMIT_STATUS_ON_0X417", status):  # this build's list has it too
      export(self.out, ("1" * 64,), (*M.ROWS, row17), (*M.PANDA_BOUNDS, (1, 1)), status)
      with mock.patch.object(database, "BUILT_IN_DATABASE", dataclasses.replace(database.BUILT_IN_DATABASE, hash="1" * 64)):
        db = database.read_database(self.out / "v1/16.json")
    self.assertEqual((db.source, db.limit_status_on_0x417), (database.DOWNLOADED, status))

  def test_an_unchanged_database_publishes_nothing(self):
    history = export(self.out, ("1" * 64,))
    files = {p: p.read_bytes() for p in self.out.rglob("*") if p.is_file()}
    with mock.patch.object(Path, "write_text") as write:
      self.assertEqual(export(self.out, history), history)
    write.assert_not_called()
    self.assertEqual({p: p.read_bytes() for p in self.out.rglob("*") if p.is_file()}, files)

  def test_a_new_format_writes_its_files_for_a_database_already_published(self):
    """The database is the last published, but under another format: this format's files are written, the history
    left as it is (the database is not a new one)."""
    history = ["1" * 64, database.database_hash(M.ROWS)]
    self.assertEqual(export(self.out, history), history)
    data = json.loads((self.out / database.file_name()).read_text())
    self.assertEqual((data["hash"], data["earlier"]), (history[-1], ["1" * 64]))
    self.assertFalse((self.out / "history.json").exists())  # unchanged: never rewritten

  def test_the_command_line_adds_to_the_history_in_its_folder(self):
    (self.out / "history.json").write_text(json.dumps(["1" * 64]))
    database.main([str(self.out), "--commit", COMMIT, "--date", DATE])
    self.assertEqual(json.loads((self.out / "history.json").read_text()), ["1" * 64, database.BUILT_IN_DATABASE.hash])
    self.assertEqual(json.loads((self.out / database.file_name()).read_text())["earlier"], ["1" * 64])
    database.main([str(self.out), "--commit", COMMIT, "--date", DATE])  # again: unchanged, nothing added
    self.assertEqual(len(json.loads((self.out / "history.json").read_text())), 2)

  def test_a_row_the_panda_tables_disagree_with_is_never_published(self):
    bad = dataclasses.replace(M.ROWS[0], panda_limit=2)
    with self.assertRaises(ValueError):
      export(self.out, rows=(*M.ROWS, bad))
    self.assertEqual(list(self.out.iterdir()), [])

  def test_the_format_names_the_fields(self):
    """A file holds every field of every row: a change to ModuleRow's fields, or its tables', is a new format, or
    builds reading this one would refuse every file published after it (bump FORMAT and pin the new fields here)."""
    names = {t.__name__: tuple(f.name for f in dataclasses.fields(t)) for t in (M.ModuleRow, M.ModulePreview, M.ModuleLimit, M.Source)}
    self.assertEqual((database.FORMAT, names), (1, {
      "ModuleRow": ("vehicle", "pairs", "level", "note", "preview", "limit", "t_start", "evidence", "basis", "path_angle",
                    "path_angle_run", "panda_curve", "ramp_type", "lent", "panda_limit", "panda_bound", "at_once"),
      "ModulePreview": ("sources", "t_max", "t_min", "t_per_curvature", "t_precision", "t_rise", "t_fall", "speeds_kph", "d_low",
                        "d_high", "k2_distances", "k2", "curvature_rate", "path_angle_rate"),
      "ModuleLimit": ("sources", "speeds_kph", "lat_accel"),
      "Source": ("strategy", "data_file", "sha256"),
    }))

  def test_the_hash_is_of_every_number_of_every_row(self):
    """Hashed from the rows themselves when the library loads: any change to a row changes it, the same rows give the
    same hash."""
    self.assertEqual(database.BUILT_IN_DATABASE.hash, database.database_hash(M.ROWS))
    self.assertRegex(database.BUILT_IN_DATABASE.hash, r"^[0-9a-f]{64}$")
    self.assertEqual(database.database_hash(tuple(M.ROWS)), database.database_hash(list(M.ROWS)))
    preview = dataclasses.replace(M.PREVIEW_F150_2021, k2=(0.197, *M.PREVIEW_F150_2021.k2[1:]))  # the first row's
    for changed in (dataclasses.replace(M.ROWS[0], preview=preview), dataclasses.replace(M.ROWS[0], basis="other")):
      self.assertNotEqual(database.database_hash((changed, *M.ROWS[1:])), database.BUILT_IN_DATABASE.hash)
    # the side tables are the database's too
    self.assertNotEqual(database.database_hash(M.ROWS, limit_status_on_0x417=M.LIMIT_STATUS_ON_0X417[1:]), database.BUILT_IN_DATABASE.hash)
    self.assertNotEqual(database.database_hash(M.ROWS, superseded=M.SUPERSEDED[1:]), database.BUILT_IN_DATABASE.hash)
    # the 0x417 list's order is part of it: the export writes it in the table's order, so the same table hashes the same
    self.assertNotEqual(database.database_hash(M.ROWS, limit_status_on_0x417=M.LIMIT_STATUS_ON_0X417[::-1]), database.BUILT_IN_DATABASE.hash)
    self.assertNotEqual(database.database_hash(M.ROWS[:-1]), database.BUILT_IN_DATABASE.hash)


ROW17 = dataclasses.replace(M.ROWS[0], vehicle="new", pairs=(("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA"),))  # a new row on bound 1


def file_data(rows=(*M.ROWS, ROW17), **header) -> dict:
  """A file as export writes it for this build, newer than the build, with these rows; header: fields changed."""
  data = {"format": database.FORMAT, "bounds": len(M.PANDA_BOUNDS), "commit": COMMIT, "date": DATE, "hash": "b" * 64,
          "earlier": [EARLIER, database.BUILT_IN_DATABASE.hash], "rows": database.rows_json(rows),
          "rows_hash": database.json_hash(database.rows_json(rows)),
          "limit_status_on_0x417": list(M.LIMIT_STATUS_ON_0X417), "superseded": [list(t) for t in M.SUPERSEDED]}
  return data | header


class TestRead(unittest.TestCase):
  """A file is used whole or not at all: anything wrong with it and the car start uses the build's own rows."""
  def setUp(self):
    self.path = Path(tempfile.mkdtemp()) / "16.json"

  def read(self, data, rehash=True):
    """rehash: give a file whose rows a test changed the hash of its changed rows, so only the change is tested."""
    if rehash and isinstance(data, dict) and "rows_hash" in data and isinstance(data.get("rows"), list):
      data = data | {"rows_hash": database.json_hash(data["rows"])}
    self.path.write_text(data if isinstance(data, str) else json.dumps(data))
    return database.read_database(self.path)

  def assertRefused(self, data, reason=None, rehash=True):
    db = self.read(data, rehash)
    self.assertEqual((db.rows, db.hash, db.source, db.commit, db.date),
                     (M.ROWS, database.BUILT_IN_DATABASE.hash, database.BUILT_IN, "", ""))
    self.assertTrue(db.reason)
    if reason is not None:
      self.assertEqual(db.reason, reason)
    return db.reason

  def test_a_usable_file_replaces_the_built_in_rows_entirely(self):
    db = self.read(file_data(rows=(ROW17,)))
    self.assertEqual((db.rows, db.hash, db.source, db.commit, db.date, db.reason), ((ROW17,), "b" * 64, database.DOWNLOADED, COMMIT, DATE, ""))

  def test_no_file_is_the_built_in_database(self):
    self.assertIs(database.read_database(None), database.BUILT_IN_DATABASE)
    self.assertIs(database.read_database(""), database.BUILT_IN_DATABASE)
    db = database.read_database(self.path)  # a path with no file there
    self.assertEqual((db.rows, db.source), (M.ROWS, database.BUILT_IN))
    self.assertTrue(db.reason)

  def test_a_file_over_the_size_cap_is_refused_before_it_is_read(self):
    data = json.dumps(file_data())
    self.assertLess(len(data), database.MAX_FILE_BYTES // 10)  # today's file, with room to grow
    with mock.patch.object(database, "MAX_FILE_BYTES", len(data) - 1), mock.patch.object(Path, "read_text") as read_text:
      self.assertTrue("bytes" in self.assertRefused(data))
    read_text.assert_not_called()
    with mock.patch.object(database, "MAX_FILE_BYTES", len(data)):
      self.assertEqual(self.read(data).source, database.DOWNLOADED)

  def test_a_file_that_does_not_parse_is_refused(self):
    for text in ("", "{", "[]", "null", '"rows"', b"\xff".decode("latin-1")):
      with self.subTest(text=text):
        self.assertRefused(text)
    self.assertRefused("[" * 100000)  # nested deeper than the parser goes

  def test_a_number_no_float_holds_is_refused(self):
    """In a number no range check bounds (T per curvature), written into the file's text with its rows hash right."""
    data = file_data(rows=(dataclasses.replace(ROW17, preview=dataclasses.replace(M.PREVIEW_F150_2021, t_per_curvature=12345.5)),))
    text = json.dumps(data)
    for token in ("NaN", "Infinity", "-Infinity", "1e999", "1" * 400):
      with self.subTest(token=token):
        changed = text.replace("12345.5", token)
        self.assertRefused(changed.replace(data["rows_hash"], database.json_hash(json.loads(changed)["rows"])))
    self.assertEqual(self.read(text).source, database.DOWNLOADED)

  def test_a_file_whose_rows_are_not_the_ones_it_was_written_with_is_refused(self):
    """rows_hash is of the file's own rows: a row list cut short or edited after the export is refused."""
    data = file_data()
    for rows in (data["rows"][:-1], [data["rows"][0] | {"vehicle": "edited"}, *data["rows"][1:]]):
      db = self.read(data | {"rows": rows}, rehash=False)
      self.assertEqual((db.source, bool(db.reason)), (database.BUILT_IN, True))
      self.assertEqual(self.read(data | {"rows": rows}).source, database.DOWNLOADED)  # with its own hash: used

  def test_a_missing_or_unknown_field_is_refused(self):
    data = file_data()
    for key in data:
      with self.subTest(missing=key):
        self.assertRefused({k: v for k, v in data.items() if k != key})
    self.assertRefused(data | {"extra": 1})
    for change in ({"extra": 1}, {"preview": {**data["rows"][0]["preview"], "extra": 1}}):
      with self.subTest(row=change):
        self.assertRefused(data | {"rows": [data["rows"][0] | change, *data["rows"][1:]]})
    row = dict(data["rows"][0])
    del row["at_once"]
    self.assertRefused(data | {"rows": [row, *data["rows"][1:]]})

  def test_a_field_of_the_wrong_type_is_refused(self):
    data = file_data()
    first = data["rows"][0]
    for change in ({"panda_bound": True}, {"panda_bound": 1.0}, {"preview": {**first["preview"], "t_per_curvature": True}},
                   {"panda_bound": "1"}, {"path_angle": 1}, {"t_start": "2.0"}, {"pairs": [["ZZ9Y-14D003-AA", "ZZ9Y-14D007-AA", "x"]]},
                   {"vehicle": None}, {"pairs": [["ML3V-14D003-BD"]]}, {"pairs": "ML3V"}, {"limit": [1.0]},
                   {"preview": {**first["preview"], "k2": 0.1}}, {"preview": {**first["preview"], "t_max": None}}):
      with self.subTest(change=change):
        self.assertRefused(data | {"rows": [first | change, *data["rows"][1:]]})
    for change in ({"format": "1"}, {"bounds": 16.0}, {"earlier": database.BUILT_IN_DATABASE.hash}, {"commit": 1}, {"rows": {}}):
      with self.subTest(change=change):
        self.assertRefused(data | change)

  def test_a_file_with_no_rows_is_refused(self):
    self.assertRefused(file_data(rows=()))

  def test_the_commit_date_and_hashes_are_what_export_writes(self):
    """A host shows and logs them: a 40-digit hex commit, an ISO date, 64-digit hex hashes."""
    for change in ({"commit": "c"}, {"commit": COMMIT[:-1]}, {"commit": COMMIT.upper()}, {"commit": "g" + COMMIT[1:]},
                   {"commit": COMMIT + "\n"}, {"date": "not a date"}, {"date": ""}, {"hash": ""}, {"hash": "B" * 64},
                   {"earlier": [EARLIER, database.BUILT_IN_DATABASE.hash, "x"]}):
      with self.subTest(change=change):
        self.assertRefused(file_data(**change))
    with self.subTest(change="rows_hash"):
      self.assertRefused(file_data() | {"rows_hash": "z" * 64}, rehash=False)
    for date in ("2026-12-22T12:00:00+00:00", "2026-12-22T07:00:00-05:00"):  # git log --format=%cI
      self.assertEqual(self.read(file_data(date=date)).date, date)
    for date in ("20261222", "2026-W52-2", "2026-12-22T10", "0001-01-01", "2026-12-22", "2026-12-22T12:00:00Z",
                 "2026-12-22 12:00:00+00:00", "2026-13-22T12:00:00+00:00", "2026-12-22T12:00:00+00:00\n"):
      with self.subTest(date=date):
        self.assertRefused(file_data(date=date))

  def test_a_file_for_another_format_or_bound_count_is_refused(self):
    for change in ({"format": database.FORMAT + 1}, {"format": 0}, {"bounds": len(M.PANDA_BOUNDS) + 1},
                   {"bounds": len(M.PANDA_BOUNDS) - 1}):
      with self.subTest(change=change):
        self.assertRefused(file_data(**change))

  def test_a_file_not_newer_than_the_build_is_refused(self):
    """Newer only when the build's own database is among those published before the file's."""
    self.assertEqual(self.assertRefused(file_data(earlier=[EARLIER])), database.NOT_NEWER)
    self.assertEqual(self.assertRefused(file_data(earlier=[])), database.NOT_NEWER)
    # the build's own database published again (a revert): its own hash is never among its earlier ones
    self.assertEqual(self.assertRefused(file_data(hash=database.BUILT_IN_DATABASE.hash, earlier=[EARLIER])), database.NOT_NEWER)

  def test_a_row_naming_a_bound_the_build_lacks_is_refused(self):
    for bound in (len(M.PANDA_BOUNDS) + 1, 32, -1):
      with self.subTest(bound=bound):
        self.assertRefused(file_data(rows=(*M.ROWS, dataclasses.replace(ROW17, panda_bound=bound))))
    # -3 read as a position would be bound 13: no curve, the 2025 Explorer's limit table
    explorer = dataclasses.replace(ROW17, path_angle=False, path_angle_run="", panda_curve=0, panda_limit=8, limit=M.LIMIT_EXPLORER_2025)
    self.assertEqual(self.read(file_data(rows=(dataclasses.replace(explorer, panda_bound=13),))).source, database.DOWNLOADED)
    self.assertRefused(file_data(rows=(dataclasses.replace(explorer, panda_bound=-3),)))


class TestRowsAgreeWithThePanda(unittest.TestCase):
  """What the panda's compiled tables and the startup bits rest on, checked on every row of a file by the same code
  that checks the build's own rows: a downloaded row can only name what the panda already holds."""
  def setUp(self):
    self.path = Path(tempfile.mkdtemp()) / "16.json"

  def used(self, row) -> bool:
    data = file_data(rows=(*M.ROWS, row))
    self.path.write_text(json.dumps(data))
    return database.read_database(self.path).source == database.DOWNLOADED

  def test_every_built_in_row_agrees(self):
    for r in M.ROWS:
      self.assertEqual(database.row_problem(r), "", r.vehicle)
    self.assertTrue(self.used(ROW17))

  def test_a_row_whose_curve_or_limit_table_is_not_its_bounds_is_refused(self):
    for change in ({"panda_curve": 2}, {"panda_limit": 2}, {"panda_bound": 12}, {"panda_bound": 0}):
      with self.subTest(change=change):
        self.assertFalse(self.used(dataclasses.replace(ROW17, **change)))

  def test_path_angle_needs_a_curve_a_preview_a_start_and_what_was_run(self):
    for change in ({"path_angle": False}, {"preview": None}, {"t_start": None}, {"path_angle_run": ""},
                   {"panda_bound": 4, "panda_curve": 0}):  # bound 4: no curve, the F-150's limit table
      with self.subTest(change=change):
        self.assertFalse(self.used(dataclasses.replace(ROW17, **change)))
    # no path angle, no curve: the F-150's limit table on bound 4
    self.assertTrue(self.used(dataclasses.replace(ROW17, path_angle=False, path_angle_run="", panda_bound=4, panda_curve=0)))

  def test_a_path_angle_rows_preview_is_its_curves_in_every_number_the_panda_holds(self):
    p = M.PREVIEW_F150_2021  # ROW17's
    for change in ({"k2": (0.197, *p.k2[1:])}, {"d_high": (16.0, *p.d_high[1:])}, {"d_low": (14.0, *p.d_low[1:])},
                   {"speeds_kph": (0.0, 16.0, *p.speeds_kph[2:])}, {"k2_distances": (11.0, *p.k2_distances[1:])},
                   {"t_min": 1.3}, {"curvature_rate": 0.004}, {"path_angle_rate": 0.2}):
      with self.subTest(change=change):
        self.assertFalse(self.used(dataclasses.replace(ROW17, preview=dataclasses.replace(p, **change))))
    # what the panda doesn't hold may differ (the Aviator's T per curvature on the Explorer's curve)
    self.assertTrue(self.used(dataclasses.replace(ROW17, preview=dataclasses.replace(p, t_per_curvature=1000.0))))
    # and its T at power-up is never under its curve's
    self.assertFalse(self.used(dataclasses.replace(ROW17, t_start=M.PANDA_CURVES_T_START[0] - 0.1)))
    self.assertTrue(self.used(dataclasses.replace(ROW17, t_start=M.PANDA_CURVES_T_START[0] + 0.1,
                                                  preview=dataclasses.replace(p, t_max=M.PANDA_CURVES_T_START[0] + 0.2))))

  def test_a_rows_limit_is_its_panda_tables(self):
    lim = M.LIMIT_F150_2021  # ROW17's
    for change in ({"limit": dataclasses.replace(lim, lat_accel=(2.9, *lim.lat_accel[1:]))},
                   {"limit": dataclasses.replace(lim, speeds_kph=(0.0, 1.0, *lim.speeds_kph[2:]))},
                   {"limit": None}):
      with self.subTest(change=change):
        self.assertFalse(self.used(dataclasses.replace(ROW17, **change)))
    # bound 5: the Explorer's curve and comma's cap (table 4, no limit of its module's own)
    explorer = next(r for r in M.ROWS if r.panda_bound == 5)
    new = dataclasses.replace(explorer, vehicle="new", pairs=ROW17.pairs)
    self.assertTrue(self.used(new))
    self.assertFalse(self.used(dataclasses.replace(new, limit=M.LIMIT_F150_2021)))

  def test_every_row_names_a_pair_and_no_pair_is_in_two_rows(self):
    """As the built-in rows are (tests/test_strategy.py test_rows_are_consistent): a row with no pair never matches, and a
    pair in two rows matches the first only."""
    self.assertFalse(self.used(dataclasses.replace(ROW17, pairs=())))
    self.assertFalse(self.used(dataclasses.replace(ROW17, pairs=(*ROW17.pairs, M.ROWS[0].pairs[0]))))
    self.assertTrue(database.rows_problem((ROW17, dataclasses.replace(ROW17, vehicle="again"))))
    self.assertEqual(database.rows_problem(M.ROWS), "")

  def test_the_side_tables_name_part_numbers_and_no_row_runs_a_replaced_level(self):
    old = next(s for s, _, _ in M.SUPERSEDED)
    for header in ({"limit_status_on_0x417": ["x"]}, {"superseded": [["x", "", "replaced"]]}, {"superseded": [["ZZ9Z-14D003-AA", ""]]}):
      with self.subTest(header=header):
        self.path.write_text(json.dumps(file_data(rows=(ROW17,), **header)))
        self.assertEqual(database.read_database(self.path).source, database.BUILT_IN)
    self.assertFalse(self.used(dataclasses.replace(ROW17, pairs=((old, "ZZ9Z-14D007-AA"),))))

  def test_the_0x417_list_only_grows_and_only_for_a_module_the_file_brings(self):
    """The list sets a panda bit on every CAN Ford, Database Tuning on or off: a file keeps every entry this build has,
    and adds one only for a module new to this build that the file has a row for."""
    def used(status, rows=(*M.ROWS, ROW17)):
      self.path.write_text(json.dumps(file_data(rows=rows, limit_status_on_0x417=list(status))))
      return database.read_database(self.path).source == database.DOWNLOADED
    own = M.LIMIT_STATUS_ON_0X417
    self.assertFalse(used(["NZ6C-14D003-AL", "PZ11-14D003-EA"]))  # both Explorer programs out, two other cars in
    self.assertFalse(used(own[:1]))  # one left out
    self.assertFalse(used((*own, "NZ6C-14D003-AL")))  # a module this build has a row for
    self.assertFalse(used((*own, "ZZ9Y-14D003-AA")))  # a module the file has no row for
    self.assertTrue(used((*own, "ZZ9Z-14D003-AA")))  # the file's new module (ROW17)
    self.assertTrue(used(own[::-1]))  # the same entries in another order
    self.assertFalse(used((*own, "ZZ9Z-14D003-AA"), rows=M.ROWS))  # without its row

  def test_every_pair_is_two_part_numbers_and_a_wildcard_only_with_a_loan(self):
    """As the built-in rows are: a pair the module could never answer is refused, and a '*' data file, which matches
    every data file of its strategy, only on a row that names the loan (ModuleRow.lent)."""
    for pairs in ((("", ""),), (("x", "y"),), (("ML3V-14D003-BD", "ML34-14D007-edl"),), (("ML3V-14D003-BD ", "ML34-14D007-EDL"),),
                  (("ML3V-14D003-BO", "ML34-14D007-EDL"),), (("ZZ9Z-14D003-AA", "*"),)):
      with self.subTest(pairs=pairs):
        self.assertFalse(self.used(dataclasses.replace(ROW17, pairs=pairs)))
    self.assertTrue(self.used(dataclasses.replace(ROW17, pairs=(("ZZ9Z-14D003-AA", "*"),), lent="the BD row's numbers")))
    # with its own exact pairs beside it in the same row, too
    self.assertTrue(self.used(dataclasses.replace(ROW17, pairs=(("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA"), ("ZZ9Z-14D003-AA", "*")), lent="x")))

  def test_a_wildcards_strategy_is_in_no_other_row(self):
    """A '*' pair matches every data file of its strategy, so another row of that strategy would be caught by whichever
    comes first: a strategy with a '*' pair is in that row only (the built-in rows hold no '*' at all)."""
    wild = dataclasses.replace(ROW17, pairs=(("ML3V-14D003-BD", "*"),), lent="x")
    self.path.write_text(json.dumps(file_data(rows=(wild, *M.ROWS))))
    self.assertEqual(database.read_database(self.path).source, database.BUILT_IN)
    self.path.write_text(json.dumps(file_data(rows=(*M.ROWS, wild))))
    self.assertEqual(database.read_database(self.path).source, database.BUILT_IN)
    self.assertEqual([r.vehicle for r in M.ROWS if any(d == database.ANY_DATA_FILE for _, d in r.pairs)], [])

  def test_the_pair_check_is_linear(self):
    """Many rows checked at once: a pair looked up in a set, not in every pair before it."""
    letters = "ABCDEFGHJKLMNPQRSTUVWXYZ"  # a part number's, no I or O
    suffixes = ("".join(letters[i // 24 ** k % 24] for k in range(4)) for i in range(40000))
    rows = tuple(dataclasses.replace(ROW17, pairs=(("ZZ9Z-14D003-AA", f"ZZ9Z-14D007-{x}"),)) for x in suffixes)
    start = time.monotonic()
    self.assertEqual(database.rows_problem(rows), "")
    self.assertLess(time.monotonic() - start, 1.0)  # about 0.1 s; a scan of every pair before each took 7 s
    self.assertTrue(database.rows_problem((*rows, rows[123])))

  def test_a_row_must_be_a_support_level_and_steered_rows_name_a_limit_table(self):
    for change in ({"level": "Full"}, {"level": ""}, {"ramp_type": 4}, {"ramp_type": -1}):
      with self.subTest(change=change):
        self.assertFalse(self.used(dataclasses.replace(ROW17, **change)))
        self.assertTrue(database.row_problem(dataclasses.replace(ROW17, **change)))  # a reason, not an exception
    off = dataclasses.replace(ROW17, path_angle=False, path_angle_run="", panda_bound=0, panda_curve=0, panda_limit=0)
    for level in ("full", "curvature"):
      self.assertFalse(self.used(dataclasses.replace(off, level=level)))
    for level in ("fallback", "not_supported"):
      self.assertTrue(self.used(dataclasses.replace(off, level=level)))


class TestCarStart(unittest.TestCase):
  """The host hands car init the file's path (hosts/sunnypilot/safety_param.py DATABASE_PARAM); every lookup of that car
  start, the startup bits' and the car controller's, then reads the same database."""
  def setUp(self):
    self.path = Path(tempfile.mkdtemp()) / "16.json"

  def tearDown(self):
    strategy.use_database(None)

  def start(self, module, rows=(*M.ROWS, ROW17), path=True, **header):
    self.path.write_text(json.dumps(file_data(rows, **header)))
    CP, CP_SP = car_params(CAR.FORD_F_150_MK14, module), structs.CarParamsSP()
    init_ford_lateral_sp(CP, CP_SP, FIRMWARE | ({DATABASE_PARAM: str(self.path)} if path else {}))
    lateral = BluePilotLateral(CP, CP_SP, CANPacker(DBC), fordcan.CanBus(CP))
    return CP_SP.safetyParam, lateral, strategy.match_car(CP)

  def test_a_module_only_the_file_has_steers_by_its_row(self):
    bits, lateral, match = self.start(UNKNOWN)
    self.assertEqual(bits, firmware_bits(1))
    self.assertEqual((lateral.match.row.vehicle, lateral.bound, lateral.path_angle), ("new", 1, True))
    self.assertEqual((match.database.source, match.database.commit, match.database.date), (database.DOWNLOADED, COMMIT, DATE))
    self.assertEqual(lateral.match.database, match.database)

  def test_the_file_replaces_the_built_in_rows_for_the_bits_and_the_controller_alike(self):
    bits, lateral, match = self.start(F150_2021, rows=(ROW17,))  # a file without the F-150's row
    self.assertEqual((bits, lateral.match.row, lateral.active), (CLASSIC, None, False))
    self.assertEqual(match.database.source, database.DOWNLOADED)

  def test_a_refused_file_or_none_is_the_built_in_database(self):
    for case in ({"earlier": [EARLIER]}, {"format": 0}, {"path": False}):
      with self.subTest(case=case):
        bits, lateral, match = self.start(UNKNOWN, **case)
        self.assertEqual((bits, lateral.match.row, match.database.source), (CLASSIC, None, database.BUILT_IN))
        self.assertEqual(bool(match.database.reason), case != {"path": False})
        bits, lateral, match = self.start(F150_2021, **case)
        self.assertEqual((bits, lateral.match.row.vehicle, lateral.bound), (firmware_bits(1), "F-150 2021-23", 1))

  def test_a_table_that_can_not_be_built_is_the_built_in_database(self):
    """Car start never fails on a file: if building the table from rows the check passed raises, the build's own."""
    real = strategy._row

    def row(r):
      if r.vehicle == "new":
        raise ZeroDivisionError("a row that can't be built")
      return real(r)
    with mock.patch.object(strategy, "_row", row):
      bits, lateral, match = self.start(UNKNOWN)
    self.assertEqual((bits, lateral.match.row, match.database.source), (CLASSIC, None, database.BUILT_IN))
    self.assertTrue("can't be built" in match.database.reason)
    self.assertEqual(self.start(F150_2021)[0], firmware_bits(1))

  def test_the_side_tables_are_the_car_starts_database_too(self):
    """Which modules send their status on 0x417, and which levels Ford replaced, are keyed by strategy like the rows: a
    downloaded database carries both, and every reader of that car start reads its own."""
    new, old = UNKNOWN[0], next(s for s, _, _ in M.SUPERSEDED)
    explorer = car_params(CAR.FORD_EXPLORER_MK6, ("ZZ9Z-14D003-AA", "ZZ9Z-14D007-AA"))
    self.assertFalse(strategy.status_on_0x417(explorer.carFw))
    match = self.start(UNKNOWN, limit_status_on_0x417=[*M.LIMIT_STATUS_ON_0X417, new], superseded=[["ZZ9Y-14D003-AA", "", "replaced"]])[2]
    self.assertEqual(match.database.source, database.DOWNLOADED)
    self.assertTrue(strategy.status_on_0x417(explorer.carFw))
    self.assertTrue(strategy.limit_status_on_0x417(explorer))
    self.assertEqual(strategy.match_strategy(strategy.PscmIdentity("ZZ9Y-14D003-AA", "ZZ9Z-14D007-AB")).reason, "replaced")
    self.assertEqual(strategy.match_strategy(strategy.PscmIdentity(old, "RL34-14D007-ECD")).reason, strategy.UNKNOWN_STRATEGY)
    self.start(UNKNOWN, path=False)  # the next car start, without the file: the build's own again
    self.assertFalse(strategy.status_on_0x417(explorer.carFw))
    self.assertEqual(strategy.match_strategy(strategy.PscmIdentity(old, "RL34-14D007-ECD")).reason, strategy.OLDER_SOFTWARE)

  def test_each_car_start_reads_again(self):
    self.start(UNKNOWN)
    bits, lateral, match = self.start(UNKNOWN, path=False)
    self.assertEqual((bits, lateral.match.row, match.database), (CLASSIC, None, database.BUILT_IN_DATABASE))


class TestRowRanges(unittest.TestCase):
  """The numbers the controller steers by that the panda doesn't hold, in the ranges every built-in row is in
  (tests/test_strategy.py test_rows_are_consistent reads the same check)."""
  def setUp(self):
    self.path = Path(tempfile.mkdtemp()) / "16.json"

  used = TestRowsAgreeWithThePanda.used

  def test_path_angle_only_on_a_full_row(self):
    self.assertFalse(self.used(dataclasses.replace(ROW17, level="curvature")))  # path angle only on a full row

  def test_a_limit_has_a_value_at_each_of_its_speeds_in_order(self):
    lim = M.LIMIT_F150_2021
    off = dataclasses.replace(ROW17, level="fallback", path_angle=False, path_angle_run="", panda_bound=0, panda_curve=0, panda_limit=0)
    self.assertTrue(self.used(off))
    for limit in (dataclasses.replace(lim, lat_accel=lim.lat_accel[:-1]), dataclasses.replace(lim, speeds_kph=(15.0, 0.0, *lim.speeds_kph[2:])),
                  dataclasses.replace(lim, speeds_kph=(0.0, 0.0, *lim.speeds_kph[2:]))):  # two values at one speed
      with self.subTest(limit=limit):
        self.assertFalse(self.used(dataclasses.replace(off, limit=limit)))

  def test_a_fallback_row_sends_the_fallbacks_ramp_type(self):
    off = dataclasses.replace(ROW17, level="fallback", path_angle=False, path_angle_run="", panda_bound=0, panda_curve=0, panda_limit=0)
    self.assertTrue(self.used(dataclasses.replace(off, ramp_type=strategy.FALLBACK_RAMP_TYPE)))
    self.assertFalse(self.used(dataclasses.replace(off, ramp_type=3)))
    self.assertTrue(self.used(dataclasses.replace(off, level="not_supported", ramp_type=3)))


if __name__ == "__main__":
  unittest.main()
