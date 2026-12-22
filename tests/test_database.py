"""The published database (core/database.py): exported from core/module_tables.py, read back at car start only when
it is whole, for this build and newer than it."""
import dataclasses
import hashlib
import json
import tempfile
import unittest
from pathlib import Path

from ..core import database, module_tables as M

COMMIT, DATE = "0123456789abcdef0123456789abcdef01234567", "2026-12-22T12:00:00Z"
EARLIER = "a" * 64  # a database published before this build's


def export(out: Path, history=(EARLIER,), rows=M.ROWS, bounds=M.PANDA_BOUNDS):
  return database.export(out, COMMIT, DATE, list(history), rows, bounds)


class TestExport(unittest.TestCase):
  def setUp(self):
    self.out = Path(tempfile.mkdtemp())

  def test_a_file_reads_back_to_the_rows_it_was_built_from(self):
    export(self.out)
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

  def test_an_unchanged_database_publishes_nothing(self):
    history = ["1" * 64, database.database_hash(M.ROWS)]
    self.assertEqual(export(self.out, history), history)
    self.assertEqual(list(self.out.iterdir()), [])

  def test_the_hash_is_of_every_number_of_every_row(self):
    """Hashed from the rows themselves when the library loads: any change to a row changes it, the same rows give the
    same hash."""
    self.assertEqual(database.BUILT_IN_DATABASE.hash, database.database_hash(M.ROWS))
    self.assertRegex(database.BUILT_IN_DATABASE.hash, r"^[0-9a-f]{64}$")
    self.assertEqual(database.database_hash(tuple(M.ROWS)), database.database_hash(list(M.ROWS)))
    preview = dataclasses.replace(M.ROWS[0].preview, k2=(0.197, *M.ROWS[0].preview.k2[1:]))
    for changed in (dataclasses.replace(M.ROWS[0], preview=preview), dataclasses.replace(M.ROWS[0], basis="other")):
      self.assertNotEqual(database.database_hash((changed, *M.ROWS[1:])), database.BUILT_IN_DATABASE.hash)
    self.assertNotEqual(database.database_hash(M.ROWS[:-1]), database.BUILT_IN_DATABASE.hash)


if __name__ == "__main__":
  unittest.main()
