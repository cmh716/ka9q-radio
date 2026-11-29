#!/usr/bin/env python3
"""Tests for fcc-uls: small made-up ULS files (the FCC's layout) loaded, and
the lookups. Run: python3 contrib/fcc-uls-test.py"""
# SPDX-License-Identifier: GPL-3.0-or-later
import contextlib
import importlib.util
import io
import sqlite3
import sys
import tempfile
import unittest
import zipfile
from importlib.machinery import SourceFileLoader
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
loader = SourceFileLoader('fcc_uls', str(HERE / 'fcc-uls'))
spec = importlib.util.spec_from_loader('fcc_uls', loader)
uls = importlib.util.module_from_spec(spec)
loader.exec_module(uls)


def rec(kind, values, width):
    p = [''] * width
    p[0] = kind
    for i, v in values.items():
        p[i] = str(v)
    return '|'.join(p)


def zip_of(path, files):
    with zipfile.ZipFile(path, 'w') as z:
        for name, lines in files.items():
            z.writestr(name, ''.join(x + '\r\n' for x in lines))


def lo(usi, call, loc, state, city, lat, lon, kind='F'):
    (ld, lm), (od, om) = divmod(abs(lat) * 60, 60)[::-1], divmod(abs(lon) * 60, 60)[::-1]
    return rec('LO', {1: usi, 4: call, 6: kind, 8: loc, 12: city, 14: state,
                      19: int(abs(lat)), 20: round((abs(lat) % 1) * 60, 4), 21: 0, 22: 'N' if lat >= 0 else 'S',
                      23: int(abs(lon)), 24: round((abs(lon) % 1) * 60, 4), 25: 0, 26: 'W' if lon < 0 else 'E'}, 51)


LAND = {
    'HD.dat': [rec('HD', {1: 1, 4: 'WQAB123', 5: 'A', 6: 'IG', 8: '01/01/2030'}, 59),
               rec('HD', {1: 2, 4: 'KZZ900', 5: 'A', 6: 'PW', 8: '01/01/2031'}, 59),
               rec('HD', {1: 3, 4: 'WQOH999', 5: 'A', 6: 'IG', 8: '01/01/2030'}, 59),
               rec('HD', {1: 4, 4: 'WQEXP01', 5: 'E', 6: 'IG', 8: '01/01/2020'}, 59)],
    'LO.dat': [lo(1, 'WQAB123', 1, 'NY', 'NEARBY', 43.0, -78.0),
               lo(2, 'KZZ900', 1, 'PA', 'FARTHER', 42.0, -79.0),
               lo(2, 'KZZ900', 2, 'OH', 'ELSEWHERE', 41.0, -81.0),
               lo(3, 'WQOH999', 1, 'OH', 'OHIO', 41.0, -81.0),
               lo(4, 'WQEXP01', 1, 'NY', 'GONE', 43.0, -78.0)],
    'FR.dat': [rec('FR', {1: 1, 4: 'WQAB123', 6: 1, 7: 1, 8: 'FB2', 10: '452.10000000', 15: '50.000'}, 30),
               rec('FR', {1: 1, 4: 'WQAB123', 6: 1, 7: 1, 8: 'FB2', 10: '1500.00000000'}, 30),
               rec('FR', {1: 2, 4: 'KZZ900', 6: 1, 7: 1, 8: 'FB', 10: '452.10000000'}, 30),
               rec('FR', {1: 2, 4: 'KZZ900', 6: 2, 7: 1, 8: 'FB', 10: '460.50000000'}, 30),
               rec('FR', {1: 3, 4: 'WQOH999', 6: 1, 7: 1, 8: 'FB', 10: '452.10000000'}, 30),
               rec('FR', {1: 4, 4: 'WQEXP01', 6: 1, 7: 1, 8: 'FB', 10: '452.10000000'}, 30)],
    'EM.dat': [rec('EM', {1: 1, 4: 'WQAB123', 5: 1, 6: 1, 7: '452.10000000', 9: '11K2F3E'}, 16),
               rec('EM', {1: 1, 4: 'WQAB123', 5: 1, 6: 1, 7: '452.10000000', 9: '7K60FXE'}, 16)],
    'EN.dat': [rec('EN', {1: 1, 4: 'WQAB123', 5: 'L', 7: 'Acme Trucking', 12: '5551234', 16: 'NEARBY', 17: 'NY'}, 30),
               rec('EN', {1: 1, 4: 'WQAB123', 5: 'CL', 7: 'A Contact', 16: 'X', 17: 'NY'}, 30),
               rec('EN', {1: 2, 4: 'KZZ900', 5: 'L', 7: 'County Roads', 16: 'FARTHER', 17: 'PA'}, 30)],
}
AMATEUR = {
    'HD.dat': [rec('HD', {1: 10, 4: 'W2ABC', 5: 'A', 6: 'HA', 8: '01/01/2032'}, 59),
               rec('HD', {1: 11, 4: 'K9OLD', 5: 'C', 6: 'HA', 8: '01/01/2010'}, 59)],
    'EN.dat': [rec('EN', {1: 10, 4: 'W2ABC', 5: 'L', 7: 'A Ham', 16: 'TOWN', 17: 'NY'}, 30),
               rec('EN', {1: 11, 4: 'K9OLD', 5: 'L', 7: 'Old Ham', 16: 'TOWN', 17: 'NY'}, 30)],
}


class Uls(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        d = Path(self.tmp.name)
        zip_of(d / 'land.zip', LAND)
        zip_of(d / 'amat.zip', AMATEUR)
        self.db = sqlite3.connect(':memory:')
        self.db.executescript(uls.SCHEMA)
        with zipfile.ZipFile(d / 'land.zip') as z:
            self.counts = uls.load_land_mobile(self.db, z, {'NY', 'PA'}, (30, 960))
        with zipfile.ZipFile(d / 'amat.zip') as z:
            self.hams = uls.load_amateur(self.db, z)
        self.db.row_factory = sqlite3.Row
        self.home = (43.0, -78.0)

    def tearDown(self):
        self.tmp.cleanup()

    def test_kept(self):
        calls = {r['call'] for r in self.db.execute('SELECT call FROM license')}
        # Ohio's and the expired left out; the active amateur kept
        self.assertEqual(calls, {'WQAB123', 'KZZ900', 'W2ABC'})
        self.assertEqual(self.counts, (2, 3))  # (1500 MHz out of the band)
        self.assertEqual(self.hams, 1)

    def test_emission_and_site(self):
        f = self.db.execute("SELECT * FROM freq WHERE usi = 1").fetchone()
        self.assertEqual(f['emission'], '11K2F3E 7K60FXE')
        self.assertEqual((f['class'], f['watts']), ('FB2', 50.0))
        s = self.db.execute('SELECT * FROM site WHERE usi = 1').fetchone()
        self.assertAlmostEqual(s['lat'], 43.0, 3)
        self.assertAlmostEqual(s['lon'], -78.0, 3)
        # A kept license's site in another state is kept too
        self.assertEqual(self.db.execute('SELECT count(*) FROM site WHERE usi = 2').fetchone()[0], 2)

    def test_licensee_only(self):
        # The licensee's entity, not its contact; no phone kept
        lic = self.db.execute("SELECT * FROM license WHERE call = 'WQAB123'").fetchone()
        self.assertEqual(lic['name'], 'Acme Trucking')
        self.assertNotIn('5551234', ' '.join(str(x) for x in lic))

    def test_nearest_first(self):
        found, unplaced = uls.licensed_on(self.db, 452.1, 0.0025, self.home)
        self.assertEqual([l['call'] for _, l in found], ['WQAB123', 'KZZ900'])
        self.assertLess(found[0][0], 1)
        self.assertGreater(found[1][0], 100)
        found, unplaced = uls.licensed_on(self.db, 452.1, 0.0025, self.home, 50)
        self.assertEqual(([l['call'] for _, l in found], unplaced), (['WQAB123'], 0))

    def test_no_coordinates_not_within(self):
        # A license whose sites have no coordinates isn't "within 50 km": counted apart
        self.db.execute("UPDATE site SET lat = NULL, lon = NULL WHERE usi = 1")
        found, unplaced = uls.licensed_on(self.db, 452.1, 0.0025, self.home, 50)
        self.assertEqual((found, unplaced), ([], 1))
        found, unplaced = uls.licensed_on(self.db, 452.1, 0.0025, self.home)
        self.assertEqual(([l['call'] for _, l in found], unplaced), (['KZZ900', 'WQAB123'], 0))

    def test_two_sites_same_city(self):
        self.db.execute("INSERT INTO site VALUES(1, 2, 'F', '', 'NEARBY', '', 'NY', 43.1, -78.1, NULL)")
        self.db.execute("INSERT INTO freq VALUES(1, 2, 1, 452.1, 'FB2', 50, NULL, NULL, '11K2F3E 7K60FXE')")
        lic = self.db.execute("SELECT * FROM license WHERE call = 'WQAB123'").fetchone()
        self.assertEqual(len(uls.describe(self.db, lic, self.home, 452.1)), 3)

    def test_incomplete_download(self):
        d = Path(self.tmp.name)
        zip_of(d / 'bad.zip', {k: v for k, v in LAND.items() if k != 'FR.dat'})
        with zipfile.ZipFile(d / 'bad.zip') as z, self.assertRaises(SystemExit):
            uls.check_members(z, 'l_LMpriv', 'land')
        with zipfile.ZipFile(d / 'amat.zip') as z:
            uls.check_members(z, 'l_amat', 'personal')

    def test_describe(self):
        lic = self.db.execute("SELECT * FROM license WHERE call = 'KZZ900'").fetchone()
        lines = uls.describe(self.db, lic, self.home)
        self.assertIn('County Roads', lines[0])
        self.assertEqual(len(lines), 3)
        self.assertIn('460.50000', lines[2])
        self.assertIn('OH', lines[2])
        self.assertEqual(len(uls.describe(self.db, lic, self.home, 452.1)), 2)

    def test_records_with_newline_in_a_field(self):
        d = Path(self.tmp.name)
        zip_of(d / 'n.zip', {'EN.dat': ['EN|1|||A|L||Name\nwith a break|x', 'EN|2|||B|L||Next|y']})
        with zipfile.ZipFile(d / 'n.zip') as z:
            got = list(uls.records(z, 'EN.dat'))
        self.assertEqual([p[1] for p in got], ['1', '2'])
        self.assertEqual(got[0][7], 'Name\nwith a break')

    def test_heard(self):
        d = Path(self.tmp.name)
        tones = d / 'tones.csv'
        tones.write_text('frequency_mhz,transmissions,first,last,commonest,heard,ids\n'
                         '452.10000,5,a,b,"voice","voice x5","WQAB123 x2"\n'
                         '460.50000,3,a,b,"DMR","DMR x3","KZZ900 x1; W2ABC x1; N0NE x1"\n'
                         '452.10000,1,a,b,"none","none x1",""\n'
                         '1500.00000,1,a,b,"none","none x1","WQAB123 x1"\n'
                         '452.20000,1,a,b,"none","none x1","KZZ900 x1"\n')
        db = d / 'uls.db'
        disk = sqlite3.connect(db)
        self.db.execute("INSERT INTO meta VALUES('band', '30-960')")
        self.db.commit()
        self.db.backup(disk)
        disk.close()
        s = {'database': db, 'home': self.home, 'tones': tones}
        args = type('A', (), {'tones': None, 'ids_only': False, 'km': 80, 'limit': 3})()
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            uls.cmd_heard(s, args)
        text = out.getvalue()
        self.assertIn('ID WQAB123 x2 (licensed here): WQAB123  Acme Trucking', text)
        self.assertIn('ID KZZ900 x1 (licensed here)', text)
        self.assertIn("ID WQAB123 x1 (outside the database's band: not known)", text)
        self.assertIn('ID KZZ900 x1 (NOT licensed on this frequency)', text)
        self.assertIn('ID W2ABC x1: W2ABC  A Ham', text)
        self.assertIn('ID N0NE x1: not in the database', text)
        self.assertIn('licensed: WQAB123  Acme Trucking', text)  # no ID: who's licensed, within 80 km
        self.assertNotIn('licensed: KZZ900', text)
        args.ids_only = True
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            uls.cmd_heard(s, args)
        self.assertNotIn('licensed:', out.getvalue())


if __name__ == '__main__':
    unittest.main()
