import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from state_io import write_snapshot


class SnapshotTests(unittest.TestCase):
    def test_locked_destination_preserves_snapshot_and_recovers(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'state.json'
            self.assertTrue(write_snapshot(path,{'timestamp':1}))
            with patch('state_io.os.replace',side_effect=PermissionError('WinError 5')):
                self.assertFalse(write_snapshot(path,{'timestamp':2}))
            self.assertEqual(json.loads(path.read_text()),{'timestamp':1})
            self.assertEqual(list(Path(folder).glob('*.tmp')),[])
            self.assertTrue(write_snapshot(path,{'timestamp':3}))
            self.assertEqual(json.loads(path.read_text()),{'timestamp':3})

    def test_missing_folder_does_not_kill_producer(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertFalse(write_snapshot(Path(folder)/'missing'/'state.json',{}))


if __name__=='__main__':
    unittest.main()
