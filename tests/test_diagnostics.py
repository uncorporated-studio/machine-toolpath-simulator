import csv
import tempfile
import unittest
from pathlib import Path
from telemetry import RunLog
from engine import Engine, CONFIG

class TestLog(unittest.TestCase):
    def test_csv_events_and_close(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = RunLog(tmp)
            log.add({'event': 'command', 'event_ms': 12.3, 'speed_factor': 1.0})
            log.close()
            with log.path.open(newline='') as f:
                data = list(csv.DictReader(f))
            self.assertEqual(data[0]['event'], 'command')
            self.assertEqual(data[0]['speed_factor'], '1.0')

    def test_initial_state_has_diagnostic_fields(self):
        e = Engine()
        state = e.state()
        self.assertIsNone(state['last_send_ms'])
        self.assertIsNone(state['speed_override_percent'])
        self.assertFalse(state['log_available'])

if __name__ == '__main__':
    unittest.main()
