import json
import unittest
from unittest.mock import patch
from duet_client import DuetClient, DuetError


class TestExpiredSessions(unittest.TestCase):
    def test_401_reconnects_and_retries_model(self):
        client = DuetClient('http://sofia-plotter.local')
        client.session_key = 111
        seen = []

        def simulate_request(method, path, body=None, timeout=4.0, key=True):
            seen.append((method, path))
            if path == '/machine/model' and len(seen) == 1:
                raise DuetError('Duet HTTP 401: Unauthorized on GET /machine/model')
            if path.startswith('/machine/connect'):
                return json.dumps({'sessionKey': 222})
            if path == '/machine/model':
                return json.dumps({'state': {'status': 'idle'}})
            raise AssertionError(path)

        with patch.object(client, '_request', side_effect=simulate_request):
            result = client.model()
        self.assertEqual(result['state']['status'], 'idle')
        self.assertEqual(client.session_key, 222)
        self.assertEqual([x[1].split('?')[0] for x in seen], ['/machine/model', '/machine/connect', '/machine/model'])

    def test_unrelated_error_not_retried(self):
        client = DuetClient('http://sofia-plotter.local')
        client.session_key = 111
        with patch.object(client, '_request', side_effect=DuetError('Duet HTTP 500: Server Error')) as req:
            with self.assertRaises(DuetError):
                client.model()
            self.assertEqual(req.call_count, 1)
