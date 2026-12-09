"""Verify batching and fallback without connecting to physical hardware."""
import time
import unittest
from unittest.mock import patch
from engine import Engine, CONFIG
from duet_client import DuetClient, DuetError


class FakeDuet:
    connected = True

    def __init__(self, start):
        self.pos = {"x": start[0], "y": start[1], "z": -15.0}
        self.base = 'http://fake-duet'
        self.acceleration = {"X":200, "Y":200, "Z":100}
        self.http_posts = []
        self.fail_batch = False

    def model(self):
        axes = [dict(letter=l, homed=True, acceleration=self.acceleration[l], min=limits[0], max=limits[1],
                     machinePosition=self.pos[l.lower()])
                for l, limits in CONFIG["hard_limits_mm"].items()]
        return {"state": {"status": "idle"}, "move": {"axes": axes, "speedFactor": 1}}

    def code(self, code, asynchronous=True):
        self.http_posts.append([code])
        self._move(code)

    def code_batch(self, commands, asynchronous=True):
        if self.fail_batch:
            raise DuetError('Cannot reach Duet: timed out')
        self.http_posts.append(list(commands))
        for command in commands: self._move(command)

    def _move(self, code):
        if code.startswith("M201 "):
            for word in code.split()[1:]:
                self.acceleration[word[0]] = float(word[1:])
        if code.startswith("G53 G1"):
            for part in code.split():
                if part.startswith('X'): self.pos['x'] = float(part[1:])
                if part.startswith('Y'): self.pos['y'] = float(part[1:])


def live_engine(batching=False, rate=15, sim_speed=40):
    e = Engine()
    box = dict(x_min=410, x_max=510, y_min=-700, y_max=-600)
    e.set_path([[0,0], [100,0]], box)
    fake = FakeDuet(e.path[0])
    e.duet = fake
    e.start({"mode":"live", "sample_hz":rate, "sim_speed":sim_speed,
             "feed_mm_min":1800, "batching":batching})
    return e, fake

class TestBatching(unittest.TestCase):
    def test_off_preserves_one_command_per_request(self):
        e, fake = live_engine(batching=False)
        try:
            time.sleep(.48)
            self.assertGreater(e.requests_sent, 2)
            self.assertEqual(e.requests_sent, e.commands_sent)
            self.assertTrue(all(len(post)==1 for post in fake.http_posts))
            self.assertFalse(e.state()['batching'])
        finally: e.stop()

    def test_on_sends_multiline_batches_preserving_order(self):
        e, fake = live_engine(batching=True)
        try:
            time.sleep(.80)
            s = e.state()
            self.assertTrue(s['batching'])
            self.assertGreater(s['commands_sent'], s['requests_sent'])
            self.assertTrue(any(len(post)>=2 for post in fake.http_posts))
            self.assertTrue(all(len(post)<=3 for post in fake.http_posts))
            self.assertGreaterEqual(sum(map(len,fake.http_posts))-2, s['commands_sent'])
            coordinates=[]
            for post in fake.http_posts:
                for code in post:
                    if code in ('G21', 'G90'):
                        continue
                    self.assertTrue(code.startswith('G53 G1 X'))
                    self.assertNotIn(' Z', code)
                    coordinates.append(float(code.split(' X')[1].split()[0]))
            self.assertEqual(coordinates,sorted(coordinates))
            self.assertEqual(e.state()['error'],'')
        finally: e.stop()

    def test_batch_timeout_not_retried(self):
        e = Engine()
        box = dict(x_min=410, x_max=510, y_min=-700, y_max=-600)
        e.set_path([[0,0], [100,0]], box)
        fake=FakeDuet(e.path[0]); fake.fail_batch=True; e.duet=fake
        e.start({"mode":"live", "sample_hz":15,"sim_speed":40,"feed_mm_min":1800,"batching":True})
        try:
            time.sleep(.3)
            self.assertIn('timed out',e.state()['error'])
            self.assertEqual(e.state()['commands_sent'],0)
            self.assertFalse(any(cmd.startswith("G53 G1") for post in fake.http_posts for cmd in post))
        finally:e.stop()

    def test_reject_non_boolean_batch_mode(self):
        e=Engine()
        with self.assertRaisesRegex(ValueError,'Batching must'):
            e.start({'batching':'on'})

    def test_multiline_http_payload(self):
        client = DuetClient('http://fake-duet')
        client.session_key=1234
        with patch.object(client,'_retry_expired_session',return_value='') as sender:
            client.code_batch(['G53 G1 X1 Y2 F1000','G53 G1 X3 Y4 F1000'])
            sender.assert_called_once_with('POST','/machine/code?async=true',
                body='G53 G1 X1 Y2 F1000\nG53 G1 X3 Y4 F1000',timeout=5.0)
            with self.assertRaises(DuetError):
                client.code_batch(['G1 X1\nM112'])
            self.assertEqual(sender.call_count,1)

if __name__=='__main__': unittest.main()
