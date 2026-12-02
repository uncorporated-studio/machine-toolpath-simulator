"""Offline file must contain exactly the same motion commands as the live sampler."""
import unittest
from engine import Engine, playback_packets, gcode_move

class TestOfflineExport(unittest.TestCase):
    def setUp(self):
        self.e = Engine()
        self.e.set_path([[0,0],[100,0],[100,30],[130,30]],self.e.box)

    def test_same_sampled_points_as_live_schedule(self):
        rate, speed, feed = 15., 40., 3600.
        text = self.e.export_gcode({"sample_hz":rate,"sim_speed":speed,"feed_mm_min":feed})
        cmds = [l for l in text.splitlines() if l.startswith("G53 G1")]
        expected=[gcode_move(xy, feed) for _,_,xy in playback_packets(self.e.path,self.e.lengths,rate,speed)]
        self.assertEqual(cmds,expected)
        self.assertEqual(cmds[0],gcode_move(self.e.path[0],feed))
        self.assertEqual(cmds[-1],gcode_move(self.e.path[-1],feed))
        self.assertFalse(any(' Z' in line or ' A' in line for line in cmds))
        self.assertIn('G21\nG90\n',text)

    def test_configured_limits_are_respected(self):
        with self.assertRaisesRegex(ValueError,'outside permitted'):
            self.e.export_gcode({"sample_hz":15,"sim_speed":20,"feed_mm_min":10001})
        with self.assertRaisesRegex(ValueError,'outside permitted'):
            self.e.export_gcode({"sample_hz":0,"sim_speed":20,"feed_mm_min":1800})

    def test_no_connection_required_and_no_live_state_change(self):
        before=self.e.state()
        text=self.e.export_gcode({"sample_hz":15,"sim_speed":40,"feed_mm_min":1800})
        self.assertIn('G53 G1',text)
        self.assertEqual(self.e.state()['mode'],before['mode'])
        self.assertFalse(self.e.state()['playing'])
        self.assertEqual(self.e.state()['commands_sent'],0)

    def test_export_refuses_while_simulation_running(self):
        self.e.start({"mode":"simulation","sample_hz":15,"sim_speed":20,"feed_mm_min":1800})
        try:
            with self.assertRaisesRegex(ValueError,'Stop playback'):
                self.e.export_gcode({"sample_hz":15,"sim_speed":20,"feed_mm_min":1800})
        finally:
            self.e.stop()

if __name__=='__main__':
    unittest.main()
