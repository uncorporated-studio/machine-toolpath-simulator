import json
import socketserver
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from dsf_stream import CodeStreamClient
from duet_client import DuetClient, DuetError
from engine import Engine
from test_batching import FakeDuet


class StreamPeer(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.settimeout(2)
        self.wfile.write(json.dumps({"id": 7, "version": self.server.version}).encode())
        init = bytearray()
        while not init.endswith(b"}"):
            byte = self.rfile.read(1)
            if not byte:
                return
            init.extend(byte)
        self.server.init = json.loads(init)
        self.wfile.write(b'{"success":true}')
        for line in self.rfile:
            cmd = line.decode().rstrip()
            if cmd.startswith('echo "'):
                marker = json.loads(cmd[5:])
                self.wfile.write(marker[:8].encode())
                self.wfile.write(marker[8:].encode() + b"\n")
            else:
                self.server.commands.append(cmd)
                if self.server.drop_reply:
                    return
                if self.server.reject:
                    self.wfile.write(b"Error: invalid move")
                else:
                    self.server.machine.code(cmd)


class TestPiStream(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = str(Path(directory.name) / "dsf.sock")
        self.server = socketserver.UnixStreamServer(path, StreamPeer)
        self.addCleanup(self.server.server_close)
        self.server.commands = []
        self.server.machine = FakeDuet((410, -700))
        self.server.version = 12
        self.server.reject = self.server.drop_reply = False
        self.server.timeout = 2
        peer = threading.Thread(target=self.server.handle_request, daemon=True)
        peer.start()
        self.addCleanup(peer.join, 3)
        self.engine = Engine("pi-codestream")
        self.addCleanup(self.close_client)
        socket_path = patch.object(CodeStreamClient, "socket_path", path)
        socket_path.start()
        self.addCleanup(socket_path.stop)

        def rest(client, method, endpoint, **kwargs):
            self.assertEqual(client.base, "http://127.0.0.1")
            self.assertEqual(method, "GET")
            if endpoint.startswith("/machine/connect?"):
                return '{"sessionKey":7}'
            self.assertEqual(endpoint, "/machine/model")
            return json.dumps(self.server.machine.model())

        http = patch.object(DuetClient, "_request", autospec=True, side_effect=rest)
        self.http = http.start()
        self.addCleanup(http.stop)

    def close_client(self):
        if self.engine.duet:
            self.engine.duet.close()

    def connect(self):
        self.engine.connect("http://ignored.invalid", "")

    def test_one_connection_for_setup_motion_and_completion(self):
        self.connect()
        client = self.engine.duet
        self.assertEqual(self.server.commands, [])
        self.assertEqual(self.server.init, dict(version=12, mode="CodeStream", channel="SBC", bufferSize=1))
        moves = ["G53 G1 X5 Y-6 F600", "G53 G1 X7 Y-9 F600"]
        client.code("G90", asynchronous=False)
        client.code_batch(moves)
        client.code("M400", asynchronous=False)
        self.assertEqual(self.server.commands, ["G90", *moves, "M400"])
        self.assertTrue(self.engine.state()["connected"])
        self.assertEqual(client.model()["state"]["status"], "idle")
        self.assertEqual(self.http.call_count, 3)

    def test_lost_reply_requires_explicit_reconnect(self):
        self.connect()
        self.server.drop_reply = True
        with self.assertRaisesRegex(DuetError, "closed"):
            self.engine.duet.code_batch(["G1 X5", "G1 X6"])
        self.assertFalse(self.engine.state()["connected"])
        with self.assertRaises(DuetError):
            self.engine.duet.code("G1 X7")
        self.assertEqual(self.http.call_count, 2)
        self.assertEqual(self.server.commands, ["G1 X5"])

    def test_timed_playback_reaches_endpoint_with_verified_caps(self):
        engine = self.engine
        doc = {"fields": ["t", "x", "y"], "paper": {"unit": "mm", "width": 2, "height": 2},
               "frames": [[0, 0, 0], [.01, 1, 1], [.02, 2, 2]]}
        box = dict(x_min=410, x_max=415, y_min=-700, y_max=-695)
        engine.set_path(doc, box, timeline=True)
        machine = self.server.machine
        machine.pos.update(zip(("x", "y"), engine.path[0]))
        machine.acceleration["X"] = 650
        self.connect()
        with tempfile.TemporaryDirectory() as folder, patch("engine.ROOT", Path(folder)):
            engine.start(dict(mode="live", playback_factor=.5, move_to_start=True,
                              path_revision=engine.path_revision, batching=True))
            for worker in engine.workers:
                worker.join(3)
            self.assertFalse(engine.playing)
            self.assertEqual(engine.error, "")
            self.assertIn("reported_endpoint", engine.log_path().read_text())
        self.assertEqual(self.server.commands[:3], ["G21", "G90", "M201 X500"])
        self.assertEqual(self.server.commands[-1], "M400")
        self.assertTrue(any(cmd.endswith(" F10000.00000000") for cmd in self.server.commands))
        self.assertEqual((machine.pos["x"], machine.pos["y"]), tuple(engine.path[-1]))

    def test_code_rejection_observed_before_echo(self):
        self.connect()
        self.server.reject = True
        with self.assertRaisesRegex(DuetError, "invalid move"):
            self.engine.duet.code("G90", asynchronous=False)
        self.assertFalse(self.engine.state()["connected"])

    def test_incompatible_dsf_rejected_before_any_code(self):
        self.server.version = 11
        with self.assertRaisesRegex(DuetError, "version 11"):
            self.connect()
        self.assertFalse(self.engine.state()["connected"])
        self.assertEqual(self.server.commands, [])


class TestBridgeModes(unittest.TestCase):
    def test_http_endpoints(self):
        for mode, endpoint in (("mac-http", "http://remote"), ("pi-http", "http://127.0.0.1")):
            with self.subTest(mode=mode), patch.object(DuetClient, "_request") as http:
                http.side_effect = ['{"sessionKey":7}', '{}', '']
                engine = Engine(mode)
                engine.connect("http://remote", "")
                self.assertEqual(engine.duet.base, endpoint)
                engine.duet.code_batch(["G1 X1", "G1 X2"])
                self.assertEqual(http.call_args.args, ("POST", "/machine/code?async=true"))

    def test_comparable_submission_counts_and_reported_speeds(self):
        for mode in ("mac-http", "pi-http", "pi-codestream"):
            engine = Engine(mode)
            engine.requests_sent = 3
            engine.runlog = Mock()
            engine._log("batch")
            row = engine.runlog.add.call_args.args[0]
            self.assertEqual(row["bridge_mode"], mode)
            self.assertEqual(row["movement_submissions"], 3)
            self.assertEqual(row["http_requests"], 0 if mode == "pi-codestream" else 3)
            self.assertIsNone(row["top_speed_mm_s"])
            engine._log("status", current_move={"requestedSpeed": 80, "topSpeed": 40})
            row = engine.runlog.add.call_args.args[0]
            self.assertEqual((row["requested_speed_mm_s"], row["top_speed_mm_s"]), (80, 40))

    def test_invalid_mode_fails_before_connect(self):
        with self.assertRaisesRegex(ValueError, "PLOTTER_BRIDGE_MODE"):
            Engine("pi")
