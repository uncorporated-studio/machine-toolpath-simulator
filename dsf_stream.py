"""Persistent Pi-local DSF CodeStream for commands, with REST model polling."""
import json
import socket
import threading
import time
import uuid

from duet_client import DuetClient, DuetError


class CodeStreamClient(DuetClient):
    socket_path = "/run/dsf/dcs.sock"
    protocol_version = 12
    timeout = 5.0
    max_reply = 65536

    def __init__(self, base_url, password=""):
        super().__init__(base_url, password)
        self.stream = None
        self.pending = bytearray()
        self.command_lock = threading.Lock()

    @property
    def connected(self):
        return self.stream is not None and super().connected

    def close(self):
        if self.stream is not None:
            self.stream.close()
            self.stream = None
        self.pending.clear()
        super().close()

    def _receive(self, deadline, size=4096):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise DuetError("DSF CodeStream reply timed out")
        self.stream.settimeout(remaining)
        chunk = self.stream.recv(size)
        if not chunk:
            raise DuetError("DSF closed the code stream")
        self.pending.extend(chunk)
        if len(self.pending) > self.max_reply:
            raise DuetError("DSF CodeStream reply too large")

    def _handshake_reply(self):
        # DSF sends two short JSON objects without length or newline framing.
        # Leave any bytes following the handshake in the socket.
        deadline = time.monotonic() + self.timeout
        while True:
            self._receive(deadline, size=1)
            if not self.pending.endswith(b"}"):
                continue
            try:
                obj = json.loads(self.pending)
            except ValueError:
                continue  # Nested objects can end before the outer one.
            self.pending.clear()
            if not isinstance(obj, dict):
                raise DuetError("Invalid DSF handshake")
            if obj.get("success") is False or obj.get("errorType"):
                raise DuetError(f"DSF rejected connection: {obj.get('errorMessage', obj)}")
            return obj

    def connect(self):
        self.close()
        try:
            model = super().connect()
            self.stream = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            self.stream.settimeout(self.timeout)
            self.stream.connect(self.socket_path)
            version = self._handshake_reply().get("version")
            if type(version) is not int or version < self.protocol_version:
                raise DuetError(f"DSF advertised IPC version {version}, need {self.protocol_version}")
            init = dict(mode="CodeStream", version=self.protocol_version, channel="SBC", bufferSize=1)
            self.stream.sendall(json.dumps(init).encode())
            ack = self._handshake_reply()
            if ack.get("success") is not True or ack.get("result") is not None:
                raise DuetError(f"DSF did not accept CodeStream mode: {ack}")
            self._exchange("")  # Verify the reply path with a motion-free echo.
            return model
        except OSError as exc:
            self.close()
            raise DuetError(f"Cannot connect to DSF CodeStream at {self.socket_path}: {exc}") from exc
        except Exception:
            self.close()
            raise

    def _exchange(self, payload):
        # Empty G-code replies have no reliable delimiter. A unique echo after
        # the batch marks its end. One DSF code slot keeps replies in order.
        marker = "sim_" + uuid.uuid4().hex
        lines = [payload] if payload else []
        lines.append(f'echo "{marker}"')
        self.stream.settimeout(self.timeout)
        self.stream.sendall(("\n".join(lines) + "\n").encode())
        token = marker.encode()
        deadline = time.monotonic() + self.timeout
        while token not in self.pending:
            self._receive(deadline)
        end = self.pending.index(token)
        reply = self.pending[:end].decode(errors="replace")
        del self.pending[:end + len(token)]
        if "error:" in reply.lower() or '"success":false' in reply.replace(" ", "").lower() or '"errorType"' in reply:
            raise DuetError(f"DSF rejected G-code: {reply.strip()}")
        return reply

    def _post_code(self, query, payload):
        with self.command_lock:
            if not self.connected:
                raise DuetError("Reconnect the DSF code stream before sending")
            try:
                # Even asynchronous moves need a submission acknowledgement.
                # The engine uses M400 explicitly when physical completion matters.
                return self._exchange(payload)
            except (DuetError, OSError) as exc:
                self.close()
                raise DuetError(f"DSF code stream stopped: {exc}. Check the machine before reconnecting.") from exc
