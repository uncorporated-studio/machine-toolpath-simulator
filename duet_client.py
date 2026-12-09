"""Read-only machine status plus explicitly enabled DSF /machine/code commands.

No firmware configuration files are changed by this client.
"""
import json
import urllib.error
import urllib.parse
import urllib.request


class DuetError(Exception):
    pass


class DuetClient:
    def __init__(self, base_url, password=""):
        url = urllib.parse.urlsplit(base_url.strip().rstrip("/"))
        if url.scheme not in ("http", "https") or not url.hostname:
            raise DuetError("Enter a complete Duet Web Control URL (e.g. http://192.168.2.2)")
        if url.username or url.password or url.query or url.fragment:
            raise DuetError("Use a plain URL without a username, query string or fragment")
        self.base = urllib.parse.urlunsplit((url.scheme, url.netloc, "", "", ""))
        self.password = password
        self.session_key = None

    @property
    def connected(self):
        return self.session_key is not None

    def close(self):
        self.session_key = None

    def _request(self, method, path, body=None, timeout=4.0, key=True):
        headers = {"Accept": "application/json"}
        if key and self.session_key is not None:
            headers["X-Session-Key"] = str(self.session_key)
        data = None if body is None else body.encode("utf-8")
        if data is not None:
            headers["Content-Type"] = "text/plain; charset=utf-8"
        request = urllib.request.Request(self.base + path, data=data, method=method, headers=headers)
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                return response.read().decode("utf-8", errors="replace")
        except urllib.error.HTTPError as exc:
            raise DuetError(f"Duet HTTP {exc.code}: {exc.reason} on {method} {path.split('?', 1)[0]}") from exc
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            raise DuetError(f"Cannot reach Duet: {exc}") from exc

    def connect(self):
        query = urllib.parse.urlencode({"password": self.password})
        reply = json.loads(self._request("GET", f"/machine/connect?{query}", key=False))
        key = reply.get("sessionKey")
        if key is None:
            raise DuetError("The server did not return a DSF session key. Is this Duet running SBC mode?")
        self.session_key = key
        return self.model()

    def _retry_expired_session(self, method, path, body=None, timeout=4.0):
        try:
            return self._request(method, path, body=body, timeout=timeout)
        except DuetError as exc:
            if not any(f"HTTP {status}" in str(exc) for status in (401, 403)):
                raise
            # DSF sessions can expire while a user is inspecting the UI.
            query = urllib.parse.urlencode({"password": self.password})
            reply = json.loads(self._request("GET", f"/machine/connect?{query}", key=False))
            self.session_key = reply["sessionKey"]
            return self._request(method, path, body=body, timeout=timeout)

    def model(self):
        if self.session_key is None:
            raise DuetError("Not connected to DSF")
        return json.loads(self._retry_expired_session("GET", "/machine/model"))

    def code(self, code, asynchronous=True):
        if self.session_key is None:
            raise DuetError("Not connected")
        if "\n" in code or "\r" in code:
            raise DuetError("Send one G-code command per request")
        query = "true" if asynchronous else "false"
        return self._post_code(query, code)

    def code_batch(self, commands, asynchronous=True):
        """Submit multiple G-code lines in one DSF REST request.

        HTTP success means accepted/scheduled, not physically executed.
        A timeout is ambiguous; never retry an unknown-outcome POST.
        """
        if self.session_key is None:
            raise DuetError("Not connected")
        if not isinstance(commands, (list, tuple)) or not 1 <= len(commands) <= 10:
            raise DuetError("A batch must contain 1–10 G-code commands")
        for command in commands:
            if not isinstance(command, str) or not command.strip() or "\n" in command or "\r" in command:
                raise DuetError("Each batch item must be one G-code command")
        query = "true" if asynchronous else "false"
        return self._post_code(query, "\n".join(commands))

    def _post_code(self, query, payload):
        reply = self._retry_expired_session("POST", f"/machine/code?async={query}", body=payload, timeout=5.0)
        if any(line.lstrip().lower().startswith("error:") for line in reply.splitlines()):
            raise DuetError(f"Duet rejected G-code: {reply.strip()}")
        return reply


def axes_from_model(model):
    axes = model.get("move", {}).get("axes", [])
    return {axis.get("letter", "").upper(): axis for axis in axes}


def machine_position(model):
    axes = axes_from_model(model)
    result = {}
    for name in ("X", "Y", "Z"):
        axis = axes.get(name, {})
        result[name.lower()] = axis.get("machinePosition")
    return result
