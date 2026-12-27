"""A small HTTP and WebSocket server on asyncio, with the standard library only (the project has no WebSocket package):
the remote gateway (remote.py) serves its one page and its one WebSocket with it.

What it does: GET requests to a handler, the WebSocket handshake and framing of RFC 6455 version 13 (text, binary, ping,
pong, close; messages in fragments; client frames must be masked), optional TLS from an ssl.SSLContext. Limits: a
request's header 8 kB within 5 s, a WebSocket message max_message bytes in MAX_PIECES frames, MAX_CONNECTIONS open
connections. Left out on purpose: extensions (no compression: the pictures are JPEG), subprotocols, HTTP keep-alive,
request bodies, HTTP/2.
A client that breaks the protocol is closed with the code the RFC gives for it.
"""
import asyncio
import base64
import hashlib
import os
import struct

GUID = b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"          # RFC 6455, section 1.3
TEXT, BINARY, CLOSE, PING, PONG = 1, 2, 8, 9, 10
MAX_HEADER, HEADER_S, MAX_CONNECTIONS = 8192, 5.0, 64   # our choices
MAX_PIECES = 64                                         # frames of one message (they may be empty)
REASONS = {200: "OK", 400: "Bad Request", 403: "Forbidden", 404: "Not Found", 405: "Method Not Allowed",
           426: "Upgrade Required", 431: "Request Header Fields Too Large", 503: "Service Unavailable"}


class Closed(Exception):
    """The WebSocket is closed (by either side, or the connection dropped)."""

    def __init__(self, code=1006):
        super().__init__(f"closed ({code})")
        self.code = code


class ProtocolError(Exception):
    def __init__(self, code, why):
        super().__init__(why)
        self.code = code


def accept_key(key):
    return base64.b64encode(hashlib.sha1(key.encode("ascii") + GUID).digest()).decode()


def frame(opcode, payload=b"", fin=True, mask=None):
    """One frame's bytes; mask: 4 bytes (a client's frames), None: a server's."""
    n = len(payload)
    bit = 0x80 if mask is not None else 0
    head = bytes([(0x80 if fin else 0) | opcode])
    if n < 126:
        head += bytes([bit | n])
    elif n < 65536:
        head += struct.pack("!BH", bit | 126, n)
    else:
        head += struct.pack("!BQ", bit | 127, n)
    return head + payload if mask is None else head + mask + unmask(payload, mask)


def unmask(data, mask):
    """XOR with the repeated 4-byte mask (its own inverse)."""
    n = len(data)
    if not n:
        return b""
    key = (mask * (n // 4 + 1))[:n]
    return (int.from_bytes(data, "little") ^ int.from_bytes(key, "little")).to_bytes(n, "little")


async def read_frame(reader, limit, masked=True):
    """(fin, opcode, payload) of the next frame. masked: whether the other side has to mask (a client has to)."""
    b0, b1 = await reader.readexactly(2)
    fin, opcode, n = bool(b0 & 0x80), b0 & 0x0F, b1 & 0x7F
    if b0 & 0x70:
        raise ProtocolError(1002, "reserved bits set")
    if opcode not in (0, TEXT, BINARY, CLOSE, PING, PONG):
        raise ProtocolError(1002, f"unknown opcode {opcode}")
    if bool(b1 & 0x80) != masked:
        raise ProtocolError(1002, "client frames must be masked" if masked else "server frames must not be masked")
    if opcode >= 8 and (n > 125 or not fin):
        raise ProtocolError(1002, "a control frame is short and in one piece")
    if n == 126:
        n = struct.unpack("!H", await reader.readexactly(2))[0]
    elif n == 127:
        n = struct.unpack("!Q", await reader.readexactly(8))[0]
    if n > limit:                                  # before any of it is read
        raise ProtocolError(1009, "message too big")
    mask = await reader.readexactly(4) if masked else None
    data = await reader.readexactly(n)
    return fin, opcode, unmask(data, mask) if masked else data


class WebSocket:
    """One open WebSocket. recv() -> (is_text, str or bytes), raises Closed; send() text (str) or binary (bytes), from
    one task at a time.
    masked: the other side masks its frames (the server's end); False for a client's end, which masks its own."""

    def __init__(self, reader, writer, max_message=4096, masked=True):
        self.reader, self.writer, self.max_message, self.masked = reader, writer, max_message, masked
        self.closed = False
        self.close_code = None

    def _write(self, opcode, payload):
        if self.closed or self.writer.transport.is_closing():
            raise Closed(self.close_code or 1006)
        self.writer.write(frame(opcode, payload, mask=None if self.masked else os.urandom(4)))

    async def send(self, message):
        data = message.encode() if isinstance(message, str) else message
        self._write(TEXT if isinstance(message, str) else BINARY, data)
        try:
            await self.writer.drain()
        except (OSError, RuntimeError):
            self.closed = True
            raise Closed() from None

    @property
    def buffered(self):
        """Bytes given to send() that the system has not taken yet."""
        try:
            return self.writer.transport.get_write_buffer_size()
        except (AttributeError, RuntimeError):
            return 0

    async def recv(self):
        parts, kind, size = [], None, 0
        while True:
            if self.closed:
                raise Closed(self.close_code or 1006)
            try:
                fin, opcode, data = await read_frame(self.reader, self.max_message - size, self.masked)
                if opcode == PING:
                    if self.buffered < MAX_HEADER:         # somebody who pings and never reads gets no more answers
                        self._write(PONG, data)
                    continue
                if opcode == PONG:
                    continue
                if opcode == CLOSE:
                    code = struct.unpack("!H", data[:2])[0] if len(data) >= 2 else 1005
                    await self.close(1000)
                    raise Closed(code)
                if (opcode == 0) == (kind is None):
                    raise ProtocolError(1002, "a continuation without a start, or a start inside a message")
                kind = opcode or kind
                parts.append(data)
                size += len(data)
                if len(parts) > MAX_PIECES:
                    raise ProtocolError(1008, "message in too many pieces")
                if fin:
                    data = b"".join(parts)
                    if kind == BINARY:
                        return False, data
                    try:
                        return True, data.decode("utf-8")
                    except UnicodeDecodeError:
                        raise ProtocolError(1007, "text that is not UTF-8") from None
            except ProtocolError as e:
                await self.close(e.code, str(e))
                raise Closed(e.code) from None
            except (OSError, asyncio.IncompleteReadError):
                self.closed = True
                raise Closed(1006) from None

    async def close(self, code=1000, reason=""):
        if self.closed:
            return
        try:
            self._write(CLOSE, struct.pack("!H", code) + reason.encode()[:120])
        except (OSError, RuntimeError, Closed):
            pass
        self.closed, self.close_code = True, code
        self.writer.close()                        # once what is written is out; at the latest in 2 s
        asyncio.get_running_loop().call_later(2.0, self.writer.transport.abort)


class Request:
    def __init__(self, method, path, headers, peer):
        self.method, self.path, self.headers, self.peer = method, path, headers, peer


def parse_request(data, peer=""):
    """A request's head. Raises ValueError when it is none, or repeats a header that decides who may connect."""
    lines = data.decode("latin-1").split("\r\n")
    method, target, version = lines[0].split(" ")
    if not version.startswith("HTTP/1."):
        raise ValueError("not HTTP/1")
    headers = {}
    for line in lines[1:]:
        if not line:
            break
        name, sep, value = line.partition(":")
        name = name.lower()
        if not sep or name != name.strip():
            raise ValueError("bad header")
        if name in headers and name in ("host", "origin", "upgrade", "sec-websocket-key"):
            raise ValueError("header given twice")
        headers[name] = value.strip()
    return Request(method, target.split("?", 1)[0].split("#", 1)[0], headers, peer)


class Server:
    """allow(request) -> bool for every request; page(request) -> (status, content type, bytes, extra headers) for a
    GET; on_socket(websocket, request) runs for each WebSocket at ws_path until it returns."""

    def __init__(self, page, on_socket, allow=lambda req: True, ws_path="/ws", max_message=4096, log=print):
        self.page, self.on_socket, self.allow, self.ws_path = page, on_socket, allow, ws_path
        self.max_message, self.log = max_message, log
        self.open = 0
        self.server = None

    async def start(self, host, port, ssl=None):
        self.server = await asyncio.start_server(self._client, host, port, ssl=ssl, limit=MAX_HEADER)
        self.port = self.server.sockets[0].getsockname()[1]
        return self.port

    async def stop(self):
        if self.server is not None:
            self.server.close()

    async def _client(self, reader, writer):
        if self.open >= MAX_CONNECTIONS:
            writer.close()
            return
        self.open += 1
        try:
            await self._serve(reader, writer)
        except (OSError, Closed, asyncio.IncompleteReadError, asyncio.TimeoutError):
            pass
        finally:
            self.open -= 1
            writer.close()

    async def _reply(self, writer, status, ctype="text/plain", body=None, extra=()):
        body = REASONS[status].encode() if body is None else body
        head = [f"HTTP/1.1 {status} {REASONS[status]}", f"Content-Type: {ctype}; charset=utf-8",
                f"Content-Length: {len(body)}", "Connection: close", "Cache-Control: no-store",
                "X-Content-Type-Options: nosniff", *(f"{k}: {v}" for k, v in extra)]
        writer.write("\r\n".join(head).encode("latin-1") + b"\r\n\r\n" + body)
        await asyncio.wait_for(writer.drain(), HEADER_S)

    async def _serve(self, reader, writer):
        try:
            head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), HEADER_S)
        except asyncio.LimitOverrunError:
            return await self._reply(writer, 431)
        peer = (writer.get_extra_info("peername") or ("",))[0]
        try:
            req = parse_request(head, peer)
        except ValueError:
            return await self._reply(writer, 400)
        if not self.allow(req):
            return await self._reply(writer, 403)
        if req.method != "GET":
            return await self._reply(writer, 405)
        if req.path != self.ws_path:
            return await self._reply(writer, *self.page(req))
        h = req.headers
        if h.get("upgrade", "").lower() != "websocket" or "upgrade" not in h.get("connection", "").lower() \
                or h.get("sec-websocket-version") != "13":
            return await self._reply(writer, 426, extra=[("Upgrade", "websocket"), ("Sec-WebSocket-Version", "13")])
        key = h.get("sec-websocket-key", "")
        try:
            good = len(base64.b64decode(key, validate=True)) == 16
        except ValueError:
            good = False
        if not good:
            return await self._reply(writer, 400)
        writer.write((f"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                      f"Sec-WebSocket-Accept: {accept_key(key)}\r\n\r\n").encode())
        ws = WebSocket(reader, writer, self.max_message)
        try:
            await self.on_socket(ws, req)
        finally:
            await ws.close()


async def connect(host, port, path="/ws", origin=None, headers=(), max_message=1 << 24, ssl=None):
    """A client's end, for tests and checks. Returns the WebSocket; OSError with the status line when refused."""
    reader, writer = await asyncio.open_connection(host, port, ssl=ssl, limit=1 << 20)
    key = base64.b64encode(os.urandom(16)).decode()
    lines = [f"GET {path} HTTP/1.1", f"Host: {host}:{port}", "Upgrade: websocket", "Connection: Upgrade",
             f"Sec-WebSocket-Key: {key}", "Sec-WebSocket-Version: 13"]
    if origin:
        lines.append(f"Origin: {origin}")
    lines += [f"{k}: {v}" for k, v in headers]
    writer.write("\r\n".join(lines).encode() + b"\r\n\r\n")
    head = (await reader.readuntil(b"\r\n\r\n")).decode("latin-1")
    if " 101 " not in head.split("\r\n")[0] or accept_key(key) not in head:
        writer.close()
        raise OSError(head.split("\r\n")[0])
    return WebSocket(reader, writer, max_message, masked=False)
