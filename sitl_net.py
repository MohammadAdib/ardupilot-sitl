"""How sitl_gui.py and sitl_video.py fetch their map tiles: HTTPS over connections that are kept open, and that
don't wait on an address that doesn't answer. Standard library only.

Why not urllib as it comes: it makes a new connection for every tile, and Python makes a connection by trying
the server's addresses one after another, each for the whole timeout. Where the network hands out IPv6 addresses
that lead nowhere (not rare), every new connection then waits on each of the server's IPv6 addresses in turn
before it tries the IPv4 one that works: over a minute for one tile, and a map that stays empty.
"""

import http.client
import itertools
import socket
import ssl
import sys
import time

PATIENCE = 3.0        # seconds one address gets to answer
FORGET = 300.0        # seconds an address family that didn't answer is tried last
_context = None       # made by the first request, for all of them
_failed = {}          # address family -> when it last didn't answer (it is the route that is down, not one server)


def connect(address, timeout=10.0, source_address=None):
    """A TCP connection to (host, port), as socket.create_connection makes one, but impatient: each address gets
    PATIENCE seconds, IPv6 and IPv4 addresses take turns, and a family that has just failed goes last."""
    host, port = address
    families = {}
    for info in socket.getaddrinfo(host, port, type=socket.SOCK_STREAM):
        families.setdefault(info[0], []).append(info)
    now = time.monotonic()
    order = sorted(families, key=lambda family: now - _failed.get(family, -1e9) < FORGET)       # stable
    turns = (info for turn in itertools.zip_longest(*(families[f] for f in order)) for info in turn if info)
    error = None
    for family, kind, proto, _, addr in itertools.islice(turns, 6):
        sock = None
        try:
            sock = socket.socket(family, kind, proto)
            sock.settimeout(min(PATIENCE, timeout) if timeout else PATIENCE)
            if source_address:
                sock.bind(source_address)
            sock.connect(addr)
            sock.settimeout(timeout)
            _failed.pop(family, None)
            return sock
        except OSError as e:
            error = e
            _failed[family] = now
            if sock is not None:
                sock.close()
    raise error or OSError('no address for %s' % host)


def context():
    """What HTTPS certificates are checked with. The packaged Linux and macOS programs bring their own list of
    authorities (certifi): Python's is where it was on the machine they were built on, which may not be here."""
    global _context
    if _context is None:
        made = ssl.create_default_context()
        if sys.platform != 'win32':
            try:
                import certifi
                made.load_verify_locations(certifi.where())
            except (ImportError, OSError):
                pass
        _context = made
    return _context


class Fetcher:
    """GETs from HTTPS servers, over one connection to each that is kept open from one request to the next (a new
    TLS handshake for every tile takes several times as long). Not for sharing between threads: one each."""

    def __init__(self, agent, timeout=10.0):
        self.agent, self.timeout = agent, timeout
        self.conns = {}

    def get(self, url):
        """(HTTP status, body) of https://host/path. OSError if the server can't be reached."""
        host, _, path = url.partition('://')[2].partition('/')
        for again in (False, True):          # once more on a kept connection the server has closed meanwhile
            conn = self.conns.get(host)
            try:
                if conn is None:
                    conn = self.conns[host] = http.client.HTTPSConnection(host, timeout=self.timeout, context=context())
                    conn._create_connection = connect       # http.client's own hook for how its socket is made
                conn.request('GET', '/' + path, headers={'User-Agent': self.agent})
                reply = conn.getresponse()
                return reply.status, reply.read()
            except (OSError, http.client.HTTPException) as e:
                self.conns.pop(host, None)
                if conn is not None:
                    conn.close()
                if again:
                    raise OSError('%s: %s' % (host, e)) from e

    def close(self):
        for conn in self.conns.values():
            conn.close()
        self.conns = {}
