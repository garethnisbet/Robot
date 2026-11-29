#!/usr/bin/env python3
"""
Robot Visualisation — WebSocket + HTTP Server

Serves the Three.js viewer and provides a two-way WebSocket API
for remote robot control.

Usage:
    pip install aiohttp
    python server.py [--port 8000] [--config meca500_config.json]

WebSocket endpoint: ws://localhost:8000/ws

API Protocol (JSON over WebSocket):
────────────────────────────────────
Commands (send TO the viewer):
  {"cmd": "getState"}
  {"cmd": "setJoints", "angles": [j1, j2, ...jN]}                # degrees (all joints)
  {"cmd": "setSingleJoint", "index": i, "angle": deg}           # set one joint by index
  {"cmd": "home"}                                                 # all joints to 0
  {"cmd": "setMode", "mode": "FK"}                                # "FK" or "IK"
  {"cmd": "setIKTarget", "position": [x,y,z], "orientation": [a,b,g]}  # mm, deg (Z-up)
  {"cmd": "moveTo", "position": [x,y,z], "orientation": [a,b,g]}       # switch to IK + set target
  {"cmd": "translateDevice", "delta": [dx,dy,dz], "space": "parent"}   # mm; space: parent|local|world
  {"cmd": "rotateDevice", "delta": [rx,ry,rz], "space": "parent"}      # deg; space: parent|local|world
  {"cmd": "translateObject", "name": "Cube", "delta": [dx,dy,dz], "space": "parent"}
  {"cmd": "rotateObject", "name": "Cube", "delta": [rx,ry,rz], "space": "parent"}
  {"cmd": "setPlatformPose", "pose": [x,y,z,rx,ry,rz]}                 # hexapod: set pose (mm, deg)
  {"cmd": "hexapodFK", "pose": [x,y,z,rx,ry,rz]}                       # hexapod FK: pose → leg lengths
  {"cmd": "hexapodIK", "legLengths": [l1..l6]}                         # hexapod IK: leg lengths (mm) → pose
  {"cmd": "getLegLengths"}                                               # hexapod: get current leg lengths
  {"cmd": "setLegLengths", "legLengths": [l1..l6]}                     # hexapod: set pose via leg lengths

State (sent FROM the viewer):
  {
    "type": "state",
    "joints": [j1..jN],          # degrees (all joints)
    "eePosition": [x, y, z],    # mm, Z-up
    "eeOrientation": [a, b, g], # degrees, Euler (a=Rx, b=Ry, g=Rz) relative to home (home = [0, 90, 0])
    "mode": "FK" | "IK",
    "ikError": null | <mm>
  }

Session routing:
  Viewers connect with ?role=viewer&session=<id>
  Controllers connect with ?role=controller&session=<id>
  If no session is given for a controller, messages are broadcast to all viewers.
  GET /sessions  →  list active session IDs

Source files for point clouds and splats (scene JSON stores their paths):
  GET /api/files/locate?name=<file name>[&size=<bytes>][&near=<old path>][&fresh=1]
        →  {"paths": [...], "matches": [{path, size, distance}], "others": [...]}
        near: search outward from the old file's folder, nearest first
  GET /api/files/read?path=<absolute path>                →  the file's bytes
  Loopback clients only (unless --allow-remote-files), .ply/.splat/.ksplat/.spz
  only, and only beneath the search roots (--search-root, default: home dir).
"""

import argparse
import asyncio
import json
import logging
import os
import ssl
import subprocess
import tempfile
import time
import uuid
from pathlib import Path

from aiohttp import web

logging.basicConfig(level=logging.INFO, format="%(asctime)s  %(message)s")
log = logging.getLogger("robot-server")

ROOT = Path(__file__).parent

# sessions[session_id] = set of viewer websockets
sessions: dict = {}
# session_controllers[session_id | None] = set of controller websockets
# None key = "all sessions" (no session filter)
session_controllers: dict = {}


def _short_id() -> str:
    return uuid.uuid4().hex[:8]


def _viewer_count() -> int:
    return sum(len(v) for v in sessions.values())


def _controller_count() -> int:
    return sum(len(v) for v in session_controllers.values())


async def ws_handler(request):
    # Scene exports carry mesh geometry (a detector model is several MB);
    # aiohttp's default 4 MB cap would drop them.
    ws = web.WebSocketResponse(max_msg_size=64 * 1024 * 1024)
    await ws.prepare(request)

    role = request.query.get("role", "controller")
    peer = request.remote

    if role == "viewer":
        session_id = request.query.get("session") or _short_id()
        sessions.setdefault(session_id, set()).add(ws)
        log.info(
            f"viewer [{session_id}] connected from {peer}"
            f"  (sessions={len(sessions)}, viewers={_viewer_count()}, controllers={_controller_count()})"
        )
        # Confirm assigned session ID back to the viewer
        await ws.send_json({"type": "session", "id": session_id})
    else:
        session_id = request.query.get("session") or None
        session_controllers.setdefault(session_id, set()).add(ws)
        label = session_id if session_id else "*"
        log.info(
            f"controller [{label}] connected from {peer}"
            f"  (sessions={len(sessions)}, viewers={_viewer_count()}, controllers={_controller_count()})"
        )

    try:
        async for msg in ws:
            if msg.type == web.WSMsgType.TEXT:
                try:
                    data = json.loads(msg.data)
                except json.JSONDecodeError:
                    await ws.send_json({"error": "invalid JSON"})
                    continue

                if role == "controller":
                    # Route to the targeted session's viewers, or all viewers if no session filter
                    if session_id:
                        target_viewers = list(sessions.get(session_id, set()))
                    else:
                        target_viewers = [v for vset in sessions.values() for v in vset]
                    for v in target_viewers:
                        try:
                            await v.send_json(data)
                        except Exception:
                            for s in sessions.values():
                                s.discard(v)

                elif role == "viewer":
                    # Forward state to controllers targeting this session + unfiltered controllers
                    target_controllers = list(
                        session_controllers.get(session_id, set()) |
                        session_controllers.get(None, set())
                    )
                    for c in target_controllers:
                        try:
                            await c.send_json(data)
                        except Exception:
                            for s in session_controllers.values():
                                s.discard(c)

            elif msg.type in (web.WSMsgType.ERROR, web.WSMsgType.CLOSE):
                break
    finally:
        if role == "viewer":
            s = sessions.get(session_id, set())
            s.discard(ws)
            if not s:
                sessions.pop(session_id, None)
            log.info(
                f"viewer [{session_id}] disconnected from {peer}"
                f"  (sessions={len(sessions)}, viewers={_viewer_count()}, controllers={_controller_count()})"
            )
        else:
            label = session_id if session_id else "*"
            s = session_controllers.get(session_id, set())
            s.discard(ws)
            if not s:
                session_controllers.pop(session_id, None)
            log.info(
                f"controller [{label}] disconnected from {peer}"
                f"  (sessions={len(sessions)}, viewers={_viewer_count()}, controllers={_controller_count()})"
            )

    return ws


# ── Point-cloud / splat source files ──────────────────────────────────────
# A browser never learns a picked file's absolute path, so the viewer asks the
# server (which runs on the same machine) to find it by name and size, and to
# read it back when a saved scene is reopened. These endpoints read the local
# disk, so they answer loopback clients only, unless --allow-remote-files is
# given (e.g. a VR headset on the LAN), and never outside the search roots or
# for anything but the heavy formats the viewer stores by reference.
SOURCE_EXTS = {".ply", ".splat", ".ksplat", ".spz"}
SKIP_DIRS = {"node_modules", "__pycache__", "proc", "sys", "dev", "snap"}
INDEX_MAX_AGE = 60.0      # seconds before a locate re-walks the search roots
WALK_TIME_LIMIT = 30.0    # seconds; an unbounded walk of a big disk would hang

search_roots: list = [Path.home()]
allow_remote_files = False
_file_index = {"built": 0.0, "files": []}   # [(lower name, path, size)]


def _file_access_allowed(request) -> bool:
    if allow_remote_files:
        return True
    return request.remote in ("127.0.0.1", "::1", "localhost")


def _under_roots(path: Path) -> bool:
    return any(path.is_relative_to(r) for r in search_roots)


def _build_file_index():
    files = []
    deadline = time.monotonic() + WALK_TIME_LIMIT
    for root in search_roots:
        for dirpath, dirnames, filenames in os.walk(root, followlinks=False):
            dirnames[:] = [d for d in dirnames if not d.startswith(".") and d not in SKIP_DIRS]
            for fn in filenames:
                if os.path.splitext(fn)[1].lower() in SOURCE_EXTS:
                    full = os.path.join(dirpath, fn)
                    try:
                        files.append((fn.lower(), full, os.path.getsize(full)))
                    except OSError:
                        pass
            if time.monotonic() > deadline:
                log.warning(f"source-file search stopped after {WALK_TIME_LIMIT:.0f} s; "
                            "narrow it with --search-root")
                return files
    return files


def _skip_dir(d: str) -> bool:
    return d.startswith(".") or d in SKIP_DIRS


def _search_outward(key: str, near: Path, size, deadline: float):
    """Find files named `key` (lowercased), nearest to `near` first.

    Starts in near's folder (or its nearest existing ancestor), then widens one
    parent at a time up to the search root that holds it, each step skipping
    the subtree already searched; other roots come last. `distance` is how
    many levels up the search had to go. With a size, the walk stops after the
    first level that holds a same-size file: a file that moved a folder or two
    is found without walking the whole disk. Returns (matches, others):
    same-size hits, and name-only hits (all hits when size is None), each a
    list of (path, size, distance)."""
    start = near.parent
    while not start.is_dir() and start != start.parent:
        start = start.parent
    root = next((r for r in search_roots if start.is_relative_to(r)), None)
    if root is None:
        return None                                     # hint outside the roots
    matches, others = [], []

    def walk(top: Path, skip_child, distance):
        for dirpath, dirnames, filenames in os.walk(top, followlinks=False):
            if dirpath == str(top):
                dirnames[:] = [d for d in dirnames
                               if not _skip_dir(d) and (skip_child is None or d != skip_child)]
            else:
                dirnames[:] = [d for d in dirnames if not _skip_dir(d)]
            for fn in filenames:
                if fn.lower() != key:
                    continue
                full = os.path.join(dirpath, fn)
                try:
                    sz = os.path.getsize(full)
                except OSError:
                    continue
                (matches if size is not None and sz == size else others).append((full, sz, distance))
            if time.monotonic() > deadline:
                return False
        return True

    level, prev, cur = 0, None, start
    while True:
        if not walk(cur, prev.name if prev else None, level):
            log.warning("nearby source-file search hit the time limit")
            break
        if matches:
            break
        if cur == root:
            # Nothing near: the remaining roots, as far away as it gets.
            for other in search_roots:
                if other != root and not walk(other, None, level + 1):
                    break
            break
        level, prev, cur = level + 1, cur, cur.parent
    return matches, others


async def locate_file_handler(request):
    if not _file_access_allowed(request):
        raise web.HTTPForbidden(text="source-file access is limited to localhost")
    name = request.query.get("name", "")
    if not name or Path(name).suffix.lower() not in SOURCE_EXTS:
        raise web.HTTPBadRequest(text="name must be a .ply/.splat/.ksplat/.spz file name")
    size = request.query.get("size")
    size = int(size) if size and size.isdigit() else None

    key = Path(name).name.lower()

    def by_nearness(hits):
        def mtime(p):
            try:
                return os.path.getmtime(p)
            except OSError:
                return 0
        return sorted(hits, key=lambda h: (h[2], -mtime(h[0])))[:50]

    def as_json(hits):
        return [{"path": p, "size": sz, "distance": d} for p, sz, d in hits]

    # near=<old absolute path>: search outward from where the file used to be.
    near = request.query.get("near", "")
    if near and os.path.isabs(near):
        deadline = time.monotonic() + WALK_TIME_LIMIT
        result = await asyncio.get_running_loop().run_in_executor(
            None, _search_outward, key, Path(near).resolve(), size, deadline)
        if result is not None:
            matches, others = by_nearness(result[0]), by_nearness(result[1])
            primary = matches if size is not None else others
            return web.json_response({
                "paths": [p for p, _, _ in primary],
                "matches": as_json(primary),
                "others": as_json(others) if size is not None else [],
            })

    async def lookup(rebuild):
        if rebuild:
            _file_index["files"] = await asyncio.get_running_loop().run_in_executor(None, _build_file_index)
            _file_index["built"] = time.time()
        found = [(p, sz) for (n, p, sz) in _file_index["files"] if n == key and os.path.isfile(p)]
        return [h for h in found if h[1] == size] if size is not None else found

    # fresh=1 (the viewer's Search button) always re-walks: the user is
    # looking for a file that has just moved. Otherwise reuse a recent index,
    # re-walking once on a miss in case the file is new since it was built.
    age = time.time() - _file_index["built"]
    fresh = request.query.get("fresh") == "1" or age > INDEX_MAX_AGE
    hits = await lookup(fresh)
    if not hits and not fresh:
        hits = await lookup(True)
    hits.sort(key=lambda h: -os.path.getmtime(h[0]))       # newest first
    hits = hits[:50]
    return web.json_response({
        "paths": [p for p, _ in hits],
        "matches": [{"path": p, "size": sz, "distance": None} for p, sz in hits],
        "others": [],
    })


async def read_file_handler(request):
    if not _file_access_allowed(request):
        raise web.HTTPForbidden(text="source-file access is limited to localhost")
    raw = request.query.get("path", "")
    if not raw or not os.path.isabs(raw):
        raise web.HTTPBadRequest(text="path must be absolute")
    path = Path(raw).resolve()
    if path.suffix.lower() not in SOURCE_EXTS or not _under_roots(path):
        raise web.HTTPForbidden(text="path is not a point-cloud/splat file under the search roots")
    if not path.is_file():
        raise web.HTTPNotFound(text="file not found")
    return web.FileResponse(path, headers={"Content-Type": "application/octet-stream"})


async def healthz_handler(request):
    return web.Response(text="ok")


async def sessions_handler(request):
    """Return list of active viewer sessions."""
    data = [
        {"id": sid, "viewers": len(vws)}
        for sid, vws in sessions.items()
        if vws
    ]
    return web.json_response(data)


@web.middleware
async def cross_origin_isolation_mw(request, handler):
    """Add COOP/COEP headers so the page is cross-origin isolated, and
    force every response to be revalidated before it is reused.

    Isolation makes SharedArrayBuffer available, which lets the Gaussian-splat
    viewer run its depth sort zero-copy in a worker (big win on mobile/VR).
    All assets here are same-origin, so isolation does not break any loads.

    The static route sends Last-Modified but no freshness information, which
    leaves the browser free to guess one: a module edited hours ago looks
    fresh for a long while, so a reload can quietly keep running yesterday's
    code while the server serves today's. "no-cache" does not disable the
    cache -- it keeps the stored copy and requires a conditional request
    first, so an unchanged file still costs only a 304.
    """
    resp = await handler(request)
    # The WebSocket upgrade response is already sent during handler execution;
    # don't try to mutate its headers.
    if not isinstance(resp, web.WebSocketResponse):
        resp.headers["Cross-Origin-Opener-Policy"] = "same-origin"
        resp.headers["Cross-Origin-Embedder-Policy"] = "require-corp"
        resp.headers["Cross-Origin-Resource-Policy"] = "same-origin"
        resp.headers.setdefault("Cache-Control", "no-cache")
    return resp


def create_app(config_path=None):
    app = web.Application(middlewares=[cross_origin_isolation_mw])

    config_name = Path(config_path).name if config_path else "meca500_config.json"

    async def index_handler(request):
        if "config" not in request.query:
            raise web.HTTPFound(f"/?config={config_name}")
        return web.FileResponse(ROOT / "threejs_scene.html")

    app.router.add_get("/healthz", healthz_handler)
    app.router.add_get("/sessions", sessions_handler)
    app.router.add_get("/ws", ws_handler)
    app.router.add_get("/api/files/locate", locate_file_handler)
    app.router.add_get("/api/files/read", read_file_handler)
    app.router.add_get("/", index_handler)

    app.router.add_static("/", ROOT, show_index=False)
    return app


def _make_ssl_context(certfile=None, keyfile=None):
    """Create an SSL context, generating a self-signed cert if none provided."""
    if certfile and keyfile:
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(certfile, keyfile)
        return ctx

    cert_dir = Path(tempfile.mkdtemp(prefix="robot-ssl-"))
    cert_path = cert_dir / "cert.pem"
    key_path = cert_dir / "key.pem"
    subprocess.run([
        "openssl", "req", "-x509", "-newkey", "rsa:2048",
        "-keyout", str(key_path), "-out", str(cert_path),
        "-days", "365", "-nodes",
        "-subj", "/CN=localhost",
        "-addext", "subjectAltName=DNS:localhost,IP:127.0.0.1",
    ], check=True, capture_output=True)
    log.info(f"Generated self-signed certificate in {cert_dir}")

    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(str(cert_path), str(key_path))
    return ctx


async def _run_https(app, host, port, ssl_ctx):
    """Run HTTPS on `port`."""
    runner = web.AppRunner(app)
    await runner.setup()
    https_site = web.TCPSite(runner, host, port, ssl_context=ssl_ctx)
    await https_site.start()

    try:
        await asyncio.Event().wait()
    finally:
        await runner.cleanup()


def main():
    parser = argparse.ArgumentParser(description="Robot Visualisation WebSocket Server")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port (default: 8080)")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default: 0.0.0.0)")
    parser.add_argument("--config", default="meca500_config.json",
                        help="Path to robot config JSON (default: meca500_config.json)")
    parser.add_argument("--ssl", action="store_true", default=False,
                        help="Enable HTTPS (auto-generates self-signed cert if --cert/--key not given)")
    parser.add_argument("--cert", default=None, help="Path to SSL certificate file")
    parser.add_argument("--key", default=None, help="Path to SSL private key file")
    parser.add_argument("--search-root", action="append", default=None, metavar="DIR",
                        help="Directory searched for point-cloud/splat source files "
                             "(repeatable; default: your home directory)")
    parser.add_argument("--allow-remote-files", action="store_true", default=False,
                        help="Let non-localhost viewers read point-cloud/splat files "
                             "from the search roots (e.g. a VR headset on the LAN)")
    args = parser.parse_args()

    global search_roots, allow_remote_files
    if args.search_root:
        search_roots = [Path(r).expanduser().resolve() for r in args.search_root]
    else:
        search_roots = [Path.home().resolve()]
    allow_remote_files = args.allow_remote_files

    ssl_ctx = None
    if args.ssl or args.cert:
        ssl_ctx = _make_ssl_context(args.cert, args.key)

    app = create_app(config_path=args.config)
    config_name = Path(args.config).name

    if ssl_ctx:
        https_port = args.port
        log.info(f"Starting HTTPS server on https://{args.host}:{https_port}")
        log.info(f"Open https://localhost:{https_port}/?config={config_name} in your browser")
        log.info(f"WebSocket API at wss://localhost:{https_port}/ws")
        log.info(f"Robot config: {args.config}")
        asyncio.run(_run_https(app, args.host, https_port, ssl_ctx))
    else:
        log.info(f"Starting server on http://{args.host}:{args.port}")
        log.info(f"Open http://localhost:{args.port}/?config={config_name} in your browser")
        log.info(f"WebSocket API at ws://localhost:{args.port}/ws")
        log.info(f"Active sessions at http://localhost:{args.port}/sessions")
        log.info(f"Robot config: {args.config}")
        web.run_app(app, host=args.host, port=args.port, print=None)


if __name__ == "__main__":
    main()
