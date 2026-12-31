#!/usr/bin/env python3
"""Serve a read-only Limelight feed to clients on this computer."""

import copy
import http.server
import ipaddress
import json
from pathlib import Path
import re
import threading
import time
import websocket

from hive_snapscript import ROBOT_CAMERA, camera_mount
from snap_result import decode_snap_result

_TEST_CAMERA = camera_mount(0, 0)


_STALE_AFTER = 0.250
_POSE_FIELDS = ('position_m', 'rotation_camera_to_field', 'hive_delta_deg', 'tip')
_DASHBOARD_HTML = (Path(__file__).resolve().parent / 'dashboard.html').read_bytes()


def validate_camera_host(host):
    """Return a trimmed DNS name or IP address, rejecting URL fragments."""
    if not isinstance(host, str):
        raise ValueError('host must be a hostname or IP address')
    host = host.strip()
    if not host or len(host) > 253:
        raise ValueError('host must be a non-empty hostname or IP address')
    try:
        ipaddress.ip_address(host)
        return host
    except ValueError:
        pass
    hostname = host[:-1] if host.endswith('.') else host
    labels = hostname.split('.')
    if not hostname or any(
        not label
        or len(label) > 63
        or not re.fullmatch(r'[A-Za-z0-9](?:[A-Za-z0-9-]*[A-Za-z0-9])?', label)
        for label in labels
    ):
        raise ValueError('host must be a hostname or IP address')
    return host


class DashboardFeed:
    """Thread-safe latest snapshot and monotonically increasing revision."""

    def __init__(self):
        self._lock = threading.Lock()
        self._state = {'status': 'starting'}
        self._revision = 0

    def publish(self, state):
        if not isinstance(state, dict):
            raise TypeError('dashboard state must be a dictionary')
        replacement = copy.deepcopy(state)
        with self._lock:
            self._state = replacement
            self._revision += 1
            return self._revision

    def snapshot(self):
        with self._lock:
            return copy.deepcopy(self._state), self._revision


class DashboardService:
    """Read camera results over port 5806 and serve them over loopback HTTP."""

    def __init__(self, camera_host='limelight.local',
                 connector=websocket.create_connection, retry_delay=0.25):
        self.feed = DashboardFeed()
        self._host_lock = threading.Lock()
        self._camera_host = validate_camera_host(camera_host)
        self._connector = connector
        self._retry_delay = max(0.01, min(float(retry_delay), 2.0))
        self._stop_event = threading.Event()
        self._reconnect_event = threading.Event()
        self._reader_thread = None
        self._http_server = None
        self._http_thread = None

    @property
    def camera_host(self):
        with self._host_lock:
            return self._camera_host

    @property
    def http_address(self):
        if self._http_server is None:
            return None
        return self._http_server.server_address[:2]

    def set_camera_host(self, host):
        host = validate_camera_host(host)
        with self._host_lock:
            self._camera_host = host
        state, _ = self.feed.snapshot()
        state = self._without_pose(state)
        state.update({
            'status': 'connecting',
            'connection_status': 'connecting',
            'camera_host': host,
        })
        self.feed.publish(state)
        self._reconnect_event.set()
        return host

    def start_reader(self):
        if self._reader_thread and self._reader_thread.is_alive():
            return
        self._stop_event.clear()
        self._reader_thread = threading.Thread(
            target=self._read_camera, name='hive-camera-reader', daemon=True)
        self._reader_thread.start()

    def start_http(self, port=8000):
        if self._http_server:
            return self.http_address
        handler = self._handler_type()
        server = http.server.ThreadingHTTPServer(('127.0.0.1', port), handler)
        server.daemon_threads = True
        self._http_server = server
        self._http_thread = threading.Thread(
            target=server.serve_forever, kwargs={'poll_interval': 0.05},
            name='hive-dashboard-http', daemon=True)
        self._http_thread.start()
        return self.http_address

    def start(self, port=8000):
        self.start_reader()
        self.start_http(port)
        return self.http_address

    def stop(self):
        self._stop_event.set()
        self._reconnect_event.set()
        if self._http_server:
            self._http_server.shutdown()
            self._http_server.server_close()
            self._http_server = None
        if self._reader_thread and self._reader_thread is not threading.current_thread():
            self._reader_thread.join(timeout=1)
        if self._http_thread and self._http_thread is not threading.current_thread():
            self._http_thread.join(timeout=1)

    @staticmethod
    def _without_pose(state):
        state = copy.deepcopy(state)
        for field in _POSE_FIELDS:
            state.pop(field, None)
        return state

    def _publish_connection(self, status, host, reason=None):
        current, _ = self.feed.snapshot()
        state = self._without_pose(current)
        state.update({
            'status': status,
            'connection_status': status,
            'camera_host': host,
        })
        if reason is not None:
            if reason:
                state['reason'] = reason
            else:
                state.pop('reason', None)
        self.feed.publish(state)

    def _frame_timestamp(self, packet):
        body = packet.get('Results', packet)
        if not isinstance(body, dict):
            return None
        timestamp = body.get('ts')
        if timestamp is not None:
            return timestamp
        output = body.get('PythonOut')
        return output[7] if isinstance(output, (list, tuple)) and len(output) >= 8 else None

    def _publish_packet(self, packet, host, now, last_timestamp):
        body = packet.get('Results', packet)
        test_profile = isinstance(body, dict) and body.get('pID') == 9
        result = decode_snap_result(packet, _TEST_CAMERA if test_profile else ROBOT_CAMERA)
        timestamp = self._frame_timestamp(packet)
        if timestamp is not None:
            result['frame_timestamp'] = timestamp
        unique_frame = timestamp is not None and timestamp != last_timestamp
        if not unique_frame:
            return last_timestamp, None

        state, _ = self.feed.snapshot()
        state = self._without_pose(state)
        state.update(result)
        if result.get('status') == 'tracking' and 'reason' not in result:
            state.pop('reason', None)
        state.update({
            'connection_status': 'connected',
            'camera_host': host,
        })
        self.feed.publish(state)
        return (timestamp if unique_frame else last_timestamp,
                now if unique_frame else None)

    def _mark_stale_if_due(self, last_frame_received):
        if (last_frame_received is None
                or time.monotonic() - last_frame_received < _STALE_AFTER):
            return
        state, _ = self.feed.snapshot()
        if state.get('status') == 'stale':
            return
        state = self._without_pose(state)
        state['status'] = 'stale'
        if not state.get('reason'):
            state['reason'] = 'No unique camera frame received for 250 ms'
        self.feed.publish(state)

    def _read_camera(self):
        while not self._stop_event.is_set():
            host = self.camera_host
            stream = None
            last_timestamp = None
            last_frame_received = None
            self._reconnect_event.clear()
            self._publish_connection('connecting', host)
            try:
                address_host = f'[{host}]' if ':' in host and not host.startswith('[') else host
                stream = self._connector(
                    'ws://' + address_host + ':5806',
                    timeout=3,
                    http_no_proxy=['*'],
                )
                stream.settimeout(0.1)
                self._publish_connection('connected', host)
                last_frame_received = time.monotonic()
                while not self._stop_event.is_set():
                    if self._reconnect_event.is_set() or host != self.camera_host:
                        break
                    try:
                        packet = json.loads(stream.recv())
                    except websocket.WebSocketTimeoutException:
                        self._mark_stale_if_due(last_frame_received)
                        continue
                    if not isinstance(packet, dict):
                        raise ValueError('camera packet must be a JSON object')
                    now = time.monotonic()
                    last_timestamp, received_at = self._publish_packet(
                        packet, host, now, last_timestamp)
                    if received_at is not None:
                        last_frame_received = received_at
                    self._mark_stale_if_due(last_frame_received)
            except Exception as error:
                if not self._stop_event.is_set() and not self._reconnect_event.is_set():
                    self._publish_connection('unreachable', host, str(error))
            finally:
                if stream is not None:
                    try:
                        stream.close()
                    except Exception:
                        pass
            if self._stop_event.is_set():
                break
            if not self._reconnect_event.is_set():
                self._stop_event.wait(self._retry_delay)

    def _handler_type(self):
        service = self

        class DashboardHandler(http.server.BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def log_message(self, _format, *args):
                return

            def _json(self, status, payload):
                body = json.dumps(payload).encode('utf-8')
                self.send_response(status)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path in ('/', '/dashboard.html'):
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(_DASHBOARD_HTML)))
                    self.end_headers()
                    self.wfile.write(_DASHBOARD_HTML)
                    return
                if self.path == '/events':
                    self._events()
                    return
                if self.path == '/camera-host':
                    self.send_error(405)
                    return
                self.send_error(404)

            def _events(self):
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
                self.send_header('Cache-Control', 'no-cache')
                self.send_header('Connection', 'keep-alive')
                self.end_headers()
                revision = None
                try:
                    while not service._stop_event.is_set():
                        state, current_revision = service.feed.snapshot()
                        if current_revision != revision:
                            message = json.dumps({
                                'revision': current_revision,
                                'state': state,
                            }, separators=(',', ':'))
                            self.wfile.write(('data: ' + message + '\n\n').encode('utf-8'))
                            self.wfile.flush()
                            revision = current_revision
                        service._stop_event.wait(0.05)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

            def do_POST(self):
                if self.path != '/camera-host':
                    self.send_error(404)
                    return
                try:
                    length = int(self.headers.get('Content-Length', '0'))
                    if length <= 0 or length > 4096:
                        raise ValueError('request body must contain a host')
                    payload = json.loads(self.rfile.read(length))
                    if not isinstance(payload, dict):
                        raise ValueError('request body must be a JSON object')
                    host = service.set_camera_host(payload.get('host'))
                except (ValueError, TypeError, json.JSONDecodeError) as error:
                    self._json(400, {'error': str(error)})
                    return
                self._json(200, {'host': host})

            def _method_not_allowed(self):
                self.send_error(405)

            do_HEAD = _method_not_allowed
            do_PUT = _method_not_allowed
            do_PATCH = _method_not_allowed
            do_DELETE = _method_not_allowed
            do_OPTIONS = _method_not_allowed

        return DashboardHandler


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-host', default='limelight.local')
    parser.add_argument('--port', type=int, default=8000)
    args = parser.parse_args()
    service = DashboardService(camera_host=args.camera_host)
    service.start(port=args.port)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        service.stop()


if __name__ == '__main__':
    main()
