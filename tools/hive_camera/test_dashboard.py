import http.client
import json
from pathlib import Path
import re
import shutil
import subprocess
import threading
import time
import unittest
from urllib.parse import urlsplit

import websocket

from dashboard import DashboardFeed, DashboardService, validate_camera_host


def render_dashboard_fixture(*states, event_times=None, tick_times=(), actions=None):
    html = (Path(__file__).with_name('dashboard.html')).read_text(encoding='utf-8')
    script = re.search(r'<script>(.*?)</script>', html, re.DOTALL).group(1)
    if event_times is None:
        event_times = [100] * len(states)
    event_script = ''.join(
        f'\nfakeNow = {timestamp}; render({json.dumps(state)}); '
        'renderSnapshots.push(snapshot());'
        for state, timestamp in zip(states, event_times)
    )
    tick_script = ''.join(
        f'\nfakeNow = {timestamp}; timerCallback(); tickSnapshots.push(snapshot());'
        for timestamp in tick_times
    )
    timeline_script = ''
    if actions is not None:
        event_script = ''
        tick_script = ''
        for action in actions:
            if action[0] == 'render':
                _, state, timestamp = action
                timeline_script += (
                    f'\nfakeNow = {timestamp}; render({json.dumps(state)}); '
                    'renderSnapshots.push(snapshot());'
                )
            else:
                _, timestamp = action
                timeline_script += (
                    f'\nfakeNow = {timestamp}; timerCallback(); '
                    'tickSnapshots.push(snapshot());'
                )
    harness = r"""
const elements = new Map();
let fakeNow = 100;
let timerCallback;
function element(id) {
  if (!elements.has(id)) elements.set(id, {
    attributes: {}, textContent: '', className: '',
    classList: {add() {}, remove() {}},
    setAttribute(name, value) { this.attributes[name] = value; },
    addEventListener() {},
  });
  return elements.get(id);
}
global.document = {getElementById: element};
global.EventSource = class { constructor() {} };
global.performance = {now: () => fakeNow};
global.setInterval = callback => { timerCallback = callback; return 0; };
function snapshot() {
  return {
    markerVisibility: element('camera-marker').attributes.visibility,
    markerTransform: element('camera-marker').attributes.transform,
    cameraHeight: element('camera-height').textContent,
    redAngle: element('red-angle').textContent,
    redTip: element('red-tip').textContent,
    blueAngle: element('blue-angle').textContent,
    blueTip: element('blue-tip').textContent,
    frameAge: element('frame-age').textContent,
    status: element('status').textContent,
    reason: element('reason').textContent,
  };
}
const tickSnapshots = [];
const renderSnapshots = [];
""" + script + event_script + tick_script + timeline_script + r"""
console.log(JSON.stringify({...snapshot(), renderSnapshots, tickSnapshots}));
"""
    result = subprocess.run(
        ['node', '-e', harness],
        check=True,
        capture_output=True,
        text=True,
    )
    return json.loads(result.stdout)


def packet(flags=7, timestamp=1):
    return {
        'Results': {
            'pID': 9,
            'ts': timestamp,
            'PythonOut': [flags, 0.1, -0.2, 0.8, 15, 23, -31, timestamp],
        }
    }


class FakeStream:
    def __init__(self, packets=(), error=None):
        self.packets = list(packets)
        self.error = error
        self.closed = False
        self.timeout = None

    def settimeout(self, timeout):
        self.timeout = timeout

    def recv(self):
        if self.packets:
            return json.dumps(self.packets.pop(0))
        if self.error:
            error, self.error = self.error, None
            raise error
        time.sleep(0.01)
        raise websocket.WebSocketTimeoutException('read timeout')

    def close(self):
        self.closed = True


class FakeConnector:
    def __init__(self, streams):
        self.streams = list(streams)
        self.calls = []
        self.lock = threading.Lock()

    def __call__(self, url, **kwargs):
        with self.lock:
            self.calls.append((url, kwargs))
            if not self.streams:
                raise OSError('no scripted stream')
            stream = self.streams.pop(0)
        if isinstance(stream, Exception):
            raise stream
        return stream


class DashboardFeedTests(unittest.TestCase):
    def test_publish_atomically_replaces_state_and_advances_revision(self):
        feed = DashboardFeed()
        state = {'status': 'tracking', 'position_m': [1, 2, 3]}

        self.assertEqual(feed.snapshot(), ({'status': 'starting'}, 0))
        self.assertEqual(feed.publish(state), 1)
        state['position_m'][0] = 99
        snapshot, revision = feed.snapshot()

        self.assertEqual(revision, 1)
        self.assertEqual(snapshot['position_m'], [1, 2, 3])
        self.assertEqual(feed.publish({'status': 'stale'}), 2)
        self.assertEqual(feed.snapshot(), ({'status': 'stale'}, 2))


class DashboardHostTests(unittest.TestCase):
    def test_camera_host_validation_rejects_blank_and_accepts_dns_and_ip(self):
        for value in ('', '   ', 'http://limelight.local', 'host/path', 'bad host'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                validate_camera_host(value)

        self.assertEqual(validate_camera_host('  limelight.local '), 'limelight.local')
        self.assertEqual(validate_camera_host('192.168.1.12'), '192.168.1.12')


class DashboardWorkerTests(unittest.TestCase):
    def wait_for(self, service, predicate, timeout=1.5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            state, _ = service.feed.snapshot()
            if predicate(state):
                return state
            time.sleep(0.01)
        self.fail(f'timed out waiting for feed state; last state was {state!r}')

    def test_reasonless_connection_update_preserves_invalid_frame_reason(self):
        service = DashboardService(connector=FakeConnector([]))
        service._publish_packet(
            packet(flags=0, timestamp=50),
            service.camera_host,
            now=1,
            last_timestamp=None,
        )

        service._publish_connection('connected', service.camera_host)

        state, _ = service.feed.snapshot()
        self.assertEqual(state['status'], 'connected')
        self.assertEqual(
            state['reason'],
            'No usable tag observations, or requested gyro input is stale',
        )

    def test_successful_new_frame_clears_inherited_invalid_reason(self):
        service = DashboardService(connector=FakeConnector([]))
        last_timestamp, _ = service._publish_packet(
            packet(flags=0, timestamp=51),
            service.camera_host,
            now=1,
            last_timestamp=None,
        )

        service._publish_packet(
            packet(flags=7, timestamp=52),
            service.camera_host,
            now=2,
            last_timestamp=last_timestamp,
        )

        state, _ = service.feed.snapshot()
        self.assertEqual(state['status'], 'tracking')
        self.assertEqual(state['frame_timestamp'], 52)
        self.assertNotIn('reason', state)
        self.assertIn('position_m', state)

    def test_tracking_packet_reusing_invalid_timestamp_is_ignored_entirely(self):
        service = DashboardService(connector=FakeConnector([]))
        timestamp, received_at = service._publish_packet(
            packet(flags=0, timestamp=53),
            service.camera_host,
            now=1,
            last_timestamp=None,
        )
        self.assertEqual(timestamp, 53)
        self.assertEqual(received_at, 1)
        before, revision = service.feed.snapshot()

        repeated_timestamp, repeated_received_at = service._publish_packet(
            packet(flags=7, timestamp=53),
            service.camera_host,
            now=2,
            last_timestamp=timestamp,
        )
        after, repeated_revision = service.feed.snapshot()

        self.assertEqual(repeated_timestamp, timestamp)
        self.assertIsNone(repeated_received_at)
        self.assertEqual(repeated_revision, revision)
        self.assertEqual(after, before)
        self.assertEqual(after['status'], 'no usable pose')
        self.assertEqual(
            after['reason'],
            'No usable tag observations, or requested gyro input is stale',
        )
        self.assertNotIn('position_m', after)
        self.assertNotIn('hive_delta_deg', after)

    def test_invalid_packet_reusing_tracking_timestamp_is_ignored_entirely(self):
        service = DashboardService(connector=FakeConnector([]))
        timestamp, received_at = service._publish_packet(
            packet(flags=7, timestamp=54),
            service.camera_host,
            now=1,
            last_timestamp=None,
        )
        self.assertEqual(received_at, 1)
        before, revision = service.feed.snapshot()

        repeated_timestamp, repeated_received_at = service._publish_packet(
            packet(flags=0, timestamp=54),
            service.camera_host,
            now=2,
            last_timestamp=timestamp,
        )
        after, repeated_revision = service.feed.snapshot()

        self.assertEqual(repeated_timestamp, timestamp)
        self.assertIsNone(repeated_received_at)
        self.assertEqual(repeated_revision, revision)
        self.assertEqual(after, before)
        self.assertEqual(after['status'], 'tracking')
        self.assertIn('position_m', after)
        self.assertIn('hive_delta_deg', after)

    def test_packet_without_timestamp_does_not_replace_frame_or_connection_state(self):
        service = DashboardService(connector=FakeConnector([]))
        service._publish_connection('connected', service.camera_host)
        timestamp, received_at = service._publish_packet(
            packet(flags=7, timestamp=55),
            service.camera_host,
            now=1,
            last_timestamp=None,
        )
        self.assertEqual(received_at, 1)
        before, revision = service.feed.snapshot()
        missing_timestamp = {'Results': {'PythonOut': []}}

        repeated_timestamp, repeated_received_at = service._publish_packet(
            missing_timestamp,
            service.camera_host,
            now=2,
            last_timestamp=timestamp,
        )
        after, repeated_revision = service.feed.snapshot()

        self.assertEqual(repeated_timestamp, timestamp)
        self.assertIsNone(repeated_received_at)
        self.assertEqual(repeated_revision, revision)
        self.assertEqual(after, before)
        self.assertEqual(after['status'], 'tracking')
        self.assertEqual(after['connection_status'], 'connected')
        self.assertEqual(after['camera_host'], service.camera_host)
        self.assertIn('position_m', after)

    def test_invalid_packet_clears_pose_immediately(self):
        stream = FakeStream([packet(flags=0, timestamp=10)])
        service = DashboardService(connector=FakeConnector([stream]))
        service.start_reader()
        try:
            invalid = self.wait_for(
                service, lambda state: state.get('status') == 'no usable pose')
            self.assertNotIn('position_m', invalid)
            self.assertNotIn('hive_delta_deg', invalid)
            self.assertNotIn('rotation_camera_to_field', invalid)
            self.assertEqual(invalid['frame_timestamp'], 10)
        finally:
            service.stop()

    def test_invalid_packet_uses_python_output_timestamp_fallback(self):
        invalid_packet = packet(flags=0, timestamp=11)
        del invalid_packet['Results']['ts']
        stream = FakeStream([invalid_packet])
        service = DashboardService(connector=FakeConnector([stream]))
        service.start_reader()
        try:
            invalid = self.wait_for(
                service, lambda state: state.get('status') == 'no usable pose')
            self.assertEqual(invalid['frame_timestamp'], 11)
        finally:
            service.stop()

    def test_valid_hive_packet_tracks_angles_from_read_only_stream(self):
        stream = FakeStream([packet(flags=7, timestamp=11)])
        connector = FakeConnector([stream])
        service = DashboardService(connector=connector)
        service.start_reader()
        try:
            tracking = self.wait_for(service, lambda state: state.get('status') == 'tracking')
            self.assertEqual(tracking['hive_delta_deg'], {'red': 23.0, 'blue': -31.0})
            self.assertEqual(tracking['pipeline_index'], 9)
            self.assertEqual(connector.calls[0][0], 'ws://limelight.local:5806')
            self.assertEqual(connector.calls[0][1]['timeout'], 3)
            self.assertEqual(connector.calls[0][1]['http_no_proxy'], ['*'])
            self.assertEqual(stream.timeout, 0.1)
        finally:
            service.stop()

    def test_duplicate_frames_do_not_refresh_and_stale_state_clears_pose(self):
        stream = FakeStream([packet(timestamp=22), packet(timestamp=22)])
        service = DashboardService(connector=FakeConnector([stream]))
        service.start_reader()
        try:
            self.wait_for(service, lambda state: state.get('status') == 'tracking')
            stale = self.wait_for(service, lambda state: state.get('status') == 'stale', timeout=1)
            self.assertEqual(stale['reason'], 'No unique camera frame received for 250 ms')
            for key in ('position_m', 'rotation_camera_to_field', 'hive_delta_deg'):
                self.assertNotIn(key, stale)
        finally:
            service.stop()

    def test_invalid_packet_reason_survives_stale_transition(self):
        stream = FakeStream([packet(flags=0, timestamp=23)])
        service = DashboardService(connector=FakeConnector([stream]))
        service.start_reader()
        try:
            invalid = self.wait_for(
                service, lambda state: state.get('status') == 'no usable pose')
            self.assertEqual(
                invalid['reason'],
                'No usable tag observations, or requested gyro input is stale',
            )

            stale = self.wait_for(
                service, lambda state: state.get('status') == 'stale', timeout=1)

            self.assertEqual(
                stale['reason'],
                'No usable tag observations, or requested gyro input is stale',
            )
            for key in ('position_m', 'rotation_camera_to_field', 'hive_delta_deg', 'tip'):
                self.assertNotIn(key, stale)
        finally:
            service.stop()

    def test_stream_failure_publishes_unreachable_and_reconnects(self):
        first = FakeStream(error=OSError('stream lost'))
        second = FakeStream([packet(timestamp=31)])
        connector = FakeConnector([first, second])
        service = DashboardService(connector=connector, retry_delay=0.1)
        service.start_reader()
        try:
            self.wait_for(service, lambda value: value.get('status') == 'unreachable')
            state = self.wait_for(service, lambda value: value.get('status') == 'tracking')
            self.assertEqual(state['pipeline_index'], 9)
            self.assertGreaterEqual(len(connector.calls), 2)
            self.assertTrue(first.closed)
        finally:
            service.stop()

    def test_host_override_reconnects_to_new_host_only(self):
        first = FakeStream()
        second = FakeStream([packet(timestamp=41)])
        connector = FakeConnector([first, second])
        service = DashboardService(connector=connector, retry_delay=0.1)
        service.start_reader()
        try:
            self.wait_for(service, lambda state: state.get('connection_status') == 'connected')
            service.set_camera_host('192.168.1.12')
            self.wait_for(
                service,
                lambda state: state.get('status') == 'tracking'
                and state.get('frame_timestamp') == 41,
            )
            urls = [url for url, _ in connector.calls]
            self.assertEqual(urls, [
                'ws://limelight.local:5806',
                'ws://192.168.1.12:5806',
            ])
        finally:
            service.stop()


class DashboardHttpTests(unittest.TestCase):
    def setUp(self):
        self.connector = FakeConnector([FakeStream(), FakeStream()])
        self.service = DashboardService(connector=self.connector)
        self.service.start_reader()
        self.service.start_http(port=0)
        self.host, self.port = self.service.http_address
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            state, _ = self.service.feed.snapshot()
            if state.get('connection_status') == 'connected':
                break
            time.sleep(0.01)

    def tearDown(self):
        self.service.stop()

    def request(self, method, path, body=None):
        connection = http.client.HTTPConnection(self.host, self.port, timeout=1)
        headers = {'Content-Type': 'application/json'} if body is not None else {}
        encoded = json.dumps(body) if body is not None else None
        connection.request(method, path, body=encoded, headers=headers)
        response = connection.getresponse()
        payload = response.read()
        connection.close()
        return response.status, response.getheader('Content-Type'), payload

    def test_http_server_binds_loopback_and_serves_dashboard(self):
        self.assertEqual(self.host, '127.0.0.1')
        status, content_type, body = self.request('GET', '/dashboard.html')
        self.assertEqual(status, 200)
        self.assertIn('text/html', content_type)
        self.assertIn(b'EventSource', body)

    def test_root_serves_self_contained_dashboard_contract(self):
        status, content_type, body = self.request('GET', '/')
        self.assertEqual(status, 200)
        self.assertIn('text/html', content_type)
        document = body.decode('utf-8')
        self.assertIn("new EventSource('/events')", document)
        self.assertIn('id="field-map"', document)
        self.assertIn('id="red-hive"', document)
        self.assertIn('id="blue-hive"', document)
        self.assertIn("await fetch('/camera-host'", document)
        self.assertNotIn('<script src=', document)
        self.assertNotIn('<link ', document)

    def test_initial_hive_profiles_say_not_visible(self):
        document = (Path(__file__).with_name('dashboard.html')).read_text(encoding='utf-8')
        for color in ('red', 'blue'):
            with self.subTest(color=color):
                self.assertTrue(
                    f'id="{color}-angle">Angle —</span>' in document,
                    f'{color} initial angle is not blank',
                )
                self.assertTrue(
                    f'id="{color}-tip">Tip not visible</span>' in document,
                    f'{color} initial tip is not labeled not visible',
                )

    @unittest.skipUnless(shutil.which('node'), 'node is needed to exercise dashboard JavaScript')
    def test_map_arrow_uses_image_x_for_known_field_yaw(self):
        state = {
            'status': 'tracking',
            'position_m': [0, 0, 1],
            'rotation_camera_to_field': [
                [0, -1, 0],
                [1, 0, 0],
                [0, 0, 1],
            ],
        }

        rendered = render_dashboard_fixture(state)

        self.assertEqual(rendered['markerVisibility'], 'visible')
        self.assertIn('rotate(-90.00)', rendered['markerTransform'])

    @unittest.skipUnless(shutil.which('node'), 'node is needed to exercise dashboard JavaScript')
    def test_tracking_without_hive_visibility_shows_unknown_not_zero(self):
        rendered = render_dashboard_fixture({
            'status': 'tracking',
            'position_m': [0, 0, 1],
            'rotation_camera_to_field': [
                [1, 0, 0],
                [0, 1, 0],
                [0, 0, 1],
            ],
        })

        self.assertEqual(rendered['redAngle'], 'Angle —')
        self.assertEqual(rendered['redTip'], 'Tip not visible')
        self.assertEqual(rendered['blueAngle'], 'Angle —')
        self.assertEqual(rendered['blueTip'], 'Tip not visible')

    @unittest.skipUnless(shutil.which('node'), 'node is needed to exercise dashboard JavaScript')
    def test_frame_age_only_advances_for_new_frame_timestamp(self):
        frame = {
            'status': 'tracking',
            'frame_timestamp': 40,
            'position_m': [0, 0, 1],
            'rotation_camera_to_field': [
                [1, 0, 0],
                [0, 1, 0],
                [0, 0, 1],
            ],
        }
        rendered = render_dashboard_fixture(
            actions=[
                ('render', frame, 100),
                ('render', {
                    'status': 'connected',
                    'connection_status': 'connected',
                    'frame_timestamp': 40,
                }, 200),
                ('render', {'status': 'tracking', 'frame_timestamp': 40}, 250),
                ('tick', 400),
                ('render', {**frame, 'frame_timestamp': 41}, 450),
                ('tick', 500),
            ],
        )

        self.assertEqual(rendered['tickSnapshots'][0]['frameAge'], '300 ms')
        self.assertEqual(rendered['tickSnapshots'][0]['status'], 'stale')
        self.assertEqual(rendered['tickSnapshots'][1]['frameAge'], '50 ms')
        self.assertEqual(rendered['tickSnapshots'][1]['status'], 'tracking')

    @unittest.skipUnless(shutil.which('node'), 'node is needed to exercise dashboard JavaScript')
    def test_frame_age_preserves_backend_reason_after_stale_timeout(self):
        reason = 'No usable tag observations, or requested gyro input is stale'
        rendered = render_dashboard_fixture(
            {
                'status': 'unavailable',
                'reason': reason,
                'frame_timestamp': 17,
            },
            event_times=[100],
            tick_times=[400],
        )

        self.assertEqual(rendered['tickSnapshots'][0]['status'], 'stale')
        self.assertEqual(rendered['tickSnapshots'][0]['reason'], reason)

    @unittest.skipUnless(shutil.which('node'), 'node is needed to exercise dashboard JavaScript')
    def test_reasonless_non_frame_status_preserves_diagnostic(self):
        reason = 'No usable tags; gyro input is stale'
        rendered = render_dashboard_fixture(
            actions=[
                ('render', {
                    'status': 'unavailable',
                    'reason': reason,
                    'frame_timestamp': 17,
                }, 100),
                ('render', {
                    'status': 'connected',
                    'connection_status': 'connected',
                    'frame_timestamp': 17,
                }, 200),
                ('tick', 400),
            ],
        )

        self.assertEqual(rendered['renderSnapshots'][0]['reason'], reason)
        self.assertEqual(rendered['renderSnapshots'][1]['reason'], reason)
        self.assertEqual(rendered['tickSnapshots'][0]['reason'], reason)

    @unittest.skipUnless(shutil.which('node'), 'node is needed to exercise dashboard JavaScript')
    def test_new_successful_frame_without_reason_clears_diagnostic(self):
        reason = 'No usable tags; gyro input is stale'
        rendered = render_dashboard_fixture(
            {
                'status': 'unavailable',
                'reason': reason,
                'frame_timestamp': 17,
            },
            {
                'status': 'tracking',
                'frame_timestamp': 18,
                'position_m': [0, 0, 1],
                'rotation_camera_to_field': [
                    [1, 0, 0],
                    [0, 1, 0],
                    [0, 0, 1],
                ],
            },
            event_times=[100, 200],
        )

        self.assertEqual(rendered['renderSnapshots'][0]['reason'], reason)
        self.assertEqual(rendered['renderSnapshots'][1]['reason'], '')

    @unittest.skipUnless(shutil.which('node'), 'node is needed to exercise dashboard JavaScript')
    def test_explicit_empty_reason_clears_diagnostic_on_same_frame(self):
        rendered = render_dashboard_fixture(
            {
                'status': 'unavailable',
                'reason': 'previous diagnostic',
                'frame_timestamp': 17,
            },
            {
                'status': 'connected',
                'reason': '',
                'frame_timestamp': 17,
            },
            event_times=[100, 200],
        )

        self.assertEqual(rendered['renderSnapshots'][1]['reason'], '')

    @unittest.skipUnless(shutil.which('node'), 'node is needed to exercise dashboard JavaScript')
    def test_stale_and_invalid_frames_clear_hives_to_not_visible(self):
        visible = {
            'status': 'tracking',
            'position_m': [0, 0, 1],
            'rotation_camera_to_field': [
                [1, 0, 0],
                [0, 1, 0],
                [0, 0, 1],
            ],
            'hive_delta_deg': {'red': 0, 'blue': -8},
            'tip': {'red': 'audience side down', 'blue': 'opposite side down'},
        }
        for status in ('stale', 'no usable pose'):
            with self.subTest(status=status):
                rendered = render_dashboard_fixture(visible, {'status': status})

                self.assertEqual(rendered['redAngle'], 'Angle —')
                self.assertEqual(rendered['redTip'], 'Tip not visible')
                self.assertEqual(rendered['blueAngle'], 'Angle —')
                self.assertEqual(rendered['blueTip'], 'Tip not visible')

    @unittest.skipUnless(shutil.which('node'), 'node is needed to exercise dashboard JavaScript')
    def test_null_position_component_suppresses_marker_and_camera_height(self):
        valid = {
            'status': 'tracking',
            'position_m': [0, 0, 1],
            'rotation_camera_to_field': [
                [1, 0, 0],
                [0, 1, 0],
                [0, 0, 1],
            ],
        }
        malformed = {
            'status': 'tracking',
            'position_m': [1, None, 3],
            'rotation_camera_to_field': [1, 0, 0, 0, 1, 0, 0, 0, 1],
        }
        rendered = render_dashboard_fixture(valid, malformed)

        self.assertEqual(rendered['markerVisibility'], 'hidden')
        self.assertEqual(rendered['cameraHeight'], '—')

    def test_events_stream_serializes_snapshot_as_json_sse(self):
        state = {'status': 'tracking', 'pipeline_index': 9}
        self.service.feed.publish(state)
        _, revision = self.service.feed.snapshot()
        connection = http.client.HTTPConnection(self.host, self.port, timeout=1)
        connection.request('GET', '/events')
        response = connection.getresponse()
        self.assertEqual(response.status, 200)
        self.assertIn('text/event-stream', response.getheader('Content-Type'))
        lines = []
        while True:
            line = response.fp.readline()
            if line in (b'\r\n', b'\n'):
                break
            lines.append(line.decode().strip())
        payload = json.loads(next(line[6:] for line in lines if line.startswith('data: ')))
        self.assertEqual(payload, {'revision': revision, 'state': state})
        connection.close()

    def test_camera_host_post_validates_updates_local_host_and_rejects_other_routes(self):
        status, _, body = self.request('POST', '/camera-host', {'host': '   '})
        self.assertEqual(status, 400)
        self.assertIn(b'host', body)

        status, _, body = self.request(
            'POST', '/camera-host', {'host': 'limelight-2.local'})
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(body), {'host': 'limelight-2.local'})
        self.assertEqual(self.service.camera_host, 'limelight-2.local')
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline and len(self.connector.calls) < 2:
            time.sleep(0.01)
        self.assertEqual(
            [url for url, _ in self.connector.calls],
            ['ws://limelight.local:5806', 'ws://limelight-2.local:5806'],
        )

        self.assertEqual(self.request('GET', '/missing')[0], 404)
        self.assertEqual(self.request('GET', '/camera-host')[0], 405)
        self.assertEqual(self.request('PUT', '/events')[0], 405)
        self.assertTrue(all(urlsplit(url).port == 5806 for url, _ in self.connector.calls))


if __name__ == '__main__':
    unittest.main()
