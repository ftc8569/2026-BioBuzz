"""Decode SnapScript result packets into camera-pose status data."""
import math

from hive_snapscript import UP_CAMERA, rz, tag_pose


def decode_snap_result(packet, camera_mount=UP_CAMERA):
    body = packet.get('Results', packet)
    if not isinstance(body, dict):
        body = {}
    output = body.get('PythonOut', [])
    try:
        values = [float(value) for value in output]
    except (TypeError, ValueError):
        values = []
    pipeline_index = body.get('pID')
    metadata = {'pipeline_index': pipeline_index}
    latency = body.get('tl')
    if (isinstance(latency, (int, float))
            and not isinstance(latency, bool)
            and math.isfinite(latency)):
        metadata['solve_ms'] = latency
    if len(values) != 8 or not all(math.isfinite(value) for value in values):
        return {
            'status': 'unavailable',
            'reason': 'No HIVE Python output; verify the configured SnapScript pipeline is active',
            **metadata,
        }

    if not values[0].is_integer() or values[0] < -1 or values[0] > 15:
        return {
            'status': 'unavailable',
            'reason': 'No HIVE Python output; verify the configured SnapScript pipeline is active',
            **metadata,
        }

    flags = int(values[0])
    if flags == -1:
        return {
            'status': 'synchronizing clocks',
            'reason': 'Waiting for clock acknowledgement; localization resumes afterward',
            **metadata,
        }
    if not flags & 1:
        return {
            'status': 'no usable pose',
            'reason': (
                'Tags/contours present but no valid fit: check camera mount and HIVE geometry'
                if body.get('ta', 0) > 0 else
                'No usable tag observations, or requested gyro input is stale'
            ),
            **metadata,
        }

    result = {
        'status': 'tracking',
        **metadata,
        'position_m': values[1:4],
        'hive_delta_deg': {},
        'tip': {},
        'frame_timestamp': body.get('ts'),
        'solve_ms': body.get('tl', 0),
    }
    if not flags & 8:
        angle = math.radians(values[4])
        rotation = (
            rz(angle - math.atan2(camera_mount[1, 0], camera_mount[0, 0]))
            @ camera_mount
        )
        result['rotation_camera_to_field'] = rotation.tolist()

    for color, bit, index, audience, opposite in (
        ('red', 2, 5, 34, 30),
        ('blue', 4, 6, 38, 42),
    ):
        if flags & bit:
            hive_angle = math.radians(values[index])
            result['hive_delta_deg'][color] = values[index]
            audience_height = sum(
                tag_pose(tag_id, hive_angle)[2, 3]
                for tag_id in range(audience, audience + 4)
            ) / 4
            opposite_height = sum(
                tag_pose(tag_id, hive_angle)[2, 3]
                for tag_id in range(opposite, opposite + 4)
            ) / 4
            delta = audience_height - opposite_height
            result['tip'][color] = (
                'transition/uncertain' if abs(delta) < .03 else
                'audience side down' if delta < 0 else
                'opposite side down'
            )
    return result
