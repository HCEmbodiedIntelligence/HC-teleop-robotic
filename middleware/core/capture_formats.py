"""The saved recording choice and the independently uploaded artifacts it creates."""

SOURCE_FORMATS = {'mcap': 'MCAP', 'lerobot': 'LEROBOT_V3', 'mcap_mp4': 'CAPTURE_BUNDLE'}


def artifact_formats(save_format):
    return ('mcap', 'lerobot') if save_format == 'both' else (save_format,)


def upload_formats(job):
    # Older both recordings uploaded MCAP only. Never change a saved choice.
    return artifact_formats(job.get('upload_format') or ('mcap' if job['format'] == 'both' else job['format']))


def job_artifact_formats(job):
    return tuple(dict.fromkeys((*upload_formats(job), *artifact_formats(job['format']))))


def artifact_identity(job, fmt):
    # Preserve the ID of the independently selected primary upload, also on replay.
    return job['recording_id'] + ('-' + fmt if fmt != upload_formats(job)[0] else '')


def artifact_snapshot(job, fmt):
    if fmt == upload_formats(job)[0]:
        return job.get('capture_snapshot')
    return job.get('capture_snapshots', {}).get(SOURCE_FORMATS[fmt])


def lerobot_snapshot(metadata):
    import json
    snapshots = json.loads(metadata.get('capture_snapshots') or '{}')
    if snapshots.get('LEROBOT_V3'):
        return snapshots['LEROBOT_V3']
    snapshot = json.loads(metadata.get('capture_snapshot') or 'null')
    if snapshot:
        from humanoid_upload.capture_plan import validate_snapshot
        validate_snapshot(snapshot)
    return snapshot if snapshot and snapshot['source_format'] == 'LEROBOT_V3' else None


def frozen_motion_projection(metadata):
    from .motion_capture_projection import MOTION_CAPTURE_KEY, projection_for_capture
    if MOTION_CAPTURE_KEY not in metadata:
        return None
    import json
    from humanoid_upload.capture_plan import validate_snapshot
    primary = validate_snapshot(json.loads(metadata['capture_snapshot']), recording_id=metadata.get('recording_id'))
    other = lerobot_snapshot(metadata)
    if other:
        other = validate_snapshot(other, source_format='LEROBOT_V3')
    return projection_for_capture(metadata, primary, other)


def prepare_motion_metadata(metadata, ros_config):
    from pathlib import Path
    import json
    from .motion_capture_projection import MOTION_CAPTURE_KEY, capture_backend
    for key in (MOTION_CAPTURE_KEY, 'hc_capture_driver_backend', 'hc_capture_driver_revision'):
        metadata.pop(key, None)
    if metadata.get('capture_mode'):
        return False
    info = json.loads(metadata.get('robot_api_info') or '{}')
    servo_profile = ros_config.get('servo_j_profile')
    if (servo_profile and Path(servo_profile).name == info.get('profile_id') == metadata.get('profile_id')
            and info.get('recording', {}).get('schema') == 'hc-servoj-recording/v1'
            and info.get('endpoints', {}).get('grip_targets')):
        # Only task metadata identifies v23's native raw observation. Its
        # public robot API still describes the public ServoJ measurement.
        info['recording']['state']['name_domain'] = 'model_name'
        metadata.update(hc_capture_driver_backend='v23', hc_capture_driver_revision=info['revision'],
                        robot_api_info=json.dumps(info, separators=(',', ':')))
    return bool(capture_backend(metadata, info))
