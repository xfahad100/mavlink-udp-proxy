"""Actual VINS -> actual proxy -> isolated synthetic FC, with no hardware I/O."""
import json
import os
from pathlib import Path
import subprocess
import shutil
import socket
import tempfile
import time
import pytest
from sensor_fixture import SensorFixture
from test_proxy_integration import Harness
import nav_protocol as wire


def reset_events(path):
    return [json.loads(line.split('VINS_RESET ', 1)[1])
            for line in path.read_text().splitlines(keepends=True)
            if 'VINS_RESET ' in line and line.endswith('\n')]


def test_real_vins_idle_rotation_loss_and_indoor_recovery(tmp_path):
    binary = os.environ.get('VNAV_VINS_BINARY')
    if not binary:
        pytest.skip('Set VNAV_VINS_BINARY to test the native VINS executable')
    with tempfile.TemporaryDirectory(prefix='vio-', dir='/tmp') as directory:
        work = Path(directory)
        h = Harness(work, firmware=0x040702ff, startup='auto', auto_calibration=True, baseline_verified=False)
        paths = {key: str(work / (key + '.sock')) for key in ('imu', 'features', 'tracking')}
        paths['pose'] = h.path
        fixtures = Path(__file__).resolve().parent / 'fixtures'
        text = (fixtures / 'vins-navigation.conf').read_text()
        for key, value in [('imu_socket',paths['imu']),('feature_socket',paths['features']),
                           ('tracking_socket',paths['tracking']),('pose_socket',paths['pose'])]:
            text = '\n'.join(key+' = '+value if line.startswith(key+' =') else line for line in text.splitlines())+'\n'
        (work/'navigation.conf').write_text(text)
        yaml = (fixtures/'oak_d.yaml').read_text().replace('output_path: "/home/pi/Documents"', 'output_path: "'+directory+'"')
        (work/'oak.yaml').write_text(yaml)
        log = open(tmp_path/'vins.log', 'w')
        proc = subprocess.Popen([binary, str(work/'oak.yaml'), str(work/'navigation.conf')], stdout=log, stderr=subprocess.STDOUT)
        fixture = SensorFixture(paths, point_count=int(os.environ.get('VNAV_TEST_STEREO_POINTS', '24')))
        def produce_sensors():
            assert proc.poll() is None, 'VINS exited; inspect vins.log'
            fixture.tick()
        h.produce_pose=False;h.sensor_tick=produce_sensors
        h.rc=1500;h.send_gps=False;h.send_attitude=False;h.send_position=False
        h.fc_origin=(123456789,-987654321,123450)
        try:
            h.wait_for(lambda: len(h.messages)>5, timeout=25)
            assert proc.poll() is None
            initial=h.messages[-1][1].reset_counter
            h.armed=True
            motion_seconds=float(os.environ.get('VNAV_TEST_MOTION_SECONDS', '9'))
            assert motion_seconds>=9
            fixture.motion_start=fixture.elapsed+.2
            fixture.jitter_windows=[(fixture.elapsed+.3,fixture.elapsed+motion_seconds-1)]
            start=len(h.messages)
            for _ in range(round(motion_seconds*10)):
                h.pump(.1)
                assert proc.poll() is None
                assert time.monotonic()-h.messages[-1][0]<.3,'real VINS/proxy stream stopped during allowed gaps/rotation'
                assert h.messages[-1][1].reset_counter==initial
            assert len(h.messages)-start>motion_seconds*13
            moving=[message for _,message in h.messages[start:]]
            assert max(m.x for m in moving)-min(m.x for m in moving)>.15,'translation was not exercised'
            assert max(m.q[3] for m in moving)-min(m.q[3] for m in moving)>.1,'rotation was not exercised'
            fixture.loss=True
            h.pump(.4);stopped=len(h.messages)
            h.pump(3)
            assert len(h.messages)==stopped,'feature loss must stop ExternalNav publication'
            fixture.loss=False;fixture.freeze()
            h.pump(6)
            assert len(h.messages)==stopped,'armed VINS reset must not silently reinitialize the navigation frame'
            h.armed=False
            h.wait_for(lambda:len(h.messages)>stopped+5, timeout=20)
            assert h.messages[-1][1].reset_counter!=initial
            if (work/'proxy-events.jsonl').exists():
                events=[json.loads(line) for line in (work/'proxy-events.jsonl').read_text().splitlines()]
                assert any(e.get('last_alignment_loss')=='estimator generation changed; reinitialization required' for e in events)
            assert 'GPS_RAW_INT' not in h.outbound_types and 'GPS2_RAW' not in h.outbound_types
            events=reset_events(tmp_path/'vins.log')
            pairs={}
            for event in events:
                if event['actual_reset']:
                    pairs.setdefault(event['reset_id'],{})[event['phase']]=event
            assert pairs,'feature-loss reset must have diagnostic events'
            for pair in pairs.values():
                assert set(pair)=={'before','after'}
                before,after=pair['before'],pair['after']
                assert after['generation']==before['generation']+1
                assert after['state']==6 and after['first_imu_pose']==0
                assert before['reason']==after['reason'] and 'unspecified' not in before['reason']
                assert before['tracker_session']==after['tracker_session']==876
            assert any('pose_health_failure' in p['before']['reason'] and
                       'low_stereo' in p['before']['snapshot_checks'] for p in pairs.values())
            (tmp_path/'result.json').write_text(json.dumps(dict(scope='native VINS/proxy with synthetic stereo/IMU/FC; no hardware flight',
                messages=len(h.messages),stereo_points=fixture.point_count,motion_seconds=motion_seconds,
                initial_reset=initial,final_reset=h.messages[-1][1].reset_counter,
                injected_image_gaps=sum(dt>.1 for _,dt,_ in fixture.generated_images),
                reset_reasons=[p['before']['reason'] for p in pairs.values()]),indent=2)+'\n')
        finally:
            proc.terminate()
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
            log.close();fixture.close();h.close()
            for name in ['proxy.log','poses.csv','proxy-events.jsonl']:
                if (work/name).exists():shutil.copy2(work/name,tmp_path/name)


def test_real_vins_runs_on_left_only_corners_for_the_grace_period(tmp_path):
    """Far scene: the tracker still follows every corner but none has a stereo depth.

    VINS must keep publishing through a short spell (shorter than stereo_grace_s = 3 s), must get a
    fresh allowance once depth is back, and must stop publishing when the spell outlasts the allowance.
    Needs the native VINS executable (VNAV_VINS_BINARY), like the test above.
    """
    binary = os.environ.get('VNAV_VINS_BINARY')
    if not binary:
        pytest.skip('Set VNAV_VINS_BINARY to test the native VINS executable')
    with tempfile.TemporaryDirectory(prefix='vio-far-', dir='/tmp') as directory:
        work = Path(directory)
        h = Harness(work, firmware=0x040702ff, startup='auto', auto_calibration=True, baseline_verified=False)
        paths = {key: str(work / (key + '.sock')) for key in ('imu', 'features', 'tracking')}
        paths['pose'] = h.path
        fixtures = Path(__file__).resolve().parent / 'fixtures'
        text = (fixtures / 'vins-navigation.conf').read_text()
        for key, value in [('imu_socket',paths['imu']),('feature_socket',paths['features']),
                           ('tracking_socket',paths['tracking']),('pose_socket',paths['pose'])]:
            text = '\n'.join(key+' = '+value if line.startswith(key+' =') else line for line in text.splitlines())+'\n'
        (work/'navigation.conf').write_text(text)
        yaml = (fixtures/'oak_d.yaml').read_text().replace('output_path: "/home/pi/Documents"', 'output_path: "'+directory+'"')
        (work/'oak.yaml').write_text(yaml)
        log = open(tmp_path/'vins.log', 'w')
        proc = subprocess.Popen([binary, str(work/'oak.yaml'), str(work/'navigation.conf')], stdout=log, stderr=subprocess.STDOUT)
        fixture = SensorFixture(paths, point_count=int(os.environ.get('VNAV_TEST_STEREO_POINTS', '24')))
        def produce_sensors():
            assert proc.poll() is None, 'VINS exited; inspect vins.log'
            fixture.tick()
        h.produce_pose=False;h.sensor_tick=produce_sensors
        h.rc=1500;h.send_gps=False;h.send_attitude=False;h.send_position=False
        h.fc_origin=(123456789,-987654321,123450)
        def flowing(seconds, what):
            for _ in range(round(seconds*10)):
                h.pump(.1)
                assert proc.poll() is None
                assert time.monotonic()-h.messages[-1][0]<.3, what
                assert h.messages[-1][1].reset_counter==initial, what
        try:
            h.wait_for(lambda: len(h.messages)>5, timeout=25)
            assert proc.poll() is None
            initial=h.messages[-1][1].reset_counter
            h.armed=True
            fixture.motion_start=fixture.elapsed+.2
            flowing(3, 'stream must be running before the far scene starts')
            # 1. Two seconds without any stereo depth: inside the allowance, nothing may change.
            fixture.left_only=True
            before=len(h.messages)
            flowing(2, 'left-only corners inside the allowance must not stop ExternalNav publication')
            assert len(h.messages)-before>2*13
            assert all(m.quality>=50 for _,m in h.messages[before:])
            # 2. Depth returns: the allowance is renewed.
            fixture.left_only=False
            flowing(2, 'stream must continue when stereo depth returns')
            fixture.left_only=True
            flowing(2, 'a second short far scene must be tolerated like the first')
            # 3. It stays far: publication stops once the allowance (3 s) is used up.
            h.pump(1.6)
            stopped=len(h.messages)
            h.pump(1)
            assert len(h.messages)==stopped, 'left-only corners beyond stereo_grace_s must stop ExternalNav publication'
            h.pump(2.5)  # failure_s later VINS resets, exactly as it did before for low stereo
            events=[e for e in reset_events(tmp_path/'vins.log') if e['actual_reset'] and e['phase']=='before']
            assert any('pose_health_failure' in e['reason'] and 'low_stereo' in e['snapshot_checks'] for e in events)
            (tmp_path/'result-left-only.json').write_text(json.dumps(dict(
                scope='native VINS/proxy with synthetic left-only corners; no hardware flight',
                messages=len(h.messages), reset_reasons=[e['reason'] for e in events]),indent=2)+'\n')
        finally:
            proc.terminate()
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
            log.close();fixture.close();h.close()
            for name in ['proxy.log','poses.csv','proxy-events.jsonl']:
                if (work/name).exists():shutil.copy2(work/name,tmp_path/name)


def test_native_reset_reasons_for_input_faults(tmp_path):
    binary=os.environ.get('VNAV_VINS_BINARY')
    if not binary:
        pytest.skip('Set VNAV_VINS_BINARY to test the native VINS executable')
    fixtures=Path(__file__).resolve().parent/'fixtures'
    with tempfile.TemporaryDirectory(prefix='vio-reset-',dir='/tmp') as directory:
        work=Path(directory)
        config=(fixtures/'vins-navigation.conf').read_text()
        for key in ['imu','feature','tracking','pose']:
            config='\n'.join(key+'_socket = '+str(work/(key+'.sock')) if line.startswith(key+'_socket =') else line
                             for line in config.splitlines())+'\n'
        (work/'navigation.conf').write_text(config)
        (work/'oak.yaml').write_text((fixtures/'oak_d.yaml').read_text().replace('/home/pi/Documents',directory))
        log_path=tmp_path/'vins-reset.log'
        with log_path.open('w') as log:
            proc=subprocess.Popen([binary,str(work/'oak.yaml'),str(work/'navigation.conf')],stdout=log,stderr=subprocess.STDOUT)
            client=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
            def wait_for(predicate):
                deadline=time.monotonic()+8
                while time.monotonic()<deadline:
                    assert proc.poll() is None,log_path.read_text()
                    if predicate():return
                    time.sleep(.01)
                pytest.fail('Native reset evidence timed out: '+log_path.read_text())
            try:
                wait_for(lambda:(work/'tracking.sock').exists() and (work/'imu.sock').exists())
                client.sendto(wire.status(session=876,sequence=1),str(work/'tracking.sock'))
                client.sendto(wire.imu(session=876,sequence=1,sensor_ns=100_000_000_000,flags=6),str(work/'imu.sock'))
                time.sleep(.02)
                client.sendto(wire.imu(session=876,sequence=2,sensor_ns=100_050_000_000,flags=6),str(work/'imu.sock'))
                wait_for(lambda:any(e['phase']=='after' and e['actual_reset'] and 'imu_gap' in e['reason'] for e in reset_events(log_path)))
                client.sendto(wire.status(session=999,sequence=1),str(work/'tracking.sock'))
                wait_for(lambda:any(e['phase']=='after' and e['actual_reset'] and 'tracker_session_changed' in e['reason'] for e in reset_events(log_path)))
                # No IMU bracket is available after reset. Eight valid frames
                # fill the existing queue; the ninth must request its original
                # overflow reset and retain the queue size in the before log.
                for index in range(9):
                    client.sendto(wire.features([],session=999,sequence=index+1,
                        sensor_ns=101_000_000_000+index*50_000_000,flags=7),str(work/'feature.sock'))
                    time.sleep(.002)
                wait_for(lambda:any(e['phase']=='after' and e['actual_reset'] and 'feature_queue_overflow' in e['reason'] for e in reset_events(log_path)))
            finally:
                proc.terminate()
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:proc.kill();proc.wait()
                client.close()
        events=reset_events(log_path)
        actual=[e for e in events if e['actual_reset']]
        assert len(actual)==6
        gap_before,gap_after,tracker_before,tracker_after,queue_before,queue_after=actual
        assert [e['phase'] for e in actual]==['before','after']*3
        assert gap_before['reason']==gap_after['reason']=='imu_gap'
        assert gap_before['first_trigger']['interval_s']==pytest.approx(.05)
        assert gap_before['imu_queue']==2 and gap_after['imu_queue']==0
        assert gap_before['generation']==0 and gap_after['generation']==1
        assert tracker_before['reason']==tracker_after['reason']=='tracker_session_changed'
        assert tracker_before['first_trigger']['previous_tracker_session']==876
        assert tracker_before['first_trigger']['tracker_session']==999
        assert tracker_after['generation']==2 and tracker_after['state']==6
        assert queue_before['reason']==queue_after['reason']=='feature_queue_overflow'
        assert queue_before['feature_queue']==8 and queue_after['feature_queue']==0
        assert queue_after['generation']==3 and queue_after['first_imu_pose']==0
        assert any(e['reason']=='startup' and not e['actual_reset'] for e in events)
        assert any(e['reason']=='shutdown' and not e['actual_reset'] for e in events)
