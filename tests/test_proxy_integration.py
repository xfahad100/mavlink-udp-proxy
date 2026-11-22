"""Real compiled proxy + PTY UART + Unix datagrams + independent MAVLink peer.

Uses a synthetic FC, not SITL. Run from this directory with pytest.
"""
import math
import json
import os
from pathlib import Path
import pty
import select
import signal
import socket
import subprocess
import time
from pymavlink.dialects.v20 import ardupilotmega as mav
import nav_protocol as wire

ROOT = Path(__file__).resolve().parents[1]
PARAMS = {
    'AHRS_EKF_TYPE':3, 'EK3_ENABLE':1, 'RC7_OPTION':90, 'EK3_SRC_OPTIONS':0,
    'VISO_TYPE':1, 'VISO_ORIENT':0, 'VISO_POS_X':0, 'VISO_POS_Y':0,
    'VISO_POS_Z':0, 'VISO_SCALE':1, 'VISO_QUAL_MIN':50, 'VISO_DELAY_MS':0,
    'VISO_POS_M_NSE':.2,'VISO_VEL_M_NSE':.1,'VISO_YAW_M_NSE':.2,
}
for source, values in {1:[3,1,3,3,2],2:[6,1,6,0,6],3:[3,1,3,3,2]}.items():
    PARAMS.update({f'EK3_SRC{source}_{key}':v for key,v in zip(['POSXY','POSZ','VELXY','VELZ','YAW'],values)})

class Harness:
    def __init__(self, tmp_path, verified=True, firmware=0x040700ff, auto_calibration=False,
                 startup='gps', cache_path=None, baseline_verified=None):
        self.master, slave = pty.openpty()
        os.set_blocking(self.master, False)
        config = Path(os.environ.get('VNAV_TEST_CONFIG',str(ROOT/'config/navigation.conf'))).read_text()
        if verified:config = config.replace('= false', '= true', 3)
        config = config.replace('auto_calibration = true', 'auto_calibration = '+str(auto_calibration).lower())
        config = config.replace('startup_mode = auto', 'startup_mode = '+startup)
        if baseline_verified is False:
            config = config.replace('gps_baseline_reference_verified = true','gps_baseline_reference_verified = false')
        self.cache_path=Path(cache_path) if cache_path is not None else tmp_path/'origin.bin'
        config+='\norigin_cache_file = '+str(self.cache_path)+'\n'
        self.firmware=firmware
        self.path = str(tmp_path/'pose.sock')
        for key, value in [('pose_socket',self.path),('reset_counter_file',str(tmp_path/'reset')),('csv_log',str(tmp_path/'poses.csv')),('alignment_report',str(tmp_path/'alignment.json'))]:
            config = '\n'.join(f'{key} = {value}' if line.startswith(key+' =') else line for line in config.splitlines())+'\n'
        config_path=tmp_path/'config';config_path.write_text(config)
        self.log=open(tmp_path/'proxy.log','w')
        self.proc=subprocess.Popen([os.environ.get('VNAV_PROXY_BINARY',str(ROOT/'mavlink_udp')),os.ttyname(slave),str(config_path)],stdout=self.log,stderr=subprocess.STDOUT)
        os.close(slave)
        self.encoder=mav.MAVLink(None,srcSystem=1,srcComponent=1)
        self.parser=mav.MAVLink(None);self.parser.robust_parsing=True
        self.sock=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
        self.counter=0;self.session=321;self.generation=0;self.rc=1000
        self.armed=False;self.gps_fix=6
        self.send_gps=True;self.send_attitude=True;self.send_position=True
        self.gps_yaw_cd=9000;self.gps_hacc_mm=500
        self.uid2=bytes(range(1,19));self.fc_origin=None;self.ack_origin=True
        self.origin_set_requests=[];self.outbound_types=[]
        self.att_yaw=math.pi/2;self.input_p=(0,0,0);self.input_v=(0,0,0)
        self.fc_p=(10,20,-3)
        self.input_q=(math.cos(math.pi/12),0,0,math.sin(math.pi/12))
        self.messages=[];self.offset=time.monotonic_ns()-5_000_000_000
        self.last_telemetry=self.last_pose=0;self.corrupt=False;self.age_ns=60_000_000;self.healthy=True
        self.sensor_tick=None;self.produce_pose=True
    def send(self, m):
        try: os.write(self.master,m.pack(self.encoder))
        except BlockingIOError: pass
    def telemetry(self):
        now=time.monotonic_ns();boot=(now-self.offset)//1_000_000
        self.send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR,mav.MAV_AUTOPILOT_ARDUPILOTMEGA,
            mav.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0,0,mav.MAV_STATE_STANDBY,3))
        if self.send_attitude:
            self.send(mav.MAVLink_attitude_quaternion_message(boot,math.cos(self.att_yaw/2),0,0,math.sin(self.att_yaw/2),0,0,0))
        if self.send_position:
            self.send(mav.MAVLink_local_position_ned_message(boot,*self.fc_p,0,0,0))
        if self.send_gps:
            self.send(mav.MAVLink_gps_raw_int_message(boot*1000,self.gps_fix,247000000,1210000000,100000,100,100,0,0,20,100000,self.gps_hacc_mm,500,100,0,self.gps_yaw_cd))
        flags=(mav.EKF_ATTITUDE|mav.EKF_VELOCITY_HORIZ|mav.EKF_POS_HORIZ_ABS) if self.send_position else 0
        self.send(mav.MAVLink_ekf_status_report_message(flags,.1,.1,.1,.1,.1))
        self.send(mav.MAVLink_rc_channels_message(boot,8,1500,1500,1000,1500,1500,1500,self.rc,1500,*([65535]*10),255))
    def respond(self, m):
        self.outbound_types.append(m.get_type())
        if m.get_type()=='TIMESYNC' and m.tc1==0:
            self.send(mav.MAVLink_timesync_message(time.monotonic_ns()-self.offset,m.ts1))
        elif m.get_type()=='PARAM_REQUEST_READ':
            key=m.param_id.rstrip('\x00')
            if key in PARAMS:self.send(mav.MAVLink_param_value_message(key.encode(),PARAMS[key],mav.MAV_PARAM_TYPE_REAL32,len(PARAMS),0))
        elif m.get_type()=='COMMAND_LONG' and m.command==mav.MAV_CMD_REQUEST_MESSAGE:
            if int(m.param1)==mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
                self.send(mav.MAVLink_autopilot_version_message(0,self.firmware,0,0,0,bytes(8),bytes(8),bytes(8),0,0,0,uid2=self.uid2))
            elif int(m.param1)==mav.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN and self.fc_origin is not None:
                self.send(mav.MAVLink_gps_global_origin_message(*self.fc_origin))
        elif m.get_type()=='SET_GPS_GLOBAL_ORIGIN':
            self.origin_set_requests.append(m)
            if self.ack_origin and not self.armed and self.fc_origin is None:
                self.fc_origin=(m.latitude,m.longitude,m.altitude)
        elif m.get_type()=='ODOMETRY':self.messages.append((time.monotonic(),m))
    def pump(self, seconds, send_pose=True):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            assert self.proc.poll() is None, 'proxy exited; inspect proxy.log'
            now=time.monotonic()
            if self.sensor_tick is not None:self.sensor_tick()
            if now-self.last_telemetry>=.02:self.last_telemetry=now;self.telemetry()
            if send_pose and self.produce_pose and now-self.last_pose>=.05:
                self.last_pose=now;self.counter+=1
                b=wire.pose(session=self.session,sequence=self.counter,generation=self.generation,resets=self.generation,
                    capture_ns=time.monotonic_ns()-self.age_ns,q=self.input_q,
                    p=self.input_p,v=self.input_v,state=3 if self.healthy else 5,quality=90 if self.healthy else -1,flags=15 if self.healthy else 7)
                if self.corrupt:b=b[:-1]+bytes([b[-1]^1])
                try:self.sock.sendto(b,self.path)
                except (FileNotFoundError,ConnectionRefusedError):pass
            if select.select([self.master],[],[],.003)[0]:
                try:data=os.read(self.master,65536)
                except (BlockingIOError,OSError):data=b''
                for byte in data:
                    msg=self.parser.parse_char(bytes([byte]))
                    if msg:self.respond(msg)
    def close(self):
        self.proc.terminate()
        try:self.proc.wait(timeout=3)
        except subprocess.TimeoutExpired:self.proc.kill();self.proc.wait()
        self.log.close();self.sock.close();os.close(self.master)
    def wait_for(self, predicate, timeout=15):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            self.pump(.1)
            if predicate():return
        raise AssertionError('condition timed out; inspect proxy.log')

def test_proxy_handoff_and_faults(tmp_path):
    h=Harness(tmp_path)
    try:
        h.pump(4)
        assert not h.messages, 'must not publish before calibration'
        h.proc.send_signal(signal.SIGUSR1);h.wait_for(lambda:len(h.messages)>5)
        assert len(h.messages)>5, (tmp_path/'proxy.log').read_text()
        m=h.messages[-1][1]
        assert m.frame_id==mav.MAV_FRAME_LOCAL_FRD and m.child_frame_id==mav.MAV_FRAME_BODY_FRD
        assert abs(m.x-10)<1e-4 and abs(m.y-20)<1e-4 and abs(m.z+3)<1e-4
        assert abs(2*math.atan2(m.q[3],m.q[0])-math.pi/2)<1e-5
        assert math.isnan(m.pose_covariance[0]) and math.isnan(m.velocity_covariance[0])
        assert m.quality==90 and m.reset_counter>0
        assert abs(m.time_usec-time.monotonic_ns()/1000)<200_000
        initial_reset=m.reset_counter
        # While Source 2 is active, an altered AHRS attitude must not feed back.
        h.rc=1500;h.att_yaw=2.1;h.pump(.4)
        assert abs(2*math.atan2(h.messages[-1][1].q[3],h.messages[-1][1].q[0])-math.pi/2)<1e-5
        h.input_v=(.3,0,0)
        h.pump(.1)
        m=h.messages[-1][1]
        # R_NW = yaw(120deg)*Rx(pi). q_NB=yaw(90deg).
        assert abs(m.vx-.3*math.sin(2*math.pi/3))<1e-5
        assert abs(m.vy-.15)<1e-5
        h.input_v=(0,0,0)
        h.corrupt=True;h.pump(.25);before=len(h.messages);h.pump(.3);assert len(h.messages)==before
        h.corrupt=False;h.age_ns=600_000_000;h.pump(.25);before=len(h.messages);h.pump(.3);assert len(h.messages)==before
        h.age_ns=60_000_000;h.healthy=False;h.pump(.3);before=len(h.messages);h.pump(.3);assert len(h.messages)==before
        h.healthy=True;h.generation+=1;h.pump(.5);before=len(h.messages);h.pump(2.5);assert len(h.messages)==before
        h.rc=1000;h.att_yaw=math.pi/2;h.pump(.3);h.proc.send_signal(signal.SIGUSR1);h.wait_for(lambda:len(h.messages)>before+5)
        assert len(h.messages)>before and h.messages[-1][1].reset_counter!=initial_reset
        h.session+=1;h.counter=0;h.pump(.3);before=len(h.messages);h.pump(2.5);assert len(h.messages)==before
        print('synthetic FC integration: calibration, frames, body velocity, frozen yaw, corruption, stale data, failed health, reset/session gating, recalibration PASS')
    finally:h.close()

def test_unverified_bench_calibration_blocks_publication(tmp_path):
    h=Harness(tmp_path,verified=False,firmware=0x040702ff)
    try:
        # Provisional yaw/position alignment must work with the reported static
        # tilt discrepancy, while all publication verification gates remain shut.
        cy,sy=math.cos(math.pi/12),math.sin(math.pi/12)
        cp,sp=math.cos(math.radians(4)),math.sin(math.radians(4))
        h.input_q=(cy*cp,-sy*sp,cy*sp,sy*cp)
        h.pump(4)
        h.proc.send_signal(signal.SIGUSR1)
        report=tmp_path/'alignment.json'
        h.wait_for(lambda:report.exists())
        h.pump(2.5)
        assert not h.messages,'unverified transform must never be published'
        h.log.flush()
        log=(tmp_path/'proxy.log').read_text()
        assert 'firmware_ok=1' in log and 'aligned=1' in log
        assert 'mounting=0' in log and 'baseline=0' in log and 'latency_verified=0' in log
    finally:h.close()

def test_slow_gps_reference_tracking_then_freeze(tmp_path):
    h=Harness(tmp_path)
    try:
        h.pump(4)
        h.proc.send_signal(signal.SIGUSR1)
        h.wait_for(lambda:len(h.messages)>5)
        start=time.monotonic()
        while time.monotonic()-start<20:
            elapsed=time.monotonic()-start
            h.fc_p=(10+0.04*elapsed,20,-3+0.1*elapsed)
            h.att_yaw=math.pi/2+math.radians(0.05*elapsed)
            h.pump(.1)
        assert time.monotonic()-h.messages[-1][0]<.3,'slow GPS wander stopped publication'
        last=h.messages[-1][1]
        assert abs(last.x-h.fc_p[0])<.3,'alignment remained latched to old GPS position'
        assert last.x>10.45,'GPS-follow correction was never applied'
        assert abs(last.z+3)<1e-5,'unfused barometer height must not drive VINS translation'
        heading=2*math.atan2(last.q[3],last.q[0])
        assert math.radians(.3)<heading-math.pi/2<math.radians(1.2)
        h.rc=1500
        h.pump(.3)
        frozen=h.messages[-1][1]
        h.fc_p=(h.fc_p[0]+.2,20,h.fc_p[2]+.2)
        h.att_yaw+=math.radians(.1)
        h.pump(.8)
        last=h.messages[-1][1]
        assert abs(last.x-frozen.x)<1e-6 and abs(last.y-frozen.y)<1e-6
        assert max(abs(a-b) for a,b in zip(last.q,frozen.q))<1e-6
    finally:h.close()

def test_automatic_alignment_waits_and_recovers_without_signals(tmp_path):
    import json
    h=Harness(tmp_path,auto_calibration=True)
    report=tmp_path/'alignment.json'
    try:
        h.armed=True;h.pump(4)
        assert not report.exists() and not h.messages
        h.armed=False;h.rc=1500;h.pump(1)
        assert not report.exists() and not h.messages
        h.rc=1000;h.gps_fix=0;h.pump(1)
        assert not report.exists() and not h.messages
        h.gps_fix=6;h.input_v=(.3,0,0);h.pump(1)
        assert not report.exists() and not h.messages
        h.input_v=(0,0,0);h.healthy=False;h.pump(1)
        assert not report.exists() and not h.messages
        h.healthy=True;h.age_ns=600_000_000;h.pump(1)
        assert not report.exists() and not h.messages
        h.age_ns=60_000_000
        h.wait_for(lambda:len(h.messages)>5)
        assert json.loads(report.read_text())['generation']==0
        old_reset=h.messages[-1][1].reset_counter
        h.armed=True;h.generation+=1;h.pump(.4)
        before=len(h.messages);h.pump(1)
        assert len(h.messages)==before
        assert json.loads(report.read_text())['generation']==0
        h.armed=False
        h.wait_for(lambda:len(h.messages)>before+5)
        assert json.loads(report.read_text())['generation']==1
        assert h.messages[-1][1].reset_counter!=old_reset
        h.rc=1500;h.session+=1;h.counter=0;h.pump(.4)
        before=len(h.messages);h.pump(1)
        assert len(h.messages)==before
        assert json.loads(report.read_text())['session']!=h.session
        h.rc=1000
        h.wait_for(lambda:len(h.messages)>before+5)
        assert json.loads(report.read_text())['session']==h.session
    finally:h.close()

def test_automatic_alignment_does_not_clear_verification_or_loop(tmp_path):
    h=Harness(tmp_path,verified=False,firmware=0x040702ff,auto_calibration=True)
    try:
        h.wait_for(lambda:(tmp_path/'alignment.json').exists())
        h.pump(3)
        assert not h.messages
        h.log.flush()
        log=(tmp_path/'proxy.log').read_text()
        assert log.count('automatic calibration started')==1
        assert 'aligned=1' in log and 'extrinsics verification required' in log
        assert 'mounting=0' in log and 'baseline=0' in log and 'latency_verified=0' in log
    finally:h.close()

def test_cached_origin_indoor_cold_boot_then_gps_return(tmp_path):
    outside=tmp_path/'outside';outside.mkdir()
    inside=tmp_path/'inside';inside.mkdir()
    cache=tmp_path/'origin.bin'
    coordinates=(123456789,-987654321,123450)
    recording=Harness(outside,cache_path=cache)
    try:
        recording.fc_origin=coordinates
        recording.wait_for(cache.exists)
        assert not recording.messages
        recorded=cache.read_bytes()
        assert len(recorded)==58 and (cache.stat().st_mode&0o777)==0o600
    finally:recording.close()
    h=Harness(inside,auto_calibration=True,startup='auto',cache_path=cache,baseline_verified=False)
    try:
        h.rc=1500;h.send_gps=False;h.send_attitude=False;h.send_position=False
        h.ack_origin=False
        h.wait_for(lambda:len(h.origin_set_requests)>=2)
        assert not h.messages and not (inside/'alignment.json').exists()
        assert h.fc_origin is None,'sending the origin request must not count as confirmation'
        h.send_gps=True;h.gps_fix=2;h.ack_origin=True
        h.wait_for(lambda:len(h.messages)>5)
        assert h.fc_origin==coordinates and cache.read_bytes()==recorded
        m=h.messages[-1][1]
        assert max(abs(x) for x in (m.x,m.y,m.z))<1e-4
        assert abs(2*math.atan2(m.q[3],m.q[0]))<1e-5
        assert m.frame_id==mav.MAV_FRAME_LOCAL_FRD and m.child_frame_id==mav.MAV_FRAME_BODY_FRD
        assert 'GPS_RAW_INT' not in h.outbound_types and 'GPS2_RAW' not in h.outbound_types
        h.armed=True
        h.send_gps=True;h.gps_fix=6;h.send_attitude=True;h.send_position=True
        h.fc_origin=(coordinates[0],coordinates[1],coordinates[2]+100)
        h.fc_p=(100,200,30);h.att_yaw=math.pi/2
        before=len(h.messages)
        h.pump(1)
        assert len(h.messages)>before+10 and time.monotonic()-h.messages[-1][0]<.3
        assert cache.read_bytes()==recorded,'origin cache writes must wait until disarmed'
        last=h.messages[-1][1]
        assert abs(last.x-m.x)<1e-6 and abs(last.y-m.y)<1e-6
        assert max(abs(a-b) for a,b in zip(last.q,m.q))<1e-6
        h.generation+=1;h.pump(.4)
        before=len(h.messages);h.pump(1)
        assert len(h.messages)==before
        h.armed=False
        h.wait_for(lambda:len(h.messages)>before+5)
        h.log.flush()
        log=(inside/'proxy.log').read_text()
        assert 'frame=indoor' in log and 'origin=1' in log and 'baseline=0' in log
    finally:h.close()

def test_indoor_without_cached_or_confirmed_origin_does_not_publish(tmp_path):
    h=Harness(tmp_path,auto_calibration=True,startup='indoor',baseline_verified=False)
    try:
        h.rc=1500;h.send_gps=False;h.send_attitude=False;h.send_position=False
        h.pump(6)
        assert not h.messages and not h.origin_set_requests
        assert not (tmp_path/'alignment.json').exists()
        h.log.flush()
        assert 'indoor origin unavailable' in (tmp_path/'proxy.log').read_text()
    finally:h.close()

def test_explicit_indoor_with_weak_3d_fix_and_current_origin(tmp_path):
    h=Harness(tmp_path,auto_calibration=True,startup='indoor',baseline_verified=False)
    try:
        h.rc=1500;h.gps_fix=3;h.gps_yaw_cd=65535;h.gps_hacc_mm=8000
        h.fc_origin=(123456789,-987654321,123450)
        h.send_attitude=False;h.send_position=False
        h.wait_for(lambda:len(h.messages)>5)
        assert not h.origin_set_requests,'must not replace an existing confirmed origin'
        assert abs(h.messages[-1][1].x)<1e-4
    finally:h.close()

def test_armed_source2_continuity_and_persistent_failure_evidence(tmp_path):
    h=Harness(tmp_path,firmware=0x040702ff,auto_calibration=True,startup='auto')
    try:
        h.wait_for(lambda:len(h.messages)>5)
        initial=h.messages[-1][1].reset_counter
        h.armed=True;h.rc=1500
        h.send_gps=False;h.send_position=False;h.send_attitude=False
        start=time.monotonic()
        while time.monotonic()-start<12:
            t=time.monotonic()-start
            h.input_p=(.2*math.sin(.3*t),.2*(math.cos(.3*t)-1),0)
            h.input_v=(.06*math.cos(.3*t),-.06*math.sin(.3*t),0)
            h.pump(.1)
            assert time.monotonic()-h.messages[-1][0]<.3
            assert h.messages[-1][1].reset_counter==initial
        count=len(h.messages)
        assert count>200,'armed Source 2 stream did not continue past the reported 7-second timeout'
        h.generation+=1;h.pump(.3)
        count=len(h.messages);h.pump(2)
        assert len(h.messages)==count,'must not realign after an in-flight VINS reset'
        evidence=[json.loads(line) for line in (tmp_path/'proxy-events.jsonl').read_text().splitlines()]
        failed=[e for e in evidence if e.get('event')=='status' and e.get('vins_generation')==1]
        assert failed and all(e['tx_hz']==0 for e in failed[-1:])
        assert failed[-1]['last_alignment_loss']=='estimator generation changed; reinitialization required'
        assert failed[-1]['vins_resets']==1 and failed[-1]['mav_reset']==initial
        assert failed[-1]['reject_counts']['navigation']>0 and failed[-1]['armed']==1
        assert failed[-1]['fc_boot_s']>0
        h.armed=False;h.rc=1000
        h.send_gps=True;h.send_position=True;h.send_attitude=True
        h.input_p=(0,0,0);h.input_v=(0,0,0)
        h.wait_for(lambda:len(h.messages)>count+5)
        assert h.messages[-1][1].reset_counter==(initial+1)%256
    finally:h.close()
    events=[json.loads(line) for line in (tmp_path/'proxy-events.jsonl').read_text().splitlines()]
    assert events[-1]['event']=='exit' and events[-1]['reason']=='normal shutdown'
    import sys
    output=subprocess.check_output([sys.executable,str(ROOT/'tools/analyze_proxy_log.py'),
                                    str(tmp_path/'proxy-events.jsonl'),'--json'],text=True)
    report=json.loads(output)
    assert report['process_starts']==1 and report['malformed_lines']==0
    assert report['armed_source2_zero_tx_intervals']
    assert report['armed_source2_zero_tx_intervals'][-1]['alignment_loss']=='estimator generation changed; reinitialization required'

def test_restart_while_armed_does_not_increment_output_reset_until_new_alignment(tmp_path):
    first=Harness(tmp_path,auto_calibration=True)
    try:
        first.wait_for(lambda:len(first.messages)>5)
        initial=first.messages[-1][1].reset_counter
    finally:first.close()
    record=(tmp_path/'reset').read_bytes()
    second=Harness(tmp_path,auto_calibration=True)
    try:
        second.armed=True;second.pump(4)
        assert not second.messages and (tmp_path/'reset').read_bytes()==record
        second.armed=False
        second.wait_for(lambda:len(second.messages)>5)
        assert second.messages[-1][1].reset_counter==(initial+1)%256
    finally:second.close()
