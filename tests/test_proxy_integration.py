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
                 startup='gps', cache_path=None, baseline_verified=None, extra_config='', params=None, log_dir=None,
                 device_link=False):
        self.master, slave = pty.openpty()
        os.set_blocking(self.master, False)
        # device_link: the proxy is given a NAME (a symlink) for the port, as /dev/ttyUSB0 is a name for
        # whatever adapter is plugged in, so that unplug()/replug() can take the port away and bring it back.
        self.device=os.ttyname(slave);self.spare_slave=None
        if device_link:
            self.device=str(tmp_path/'ttyLINK');os.symlink(os.ttyname(slave),self.device)
        config = Path(os.environ.get('VNAV_TEST_CONFIG',str(ROOT/'config/navigation.conf'))).read_text()
        if verified:config = config.replace('= false', '= true', 3)
        config = config.replace('auto_calibration = true', 'auto_calibration = '+str(auto_calibration).lower())
        config = config.replace('startup_mode = auto', 'startup_mode = '+startup)
        if baseline_verified is False:
            config = config.replace('gps_baseline_reference_verified = true','gps_baseline_reference_verified = false')
        self.cache_path=Path(cache_path) if cache_path is not None else tmp_path/'origin.bin'
        config+='\norigin_cache_file = '+str(self.cache_path)+'\n'
        self.log_dir=Path(log_dir) if log_dir is not None else tmp_path/'session-logs'
        if 'log_enabled' in config:  # the session-log keys exist only in the modified proxy; keep the original binary runnable
            extra_config='log_dir = '+str(self.log_dir)+'\n'+extra_config
        for line in filter(None,(l.strip() for l in extra_config.splitlines())):  # replace a key if present, else add it
            key=line.split('=')[0].strip()
            lines=config.splitlines()
            if any(l.split('=')[0].strip()==key for l in lines if not l.lstrip().startswith('#')):
                config='\n'.join(line if (l.split('=')[0].strip()==key and not l.lstrip().startswith('#')) else l for l in lines)+'\n'
            else:config+=line+'\n'
        self.params=dict(PARAMS);self.params.update(params or {})
        self.firmware=firmware
        self.path = str(tmp_path/'pose.sock')
        for key, value in [('pose_socket',self.path),('reset_counter_file',str(tmp_path/'reset')),('csv_log',str(tmp_path/'poses.csv')),('alignment_report',str(tmp_path/'alignment.json'))]:
            config = '\n'.join(f'{key} = {value}' if line.startswith(key+' =') else line for line in config.splitlines())+'\n'
        config_path=tmp_path/'config';config_path.write_text(config)
        self.log=open(tmp_path/'proxy.log','w')
        self.proc=subprocess.Popen([os.environ.get('VNAV_PROXY_BINARY',str(ROOT/'mavlink_udp')),self.device,str(config_path)],stdout=self.log,stderr=subprocess.STDOUT)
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
        self.fc_p=(10,20,-3);self.fc_v=(0,0,0)   # EKF position / velocity (NED) reported by the synthetic FC
        self.statustexts=[]   # (monotonic time, severity, text) of every STATUSTEXT the proxy sent to the FC
        self.input_q=(math.cos(math.pi/12),0,0,math.sin(math.pi/12))
        # messages = REAL navigation ODOMETRY only. Keep-alives (quality -1, never consumed by the EKF) go to
        # keepalives; all_odometry has both, so "no gap of any kind" can be asserted on what ArduPilot's
        # 300 ms VisOdom timer actually sees.
        self.messages=[];self.keepalives=[];self.all_odometry=[];self.send_heartbeat=True
        self.offset=time.monotonic_ns()-5_000_000_000
        self.last_telemetry=self.last_pose=0;self.corrupt=False;self.age_ns=60_000_000;self.healthy=True
        self.sensor_tick=None;self.produce_pose=True
    def send(self, m):
        if self.master is None: return   # unplugged: the autopilot's bytes go nowhere
        try: os.write(self.master,m.pack(self.encoder))
        except BlockingIOError: pass
    def unplug(self):
        """The serial adapter vanishes: the proxy's descriptor hangs up and its device name disappears."""
        os.close(self.master);self.master=None;os.unlink(self.device)
        if self.spare_slave is not None:os.close(self.spare_slave);self.spare_slave=None
    def replug(self):
        """The adapter is back under the same name (a new pty behind it)."""
        self.master,self.spare_slave=pty.openpty();os.set_blocking(self.master,False)
        os.symlink(os.ttyname(self.spare_slave),self.device)
    def telemetry(self):
        now=time.monotonic_ns();boot=(now-self.offset)//1_000_000
        if self.send_heartbeat:
            self.send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR,mav.MAV_AUTOPILOT_ARDUPILOTMEGA,
                mav.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0,0,mav.MAV_STATE_STANDBY,3))
        if self.send_attitude:
            self.send(mav.MAVLink_attitude_quaternion_message(boot,math.cos(self.att_yaw/2),0,0,math.sin(self.att_yaw/2),0,0,0))
        if self.send_position:
            self.send(mav.MAVLink_local_position_ned_message(boot,*self.fc_p,*self.fc_v))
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
            if key in self.params:self.send(mav.MAVLink_param_value_message(key.encode(),self.params[key],mav.MAV_PARAM_TYPE_REAL32,len(self.params),0))
        elif m.get_type()=='COMMAND_LONG' and m.command==mav.MAV_CMD_REQUEST_MESSAGE:
            if int(m.param1)==mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
                self.send(mav.MAVLink_autopilot_version_message(0,self.firmware,0,0,0,bytes(8),bytes(8),bytes(8),0,0,0,uid2=self.uid2))
            elif int(m.param1)==mav.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN and self.fc_origin is not None:
                self.send(mav.MAVLink_gps_global_origin_message(*self.fc_origin))
        elif m.get_type()=='SET_GPS_GLOBAL_ORIGIN':
            self.origin_set_requests.append(m)
            if self.ack_origin and not self.armed and self.fc_origin is None:
                self.fc_origin=(m.latitude,m.longitude,m.altitude)
        elif m.get_type()=='STATUSTEXT':
            self.statustexts.append((time.monotonic(),m.severity,m.text.rstrip('\x00')))
        elif m.get_type()=='ODOMETRY':
            now=time.monotonic();self.all_odometry.append((now,m))
            (self.keepalives if m.quality==-1 else self.messages).append((now,m))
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
            if self.master is None:time.sleep(.003);continue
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
        self.log.close();self.sock.close()
        if self.master is not None:os.close(self.master)
        if self.spare_slave is not None:os.close(self.spare_slave)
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
    # Strict mode (calibrate_while_armed = false): the original "calibrate only while disarmed" policy.
    h=Harness(tmp_path,auto_calibration=True,extra_config='calibrate_while_armed = false')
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
    first=Harness(tmp_path,auto_calibration=True,extra_config='calibrate_while_armed = false')
    try:
        first.wait_for(lambda:len(first.messages)>5)
        initial=first.messages[-1][1].reset_counter
    finally:first.close()
    record=(tmp_path/'reset').read_bytes()
    second=Harness(tmp_path,auto_calibration=True,extra_config='calibrate_while_armed = false')
    try:
        second.armed=True;second.pump(4)
        assert not second.messages and (tmp_path/'reset').read_bytes()==record
        second.armed=False
        second.wait_for(lambda:len(second.messages)>5)
        assert second.messages[-1][1].reset_counter==(initial+1)%256
    finally:second.close()


# ---------------------------------------------------------------------------------------------------------
# ODOMETRY continuity. ArduPilot (AP_VisualOdom, 4.7.x) reports "PreArm: VisOdom: not healthy" when no ODOMETRY
# of ANY quality has arrived for 300 ms. The proxy's keep-alive (quality -1, never consumed by the EKF) is what
# bridges outages of the real data. These tests watch the gap between consecutive ODOMETRY messages as the FC
# would. The tolerance is 250 ms: 50 ms of margin under ArduPilot's 300 ms for scheduler jitter here.
# ---------------------------------------------------------------------------------------------------------
GAP_LIMIT_S = 0.25

def max_gap(stamps):
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    return max(gaps) if gaps else float('inf')

def gap_report(h, since=0.0):
    stamps = [t for t, _ in h.all_odometry if t >= since]
    # the silence since the LAST message counts too (otherwise a proxy that stops for good looks perfect)
    return max_gap(stamps + [time.monotonic()]), len(stamps)

def test_no_odometry_gap_through_every_fault(tmp_path):
    h = Harness(tmp_path)
    try:
        h.pump(4)
        h.proc.send_signal(signal.SIGUSR1); h.wait_for(lambda: len(h.messages) > 5)
        first = h.all_odometry[0][0] if h.all_odometry else None
        assert first is not None, 'no ODOMETRY at all in the first seconds\n' + (tmp_path / 'proxy.log').read_text()
        # Everything below is a data outage of the real pose stream. ODOMETRY of SOME kind must keep flowing.
        h.rc = 1500; h.pump(.4)
        h.corrupt = True; h.pump(1.0); h.corrupt = False                       # corrupted frames
        h.age_ns = 600_000_000; h.pump(1.0); h.age_ns = 60_000_000             # data too old to use
        h.healthy = False; h.pump(1.0); h.healthy = True                       # VINS reports failure
        h.generation += 1; h.pump(3.5)                                         # VINS reset: multi-second outage
        h.produce_pose = False; h.pump(2.0); h.produce_pose = True             # tracker/VINS dead entirely
        h.session += 1; h.counter = 0; h.pump(3.0)                             # new session: re-qualification
        gap, n = gap_report(h, first)
        print(f'\nODOMETRY gap test: {n} messages, {len(h.messages)} real, {len(h.keepalives)} keep-alive, max gap {gap*1000:.0f} ms')
        assert gap < GAP_LIMIT_S, f'ODOMETRY stopped for {gap*1000:.0f} ms (ArduPilot unhealthy at 300 ms)'
        # Real data and keep-alives are distinguishable, and real data is untouched by the keep-alive:
        assert all(m.quality == 90 for _, m in h.messages)
        assert len(h.keepalives) > 20
    finally: h.close()

def test_keepalive_is_inert_and_correctly_stamped(tmp_path):
    h = Harness(tmp_path)
    try:
        h.pump(5)
        assert len(h.keepalives) > 10, (tmp_path / 'proxy.log').read_text()
        qual_min = h.params['VISO_QUAL_MIN']
        for t_recv, m in h.keepalives:
            assert m.quality == -1 and m.quality < qual_min          # below VISO_QUAL_MIN: ArduPilot ignores it
            assert m.frame_id == mav.MAV_FRAME_LOCAL_FRD and m.child_frame_id == mav.MAV_FRAME_BODY_FRD
            assert (m.x, m.y, m.z, m.vx, m.vy, m.vz) == (0, 0, 0, 0, 0, 0)
            assert all(math.isnan(c) for c in m.pose_covariance) and all(math.isnan(c) for c in m.velocity_covariance)
            # stamped ~ max_measurement_age_s (0.2) + 10 ms in the past: never newer than any real pose
            age = (t_recv * 1e6 - m.time_usec) / 1e6
            assert 0.15 < age < 0.30, age
        assert not h.messages, 'keep-alives must not publish real data before calibration'
        # Rate: every ~100 ms when nothing else is flowing (starts once heartbeat, firmware and VISO_QUAL_MIN are known)
        gap, n = gap_report(h)
        span = h.all_odometry[-1][0] - h.all_odometry[0][0]
        assert gap < GAP_LIMIT_S and n >= 10 and 7 < (n - 1) / span < 13, (gap, n, span)
        print(f'\n{n} keep-alives at {(n-1)/span:.1f} Hz, max gap {gap*1000:.0f} ms')
    finally: h.close()

def test_keepalive_suppressed_while_real_data_flows(tmp_path):
    h = Harness(tmp_path)
    try:
        h.pump(4); h.proc.send_signal(signal.SIGUSR1); h.wait_for(lambda: len(h.messages) > 5)
        h.pump(.5)
        start = time.monotonic(); n_real = len(h.messages); n_ka = len(h.keepalives)
        h.pump(3)
        assert len(h.messages) - n_real > 40                       # real poses flowing (~20 Hz)
        assert len(h.keepalives) - n_ka <= 2, 'keep-alives must not be sent while real ODOMETRY is flowing'
    finally: h.close()

def test_keepalive_never_sent_when_unsafe(tmp_path):
    cases = {
        'disabled in config': dict(extra_config='keepalive_odometry = false'),
        'negative VISO_QUAL_MIN (quality -1 would reach the EKF)': dict(params={'VISO_QUAL_MIN': -5}),
        'firmware not audited': dict(firmware=0x040600ff),
    }
    for label, kwargs in cases.items():
        sub = tmp_path / label.split()[0]; sub.mkdir()
        h = Harness(sub, **kwargs)
        try:
            h.pump(4)
            assert not h.keepalives and not h.messages, (label, len(h.keepalives))
        finally: h.close()

def test_keepalive_stops_when_autopilot_heartbeat_stops(tmp_path):
    h = Harness(tmp_path)
    try:
        h.pump(4)
        assert len(h.keepalives) > 5
        h.send_heartbeat = False; h.pump(1.8)                      # heartbeat considered stale after 1.5 s
        mark = len(h.keepalives); h.pump(2.0)
        assert len(h.keepalives) == mark, 'must not claim vision health to a silent autopilot'
        h.send_heartbeat = True; h.pump(1.5)
        assert len(h.keepalives) > mark, 'must resume once the heartbeat returns'
    finally: h.close()


def test_session_logs_are_separate_timestamped_files(tmp_path):
    import re
    logs = tmp_path / 'shared-logs'
    line = re.compile(r'^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d\.\d{3}[+-]\d\d:\d\d t\+\d+\.\d{3} (DEBUG|INFO |WARN |ERROR) \S.*$')
    texts = []
    for n in range(2):                                   # two process starts of the same app
        sub = tmp_path / f'run{n}'; sub.mkdir()
        h = Harness(sub, log_dir=logs)
        try:
            h.pump(3.5)
            assert h.keepalives
        finally: h.close()
        files = sorted(logs.glob('*/mavlink_udp_*.log'))
        assert len(files) == n + 1, files                # one NEW file per start
        texts.append(files[-1].read_text())
    days = {f.parent.name for f in logs.glob('*/mavlink_udp_*.log')}
    assert all(re.fullmatch(r'\d{4}-\d\d-\d\d', d) for d in days)   # organised by date
    for text in texts:
        rows = text.splitlines()
        assert rows and all(line.match(r) for r in rows), [r for r in rows if not line.match(r)][:3]  # timestamp on EVERY line
        assert 'start app=mavlink_udp' in rows[0]
        active = [r for r in rows if 'keepalive: active' in r]           # why ODOMETRY is/was flowing is recorded
        assert active
        started = float(re.search(r' t\+(\d+\.\d+) ', active[0]).group(1))
        assert started < 1.5, f'keep-alive only active {started:.2f} s after process start'  # short window after a restart
        assert any('session: end' in r for r in rows)                    # SIGTERM shutdown is clean and recorded
    assert texts[0] != texts[1] and len({f.name for f in logs.glob('*/mavlink_udp_*.log')}) == 2


# ---------------------------------------------------------------------------------------------------------
# Pilot readiness messages (STATUSTEXT), configurable velocity gate, calibration while armed.
# ---------------------------------------------------------------------------------------------------------
def _calibrated(h):
    h.pump(4)
    h.proc.send_signal(signal.SIGUSR1)
    h.wait_for(lambda:len(h.messages)>5)

def _velocity_text(text, limit, low, high):
    """'VINS not ready: vel X>limit m/s' with low < X <= high. The proxy compares against the EKF velocity
    interpolated to the pose capture time, so the first failing sample after a step may lie anywhere on the step."""
    import re
    m=re.fullmatch(r'VINS not ready: vel (\d+\.\d\d)>%.2f m/s'%limit,text)
    return bool(m) and low<float(m.group(1))<=high+.005

def _publishing(h, seconds=1.0):
    before=len(h.messages);h.pump(seconds)
    return len(h.messages)-before>seconds*10 and time.monotonic()-h.messages[-1][0]<.3

def test_statustext_reports_each_ready_change_with_reason(tmp_path):
    h=Harness(tmp_path)
    try:
        h.pump(4)
        assert not h.statustexts,'nothing may be announced before the first ready change'
        h.proc.send_signal(signal.SIGUSR1)
        h.wait_for(lambda:any(t=='VINS ready' for _,_,t in h.statustexts),timeout=20)
        assert [s for _,s,t in h.statustexts if t=='VINS ready']==[mav.MAV_SEVERITY_INFO]
        assert _publishing(h)
        known=len(h.statustexts)
        h.fc_v=(0.7,0,0)   # EKF says 0.7 m/s north while VINS says 0: above the 0.5 m/s default
        h.wait_for(lambda:len(h.statustexts)>known,timeout=6)
        _,severity,text=h.statustexts[-1]
        assert _velocity_text(text,0.5,0.5,0.7) and severity==mav.MAV_SEVERITY_WARNING,h.statustexts
        stopped=len(h.messages);h.pump(1.0);assert len(h.messages)==stopped,'publication must stop while not ready'
        known=len(h.statustexts)
        h.fc_v=(0,0,0)
        h.wait_for(lambda:len(h.statustexts)>known,timeout=10)
        assert h.statustexts[-1][2]=='VINS ready' and h.statustexts[-1][1]==mav.MAV_SEVERITY_INFO
        assert _publishing(h)
        times=[t for t,_,_ in h.statustexts]
        assert all(b-a>=1.8 for a,b in zip(times,times[1:])),'min interval between messages not honoured'
        assert all(len(t)<=49 and t.isprintable() for _,_,t in h.statustexts)
        h.log.flush()
        assert 'statustext_tx=3' in (tmp_path/'proxy.log').read_text()
    finally:h.close()

def test_statustext_can_be_disabled(tmp_path):
    h=Harness(tmp_path,extra_config='statustext_enabled = false')
    try:
        _calibrated(h)
        h.fc_v=(0.7,0,0);h.pump(1.5);h.fc_v=(0,0,0);h.pump(4)
        assert not h.statustexts and 'STATUSTEXT' not in h.outbound_types
    finally:h.close()

def test_velocity_gate_limit_is_configurable(tmp_path):
    h=Harness(tmp_path,extra_config='handover_velocity_error_mps = 1.0')
    try:
        _calibrated(h)
        h.fc_v=(0.7,0,0)   # would stop publication at the 0.5 m/s default
        assert _publishing(h,2.0),'0.7 m/s disagreement must be tolerated with a 1.0 m/s limit'
        assert not [t for _,_,t in h.statustexts if 'not ready' in t]
        known=len(h.statustexts)
        h.fc_v=(1.3,0,0)
        h.wait_for(lambda:len(h.statustexts)>known,timeout=6)
        assert _velocity_text(h.statustexts[-1][2],1.0,1.0,1.3),h.statustexts
        stopped=len(h.messages);h.pump(1.0);assert len(h.messages)==stopped
        h.log.flush()
        session=''.join(f.read_text() for f in h.log_dir.glob('*/mavlink_udp_*.log'))
        assert 'handover_velocity_error_mps=1.000' in session and 'calibrate_while_armed=1' in session
        assert 'limit=1.000000 dVN' in (tmp_path/'proxy.log').read_text()
    finally:h.close()

def test_velocity_gate_range_is_validated(tmp_path):
    h=Harness(tmp_path,extra_config='handover_velocity_error_mps = 0.05')
    try:
        assert h.proc.wait(timeout=5)!=0
        h.log.flush()
        assert 'invalid config number handover_velocity_error_mps' in (tmp_path/'proxy.log').read_text()
    finally:h.close()

def test_gps_calibration_while_armed_default(tmp_path):
    h=Harness(tmp_path,auto_calibration=True)
    try:
        h.armed=True   # GPS source 1 (RC7 low), armed, vehicle stationary
        h.wait_for(lambda:len(h.messages)>5,timeout=25)
        assert (tmp_path/'alignment.json').exists()
        first=h.messages[-1][1].reset_counter
        # An in-flight VINS reset on source 1 is re-calibrated while still armed: exactly one new frame epoch.
        h.generation+=1;h.pump(.4);stopped=len(h.messages)
        h.wait_for(lambda:len(h.messages)>stopped+5,timeout=25)
        assert h.messages[-1][1].reset_counter==(first+1)%256
        assert json.loads((tmp_path/'alignment.json').read_text())['generation']==1
    finally:h.close()

def test_armed_calibration_never_runs_on_source2_and_cancels_when_source_changes(tmp_path):
    h=Harness(tmp_path,auto_calibration=True)
    try:
        h.armed=True;h.rc=1500   # armed on ExternalNav source 2 from the start
        h.pump(6)
        assert not h.messages and not (tmp_path/'alignment.json').exists(),'must not create a frame on source 2'
    finally:h.close()
    other=tmp_path/'cancel';other.mkdir()
    h=Harness(other,auto_calibration=True)
    try:
        h.armed=True
        h.wait_for(lambda:'collecting=1' in (other/'proxy.log').read_text(),timeout=20)   # armed collection really started
        h.pump(.5);assert not (other/'alignment.json').exists()
        h.rc=1500;h.pump(6)   # source 2 selected mid-collection (the window needs 3 s)
        assert not h.messages and not (other/'alignment.json').exists(),'collection must be cancelled on source 2'
        assert 'alignment_loss="initialization cancelled: source/arming/origin changed"' in (other/'proxy.log').read_text()
    finally:h.close()

def test_armed_calibration_waits_for_a_stationary_vehicle(tmp_path):
    h=Harness(tmp_path,auto_calibration=True)
    try:
        h.armed=True;h.fc_v=(1.0,0,0)   # armed and moving (EKF velocity 1 m/s)
        h.pump(6)
        assert not h.messages and not (tmp_path/'alignment.json').exists(),'must not calibrate while moving'
        h.fc_v=(0,0,0)
        h.wait_for(lambda:len(h.messages)>5,timeout=25)
    finally:h.close()

def test_strict_mode_keeps_disarmed_only_calibration(tmp_path):
    h=Harness(tmp_path,auto_calibration=True,extra_config='calibrate_while_armed = false')
    try:
        h.armed=True;h.pump(6)
        assert not h.messages and not (tmp_path/'alignment.json').exists()
        h.log.flush()
        assert 'initialization waiting for disarmed vehicle' in (tmp_path/'proxy.log').read_text()
        h.armed=False
        h.wait_for(lambda:len(h.messages)>5,timeout=25)
    finally:h.close()

# ---------------------------------------------------------------------------------------------------------
# Run-time files must never stop the bridge (reset counter, measurement CSV, alignment report).
# ---------------------------------------------------------------------------------------------------------
def _session_log_text(h):
    return ''.join(p.read_text() for p in h.log_dir.rglob('*.log'))

def test_unwritable_alignment_report_does_not_stop_navigation(tmp_path):
    (tmp_path/'alignment.json').mkdir()   # cannot be opened as a file
    h=Harness(tmp_path,auto_calibration=True)
    try:
        h.armed=True   # the in-flight case: armed on GPS source 1
        h.wait_for(lambda:len(h.messages)>5,timeout=25)
        assert _publishing(h)
        assert 'cannot write alignment report' in _session_log_text(h)
    finally:h.close()

def test_unusable_csv_does_not_stop_navigation(tmp_path):
    (tmp_path/'poses.csv').mkdir()
    h=Harness(tmp_path,auto_calibration=True)
    try:
        h.wait_for(lambda:len(h.messages)>5,timeout=25)
        assert _publishing(h)
        h.log.flush()
        assert 'measurement CSV disabled' in (tmp_path/'proxy.log').read_text()
    finally:h.close()

def test_csv_is_capped_and_rotated(tmp_path):
    (tmp_path/'poses.csv').write_bytes(b'x'*(1024*1024))   # an earlier run already filled it to the cap
    h=Harness(tmp_path,auto_calibration=True,extra_config='csv_max_mb = 1')
    try:
        h.wait_for(lambda:(tmp_path/'poses.csv.1').exists(),timeout=10)
        h.wait_for(lambda:len(h.messages)>5,timeout=25)
        assert (tmp_path/'poses.csv.1').stat().st_size>=1024*1024
        text=(tmp_path/'poses.csv').read_text()
        assert text.startswith('host_ns,') and 'x' not in text.splitlines()[1] and len(text.splitlines())>20
        assert _publishing(h)
    finally:h.close()

def _held_without_exiting(h, seconds):
    start=time.monotonic();h.pump(seconds)   # pump() asserts the proxy is still running
    assert not h.messages, 'navigation ODOMETRY was published although the reset counter is not saved'
    assert len(h.keepalives)>10
    first=h.all_odometry[0][0]
    gap,_=gap_report(h,max(first,start))
    assert gap<GAP_LIMIT_S, f'keep-alive stopped for {gap*1000:.0f} ms while publication was held'

def test_unreadable_reset_counter_holds_publication_then_recovers(tmp_path):
    (tmp_path/'reset').mkdir()   # cannot be opened as a file: unreadable at start-up
    h=Harness(tmp_path,auto_calibration=True)
    try:
        _held_without_exiting(h,9)
        assert all(m.reset_counter==0 for _,m in h.keepalives)
        text=_session_log_text(h)
        assert 'reset counter not saved' in text and 'publication is held' in text
        (tmp_path/'reset').rmdir()   # the operator fixes the file
        h.wait_for(lambda:len(h.messages)>5,timeout=10)
        assert h.messages[-1][1].reset_counter==1   # exactly one new frame epoch
        assert int.from_bytes((tmp_path/'reset').read_bytes(),'little')==1
        assert _publishing(h)
    finally:h.close()

def test_reset_counter_write_failure_holds_publication_then_recovers(tmp_path):
    import pytest
    try: os.mknod(tmp_path/'reset',0o600|__import__('stat').S_IFCHR,os.makedev(1,7))   # same device as /dev/full
    except (PermissionError,OSError): pytest.skip('needs permission to create a device node (run as root)')
    h=Harness(tmp_path,auto_calibration=True)
    try:
        _held_without_exiting(h,9)
        # The epoch that could not be saved is never announced to the autopilot, not even by a keep-alive.
        assert all(m.reset_counter==0 for _,m in h.keepalives)
        assert 'cannot be written (persist reset)' in _session_log_text(h)
        (tmp_path/'reset').unlink()   # space is back
        h.wait_for(lambda:len(h.messages)>5,timeout=10)
        assert h.messages[-1][1].reset_counter==1
        assert int.from_bytes((tmp_path/'reset').read_bytes(),'little')==1
    finally:h.close()


def _dropout(h, seconds):
    """Unplug for `seconds`, plug back in, and return how long real ODOMETRY took to resume after that."""
    h.unplug();h.pump(seconds)          # pump() asserts on every pass that the proxy is still running
    mark=len(h.messages);h.replug();back=time.monotonic()
    h.wait_for(lambda:len(h.messages)>mark,timeout=6)
    return h.messages[mark][0]-back

def test_serial_port_dropout_is_survived_by_the_same_process(tmp_path):
    """Flight of 8 Dec 2026: the USB serial adapter dropped out 13.5 s after arming, the proxy exited, the whole
    stack was restarted in the air and position never came back. Now the proxy keeps running, keeps its
    alignment, reopens the port and carries on, also while armed (when a new alignment would be impossible)."""
    h=Harness(tmp_path,device_link=True)
    try:
        _calibrated(h)
        assert _publishing(h)
        pid=h.proc.pid;epoch=h.messages[-1][1].reset_counter
        h.armed=True;h.pump(1.0)
        assert _publishing(h),'must be publishing while armed before the dropout'
        short=_dropout(h,.4)             # shorter than every staleness limit of the autopilot data
        assert short<.5,f'real ODOMETRY took {short:.2f} s to resume after a 0.4 s dropout'
        assert _publishing(h)
        long=_dropout(h,3.0)             # heartbeat, RC and attitude are all stale by the time the port is back
        assert long<2.0,f'real ODOMETRY took {long:.2f} s to resume after a 3 s dropout'
        assert _publishing(h)
        assert h.proc.poll() is None and h.proc.pid==pid,'the proxy must not have been restarted'
        assert all(m.reset_counter==epoch for _,m in h.messages),'same alignment, same frame epoch: no new reset'
        text=_session_log_text(h)
        assert '(loss 2)' in text and '(loss 3)' not in text and 'port reopened as' in text
        assert 'blocked: serial port to the autopilot lost' in text and 'suspended: serial port to the autopilot lost' in text
        assert 'bridge stopped' not in text and 'alignment lost' not in text
        status=[l for l in text.splitlines() if ' VNAV ' in l][-1]
        assert 'uart_connected=1' in status and 'uart_disconnects=2' in status and 'uart_reconnects=2' in status
    finally:h.close()

def test_serial_port_that_stays_away_is_retried_without_exiting(tmp_path):
    h=Harness(tmp_path,device_link=True)
    try:
        _calibrated(h)
        h.unplug();h.pump(5.0)           # five seconds with no port at all: still running, still retrying
        text=_session_log_text(h)
        assert 'port lost: UART disconnected' in text and 'port still missing after' in text
        assert 'bridge stopped' not in text
        mark=len(h.messages);h.replug()
        h.wait_for(lambda:len(h.messages)>mark,timeout=6)
        assert _publishing(h)
    finally:h.close()
