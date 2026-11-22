"""Pinned ArduCopter SITL + actual bridge, with synthetic ExternalNav.

All simulated GPS comes from ArduPilot's dual-UBlox simulator. No GPS injection,
pre-arm bypass, arming or mode commands. Disarmed protocol/transition validation;
this does NOT validate airborne controller response or flight failsafe actions.
"""
import argparse
import json
import math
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
from test_proxy_integration import PARAMS

def mul(a,b):
    w,x,y,z=a;v,i,j,k=b
    return (w*v-x*i-y*j-z*k,w*i+x*v+y*k-z*j,w*j-x*k+y*v+z*i,w*k+x*j-y*i+z*v)
def conj(a):return (a[0],-a[1],-a[2],-a[3])
def rotate(q,v):return mul(mul(q,(0,*v)),conj(q))[1:]

class SITLTest:
    def __init__(self, ap, work):
        self.ap=ap;self.work=work;work.mkdir(parents=True,exist_ok=True)
        if (work/'result.json').exists():(work/'result.json').unlink()
        self.gcs=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);self.gcs.bind(('127.0.0.1',14560));self.gcs.setblocking(False)
        self.relay=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);self.relay.bind(('127.0.0.1',14561));self.relay.setblocking(False)
        self.gcs_peer=self.relay_peer=None
        self.master,slave=pty.openpty();os.set_blocking(self.master,False)
        self.gcs_parser=mav.MAVLink(None);self.gcs_parser.robust_parsing=True
        self.proxy_parser=mav.MAVLink(None);self.proxy_parser.robust_parsing=True
        self.encoder=mav.MAVLink(None,srcSystem=255,srcComponent=190)
        self.sensor=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
        self.rc=1000;self.session=555;self.generation=0;self.seq=0;self.odom=[];self.commands=[];self.observations=[];self.texts=[];self.sim=None;self.first_sim=None;self.gps=None;self.version=None;self.source_events=[]
        self.last_rc=self.last_stream=self.last_sensor=0;self.quality=True;self.age_ns=60_000_000;self.invalid_yaw=False
        self.nw=mul((math.cos(.7/2),0,0,math.sin(.7/2)),(0,1,0,0));self.bi=(0,1,0,0)
        params=dict(PARAMS);params.update({'LOG_DISARMED':1,'LOG_BACKEND_TYPE':1,'SERIAL1_PROTOCOL':2,'SERIAL1_BAUD':1500,'VISO_DELAY_MS':0,
            'SIM_GPS1_VERR_X':.02,'SIM_GPS1_VERR_Y':.02,'SIM_GPS2_VERR_X':.02,'SIM_GPS2_VERR_Y':.02})
        self.params_path=work/'navigation.parm';self.params_path.write_text('\n'.join(f'{k} {v}' for k,v in params.items())+'\n')
        root=Path(__file__).resolve().parents[1]
        config=(root/'config/navigation.conf').read_text().replace('= false','= true',3).replace('gps_heading_instance = 0','gps_heading_instance = 1')
        self.pose_path=str(work/'pose.sock')
        for key,value in [('pose_socket',self.pose_path),('reset_counter_file',str(work/'reset')),('csv_log',str(work/'bridge.csv')),('alignment_report',str(work/'alignment.json'))]:
            config='\n'.join(f'{key} = {value}' if s.startswith(key+' =') else s for s in config.splitlines())+'\n'
        (work/'bridge.conf').write_text(config)
        self.ap_log=open(work/'sitl.log','w');self.proxy_log=open(work/'proxy.log','w')
        defaults=','.join(map(str,[ap/'Tools/autotest/default_params/copter.parm',ap/'Tools/autotest/default_params/copter-gps-for-yaw.parm',self.params_path]))
        self.sitl=subprocess.Popen([str(ap/'build/sitl/bin/arducopter'),'--model','quad','--speedup','1','--wipe','--defaults',defaults,'--serial0','udpclient:127.0.0.1:14560','--serial1','udpclient:127.0.0.1:14561'],cwd=work,stdout=self.ap_log,stderr=subprocess.STDOUT)
        self.proxy=subprocess.Popen([str(root/'mavlink_udp'),os.ttyname(slave),str(work/'bridge.conf')],stdout=self.proxy_log,stderr=subprocess.STDOUT)
        os.close(slave)
    def send(self,msg):
        if self.gcs_peer:self.gcs.sendto(msg.pack(self.encoder),self.gcs_peer)
    def param(self,name,value):self.send(mav.MAVLink_param_set_message(1,1,name.encode(),value,mav.MAV_PARAM_TYPE_REAL32))
    def receive(self,m):
        typ=m.get_type();now=time.monotonic()
        if typ=='SIM_STATE':
            self.sim=m
            if self.first_sim is None:self.first_sim=m
        elif typ=='GPS2_RAW':self.gps=m
        elif typ=='AUTOPILOT_VERSION':self.version=m.flight_sw_version
        elif typ=='STATUSTEXT':
            self.texts.append((now,m.text))
            if 'Using EKF Source Set' in m.text:self.source_events.append(m.text)
        elif typ in ('ATTITUDE_QUATERNION','LOCAL_POSITION_NED','EKF_STATUS_REPORT','HEARTBEAT'):
            self.observations.append((now,typ,m.to_dict()))
    def sensor_packet(self):
        if self.sim is None:return
        s=self.sim;origin=self.first_sim
        lat=getattr(s,'lat_int',0) or s.lat;lon=getattr(s,'lon_int',0) or s.lon
        lat0=getattr(origin,'lat_int',0) or origin.lat;lon0=getattr(origin,'lon_int',0) or origin.lon
        pn=((lat-lat0)*1e-7*math.pi/180*6378137,(lon-lon0)*1e-7*math.pi/180*6378137*math.cos(lat0*1e-7*math.pi/180),origin.alt-s.alt)
        q=mul(mul(conj(self.nw),(s.q1,s.q2,s.q3,s.q4)),self.bi)
        if self.invalid_yaw:q=(2,0,0,0)
        self.seq+=1
        data=wire.pose(session=self.session,sequence=self.seq,generation=self.generation,resets=self.generation,
            capture_ns=time.monotonic_ns()-self.age_ns,q=q,p=rotate(conj(self.nw),pn),v=rotate(conj(self.nw),(s.vn,s.ve,s.vd)),
            omega=rotate(conj(self.bi),(s.xgyro,s.ygyro,s.zgyro)),state=3 if self.quality else 5,quality=90 if self.quality else -1,flags=15 if self.quality else 7)
        try:self.sensor.sendto(data,self.pose_path)
        except (FileNotFoundError,ConnectionRefusedError):pass
    def pump(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            assert self.proxy.poll() is None,'bridge exited; see proxy.log'
            assert self.sitl.poll() is None,'SITL exited; see sitl.log'
            readable=select.select([self.gcs,self.relay,self.master],[],[],.005)[0]
            for fd in readable:
                if fd==self.gcs:
                    data,self.gcs_peer=self.gcs.recvfrom(65535)
                    for b in data:
                        msg=self.gcs_parser.parse_char(bytes([b]))
                        if msg:self.receive(msg)
                elif fd==self.relay:
                    data,self.relay_peer=self.relay.recvfrom(65535)
                    try:os.write(self.master,data)
                    except BlockingIOError:raise RuntimeError('PTY telemetry overrun')
                else:
                    try:data=os.read(self.master,65535)
                    except OSError:continue  # slave opens just after child startup
                    if self.relay_peer:self.relay.sendto(data,self.relay_peer)
                    for b in data:
                        msg=self.proxy_parser.parse_char(bytes([b]))
                        if msg and msg.get_type()=='ODOMETRY':self.odom.append((time.monotonic(),msg.to_dict()))
                        elif msg and msg.get_type()=='COMMAND_LONG':self.commands.append(msg.command)
            now=time.monotonic()
            if now-self.last_rc>.1:
                self.last_rc=now;self.send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_GCS,mav.MAV_AUTOPILOT_INVALID,0,0,mav.MAV_STATE_ACTIVE,3))
                self.send(mav.MAVLink_rc_channels_override_message(1,1,1500,1500,1000,1500,1900,1500,self.rc,1500))
            if now-self.last_stream>1:
                self.last_stream=now
                for ident in [mav.MAVLINK_MSG_ID_SIM_STATE,mav.MAVLINK_MSG_ID_ATTITUDE_QUATERNION,mav.MAVLINK_MSG_ID_LOCAL_POSITION_NED,mav.MAVLINK_MSG_ID_EKF_STATUS_REPORT,mav.MAVLINK_MSG_ID_GPS2_RAW]:
                    self.send(mav.MAVLink_command_long_message(1,1,mav.MAV_CMD_SET_MESSAGE_INTERVAL,0,ident,50000,0,0,0,0,0))
            if now-self.last_sensor>.05:self.last_sensor=now;self.sensor_packet()
    def wait_for(self,predicate,timeout=45):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            self.pump(.1)
            if predicate():return
        raise AssertionError('SITL condition timed out; see proxy.log and sitl.log')
    def close(self):
        for p in (self.proxy,self.sitl):
            p.terminate()
            try:p.wait(timeout=5)
            except subprocess.TimeoutExpired:p.kill();p.wait()
        self.ap_log.close();self.proxy_log.close();self.gcs.close();self.relay.close();self.sensor.close();os.close(self.master)

def metrics(observations,start,end):
    positions=[d for t,k,d in observations if start<=t<=end and k=='LOCAL_POSITION_NED']
    attitudes=[d for t,k,d in observations if start<=t<=end and k=='ATTITUDE_QUATERNION']
    yaws=[math.atan2(2*(d['q1']*d['q4']+d['q2']*d['q3']),1-2*(d['q3']**2+d['q4']**2)) for d in attitudes]
    yaw_step=max([abs(math.atan2(math.sin(b-a),math.cos(b-a)))*180/math.pi for a,b in zip(yaws,yaws[1:])]+[0])
    position_step=max([math.sqrt(sum((b[k]-a[k])**2 for k in ('x','y','z'))) for a,b in zip(positions,positions[1:])]+[0])
    speed=max([math.sqrt(sum(d[k]**2 for k in ('vx','vy','vz'))) for d in positions]+[0])
    return dict(samples=len(positions),max_yaw_step_deg=yaw_step,max_position_step_m=position_step,max_speed_mps=speed)

def main():
    p=argparse.ArgumentParser();p.add_argument('--ardupilot',required=True);p.add_argument('--work',required=True);args=p.parse_args()
    t=SITLTest(Path(args.ardupilot).resolve(),Path(args.work).resolve());results={};cycles=[]
    try:
        t.wait_for(lambda:t.gps is not None and t.gps.fix_type>=6 and 0<t.gps.yaw<=36000,60)
        t.pump(10);t.proxy.send_signal(signal.SIGUSR1);t.wait_for(lambda:len(t.odom)>5,45)
        assert t.version is None or t.version>>8==0x040700
        results['initial_odometry']=len(t.odom)
        for i in range(3):
            start=time.monotonic();t.rc=1500;t.pump(3);t.rc=1000;t.pump(3)
            cycles.append(metrics(t.observations,start,time.monotonic()))
        results['cycles']=cycles
        assert any('Set 2' in e for e in t.source_events),'RC7 middle never selected source 2'
        t.rc=1500;t.pump(2);before=len(t.odom);t.param('SIM_GPS1_ENABLE',0);t.param('SIM_GPS2_ENABLE',0);t.pump(4)
        assert len(t.odom)>before;results['gps_loss_external_continues']=True
        t.quality=False;t.pump(.4);before=len(t.odom);t.pump(1);assert len(t.odom)==before;results['both_failed_no_source_command']=True
        t.generation+=1;t.quality=True;t.pump(3);assert len(t.odom)==before;results['reset_blocks_until_realign']=True
        t.param('SIM_GPS1_ENABLE',1);t.param('SIM_GPS2_ENABLE',1);t.rc=1000;t.pump(10);t.proxy.send_signal(signal.SIGUSR1);t.wait_for(lambda:len(t.odom)>before+5,45)
        t.rc=1500;t.pump(2);t.age_ns=600_000_000;t.pump(.4);before=len(t.odom);t.pump(1);assert len(t.odom)==before;results['delayed_rejected']=True
        t.age_ns=60_000_000;t.invalid_yaw=True;t.pump(.4);before=len(t.odom);t.pump(1);assert len(t.odom)==before;results['invalid_quaternion_rejected']=True
        t.invalid_yaw=False;t.pump(3);t.rc=2000;t.pump(2);assert any('Set 3' in e for e in t.source_events);results['source3_gps_fallback_selected']=True
        assert mav.MAV_CMD_SET_EKF_SOURCE_SET not in t.commands
        results['source_events']=t.source_events;results['odometry_count']=len(t.odom)
        results['scope']='disarmed SITL, synthetic ExternalNav from simulation truth; no airborne/failsafe-action validation'
        for c in cycles:
            assert c['samples']>10 and c['max_yaw_step_deg']<5 and c['max_position_step_m']<.5 and c['max_speed_mps']<.5,c
        (t.work/'result.json').write_text(json.dumps(results,indent=2)+'\n');print(json.dumps(results,indent=2))
    finally:
        (t.work/'observations.json').write_text(json.dumps(t.observations)+'\n')
        (t.work/'statustext.json').write_text(json.dumps(t.texts)+'\n');t.close()
if __name__=='__main__':main()
