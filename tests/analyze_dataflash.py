"""Read-only DataFlash transition analysis; accepts real logs or SITL logs.

No flight-ready assertion is inferred from a log. Deltas include physical motion.
Source events 85/86/87 verified against ArduCopter-4.7.0 AP_Logger.h.
"""
import argparse
import json
import math
from pathlib import Path
from pymavlink import DFReader

def distance(a,b,keys):return sum((b[k]-a[k])**2 for k in keys)**.5
def analyze(path,window,core):
    reader=DFReader.DFReader_binary(str(path));rows=[];events=[];versions=[];errors=[];modes=[];poses=[];velocities=[];params={}
    while True:
        m=reader.recv_match(type=['XKF1','EV','MSG','ERR','MODE','VISP','VISV','PARM'])
        if m is None:break
        d=m.to_dict();kind=m.get_type()
        if kind=='XKF1' and m.C==core:rows.append(d)
        elif kind=='EV' and m.Id in (85,86,87):events.append(d)
        elif kind=='MSG' and ('ArduCopter' in m.Message or 'EKF Source' in m.Message):versions.append(m.Message)
        elif kind=='ERR' and m.ECode!=0:errors.append(d)
        elif kind=='MODE':modes.append(d)
        elif kind=='VISP':poses.append(d)
        elif kind=='VISV':velocities.append(d)
        elif kind=='PARM':params[m.Name]=m.Value
    transitions=[]
    for event in events:
        t=event['TimeUS'];selected=[r for r in rows if abs(r['TimeUS']-t)<=window*1e6]
        yaw=max([abs(math.degrees(math.atan2(math.sin(math.radians(b['Yaw']-a['Yaw'])),math.cos(math.radians(b['Yaw']-a['Yaw']))))) for a,b in zip(selected,selected[1:])]+[0])
        transitions.append(dict(time_s=t/1e6,source=event['Id']-84,samples=len(selected),max_yaw_step_deg=yaw,
            max_position_step_m=max([distance(a,b,('PN','PE','PD')) for a,b in zip(selected,selected[1:])]+[0]),
            max_velocity_step_mps=max([distance(a,b,('VN','VE','VD')) for a,b in zip(selected,selected[1:])]+[0]),
            max_speed_mps=max([sum(r[k]**2 for k in ('VN','VE','VD'))**.5 for r in selected]+[0])))
    used=[p for p in poses if p.get('Ign')==0]
    ages=[p['TimeUS']/1000-p['CTimeMS'] for p in poses]
    return dict(file=str(path),firmware=versions[:4],ekf_core=core,window_s=window,transitions=transitions,
        visual_pose_messages=len(poses),visual_velocity_messages=len(velocities),visual_pose_consumed=len(used),
        visual_reset_values=sorted(set(p['Rst'] for p in poses)),visual_quality_values=sorted(set(p['Q'] for p in poses)),
        visual_timestamp_age_ms=dict(min=min(ages) if ages else None,max=max(ages) if ages else None),
        nonzero_errors=errors,modes=modes,source_parameters={k:v for k,v in params.items() if k.startswith('EK3_SRC') or k.startswith('VISO') or k=='RC7_OPTION'},
        interpretation='Observed deltas include physical motion. Hardware provenance and stationary bench gates must be established separately.')
def main():
    p=argparse.ArgumentParser();p.add_argument('logs',nargs='+',type=Path);p.add_argument('--window-s',default=1.,type=float);p.add_argument('--core',default=0,type=int);p.add_argument('--output',type=Path);args=p.parse_args()
    result=[analyze(f,args.window_s,args.core) for f in args.logs];text=json.dumps(result,indent=2,allow_nan=False)+'\n'
    if args.output:args.output.write_text(text)
    else:print(text)
if __name__=='__main__':main()
