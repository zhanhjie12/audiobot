"""Read-only flight recorder. Never publishes goals, velocities or e-stop releases."""
import argparse
import json
import math
from pathlib import Path
import time
import yaml
import rclpy
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path as NavPath
from nav2_msgs.msg import CollisionMonitorState
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener

parser=argparse.ArgumentParser();parser.add_argument('--seconds',type=float,default=120)
parser.add_argument('--until-stop',action='store_true',help='可选：一次运动后锁存停车即结束；默认记录完整时间窗')
args=parser.parse_args()
ROOT = Path(__file__).resolve().parents[1]
directory = ROOT / 'app/runtime/diagnostics'
directory.mkdir(parents=True, exist_ok=True)
path=directory/('drive_attempt_'+time.strftime('%Y%m%d_%H%M%S')+'.jsonl')
rclpy.init();node=rclpy.create_node('auditbot_passive_drive_recorder')
tf_buffer=Buffer();tf_listener=TransformListener(tf_buffer,node)
latest={};received={};samples=[];invalid=0
config=yaml.safe_load((ROOT / 'app/brain/config_exhibit.yaml').read_text())
zone=config['arena']['zones']['A'];arena_start=config['arena']['start']
goal_x,goal_y=zone['x']+zone['w']/2,zone['y']+zone['h']/2
route_dx,route_dy=goal_x-arena_start['x'],goal_y-arena_start['y']
route_length=math.hypot(route_dx,route_dy)
def store(key,data):latest[key]=data;received[key]=time.monotonic()
def motor(message):
    global invalid
    try:data=json.loads(message.data)
    except ValueError:invalid+=1;return
    store('motor',{k:data.get(k) for k in ('estop','active','fault','target','measured','duty','encoder_counts',
          'battery_v','driver_error','accepted','rx','ros_errors','dt_ms')})
def odom(message):
    p=message.pose.pose;q=p.orientation;v=message.twist.twist
    store('odom',{'x':p.position.x,'y':p.position.y,'yaw':math.atan2(2*q.w*q.z,1-2*q.z*q.z),
                  'velocity':[v.linear.x,v.linear.y,v.angular.z]})
def scan(message):
    count=0
    for i,r in enumerate(message.ranges):
        if math.isfinite(r) and message.range_min<=r<=message.range_max:
            angle=message.angle_min+i*message.angle_increment
            if abs(.01+r*math.cos(angle))<.145 and abs(r*math.sin(angle))<.105:count+=1
    store('scan_body_points',count)
def plan(message):
    points=[[p.pose.position.x,p.pose.position.y] for p in message.poses]
    if not points:return
    store('nav_plan',{'frame':message.header.frame_id,'count':len(points),
        'first':points[0],'last':points[-1],
        'max_forward_deviation_m':max(((x-arena_start['x'])*route_dy-(y-arena_start['y'])*route_dx)/route_length for x,y in points),
        'points':points[::max(1,len(points)//24)]})
def localization(message):
    p=message.pose.pose;q=p.orientation
    store('amcl',{'pose':[p.position.x,p.position.y,math.atan2(2*q.w*q.z,1-2*q.z*q.z)],
        'variance':[message.pose.covariance[i] for i in [0,7,35]],
        'source_stamp':message.header.stamp.sec+message.header.stamp.nanosec/1e9})
for topic in ['/nav/cmd_vel','/nav/cmd_vel_smoothed','/cmd_vel_raw','/cmd_vel']:
    node.create_subscription(Twist,topic,lambda m,key=topic:store(key,[m.linear.x,m.linear.y,m.angular.z]),qos_profile_sensor_data)
node.create_subscription(String,'/motor_status',motor,qos_profile_sensor_data)
node.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data)
node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
node.create_subscription(NavPath,'/plan',plan,qos_profile_sensor_data)
node.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',localization,10)
node.create_subscription(CollisionMonitorState,'/collision_monitor_state',
    lambda m:store('collision',{'action':m.action_type,'polygon':m.polygon_name}),qos_profile_sensor_data)
start=time.monotonic();attempt=False;last_nonzero=None
print(json.dumps({'recording':str(path),'seconds':args.seconds,'motion_commands_sent':0}),flush=True)
try:
    with path.open('w') as output:
        next_sample=start
        while time.monotonic()-start<args.seconds:
            rclpy.spin_once(node,timeout_sec=.02);now=time.monotonic()
            if now<next_sample:continue
            next_sample=now+.1
            try:
                transform=tf_buffer.lookup_transform('map','base_link',rclpy.time.Time())
                p=transform.transform.translation;q=transform.transform.rotation
                store('map_pose',{'pose':[p.x,p.y,math.atan2(2*q.w*q.z,1-2*q.z*q.z)],
                    'source_stamp':transform.header.stamp.sec+transform.header.stamp.nanosec/1e9})
            except Exception:
                pass
            row={'elapsed_s':round(now-start,3),'unix_s':time.time(),**latest,
                 'ages_s':{k:round(now-v,3) for k,v in received.items()}}
            output.write(json.dumps(row)+'\n');output.flush();samples.append(row)
            command=latest.get('/nav/cmd_vel',[0,0,0])
            if received.get('/nav/cmd_vel',0)>now-.5 and any(abs(v)>.001 for v in command):
                attempt=True;last_nonzero=now
            if args.until_stop and attempt and last_nonzero and now-last_nonzero>2 and latest.get('motor',{}).get('estop'):
                break
finally:
    moving=[s for s in samples if any(abs(v)>.001 for v in s.get('/nav/cmd_vel',[0,0,0])) and s['ages_s'].get('/nav/cmd_vel',100)<.5]
    report={'file':str(path),'attempt_seen':attempt,'samples':len(samples),'active_command_samples':len(moving),
            'invalid_motor_packets':invalid,'motion_commands_sent':0}
    if moving:
        report['first']=moving[0];report['last']=moving[-1]
        report['peak_duty']=max((max(map(abs,s['motor']['duty'])) for s in moving if s.get('motor',{}).get('duty')),default=0)
        report['collision_samples']=sum(s.get('collision',{}).get('action',0)!=0 for s in moving)
    path.with_suffix('.summary.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report),flush=True)
    node.destroy_node();rclpy.shutdown()
