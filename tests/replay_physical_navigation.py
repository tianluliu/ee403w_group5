"""Motor-free physical Nav2 replay. Run in an isolated local ROS domain.

Arguments are the approved profile, scene name and output directory. The
fixture emulates scan, transform and drivetrain boundaries over a known world.
It runs the Jazzy planner, controller, Collision Monitor and physical BackUp.
The exploration scene also runs the physical Explorer with a scan-built grid.
"""
from dataclasses import astuple
import json
import math
import os
import statistics
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from ament_index_python.packages import get_package_prefix, get_package_share_directory
import yaml
from robot_bringup.physical import rewrite_backup_tree
from lidar_robot.validated_geometry import ValidatedGeometry
from lidar_robot.config import load_config
from lidar_robot.wheel_feedback import Twist, WheelFeedback

profile_path = sys.argv[1]
scene = sys.argv[2]
root = Path.cwd()
geometry = ValidatedGeometry.load(profile_path)
cfg = load_config(root / 'config/robot.toml')
control = WheelFeedback(cfg)
rects = [(0.636, 0.82, -0.62, -0.489)]
start = (0., 0., 0.)
target = (1.15, 0.08, 0.)
walls = (-1.6, 2.5, -1.6, 1.8)
if scene == 'mirrored':
    rects = [(a,b,-d,-c) for a,b,c,d in rects]
    target = (1.15,-.08,0.)
if scene == 'trapped':
    rects += [(-.26,-.24,-.3,.3),(.47,.49,-.4,.4)]
if scene == 'doorway':
    rects = [(.25,.38,-1.6,-.64),(.25,.38,.64,1.8),(.90,1.10,-.9,-.65)]
    start = (-.50,0,.04)
    target = (1.15,0.,0.)
if scene == 'corridor':
    walls = (-1.60,2.50,-.62,.62)
    start = (-.4,0,.03)
    target = (1.15,0.,0.)
    rects = []
if scene == 'explore':
    walls = (-1.0, 2.25, -0.95, 0.95)
    rects = [(0.65, 0.78, -0.95, -0.55)]
if scene == 'furnished':
    walls = (-1.2, 2.35, -1.35, 1.35)
    rects = [(-0.55, -0.30, 0.85, 1.10), (0.55, 0.77, -1.18, -0.75),
             (1.62, 1.90, 0.92, 1.20)]
    start = (-0.25, 0.0, 0.42)
startup = scene == 'startup'
exploring = scene in ('explore', 'furnished', 'startup')
segments = []
if startup:
    recording = json.loads((root / 'tests/fixtures/directional_startup.json').read_text())
    recorded_scan = recording['scan']
    recorded_grid = recording['slam']
    start = tuple(recording['start'])
    walls = (-6.0, 6.0, -6.0, 6.0)
    rects = []
    angle_min = recorded_scan['angle_min']
    increment = recorded_scan['angle_increment']
    mount_x, mount_y, mount_yaw = recorded_scan['mount']
    returns = []
    for index, distance in enumerate(recorded_scan['ranges']):
        angle = angle_min + index * increment + mount_yaw
        if distance is not None:
            returns.append((mount_x + distance * math.cos(angle), mount_y + distance * math.sin(angle)))
    # Reconstruct visible wall segments from adjacent measured returns.
    chain = [returns[0]]
    for endpoint in returns[1:]:
        first, last = chain[0], chain[-1]
        dx, dy = endpoint[0] - first[0], endpoint[1] - first[1]
        length = math.hypot(dx, dy)
        if math.dist(last, endpoint) < 0.10 and length and all(
                abs(dx * (py - first[1]) - dy * (px - first[0])) <= 0.008 * length
                for px, py in chain):
            chain.append(endpoint)
            continue
        if len(chain) > 1:
            segments.append((first, last))
        chain = [last, endpoint] if math.dist(last, endpoint) < 0.10 else [endpoint]
    if len(chain) > 1:
        segments.append((chain[0], chain[-1]))

if scene == 'corner':
    rects = [(.50, 1.70, -.8,-.49)]
    start = (-.15,0,-.20)

if scene not in ('recorded', 'mirrored', 'trapped', 'doorway', 'corridor', 'corner', 'explore', 'furnished', 'startup'):
    raise ValueError("unknown physical replay scene")
if not (200 <= int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 230
        and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
        and not os.environ.get("ROS_STATIC_PEERS")):
    raise ValueError("Use an isolated domain from 200 to 230 with LOCALHOST discovery and no static peers")

rclpy.init()
node = Node('physical_sim_fixture')
static = node.create_publisher(TFMessage,'/tf_static',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
tf = node.create_publisher(TFMessage,'/tf',50)
odom = node.create_publisher(Odometry,'/odom',10)
scan = node.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
grid = node.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
lease = node.create_publisher(String,'/physical/autonomous_keepalive',1)
base = node.create_publisher(String,'/physical/encoders',1)
command = (0., Twist())
last_lease = 0.0
armed = not exploring
completed = False
stop_count = 0
nav_successes = 0

def navigation_event(msg):
    global nav_successes
    event = json.loads(msg.data)
    if event.get('event') == 'navigate_to_pose_finished' and event.get('status') == 4:
        nav_successes += 1

node.create_subscription(String, '/physical/frontier_timing', navigation_event, 10)
readiness = node.create_publisher(String, '/physical/timing', 1)
planner_ready = False

def on_planner_ready(msg):
    global planner_ready
    planner_ready = msg.data

node.create_subscription(Bool, '/physical/planner_ready', on_planner_ready,
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

def authorized(msg):
    global last_lease
    if len(msg.data) == 32:
        last_lease = time.monotonic()

def prepare(_request, response):
    global armed
    armed = True
    response.success = True
    response.message = 'a' * 32
    return response

def stop_motion(_request, response):
    global armed, stop_count, command
    armed = False
    stop_count += 1
    command = (0., Twist())
    response.success = True
    response.message = 'simulated STOP/DISARM'
    return response

def explorer_done(msg):
    global completed
    completed = msg.data

if exploring:
    node.create_subscription(String, '/physical/autonomous_keepalive', authorized, 1)
    node.create_subscription(Bool, '/exploration/complete', explorer_done,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_service(Trigger, '/physical_base/prepare_autonomous_motion', prepare)
    node.create_service(Trigger, '/physical_base/revoke_autonomous_motion', stop_motion)
    node.create_service(Trigger, '/physical_base/stop', stop_motion)

recovery = []
def received(msg):
    global command
    command = time.monotonic(), control.operating_command(Twist(msg.twist.linear.x, msg.twist.angular.z))
def recovery_event(msg):
    event = json.loads(msg.data)
    print('recovery',event['event'],event['reason'],event['maneuver'],flush=True)
    recovery.append(event)
node.create_subscription(TwistStamped,'/cmd_vel',received,10)
node.create_subscription(String,'/physical/recovery',recovery_event,10)

planning_ms = []
costmap_sample = None

def observed_costmap(msg):
    global costmap_sample
    costmap_sample = msg

node.create_subscription(OccupancyGrid, '/global_costmap/costmap', observed_costmap,
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

def planner_event(msg):
    event = json.loads(msg.data)
    planning_ms.append(1000.0 * event['planning_s'])
    if event['reason'] != 'clear':
        print('planner', event, flush=True)
        if costmap_sample is not None:
            info = costmap_sample.info
            sample = dict(width=info.width, height=info.height, resolution=info.resolution,
                          data=list(costmap_sample.data),
                          origin=(info.origin.position.x, info.origin.position.y))
            with (work / 'planner-rejections.jsonl').open('a') as output:
                print(json.dumps(dict(grid=sample, pose=pose, event=event)), file=output)

node.create_subscription(String, '/physical/path_feasibility', planner_event, 10)

def tf_msg(parent, child, stamp, x=0., y=0., yaw=0.):
    msg=TransformStamped(child_frame_id=child)
    msg.header.frame_id=parent
    msg.header.stamp=stamp
    msg.transform.translation.x=x
    msg.transform.translation.y=y
    msg.transform.rotation.z=math.sin(yaw/2)
    msg.transform.rotation.w=math.cos(yaw/2)
    return msg

def raycast(x,y,c,s):
    xs = ((walls[1] if c>0 else walls[0])-x)/c if c else math.inf
    ys = ((walls[3] if s>0 else walls[2])-y)/s if s else math.inf
    hit = min(xs,ys)
    for a,b,d,e in rects:
        if not c and not a <= x <= b or not s and not d <= y <= e: continue
        cx = sorted(((a-x)/c,(b-x)/c)) if c else [-math.inf,math.inf]
        sy = sorted(((d-y)/s,(e-y)/s)) if s else [-math.inf,math.inf]
        lo,hi=max(cx[0],sy[0]), min(cx[1],sy[1])
        if 0 <= lo <= hi: hit=min(hit,lo)
    for (ax, ay), (bx, by) in segments:
        dx, dy = bx - ax, by - ay
        cross = c * dy - s * dx
        if abs(cross) > 1e-9:
            ray = ((ax - x) * dy - (ay - y) * dx) / cross
            segment = ((ax - x) * s - (ay - y) * c) / cross
            if 0 <= segment <= 1 and 0 <= ray < hit:
                hit = ray
    return hit

def occupied(x,y):
    return not(walls[0]<x<walls[1] and walls[2]<y<walls[3]) or any(a<=x<=b and c<=y<=d for a,b,c,d in rects)
m=OccupancyGrid()
m.header.frame_id='map'
m.info.resolution=.05
m.info.width=90
m.info.height=86
m.info.origin.position.x=-1.85
m.info.origin.position.y=-2.15
m.info.origin.orientation.w=1.
m.data=[100 if occupied(-1.85+(i+.5)*.05, -2.15+(j+.5)*.05) else 0 for j in range(86) for i in range(90)]
if startup:
    m.info.width = recorded_grid['width']
    m.info.height = recorded_grid['height']
    m.info.resolution = recorded_grid['resolution']
    m.info.origin.position.x, m.info.origin.position.y = recorded_grid['origin']
    m.data = [value for value, size in recorded_grid['rows_rle'] for _ in range(size)]
truth = list(m.data)
observed = list(m.data) if startup else [-1] * len(truth)

def update_map(ranges, minimum, step, maximum):
    for index, distance in enumerate(ranges):
        angle = pose[2] + math.pi + minimum + index * step
        c, s = math.cos(angle), math.sin(angle)
        hit = distance <= maximum
        samples = math.ceil(min(distance, maximum) / 0.035)
        for i in range(samples + 1):
            radius = min(distance, i * 0.035)
            x = math.floor((pose[0] + radius * c - m.info.origin.position.x) / m.info.resolution)
            y = math.floor((pose[1] + radius * s - m.info.origin.position.y) / m.info.resolution)
            if 0 <= x < m.info.width and 0 <= y < m.info.height:
                j = y * m.info.width + x
                if i == samples and hit:
                    observed[j] = 100
                elif observed[j] == -1:
                    observed[j] = 0

def contact(position):
    x, y, yaw = position
    c, s = math.cos(yaw), math.sin(yaw)
    footprint = [(x + c*u - s*v, y + s*u + c*v) for u, v in geometry.footprint]
    if any(not(walls[0] < px < walls[1] and walls[2] < py < walls[3]) for px, py in footprint):
        return True
    for points in segments:
        dx, dy = points[1][0] - points[0][0], points[1][1] - points[0][1]
        for ax, ay in ((c, s), (-s, c), (-dy, dx)):
            rover = [px * ax + py * ay for px, py in footprint]
            obstacle = [px * ax + py * ay for px, py in points]
            if max(rover) < min(obstacle) or max(obstacle) < min(rover):
                break
        else:
            return True
    for west, east, south, north in rects:
        obstacle = [(west, south), (west, north), (east, south), (east, north)]
        for ax, ay in ((1., 0.), (0., 1.), (c, s), (-s, c)):
            body_projection = [px*ax + py*ay for px, py in footprint]
            obstacle_projection = [px*ax + py*ay for px, py in obstacle]
            if max(body_projection) < min(obstacle_projection) or max(obstacle_projection) < min(body_projection):
                break
        else:
            return True
    return False

client=ActionClient(node,NavigateToPose,'navigate_to_pose')
procs=[]
work=Path(sys.argv[3])
work.mkdir(parents=True,exist_ok=True)
def run(package, binary, params, extra=()):
    config=work/(binary+'.yaml')
    config.write_text(yaml.safe_dump(params))
    logger=(work/(binary+'.log')).open('w')
    argv=[str(Path(get_package_prefix(package))/'lib'/package/binary),'--ros-args','--params-file',str(config),*extra]
    procs.append(subprocess.Popen(argv,stdout=logger,stderr=subprocess.STDOUT))
    logger.close()
    return procs[-1]

parameters=yaml.safe_load((root/'config/nav2_physical.yaml').read_text())
for costmap in ('local_costmap','global_costmap'):
    p=parameters[costmap][costmap]['ros__parameters']
    p['footprint']=json.dumps(geometry.footprint)
    p['footprint_padding']=geometry.envelope.margin
collision=parameters['collision_monitor']['ros__parameters']
stop=geometry.hard_stop_polygons(collision['VelocityPolygonHardStop'])
slow=collision['VelocityPolygonSlow']
for name,points in stop.items():
    collision['VelocityPolygonHardStop'][name]['points']=points
bounds={}
backup_params={'geometry_profile': profile_path}
for direction in ('forward','rotate_left','rotate_right'):
    xs,ys=zip(*json.loads(slow[direction]['points']))
    if direction != 'forward':
        backup_params['slow_'+direction]=json.dumps([min(xs),max(xs),min(ys),max(ys),0.])
    hx,hy=zip(*json.loads(stop[direction]))
    bounds['hold_'+direction]=json.dumps([min(*xs,*hx),max(*xs,*hx),min(*ys,*hy),max(*ys,*hy),0.])
backup_params.update({'hard_stop_'+k:v for k,v in stop.items()})
nav=parameters['bt_navigator']['ros__parameters']
share=Path(get_package_share_directory('nav2_bt_navigator'))
tree=ET.parse(share/'behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml')
rewrite_backup_tree(tree, geometry_aware=True, low_resource=True)
tree.write(work/'tree.xml')
nav.update(wait_for_service_timeout=4000,default_nav_to_pose_bt_xml=str(work/'tree.xml'),navigators=['navigate_to_pose'],
           error_code_names=['compute_path_error_code','follow_path_error_code','backup_code_id'])
parameters['controller_server']['ros__parameters']['FollowPath']['rotate_to_heading_min_angle']=.18
pose=list(start)
started=time.monotonic()
last=started
last_scan=last_map=0.
contacts=0
sent=result=None
maxspeed = max_angular = reverse_distance = 0.0
last_log=started
try:
    for package,binary,remaps in (
      ('nav2_planner','planner_server',['-r','compute_path_to_pose:=compute_path_to_pose_geometric','-r','plan:=plan_geometric']),
      ('nav2_controller','controller_server',['-r','cmd_vel:=cmd_vel_nav']),
      ('nav2_velocity_smoother','velocity_smoother',['-r','cmd_vel:=cmd_vel_nav','-r','cmd_vel_smoothed:=cmd_vel_smoothed_raw']),
      ('nav2_collision_monitor','collision_monitor',[]),
      ('nav2_bt_navigator','bt_navigator',[]),
    ):
        run(package,binary,parameters,remaps)
    planner_process = run('robot_base_bridge','physical_path_planner',{'physical_path_planner': {'ros__parameters':dict(geometry_profile=profile_path,**bounds)}})
    run('robot_base_bridge','physical_backup_node',{'physical_backup':{'ros__parameters':backup_params}})
    run('robot_base_bridge','physical_twist_governor',{'physical_twist_governor':{'ros__parameters':dict(track_width_m=.3488,geometry_profile=profile_path)}})
    time.sleep(2)
    run('nav2_lifecycle_manager','lifecycle_manager',{'lifecycle_manager':{'ros__parameters':dict(autostart=True,
        node_names=['planner_server','controller_server','velocity_smoother','collision_monitor','bt_navigator'])}})
    if exploring:
        run('robot_explorer','explorer_node',{'explorer': {'ros__parameters': {
            'autonomous': True, 'directional_frontiers': True, 'clearance_m': geometry.envelope.clearance_radius,
            'axle_frontier_geometry': json.dumps(astuple(geometry.envelope)),
            'standoff_m': geometry.envelope.front + geometry.envelope.margin + geometry.forward_stop_m + .05,
            'decision_period_s': 3.0, 'persistence_checks': 2, 'settle_time_s': 0.5,
            'failure_suppression_s': 9.0, 'readiness_topic': '/physical/timing',
            'prepare_motion_service': '/physical_base/prepare_autonomous_motion',
            'revoke_motion_service': '/physical_base/revoke_autonomous_motion',
            'stop_motion_service': '/physical_base/stop',
        }}})
    static.publish(TFMessage(transforms=[tf_msg('base_link', 'laser', node.get_clock().now().to_msg(),
                                                yaw=math.pi)]))
    stationary_since = None
    terminal=None
    while time.monotonic()-started < (145 if exploring else 75):
        now=time.monotonic()
        stamp=node.get_clock().now().to_msg()
        v=command[1] if now-command[0]<.15 and armed and (not exploring or now-last_lease < .6) else Twist()
        dt=min(.05,now-last)
        last=now
        pose[0]+=v.linear*dt*math.cos(pose[2]+v.angular*dt/2)
        pose[1]+=v.linear*dt*math.sin(pose[2]+v.angular*dt/2)
        pose[2]=math.remainder(pose[2]+v.angular*dt,math.tau)
        maxspeed = max(maxspeed, abs(v.linear))
        max_angular = max(max_angular, abs(v.angular))
        reverse_distance+=max(0.,-v.linear*dt)
        if contact(pose):
            contacts+=1
        t=tf_msg('odom','base_link',stamp,*pose)
        tf.publish(TFMessage(transforms=[t, tf_msg('map', 'odom', stamp)]))
        o=Odometry(child_frame_id='base_link')
        o.header=t.header
        o.pose.pose.position.x,o.pose.pose.position.y=pose[:2]
        o.pose.pose.orientation=t.transform.rotation
        o.twist.twist.linear.x=v.linear
        o.twist.twist.angular.z=v.angular
        odom.publish(o)
        if now-last_scan>=.095:
            last_scan=now
            l=LaserScan()
            l.header.frame_id='laser'
            l.header.stamp=stamp
            l.angle_min=-math.pi
            l.angle_increment=math.tau/720
            l.angle_max=l.angle_min+l.angle_increment*719
            l.range_min=.05
            l.range_max=8.
            if startup:
                l.angle_min = recorded_scan['angle_min']
                l.angle_increment = recorded_scan['angle_increment']
                l.angle_max = l.angle_min + l.angle_increment * (len(recorded_scan['ranges']) - 1)
                l.range_max = recorded_scan['range_max']
                if math.dist(pose[:2], start[:2]) < 0.002:
                    recorded = recorded_scan['ranges']
                    shift = round((pose[2] - start[2]) / l.angle_increment) % len(recorded)
                    l.ranges = [r if r is not None else math.inf for r in recorded[shift:] + recorded[:shift]]
                else:
                    angles = [pose[2] + math.pi + l.angle_min + i * l.angle_increment
                              for i in range(len(recorded_scan['ranges']))]
                    l.ranges = [raycast(*pose[:2], math.cos(a), math.sin(a)) for a in angles]
            else:
                angles = [pose[2] + i * l.angle_increment for i in range(720)]
                l.ranges = [raycast(*pose[:2], math.cos(a), math.sin(a)) for a in angles]
            if exploring and not startup:
                update_map(l.ranges, l.angle_min, l.angle_increment, 1.8)
                l.range_max = 1.8
                l.ranges = [distance if distance <= l.range_max else math.inf for distance in l.ranges]
            if exploring:
                readiness.publish(String(data=json.dumps(dict(ready=planner_ready and now-started > 9, waiting=['startup'],
                        ros_now_ns=stamp.sec * 1_000_000_000 + stamp.nanosec))))
            scan.publish(l)
            if armed:
                if not exploring:
                    lease.publish(String(data='a'*32))
                base.publish(String(data=json.dumps(dict(motion_enabled=True,autonomous_lease_active=True,operator_hold=False,error=None))))
        if now-last_map>=.4:
            last_map=now
            m.header.stamp=stamp
            if exploring:
                m.data = observed
            grid.publish(m)
        if now-last_log>2:
            last_log=now
            print('pose',*[round(x,3) for x in pose],v,flush=True)
        if not exploring and sent is None and planner_ready and now-started>9 and client.server_is_ready():
            goal=NavigateToPose.Goal()
            goal.pose.header.frame_id='map'
            goal.pose.header.stamp=stamp
            goal.pose.pose.position.x,goal.pose.pose.position.y=target[:2]
            goal.pose.pose.orientation.w=1.
            sent=client.send_goal_async(goal)
        if result is None and sent is not None and sent.done():
            if not sent.result().accepted: raise RuntimeError('goal rejected')
            result=sent.result().get_result_async()
        if result is not None and result.done() and terminal is None:
            terminal=now
            print('result',result.result(),flush=True)
        if startup and not armed and nav_successes and terminal is None:
            terminal = now
        if completed and terminal is None:
            terminal = now
        if terminal is not None:
            stationary_since = (stationary_since or now) if v == Twist() else None
        if stationary_since is not None and now - stationary_since > 1.0:
            timing = sorted(planning_ms)
            proc = Path(f"/proc/{planner_process.pid}")
            rss = next(row for row in (proc / "status").read_text().splitlines() if row.startswith("VmHWM:"))
            ticks = (proc / "stat").read_text().split(") ", 1)[1].split()
            cpu_s = (int(ticks[11]) + int(ticks[12])) / os.sysconf("SC_CLK_TCK")
            print(dict(plans=len(timing), median_ms=round(statistics.median(timing), 1),
                       p95_ms=round(timing[math.ceil(0.95 * len(timing)) - 1], 1),
                       peak_ms=round(max(timing), 1), rss_peak_kib=int(rss.split()[1]),
                       planner_cpu_s=cpu_s, wall_s=round(now-started, 1)), flush=True)
            if startup:
                displacement = math.dist(pose[:2], start[:2])
                print(dict(scene=scene, contacts=contacts, stationary=v == Twist(),
                           displacement=displacement, successful_frontiers=nav_successes, stop_confirmations=stop_count))
                sys.exit(0 if contacts == 0 and nav_successes and stop_count and displacement >= 0.25 else 1)
            if exploring:
                coverage = sum(a == 0 and b != -1 for a, b in zip(truth, observed)) / truth.count(0)
                print(dict(scene=scene, contacts=contacts, stationary=v == Twist(), complete=completed,
                           coverage=coverage, stop_confirmations=stop_count), flush=True)
                passed = completed and not armed and contacts == 0 and coverage >= 0.90 and stop_count >= 2
                sys.exit(0 if passed else 1)
            outcome = result.result()
            print(dict(scene=scene, contacts=contacts, goal=target, pose=pose, reverse_distance=reverse_distance,
                       terminal=outcome.status, stationary=v == Twist()), flush=True)
            if scene == 'trapped':
                passed = (outcome.status == 6 and outcome.result.error_code == 714
                          and maxspeed == max_angular == 0
                          and any(item['reason'] == 'no_safe_maneuver' for item in recovery))
            else:
                passed = outcome.status == 4 and math.dist(pose[:2], target[:2]) <= 0.181
                if scene in ('recorded', 'mirrored'):
                    signed_detour = pose[1] if scene == 'recorded' else -pose[1]
                    passed &= (0.145 <= reverse_distance <= 0.17 and signed_detour > 0.08
                               and sum(item['event'] == 'succeeded' for item in recovery) == 1)
            sys.exit(0 if passed and contacts == 0 else 1)
        rclpy.spin_once(node,timeout_sec=.01)
    raise RuntimeError('navigation timed out')
finally:
    for proc in reversed(procs):
        if proc.poll() is None:
            proc.terminate()
    for proc in reversed(procs):
        try: proc.wait(timeout=3)
        except subprocess.TimeoutExpired: proc.kill()
    node.destroy_node()
    rclpy.shutdown()
