"""Headless trial against WATonomous's stock Gazebo world. CI simulation only."""
import csv
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry, Path as Route
from sensor_msgs.msg import Image, LaserScan
from rclpy.qos import qos_profile_sensor_data
from PIL import Image as Frame, ImageDraw, ImageFont

rclpy.init()
node = rclpy.create_node('navtrace_gazebo_trial')
goal = node.create_publisher(PointStamped, '/goal_point', 5)
latest = {}
for topic, msg in [('/odom/filtered', Odometry), ('/lidar', LaserScan),
                   ('/camera', Image), ('/path', Route), ('/cmd_vel', Twist)]:
    node.create_subscription(msg, topic, lambda m, key=topic:
        latest.update({key: (time.monotonic(), m)}), qos_profile_sensor_data)

out = Path('trial')
out.mkdir(exist_ok=True)
font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 21)
target = PointStamped()
target.header.frame_id = 'sim_world'
target.point.x, target.point.y = -4.0, 0.6
start = time.monotonic()
sent = last_goal = None
moving = False
stopped = 0
frames = 0
last_print = -10
points = []
last_stamp = None

def record(cam, xy, distance, cmd):
    global frames
    if cam.encoding.lower() not in ('rgb8','bgr8'):
        return
    panel = Frame.new('RGB', (960,540), '#081521')
    camera = Frame.frombytes('RGB',(cam.width,cam.height),bytes(cam.data),
                             'raw',cam.encoding[:3].upper(),cam.step)
    panel.paste(camera.resize((480,360)),(24,82))
    draw = ImageDraw.Draw(panel)
    draw.text((24,22),'NavTrace   /   WATonomous Gazebo trial     •     ROS 2 Humble',font=font)
    draw.text((540,82),'LiDAR position in sim_world',font=font)
    def project(p):
        return (730+145*(p[0]+4.4),340-145*p[1])
    for j in range(-2,3):
        x=730+72*j
        draw.line((x,125,x,430),fill='#1b3546')
    for j in range(-2,2):
        y=340+j*72
        draw.line((535,y,930,y),fill='#1b3546')
    points.append(project(xy))
    if len(points)>1:
        draw.line(points,fill='#52e8bf',width=4)
    for p,color in [(project((-4,.6)),'#ffae51'),(points[-1],'#52e8bf')]:
        x,y=p
        draw.ellipse((x-7,y-7,x+7,y+7),fill=color)
    draw.text((540,435),'Goal   (-4.0, 0.6) m',font=font,fill='#ffae51')
    draw.text((24,483),f'Goal distance   {distance:.3f} m      Speed command   {cmd.linear.x:.2f} m/s      Turn   {cmd.angular.z:.2f} rad/s',font=font,fill='#52e8bf')
    panel.save(out/f'{frames:05d}.jpg',quality=90)
    frames+=1

with (out/'positions.csv').open('w',newline='') as f:
    log=csv.writer(f)
    log.writerow(['wall_s','x','y','distance','linear','angular','path_points'])
    while time.monotonic()-start<110:
        rclpy.spin_once(node,timeout_sec=.05)
        now=time.monotonic()
        if now-last_print>5:
            print('Live topics',list(latest),'frames',frames,flush=True)
            last_print=now
        if not all(k in latest and now-latest[k][0]<1 for k in ('/odom/filtered','/lidar','/cmd_vel')):
            continue
        od=latest['/odom/filtered'][1]
        stamp=(od.header.stamp.sec,od.header.stamp.nanosec)
        if stamp==last_stamp:
            continue
        last_stamp=stamp
        p=od.pose.pose.position
        d=math.hypot(p.x-target.point.x,p.y-target.point.y)
        cmd=latest['/cmd_vel'][1]
        n=len(latest['/path'][1].poses) if '/path' in latest else 0
        log.writerow([now-start,p.x,p.y,d,cmd.linear.x,cmd.angular.z,n])
        if '/camera' in latest:
            record(latest['/camera'][1],(p.x,p.y),d,cmd)
        if sent is None:
            if goal.get_subscription_count()==0 or now-start<4:
                continue
            assert od.header.frame_id=='sim_world' and d>.65, (od.header.frame_id,d)
            print('Initial position',p.x,p.y,'distance',d,flush=True)
            sent=now
        if last_goal is None or (n==0 and now-last_goal>1):
            target.header.stamp=node.get_clock().now().to_msg()
            goal.publish(target)
            last_goal=now
        moving |= n>0 and cmd.linear.x>0
        stopped=stopped+1 if moving and d<.18 and cmd.linear.x==cmd.angular.z==0 else 0
        if stopped>=5:
            print('ARRIVED AND STOPPED',p.x,p.y,'distance',d,'frames',frames,flush=True)
            break
    else:
        raise RuntimeError('No verified arrival. See positions.csv and simulator logs.')
node.destroy_node()
rclpy.shutdown()
