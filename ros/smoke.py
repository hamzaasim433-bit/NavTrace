"""Isolated ROS graph test. Use only with the simulated ROS nodes in CI."""
import time
import rclpy
from geometry_msgs.msg import PointStamped,Twist
from nav_msgs.msg import Odometry,Path,OccupancyGrid
from sensor_msgs.msg import LaserScan

rclpy.init()
node=rclpy.create_node('navtrace_smoke')
scan=node.create_publisher(LaserScan,'/lidar',2)
odom=node.create_publisher(Odometry,'/odom/filtered',2)
goal=node.create_publisher(PointStamped,'/goal_point',2)
seen=set()
cmd=[]
def observe(topic,msg):
    if msg.data:
        seen.add(topic)
for topic in ['/costmap','/map']:
    node.create_subscription(OccupancyGrid,topic,lambda m,key=topic:observe(key,m),2)
node.create_subscription(Path,'/path',lambda m:seen.add('/path') if m.poses else None,2)
node.create_subscription(Twist,'/cmd_vel',lambda m:cmd.append((time.monotonic(),m.linear.x,m.angular.z)),2)
s=LaserScan()
s.header.frame_id='base_link'
s.range_min=.05
s.range_max=10.
s.angle_min=-3.14159
s.angle_max=3.14159
s.angle_increment=6.28318/180
s.ranges=[float('inf')]*181
o=Odometry()
o.header.frame_id='map'
o.pose.pose.orientation.w=1.
g=PointStamped()
g.header.frame_id='map'
g.point.x=3.
start=time.monotonic()
while time.monotonic()-start<30:
    s.header.stamp=o.header.stamp=g.header.stamp=node.get_clock().now().to_msg()
    scan.publish(s)
    odom.publish(o)
    goal.publish(g)
    until=time.monotonic()+.1
    while time.monotonic()<until:
        rclpy.spin_once(node,timeout_sec=.02)
    if len(seen)==3 and cmd and cmd[-1][1]>0:
        break
else:
    raise RuntimeError(f'Missing forward motion or incomplete topic chain {seen}')
start=time.monotonic()
while time.monotonic()-start<2:
    rclpy.spin_once(node,timeout_sec=.05)
assert cmd[-1][0]>start+1.5 and cmd[-1][1:]==(0.,0.),'Stale input stop failed'
print('ROS graph, forward motion and stale input stop passed')
node.destroy_node()
rclpy.shutdown()
