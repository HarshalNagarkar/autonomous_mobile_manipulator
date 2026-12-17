"""Autonomous controller. No obstacle coordinates are given to the planner."""
import math,time,sys,traceback,json,base64
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data as sensor, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from tf2_ros import TransformBroadcaster, TransformListener, Buffer
from sensor_msgs.msg import LaserScan,Image,JointState,Imu
from std_msgs.msg import Float64,String,Bool
from nav_msgs.msg import Odometry,OccupancyGrid
from geometry_msgs.msg import TransformStamped,Twist,PoseStamped
from nav2_msgs.action import ComputePathToPose
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import Constraints,JointConstraint
from layout import A,B,C,ARM,FINGERS,HOME,CARRY,reach,cos,sin,pi,atan2
from math import hypot
def wrap(a): return atan2(sin(a),cos(a))
def yaw(q): return atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def clamp(x,m): return max(-m,min(m,x))
from box_detector_node import RGBDDetector

class Mission(RGBDDetector,Node):
    def __init__(self):
        super().__init__('porter_mission')
        self.tf=TransformBroadcaster(self)
        self.buf=Buffer()
        self.listener=TransformListener(self.buf,self)
        self.vel=self.create_publisher(Twist,'/cmd_vel',5)
        self.scanpub=self.create_publisher(LaserScan,'/clean_scan',5)
        self.jpub={j:self.create_publisher(Float64,'/command/'+j,5) for j in ARM+FINGERS}
        self.grip=self.create_publisher(Bool,'/grasp',5)
        self.status=self.create_publisher(String,'/mission_status',5)
        self.planner=ActionClient(self,ComputePathToPose,'/compute_path_to_pose')
        self.motion=self.create_client(GetMotionPlan,'/plan_kinematic_path')
        self.joints={}
        self.img=self.depth=self.grid=self.pose=self.imu=self.parcel=None
        self.state=''
        self.last_scan=-10.
        self.front=self.back=0.
        self.last_progress=-10.
        self.history=[]
        self.route=[]
        self.phase=''
        self.last_screen=-10.
        self.trail=open('../../run/trajectory.csv','w',buffering=1)
        self.trail.write('time,x,y,yaw,front_range,grasp\n')
        self.events=open('../../run/events.txt','w',buffering=1)
        for msg,topic,cb in [(Odometry,'odom',self.odom),(LaserScan,'scan',self.scan),
            (Image,'rgbd/image',lambda m:setattr(self,'img',m)),
            (Image,'rgbd/depth_image',lambda m:setattr(self,'depth',m)),
            (Imu,'imu',lambda m:setattr(self,'imu',m)),
            (JointState,'joint_states',lambda m:self.joints.update(zip(m.name,m.position))),
            (String,'grasp_state',lambda m:setattr(self,'state',m.data)),
            (Odometry,'parcel_pose',lambda m:setattr(self,'parcel',m.pose.pose.position))]:
            self.create_subscription(msg,'/'+topic,cb,sensor)
        self.create_subscription(OccupancyGrid,'/map',lambda m:setattr(self,'grid',m),
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def now(self): return self.get_clock().now().nanoseconds*1e-9
    def note(self,msg):
        line=f'[{self.now():6.1f} s]  {msg}'
        if not msg.startswith(("Path from", "MoveIt 2")):
            self.phase=msg
        self.last_screen=-10.
        print(line)
        self.events.write(line+'\n')
        self.status.publish(String(data=msg))
    def wait(self,cond,reason,timeout=90):
        end=time.monotonic()+timeout
        while not cond():
            if time.monotonic()>end: raise RuntimeError('Timed out waiting for '+reason)
            rclpy.spin_once(self,timeout_sec=.08)
    def tick(self,n=.05):
        t=self.now()+n
        self.wait(lambda:self.now()>=t,'simulation clock (check that Gazebo is playing)',120)
    def result(self,fut):
        self.wait(fut.done,'ROS response')
        return fut.result()
    def odom(self,m):
        p=m.pose.pose
        self.pose=p.position.x,p.position.y,yaw(p.orientation)
        t=TransformStamped()
        t.header.stamp=m.header.stamp
        t.header.frame_id='odom'
        t.child_frame_id='base_link'
        t.transform.translation.x,t.transform.translation.y=self.pose[:2]
        t.transform.rotation.z=sin(self.pose[2]/2)
        t.transform.rotation.w=cos(self.pose[2]/2)
        self.tf.sendTransform(t)
        if self.now()-self.last_progress>.15:
            self.trail.write('%.3f,%.4f,%.4f,%.4f,%.3f,%s\n'%(self.now(),*self.pose,self.front,self.state))
            self.last_progress=self.now()
            if not self.history or math.dist(self.history[-1],self.pose[:2])>.035:
                self.history.append(self.pose[:2])
            if self.now()-self.last_screen>.45:
                self.snapshot()
    def snapshot(self):
        g=self.grid
        if g is None or not self.buf.can_transform('map','odom',Time()):return
        self.last_screen=self.now()
        t=self.buf.lookup_transform('map','odom',Time()).transform
        h=yaw(t.rotation)
        o=g.info.origin.position
        w,ht=g.info.width,g.info.height
        scale=262/max(w,ht)
        size=(int(scale*w),int(scale*ht))
        def point(x,y):
            return [round((x*cos(h)-y*sin(h)+t.translation.x-o.x)*scale/g.info.resolution,1),
                    round(size[1]-(x*sin(h)+y*cos(h)+t.translation.y-o.y)*scale/g.info.resolution,1)]
        cells=np.frombuffer(g.data,dtype=np.int8).reshape(ht,w)[::-1]
        colors=np.array([[163,179,189],[238,244,246],[36,56,70]],dtype='uint8')
        pix=colors[np.where(cells<0,0,np.where(cells>50,2,1))]
        pix=pix[(np.arange(size[1])/scale).astype(int)[:,None],(np.arange(size[0])/scale).astype(int)]
        ppm=('P6 '+str(size[0])+' '+str(size[1])+' 255'+chr(10)).encode()+pix.tobytes()
        data=dict(status=self.phase,ppm=base64.b64encode(ppm).decode(),robot=point(*self.pose[:2]),
                  angle=h+self.pose[2],stations=[point(*p[:2]) for p in (A,B,C)],
                  history=[point(*p) for p in self.history],path=[point(*p) for p in self.route])
        f=Path('../../run/display.tmp')
        f.write_text(json.dumps(data))
        f.replace('../../run/display.json')
    def scan(self,m):
        r=np.array(m.ranges)
        a=m.angle_min+np.arange(len(r))*m.angle_increment
        x=.235+r*np.cos(a)
        y=r*np.sin(a)
        # Mask returns inside the chassis, including the mast and camera bracket.
        mask=(x<.33)&(x>-.33)&(abs(y)<.31)
        r[mask]=np.nan
        m.header.frame_id='laser'
        m.ranges=r.astype('f').tolist()
        self.scanpub.publish(m)
        self.last_scan=self.now()
        self.back=float(np.min(-x[(~mask)&(x<-.32)&(abs(y)<.38)&np.isfinite(r)],initial=12.))
        self.front=float(np.min(x[(~mask)&(x>.32)&(abs(y)<.36)&np.isfinite(r)],initial=12.))
    def drive(self,v=0.,w=0.):
        msg=Twist()
        msg.linear.x=float(v)
        msg.angular.z=float(w)
        self.vel.publish(msg)
    def stop(self):
        self.drive()
        self.tick(.4)
    def plan(self,gx,gy):
        # Map corrections from slam_toolbox are applied in both directions.
        t=self.buf.lookup_transform('map','odom',Time()).transform
        h=yaw(t.rotation)
        dx,dy=t.translation.x,t.translation.y
        goal=ComputePathToPose.Goal()
        goal.planner_id='GridBased'
        p=PoseStamped()
        p.header.frame_id='map'
        p.pose.orientation.w=1.
        p.pose.position.x=dx+gx*cos(h)-gy*sin(h)
        p.pose.position.y=dy+gx*sin(h)+gy*cos(h)
        goal.goal=p
        req=self.result(self.planner.send_goal_async(goal))
        if not req.accepted: return []
        res=self.result(req.get_result_async()).result
        path=[]
        for pt in res.path.poses:
            x,y=pt.pose.position.x-dx,pt.pose.position.y-dy
            path.append((x*cos(h)+y*sin(h),-x*sin(h)+y*cos(h)))
        return path
    def undock(self):
        self.note('Reversing clear of the station before turning')
        sx,sy,h=self.pose
        start=self.now()
        while hypot(self.pose[0]-sx,self.pose[1]-sy)<.38:
            if self.now()-start>8:raise RuntimeError('No safe space to reverse')
            clear=self.back>.57 and self.now()-self.last_scan<.55
            self.drive(-.19 if clear else 0.,clamp(2.*wrap(h-self.pose[2]),.25))
            self.tick()
        self.stop()
    def navigate(self,label,goal):
        self.note('Nav2  •  '+label)
        gx,gy,heading=goal
        # Stop short of the table, then approach slowly with the scan guard active.
        standoff=.46
        tx,ty=gx-standoff*cos(heading),gy-standoff*sin(heading)
        path=[]
        failures=0
        start=self.now()
        replan=start
        while self.now()-start<100:
            x,y,h=self.pose
            dist=hypot(gx-x,gy-y)
            if dist<.022 or (goal!=A and dist<.036 and self.front<.34): break
            docking=hypot(tx-x,ty-y)<.145 or dist<standoff-.03
            if not docking and (not path or self.now()>replan):
                new=self.plan(tx,ty)
                if not new:
                    self.stop()
                    failures+=1
                    if failures>10: raise RuntimeError('Nav2 has no safe route to '+label)
                    self.tick(.5)
                    continue
                if not path: self.note(f'Path from the live map contains {len(new)} poses')
                path=new
                failures=0
                replan=self.now()+1.4
                x,y,h=self.pose
            if docking: px,py=gx,gy
            else:
                i=min(range(len(path)),key=lambda i:hypot(path[i][0]-x,path[i][1]-y))
                while i<len(path)-1 and hypot(path[i][0]-x,path[i][1]-y)<.38:i+=1
                px,py=path[i]
            self.route=[(x,y),(gx,gy)] if docking else path[i:]
            error=wrap(atan2(py-y,px-x)-h)
            v=min(.51,1.35*dist, .20 if docking else .51)*max(0.,1.-abs(error)/.86)
            w=clamp(3.4*error,1.35)
            if self.now()-self.last_scan>.55:
                self.drive()
            elif v>.01 and self.front<(.34 if docking else .43+.23*v):
                self.drive()
                path=[]
                if abs(error)>.14:self.drive(0.,w)
                else:self.tick(.23)
            else:self.drive(v,w)
            self.tick()
        else: raise RuntimeError('Navigation timeout at '+label)
        self.stop()
        self.route=[]
        self.turn(heading)
        self.note('Arrived  •  x %.3f  y %.3f  yaw %.2f'%self.pose)
    def turn(self,target):
        start=self.now()
        while abs(e:=wrap(target-self.pose[2]))>.009:
            if self.now()-start>22:raise RuntimeError('Unable to turn to docking heading')
            self.drive(0.,clamp(3.5*e,1.25))
            self.tick(.04)
        self.stop()
    def command(self,names,values):
        for j,v in zip(names,values):self.jpub[j].publish(Float64(data=float(v)))
    def arm(self,target):
        req=GetMotionPlan.Request()
        motion=req.motion_plan_request
        motion.group_name='arm'
        motion.pipeline_id='ompl'
        motion.planner_id='RRTConnect'
        motion.num_planning_attempts=3
        motion.allowed_planning_time=3.
        motion.max_velocity_scaling_factor=.68
        motion.max_acceleration_scaling_factor=.65
        motion.start_state.joint_state.name=list(self.joints)
        motion.start_state.joint_state.position=list(self.joints.values())
        goal=Constraints()
        goal.joint_constraints=[JointConstraint(joint_name=j,position=float(a),tolerance_above=.001,
            tolerance_below=.001,weight=1.) for j,a in zip(ARM,target)]
        motion.goal_constraints=[goal]
        resp=self.result(self.motion.call_async(req)).motion_plan_response
        traj=resp.trajectory.joint_trajectory
        if resp.error_code.val!=1 or not traj.points:
            raise RuntimeError('MoveIt planning failed, code '+str(resp.error_code.val))
        times=[p.time_from_start.sec+p.time_from_start.nanosec*1e-9 for p in traj.points]
        values=np.array([p.positions for p in traj.points]).T
        if times[-1]<=0:raise RuntimeError('MoveIt returned an untimed trajectory')
        self.note(f'MoveIt 2  •  executing {len(times)} trajectory points over {times[-1]:.1f} s')
        start=self.now()
        while (elapsed:=self.now()-start)<times[-1]:
            self.command(traj.joint_names,[np.interp(elapsed,times,col) for col in values])
            self.tick(.027)
        for _ in range(4):
            self.command(ARM,target)
            self.tick(.1)
        self.wait(lambda:all(abs(self.joints[j]-x)<.012 for j,x in zip(ARM,target)),'arm tracking',10)
    def jaws(self,closed):
        for _ in range(9):
            self.command(FINGERS,[.029 if closed else 0.]*2)
            self.tick(.09)
        for _ in range(4):
            self.grip.publish(Bool(data=closed))
            self.tick(.085)
        self.wait(lambda:(self.state=='held')==closed,'gripper confirmation',6)
    def save_map(self):
        g=self.grid
        w,h=g.info.width,g.info.height
        pixels=np.array(g.data).reshape(h,w)[::-1]
        data=np.where(pixels<0,205,np.where(pixels>=50,0,254)).astype('uint8')
        Path('../../run/map.pgm').write_bytes(f'P5\n{w} {h}\n255\n'.encode()+data.tobytes())
        o=g.info.origin.position
        Path('../../run/map.yaml').write_text(f'image: map.pgm\nmode: trinary\nresolution: {g.info.resolution}\norigin: [{o.x}, {o.y}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    def run(self):
        self.note('Starting Gazebo, sensors, SLAM Toolbox, Nav2 and MoveIt 2')
        self.wait(lambda:self.pose and self.imu and self.state and self.parcel and self.img and self.depth
            and self.last_scan>=0 and all(j in self.joints for j in ARM+FINGERS),'Gazebo sensors and grasp system',160)
        self.note('Sensors ready  •  collecting LiDAR scans at A')
        self.wait(lambda:self.grid and self.buf.can_transform('map','odom',Time()) and
            self.planner.server_is_ready() and self.motion.service_is_ready(),'SLAM map and planning services',120)
        self.tick(1.5)
        self.navigate('A to B  /  pickup',B)
        x,y=self.detect()
        for _ in range(3):
            if abs(y)<.009:break
            self.turn(self.pose[2]+atan2(y,x))
            x,y=self.detect()
        if abs(y)>.019 or not .74<x<.86:raise RuntimeError('Cube outside pickup envelope')
        self.note('Opening jaws and approaching B')
        self.arm(CARRY)
        self.arm(reach(x,.748))
        self.arm(reach(x,.604))
        self.wait(lambda:self.state=='aligned','cube between fingers',7)
        self.jaws(True)
        self.note('Grasp confirmed  •  lifting')
        self.arm(reach(x,.748))
        self.arm(CARRY)
        if self.parcel.z<.73:raise RuntimeError('Cube failed to lift')
        self.undock()
        self.navigate('B to C  /  transport',C)
        self.note('Lowering cube onto the green table')
        self.arm(reach(.8,.748))
        self.arm(reach(.8,.612))
        self.jaws(False)
        self.arm(reach(.8,.748))
        self.arm(CARRY)
        self.arm(HOME)
        p=self.parcel
        if hypot(p.x,p.y-4.6)>.30 or abs(p.z-.60)>.045: raise RuntimeError(f'Parcel missed C: {p}')
        self.note('Delivery confirmed at C  •  cube released')
        self.undock()
        self.navigate('C to A  /  return',A)
        self.save_map()
        x,y,h=self.pose
        if hypot(x,y)>.075 or abs(wrap(h))>.05:raise RuntimeError('Final pose outside tolerance')
        self.note('COMPLETE  •  object at C, robot back at A. Map saved in run/map.pgm')
        self.snapshot()
if __name__=='__main__':
    rclpy.init()
    node=Mission()
    try:node.run()
    except KeyboardInterrupt:pass
    except Exception:
        print('Diagnostics:',node.pose,node.state,node.parcel,node.joints,flush=True)
        traceback.print_exc()
        sys.exit(1)
    finally:
        if rclpy.ok():
            node.drive()
            node.destroy_node()
            rclpy.shutdown()
