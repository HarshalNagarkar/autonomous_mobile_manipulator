from pathlib import Path
import subprocess,xml.etree.ElementTree as ET,yaml
from layout import *
out=Path('../../run')
out.mkdir(exist_ok=True)
def plugin(name,lib,params=''):
    return f'<plugin filename="gz-sim-{lib}-system" name="gz::sim::systems::{name}">{params}</plugin>'
def odom(topic):
    return plugin('OdometryPublisher','odometry-publisher',f"""
        <odom_frame>odom</odom_frame><robot_base_frame>base_link</robot_base_frame>
        <odom_topic>/{topic}</odom_topic><tf_topic>/{topic}_gz_tf</tf_topic>
        <dimensions>3</dimensions><odom_publish_frequency>40</odom_publish_frequency>""")
def model():
    with (out/'porter.urdf').open('w') as f:
        subprocess.run(['xacro','robot_description/urdf/robot.urdf.xacro'],stdout=f,check=True)
    xml=subprocess.check_output(['gz','sdf','-p','../../run/porter.urdf'])
    root=ET.fromstring(xml).find('model')
    base=root.find("link[@name='base_link']")
    sensors="""
      <sensor name="laser" type="gpu_lidar">
        <pose>.235 0 .373 0 0 0</pose><topic>/scan</topic><gz_frame_id>laser</gz_frame_id>
        <always_on>true</always_on><update_rate>7</update_rate>
        <lidar><scan><horizontal><samples>360</samples><resolution>1</resolution>
        <min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan>
        <range><min>.11</min><max>12</max><resolution>.01</resolution></range></lidar>
      </sensor>
      <sensor name="imu" type="imu"><pose>0 0 .245 0 0 0</pose><topic>/imu</topic><gz_frame_id>imu_link</gz_frame_id>
        <always_on>true</always_on><update_rate>30</update_rate></sensor>
      <sensor name="rgbd" type="rgbd_camera">
        <pose>.28 -.18 .57 0 0 0</pose><topic>/rgbd</topic><gz_frame_id>rgbd</gz_frame_id>
        <always_on>true</always_on><update_rate>4</update_rate>
        <camera><horizontal_fov>1.25</horizontal_fov><image><width>320</width><height>240</height>
        <format>R8G8B8</format></image><clip><near>.04</near><far>9</far></clip></camera>
      </sensor>"""
    base.extend(ET.fromstring('<s>'+sensors+'</s>'))
    plugins=odom('odom')+plugin('DiffDrive','diff-drive',"""
      <left_joint>fl_joint</left_joint><left_joint>rl_joint</left_joint>
      <right_joint>fr_joint</right_joint><right_joint>rr_joint</right_joint>
      <wheel_separation>.516</wheel_separation><wheel_radius>.111</wheel_radius>
      <topic>/cmd_vel</topic><odom_topic>/encoders</odom_topic><tf_topic>/wheel_tf</tf_topic>
      <max_linear_acceleration>1.25</max_linear_acceleration><max_angular_acceleration>3.5</max_angular_acceleration>""")
    plugins+=plugin('JointStatePublisher','joint-state-publisher','<topic>/joint_states</topic>')
    for j in ARM+FINGERS:
        plugins+=plugin('JointPositionController','joint-position-controller',f"""
          <joint_name>{j}</joint_name><topic>/command/{j}</topic>
          <use_velocity_commands>true</use_velocity_commands><cmd_max>{.055 if j in FINGERS else 1.3}</cmd_max>""")
    plugins+='<plugin filename="libporter_grasp.so" name="PorterGrasp"/>'
    root.extend(ET.fromstring('<p>'+plugins+'</p>'))
    return ET.tostring(root,encoding='unicode')


world=ET.parse('robot_simulation/worlds/warehouse.sdf')
lab=world.find('world')
lab.append(ET.parse('robot_simulation/models/cargo_box/model.sdf').find('model'))
lab.append(ET.fromstring(model()))
ET.indent(world)
world.write(out/'lab.sdf',encoding='unicode')
