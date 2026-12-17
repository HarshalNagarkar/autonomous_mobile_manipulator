"""Supervise the ROS nodes and Gazebo in a single terminal."""
import os,sys,signal,subprocess,time,yaml
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from layout import ARM
logdir=Path('../../run').resolve()
procs={}
def start(label,cmd,screen=False):
    stream=None if screen else (logdir/(label+'.log')).open('w')
    procs[label]=subprocess.Popen(cmd,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)

def node(name,package,exe,params=None,params_file=None):
    if not params_file:
        params_file=logdir/(name+'_params.yaml')
        params_file.write_text(yaml.safe_dump({name:{'ros__parameters':dict(use_sim_time=True,**params)}}))
    start(name,['/opt/ros/jazzy/lib/'+package+'/'+exe,'--ros-args','-r','__node:='+name,'--params-file',str(params_file)])

def launch():
    (logdir/'display.json').unlink(missing_ok=True)
    urdf=(logdir/'porter.urdf').read_text()
    node('robot_state_publisher','robot_state_publisher','robot_state_publisher',dict(robot_description=urdf))
    node('bridge','ros_gz_bridge','parameter_bridge',dict(config_file=str(Path('robot_simulation/config/bridge.yaml').resolve())))
    slam=yaml.safe_load((Path(get_package_share_directory('slam_toolbox'))/'config/mapper_params_online_async.yaml').read_text())['slam_toolbox']['ros__parameters']
    slam.pop('use_sim_time',None)
    slam.update(base_frame='base_link',scan_topic='/clean_scan',map_update_interval=.5,
        minimum_time_interval=.12,minimum_travel_distance=.09,minimum_travel_heading=.12,
        transform_publish_period=.04,transform_timeout=.6,max_laser_range=12.,use_lifecycle_manager=True)
    node('slam_toolbox','slam_toolbox','async_slam_toolbox_node',slam)
    node('planner_server','nav2_planner','planner_server',params_file='robot_navigation/config/nav2_params.yaml')
    node('lifecycle_manager','nav2_lifecycle_manager','lifecycle_manager',
        dict(autostart=True,bond_timeout=0.,node_names=['slam_toolbox','planner_server']))
    move=dict(robot_description=urdf,robot_description_semantic=Path('robot_moveit_config/config/robot.srdf').read_text(),
        allow_trajectory_execution=False,monitor_dynamics=False,
        planning_pipelines=['ompl'],default_planning_pipeline='ompl',
        moveit_controller_manager='moveit_simple_controller_manager/MoveItSimpleControllerManager',
        robot_description_kinematics=dict(arm=dict(kinematics_solver='kdl_kinematics_plugin/KDLKinematicsPlugin',
            kinematics_solver_timeout=.1,position_only_ik=True)),
        robot_description_planning=dict(joint_limits={j:dict(has_acceleration_limits=True,max_acceleration=2.0) for j in ARM}),
        ompl=dict(planning_plugins=['ompl_interface/OMPLPlanner'],
            request_adapters=['default_planning_request_adapters/CheckStartStateBounds','default_planning_request_adapters/CheckStartStateCollision'],
            response_adapters=['default_planning_response_adapters/AddTimeOptimalParameterization','default_planning_response_adapters/ValidateSolution'],
            planner_configs=dict(RRTConnect=dict(type='geometric::RRTConnect',range=.15)),
            arm=dict(planner_configs=['RRTConnect'],default_planner_config='RRTConnect',longest_valid_segment_fraction=.008)))
    node('move_group','moveit_ros_move_group','move_group',move)
    cmd=['gz','sim','-r','-v','2']
    if '--headless' in sys.argv: cmd+=['-s','--headless-rendering']
    else:
        gui=next(Path('/opt/ros/jazzy/opt/gz_sim_vendor/share/gz').glob('gz-sim*/gui/gui.config')).read_text()
        gui=gui.replace('show_again="true"','show_again="false"').replace('-6 0 6 0 0.5 0','-5.45 -0.80 6.55 0 0.68 0.34')
        gui=gui.split('<plugin filename="ComponentInspector"')[0]
        gui=gui.replace('1000</width>','990</width>').replace('845</height>','740</height>')
        (logdir/'view.config').write_text(gui)
        cmd+=['--gui-config',str(logdir/'view.config')]
    start('gazebo',cmd+[str(logdir/'lab.sdf')])
    if '--headless' not in sys.argv:
        start('viewer',[sys.executable,'robot_navigation/scripts/viewer.py'])
    start('mission',[sys.executable,'-u','robot_mission/robot_mission/mission_node.py','--ros-args','-p','use_sim_time:=true'],True)
    while True:
        for name,p in list(procs.items()):
            result=p.poll()
            if result is None: continue
            if name=='viewer':
                del procs[name]
                continue
            if name=='gazebo' and result==0: return 0
            if name=='mission' and result==0:
                if '--headless' in sys.argv: return 0
                print('Close Gazebo or press Ctrl+C to end the session.')
                del procs[name]
                continue
            print(f'{name} stopped with code {result}. See {logdir} for diagnostic logs.')
            if name!='mission': print((logdir/(name+'.log')).read_text()[-1500:])
            return 1
        time.sleep(.4)
def cleanup():
    for sig in [signal.SIGINT,signal.SIGTERM,signal.SIGKILL]:
        for p in procs.values():
            if p.poll() is None:
                try: os.killpg(p.pid,sig)
                except ProcessLookupError: pass
        time.sleep(.65)
if __name__=='__main__':
    try: sys.exit(launch())
    except KeyboardInterrupt: pass
    finally: cleanup()
