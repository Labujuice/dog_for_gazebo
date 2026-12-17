#!/usr/bin/env python3
"""Headless behaviour test, in-process gz Server stepped in sim time.
Usage: sim_test.py [walk|posture|jump|jump_crouch|watchdog|stairs|all]
Prints base pose at each phase end; exit 1 if dog fell (|roll|/|pitch|>0.6) or a check failed."""
import math, os, sys, tempfile, threading, time
os.environ['GZ_SIM_RESOURCE_PATH'] = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'models'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gz.sim8 import Server, ServerConfig
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.double_pb2 import Double
import gait_controller
from gait_controller import Controller

WORLD = '''<?xml version="1.0"?><sdf version="1.10"><world name="dt">
<physics type="ode"><max_step_size>0.001</max_step_size><real_time_factor>0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/><plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<gravity>0 0 -9.8</gravity>
<model name="ground"><static>true</static><link name="l"><collision name="c">
<geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
<surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
</collision></link></model>
<include><uri>model://go2</uri><pose>0 0 0.42 0 0 0</pose></include></world></sdf>'''

pose = {}
zmax = [0.0]
def on_pose(m):
    for p in m.pose:
        if p.name == 'go2':
            q = p.orientation
            pose.update(
                x=p.position.x, y=p.position.y, z=p.position.z,
                roll=math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y)),
                pitch=math.asin(max(-1, min(1, 2*(q.w*q.y-q.z*q.x)))),
                yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
            if p.position.z > zmax[0]:
                zmax[0] = p.position.z

def fmt(tag):
    g = lambda k: pose.get(k, float('nan'))
    print(f"{tag:26s} x={g('x'):+.3f} y={g('y'):+.3f} z={g('z'):.3f} "
          f"roll={g('roll'):+.3f} pitch={g('pitch'):+.3f} yaw={g('yaw'):+.3f}", flush=True)

def main():
    scenario = sys.argv[1] if len(sys.argv) > 1 else 'all'
    world = WORLD
    if scenario == 'stairs':
        steps = ''.join(
            f'<model name="step{i}"><static>true</static><link name="l">'
            f'<pose>{1.2+i*0.35} 0 {0.04+i*0.04} 0 0 0</pose>'  # top=(i+1)*0.08
            f'<collision name="c"><geometry><box><size>0.35 1.6 {0.08+i*0.08}</size></box></geometry>'
            f'<surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision>'
            f'<visual name="v"><geometry><box><size>0.35 1.6 {0.08+i*0.08}</size></box></geometry></visual>'
            f'</link></model>' for i in range(4))
        landing = ('<model name="landing"><static>true</static><link name="l">'
            '<pose>3.0 0 0.16 0 0 0</pose>'
            '<collision name="c"><geometry><box><size>1.15 1.6 0.32</size></box></geometry>'
            '<surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision>'
            '<visual name="v"><geometry><box><size>1.15 1.6 0.32</size></box></geometry></visual>'
            '</link></model>')
        world = WORLD.replace('<include>', steps + landing + '<include>')
    world_path = None
    failed = False
    try:
        with tempfile.NamedTemporaryFile('w', suffix='.world', delete=False) as tf:
            tf.write(world)
            world_path = tf.name
        cfg = ServerConfig(); cfg.set_sdf_file(world_path)
        server = Server(cfg)
        ctl = Controller()
        node = Node()
        node.subscribe(Pose_V, '/world/dt/dynamic_pose/info', on_pose)
        cmd_pub = node.advertise('/model/go2/cmd_vel', Twist)
        post_pub = node.advertise('/model/go2/posture', Double)
        jump_pub = node.advertise('/model/go2/jump', Double)
        gait_pub = node.advertise('/model/go2/gait', Double)
        t = [0.0]
        def step_secs(secs, tag=''):
            for _ in range(int(round(secs * 1000))):
                t[0] += 0.001
                ctl.step(t[0]); server.run(True, 1, False)
            if tag: fmt(tag)
        def run(secs, vx=0, vy=0, yaw=0, height=None, tag=''):
            stop = threading.Event()
            def loop():
                while not stop.is_set():
                    m = Twist(); m.linear.x, m.linear.y, m.angular.z = vx, vy, yaw
                    cmd_pub.publish(m)
                    if height is not None:
                        d = Double(); d.data = height; post_pub.publish(d)
                    time.sleep(0.02)
            th = threading.Thread(target=loop, daemon=True); th.start()
            time.sleep(0.3)  # let cmd land before stepping
            for _ in range(int(round(secs * 1000))):
                t[0] += 0.001
                ctl.step(t[0]); server.run(True, 1, False)
            stop.set(); th.join(timeout=0.5); time.sleep(0.1)
            if tag: fmt(tag)
        if scenario == 'stairs':
            d = Double(); d.data = float(os.environ.get('GO2_TEST_GAIT', 1)); gait_pub.publish(d)
            run(2, vx=0.35, height=float(os.environ.get('GO2_TEST_HEIGHT',0.32)), tag='approach stairs (walk)')
            run(float(os.environ.get('GO2_TEST_CLIMB_SECS',12)), vx=0.35, height=float(os.environ.get('GO2_TEST_HEIGHT',0.32)), tag='climb stairs vx=0.35')
            run(2, height=float(os.environ.get('GO2_TEST_HEIGHT',0.32)), tag='stop on stairs')
            run(float(os.environ.get('GO2_TEST_CLIMB_SECS',12)), vx=-0.35, height=float(os.environ.get('GO2_TEST_HEIGHT',0.32)), tag='descend vx=-0.35')
            run(2, tag='stop after descend')
        else:
            run(2, tag='stand settle')
        if scenario in ('walk', 'all'):
            run(6, vx=0.6, tag='forward vx=0.6 6s')
            run(2, tag='stop')
            run(4, vx=-0.5, tag='backward vx=-0.5 4s')
            run(2, tag='stop2')
            run(4, vy=0.4, tag='lateral vy=0.4 4s')
            run(2, tag='stop3')
            run(4, yaw=0.8, tag='yaw 0.8 4s')
            run(2, tag='stop4')
        if scenario in ('posture', 'all'):
            run(4, height=0.20, tag='crouch h=0.20')
            run(5, height=-1.0, tag='lie h=-1')
            run(5, height=0.32, tag='stand up h=0.32')
        if scenario in ('jump', 'all'):
            zmax[0] = pose.get('z', 0.0)
            d = Double(); d.data = 1.0; jump_pub.publish(d)
            run(3, tag='jump + recover 3s')
            print(f'jump apex z={zmax[0]:.3f}', flush=True)
        if scenario in ('jump_crouch', 'all'):
            run(4, height=0.20, tag='pre-jump crouch h=0.20')
            crouch_z = pose.get('z', float('nan'))
            zmax[0] = crouch_z
            d = Double(); d.data = 1.0; jump_pub.publish(d)
            time.sleep(0.1)
            step_secs(3.0, tag='jump from crouch 3s')
            end_z = pose.get('z', float('nan'))
            ok = abs(ctl.height_target - 0.20) < 1e-6 and abs(end_z - crouch_z) < 0.05
            print(f'jump_crouch apex z={zmax[0]:.3f} crouch_z={crouch_z:.3f} end_z={end_z:.3f} '
                  f'height_target={ctl.height_target:.3f} ok={ok}', flush=True)
            if not ok:
                failed = True
        if scenario in ('watchdog', 'all'):
            timeout = gait_controller.CMD_TIMEOUT
            x0, y0 = pose.get('x', 0.0), pose.get('y', 0.0)
            run(2, vx=0.6, tag='watchdog walk vx=0.6 2s')
            walk_dist = math.hypot(pose.get('x', 0.0) - x0, pose.get('y', 0.0) - y0)
            # Check NaN/Inf commands are ignored without corrupting state
            bad_cmd = Twist(); bad_cmd.linear.x = float('nan'); bad_cmd.angular.z = float('inf')
            cmd_pub.publish(bad_cmd)
            bad_post = Double(); bad_post.data = float('nan')
            post_pub.publish(bad_post)
            time.sleep(0.1)
            prev_h = ctl.height_target
            step_secs(0.001)  # stamp latest valid cmd arrival in sim time
            valid_before = abs(ctl.vx - 0.6) < 1e-6
            if timeout > 0:
                step_secs(timeout * 0.5)
                held_before_timeout = abs(ctl.vx - 0.6) < 1e-6
                step_secs(timeout * 0.5 + 0.05)
                zeroed_after_timeout = (ctl.vx == 0.0 and ctl.vy == 0.0 and ctl.yaw == 0.0)
                step_secs(0.5, tag='watchdog post-timeout 0.5s')
                xs, ys = pose.get('x', 0.0), pose.get('y', 0.0)
                step_secs(1.5, tag='watchdog stopped 1.5s')
                drift = math.hypot(pose.get('x', 0.0) - xs, pose.get('y', 0.0) - ys)
                ok = (walk_dist > 0.1 and valid_before and held_before_timeout
                      and zeroed_after_timeout and drift < 0.05 and ctl.height_target == prev_h)
                print(f'watchdog timeout={timeout:.2f}s walk_dist={walk_dist:.3f} '
                      f'valid_before={valid_before} held={held_before_timeout} '
                      f'zeroed={zeroed_after_timeout} drift={drift:.3f} ok={ok}', flush=True)
                if not ok:
                    failed = True
            else:
                print(f'watchdog disabled (GO2_CMD_TIMEOUT={timeout})', flush=True)
        fell = abs(pose.get('roll', 9)) > 0.6 or abs(pose.get('pitch', 9)) > 0.6
        print('RESULT', 'FELL' if fell else ('FAIL' if failed else 'UPRIGHT'), flush=True)
        return 1 if (fell or failed) else 0
    finally:
        if world_path and os.path.exists(world_path):
            os.unlink(world_path)

if __name__ == '__main__':
    sys.exit(main())
