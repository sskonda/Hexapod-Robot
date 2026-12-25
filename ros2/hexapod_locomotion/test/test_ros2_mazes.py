# Author: Sanat Konda
# Date: 2026-12-25
# Purpose: Exercise the real ROS 2 explorer in reproducible closed-loop planar mazes.
"""Idealized kinematics and raycast mapping; not hardware or SLAM validation."""
import json
import math
import os
import time

import pytest

pytestmark = pytest.mark.skipif(os.getenv('RUN_HEXAPOD_MAZE_TESTS') != '1',
                                reason='Enable in a ROS 2 workspace.')
rclpy = pytest.importorskip('rclpy')
np = pytest.importorskip('numpy')
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.clock import ClockType
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from hexapod_locomotion.lidar_open_space_explorer import LidarOpenSpaceExplorer

MAZES = {
    'straight': ('S.E',),
    'corner': ('S##', '.##', '..E'),
    'dead_end': ('S..', '##.', 'E..'),
    'T_branch': ('S..', '#.#', '#E#'),
    'four_way': ('#.#', 'S.E', '#.#'),
    'loop': ('S..', '.#.', '..E'),
    'blocked_branch': ('S..', '.#.', '..E'),
    'multi_branch': ('S...#', '#.#.#', '..#.#', '.#..E'),
    'disconnected': ('S.#E',),
    'narrow': ('S.E',),
    'diagonal': ('S.E',),
}
RES = .10
TILE = 15
DT = 1.0
LIMIT = 1600


def geometry(name):
    if name == 'diagonal':
        start = np.array([1.0, 1.0])
        end = np.array([3.8, 3.8])
        y, x = np.indices((49, 49))
        cells = (np.stack((x,y), axis=-1)+.5)*RES
        a = cells-start
        d = end-start
        closest = start+np.clip((a@d)/(d@d), 0, 1)[...,None]*d
        return np.linalg.norm(cells-closest, axis=-1) < .75, [start,end], start,end
    layout = MAZES[name]
    tile = 8 if name == 'narrow' else TILE
    tiles = np.array([list(row) for row in layout])
    free = np.pad(np.repeat(np.repeat(tiles != '#', tile, 0), tile, 1),
                  2, constant_values=False)
    centers = [(np.array([x, y])*tile + 2 + tile/2)*RES
               for y, x in np.argwhere(tiles != '#')]
    def center(mark):
        y, x = np.argwhere(tiles == mark)[0]
        return (np.array([x, y])*tile + 2 + tile/2)*RES
    return free, centers, center('S'), center('E')


def simulate(name, known=False, overrides=None, limit=LIMIT, heading=0., noise=False, home=False, disturbance=None, dt=DT, until_complete=False):
    free, centers, start, exit_xy = geometry(name)
    h, w = free.shape
    observed = np.where(free, 0, 100).astype(np.int8) if known else np.full(free.shape, -1, np.int8)
    pos, yaw = start.copy(), heading
    odom_pos, odom_yaw = pos.copy(), yaw
    traction,cross,drift,jam = disturbance or (1.,0.,0.,'none')
    max_yaw_error, attempts, released = 0.,0,False
    rng = np.random.default_rng(42)
    params = {'publish_target_markers': False, 'scan_timeout_sec': 2.0,
              'frontier_failure_memory_enabled': True, 'frontier_suppression_duration_sec': 5.0}
    params.update(overrides or {})
    if disturbance is not None:
        params['require_scan_pose_feedback'] = True
    rclpy.init(args=['--ros-args', '--log-level', os.getenv('MAZE_LOG_LEVEL', 'error'), *[
        item for key, value in params.items() for item in
        ('-p', f'{key}:={str(value).lower() if isinstance(value, bool) else value}')]])
    explorer = LidarOpenSpaceExplorer()
    probe = rclpy.create_node('maze_simulator')
    executor = SingleThreadedExecutor()
    executor.add_node(explorer)
    executor.add_node(probe)
    # Advance simulated time deterministically and invoke one control tick per second.
    # All sensor, map, TF and velocity messages pass through actual ROS subscriptions.
    for timer in list(explorer.timers):
        timer.cancel()
    clock = explorer.get_clock()
    clock._set_ros_time_is_active(True)
    scans = probe.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    maps = probe.create_publisher(OccupancyGrid, '/map', 10)
    scan_pose_pub = probe.create_publisher(PoseWithCovarianceStamped, '/pose', 10)
    static = StaticTransformBroadcaster(probe)
    dynamic = TransformBroadcaster(probe)
    marker = probe.create_publisher(String, '/qr_code/marker_state',
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    commands = []
    nav_states = []
    probe.create_subscription(String, '/explorer/navigation_state', lambda m: nav_states.append(m.data), 10)
    probe.create_subscription(Twist, 'cmd_vel', commands.append, 10)
    laser_tf = TransformStamped()
    laser_tf.header.frame_id, laser_tf.child_frame_id = 'base_link', 'laser'
    laser_tf.transform.rotation.w = 1.
    static.sendTransform(laser_tf)
    angles = np.arange(180)*2*math.pi/180 - math.pi
    depths = np.arange(.02, 4.01, .025)
    wall_centers = (np.argwhere(~free)[:, ::-1] + .5)*RES
    min_clearance = math.inf
    visited = set()
    traveled = 0.
    stopped = 0
    exit_time = None
    previous_v = np.zeros(2)
    previous_moving = False
    stop_starts = 0
    max_accel = 0.

    def pump(predicate):
        end = time.monotonic() + 4
        while not predicate():
            executor.spin_once(timeout_sec=.001)
            if time.monotonic() > end:
                raise AssertionError('ROS message or TF not received')

    try:
        pump(lambda: scans.get_subscription_count() and maps.get_subscription_count()
             and explorer.cmd_pub.get_subscription_count() and probe.count_subscribers('/tf'))
        for step in range(limit):
            if name == 'blocked_branch' and step == 60:
                # Block the route actually being taken; the other loop leg stays open.
                if pos[0] > pos[1]:
                    free[2:2+TILE, 30:32] = False
                else:
                    free[30:32, 2:2+TILE] = False
                wall_centers = (np.argwhere(~free)[:, ::-1]+.5)*RES
            stamp = Time(seconds=100 + step*dt, clock_type=ClockType.ROS_TIME).to_msg()
            clock.set_ros_time_override(Time(seconds=100 + step*dt, clock_type=ClockType.ROS_TIME))
            rays = pos + depths[None,:,None]*np.stack((np.cos(angles+yaw), np.sin(angles+yaw)), axis=-1)[:,None,:]
            ij = np.floor(rays/RES).astype(int)
            x, y = ij[:,:,0], ij[:,:,1]
            inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
            hit = ~inside | ~free[y.clip(0,h-1),x.clip(0,w-1)]
            hit_index = np.where(hit.any(axis=1), hit.argmax(axis=1), len(depths))
            visible = inside & (np.arange(len(depths))[None,:] <= hit_index[:,None])
            observed[y[visible],x[visible]] = np.where(free[y[visible],x[visible]],0,100)
            ranges = np.append(depths, np.inf)[hit_index]
            min_clearance = min(min_clearance, float(np.linalg.norm(
                np.maximum(np.abs(wall_centers - pos) - RES/2, 0), axis=1).min()))
            for i, center in enumerate(centers):
                if np.linalg.norm(pos-center) <= .40:
                    visited.add(i)
            if exit_time is None and np.linalg.norm(pos-exit_xy) <= .40:
                exit_time = step*dt
            if min_clearance < .30:
                break

            scan = LaserScan()
            scan.header.frame_id, scan.header.stamp = 'laser', stamp
            scan.angle_min, scan.angle_increment = float(angles[0]), float(angles[1]-angles[0])
            scan.angle_max = float(angles[-1])
            scan.range_min, scan.range_max = .02, 4.0
            if noise:
                ranges = np.where(np.isfinite(ranges), np.clip(ranges + rng.normal(0,.012,len(ranges)),.02,4.), ranges)
                ranges[rng.choice(len(ranges), size=5, replace=False)] = np.nan
            scan.ranges = ranges.tolist()
            scans.publish(scan)

            grid = OccupancyGrid()
            grid.header.frame_id, grid.header.stamp = 'map', stamp
            grid.info.width, grid.info.height, grid.info.resolution = w,h,RES
            grid.info.origin.orientation.w = 1.
            grid.data = observed.ravel().tolist()
            maps.publish(grid)
            tf = TransformStamped()
            tf.header.frame_id, tf.header.stamp, tf.child_frame_id = 'map', stamp, 'base_link'
            tf_pos,tf_yaw = (odom_pos,odom_yaw) if jam == 'biased_odom' else (pos,yaw)
            tf.transform.translation.x, tf.transform.translation.y = map(float, tf_pos)
            tf.transform.rotation.z, tf.transform.rotation.w = math.sin(tf_yaw/2),math.cos(tf_yaw/2)
            if disturbance is not None and step % 3 == 0 and not (jam == 'lost_feedback' and step >= 30):
                estimate = PoseWithCovarianceStamped()
                estimate.header.frame_id,estimate.header.stamp = 'map',stamp
                estimate.pose.pose.position.x,estimate.pose.pose.position.y = map(float,pos)
                estimate.pose.pose.orientation.z,estimate.pose.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
                estimate.pose.covariance[0] = estimate.pose.covariance[7] = estimate.pose.covariance[35] = .01
                scan_pose_pub.publish(estimate)
            dynamic.sendTransform(tf)
            pump(lambda: explorer.latest_scan is not None and explorer.latest_scan.header.stamp == stamp
                 and explorer.latest_map is not None and explorer.latest_map.header.stamp == stamp
                 and explorer.tf_buffer.can_transform('map','base_link',Time.from_msg(stamp))
                 and explorer.tf_buffer.can_transform('base_link','laser',Time.from_msg(stamp)))
            if disturbance is not None and step % 3 == 0 and not (jam == 'lost_feedback' and step >= 30):
                pump(lambda: explorer.scan_pose is not None and explorer.scan_pose[1].to_msg() == stamp)
            if home and step == 0:
                marker.publish(String(data=json.dumps({'frame_id':'map', 'markers': {
                    'exit': {'x':float(exit_xy[0]), 'y':float(exit_xy[1])}}})))
                pump(lambda: explorer.home_marker_xy is not None)
                assert explorer.start_return_home_mode()
            old = len(commands)
            explorer.control_loop()
            pump(lambda: len(commands) > old)
            command = commands[-1]
            v = np.array([command.linear.x,command.linear.y])
            moving_now = bool(np.linalg.norm(v) > 1e-6 or abs(command.angular.z) > 1e-6)
            if previous_moving and not moving_now and exit_time is None:
                stop_starts += 1
            if moving_now:
                max_accel = max(max_accel,float(np.linalg.norm(v-previous_v))/dt)
            previous_v,previous_moving = v,moving_now
            dx, dy = command.linear.x*dt, command.linear.y*dt
            assert all(math.isfinite(v) for v in (dx, dy, command.angular.z))
            attempts = max(attempts,explorer.recovery_attempts)
            if jam == 'temporary' and explorer.recovery is not None and abs(dx)+abs(dy) > 1e-6:
                released = True
            frozen = (step >= 25 and (jam in ('permanent','spin_jam','biased_odom') or
                       (jam == 'temporary' and not released))) or (jam == 'intermittent' and step % 32 < 5)
            actual_x = 0. if frozen else traction*dx-cross*dy
            actual_y = 0. if frozen else traction*dy+cross*dx
            pos += np.array([math.cos(yaw)*actual_x-math.sin(yaw)*actual_y,
                             math.sin(yaw)*actual_x+math.cos(yaw)*actual_y])
            odom_pos += np.array([math.cos(odom_yaw)*dx-math.sin(odom_yaw)*dy,
                                  math.sin(odom_yaw)*dx+math.cos(odom_yaw)*dy])
            odom_yaw += command.angular.z*dt
            moving = abs(dx)+abs(dy)+abs(command.angular.z) > 1e-6
            yaw += (command.angular.z + (drift if moving else 0.))*dt
            max_yaw_error = max(max_yaw_error,abs(math.atan2(math.sin(yaw-heading),math.cos(yaw-heading))))
            traveled += math.hypot(actual_x,actual_y)
            stopped = stopped + 1 if abs(dx)+abs(dy)+abs(command.angular.z) < 1e-7 else 0
            if stopped >= math.ceil(30/dt) or (until_complete and nav_states and nav_states[-1]=='complete') or (not until_complete and not home and exit_time is not None and
                                 (len(visited) == len(centers) or name == 'blocked_branch')):
                break
        return {'case': name, 'known': known, 'heading': heading, 'noise': noise, 'home': home,
                'reached_exit': exit_time is not None, 'mission_done': explorer.mission_mode == 'done',
                'exit_time_s': exit_time, 'center_coverage': f'{len(visited)}/{len(centers)}',
                'observed_free_pct': round(100*np.count_nonzero((observed==0)&free)/free.sum(),1),
                'minimum_clearance_m': round(min_clearance,3), 'travel_m': round(traveled,2),
                'elapsed_s': step*dt, 'stopped_ticks': stopped, 'final_xy': pos.round(2).tolist(), 'exit_distance_m': round(float(np.linalg.norm(pos-exit_xy)),3),
                'recovery_attempts': attempts,'fault':explorer.navigation_fault,
                'yaw_error_deg':round(math.degrees(max_yaw_error),2), 'jam_released':released,
                'stops_before_exit':stop_starts,'max_command_accel_mps2':round(max_accel,4),
                'navigation_state':nav_states[-1] if nav_states else None}
    finally:
        explorer.destroy_node()
        probe.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


def checked(result):
    print(json.dumps(result), flush=True)
    assert result['minimum_clearance_m'] >= .399, result
    return result


@pytest.mark.parametrize('name', ['straight','corner','dead_end','T_branch',
                                  'four_way','loop','multi_branch','blocked_branch'])
def test_explore_connected_maze(name):
    result = checked(simulate(name, limit=2500 if name == 'multi_branch' else LIMIT))
    assert result['reached_exit'] and result['observed_free_pct'] >= 99., result


@pytest.mark.parametrize('name', ['T_branch','loop','diagonal'])
def test_rotated_noisy_scan(name):
    result = checked(simulate(name, heading=math.pi/2, noise=True))
    assert result['reached_exit'] and result['observed_free_pct'] >= 99., result


@pytest.mark.parametrize('name', ['disconnected','narrow'])
def test_unreachable_maze(name):
    result = checked(simulate(name, heading=math.pi/2 if name == 'narrow' else 0.,
                              noise=name == 'narrow'))
    assert not result['reached_exit'] and result['stopped_ticks'] == 30, result


@pytest.mark.parametrize('name', ['corner','dead_end','loop','disconnected'])
def test_known_marker_goal(name):
    result = checked(simulate(name, known=True, home=True))
    assert result['stopped_ticks'] == 30, result
    if name == 'disconnected':
        assert not result['mission_done'] and result['travel_m'] == 0., result
    else:
        assert result['mission_done'] and .35 <= result['exit_distance_m'] <= .85, result


@pytest.mark.parametrize('maze,disturbance',[
    ('straight',(.60,0.,.015,'none')),        # CCW drift and longitudinal slip
    ('corner',(.65,.15,-.015,'none')),       # CW drift with lateral slip
    ('dead_end',(.70,-.12,.012,'none')),
    ('T_branch',(.55,.18,.018,'none')),
    ('loop',(.65,-.12,-.015,'intermittent')),
    ('diagonal',(.45,.12,.012,'none')),
    ('straight',(1.,0.,0.,'temporary')),
])
def test_traction_and_yaw_disturbances(maze,disturbance):
    result = checked(simulate(maze,limit=3000,disturbance=disturbance))
    assert result['reached_exit'] and not result['fault'], result
    if disturbance[3] == 'temporary':
        assert result['recovery_attempts'] and result['jam_released'], result
    else:
        assert result['yaw_error_deg'] < 25., result


@pytest.mark.parametrize('jam',['permanent','spin_jam','biased_odom','lost_feedback'])
def test_unrecoverable_motion_stops(jam):
    result = checked(simulate('straight',limit=300,disturbance=(1.,0.,.012 if jam=='spin_jam' else 0.,jam)))
    assert not result['reached_exit'] and result['fault'] and result['stopped_ticks'] == 30, result


@pytest.mark.parametrize('maze,heading,disturbance',[
    ('T_branch',-math.pi/2,(.70,.15,-.02,'none')),
    ('diagonal',math.pi,(.55,-.15,.018,'none')),
    ('blocked_branch',math.pi/2,(.70,.12,.015,'none')),
])
def test_combined_noise_heading_and_slippage(maze,heading,disturbance):
    result = checked(simulate(maze,limit=3000,heading=heading,noise=True,disturbance=disturbance))
    assert result['reached_exit'] and not result['fault'], result


@pytest.mark.parametrize('drift',[.07,-.07])
def test_yaw_disturbance_beyond_control_authority(drift):
    result = checked(simulate('straight',limit=400,disturbance=(.9,0.,drift,'none')))
    assert not result['reached_exit'], result
    assert result['fault'] and result['stopped_ticks'] == 30, result


@pytest.mark.parametrize('name,limit',[('straight',3500),('T_branch',8000)])
def test_continuous_navigation_at_control_rate(name,limit):
    result = checked(simulate(name,dt=.1,limit=limit))
    assert result['reached_exit'] and not result['fault'], result
    assert result['stops_before_exit'] == 0, result
    assert result['max_command_accel_mps2'] <= .0251, result


def test_actual_explorer_mapping_completion_state():
    result = checked(simulate('straight',limit=1200,until_complete=True))
    assert result['reached_exit'] and result['observed_free_pct'] == 100., result
    assert result['navigation_state'] == 'complete', result


if __name__ == '__main__':
    import sys
    known = '--known' in sys.argv
    pure = '--pure' in sys.argv
    params = {'reactive_fallback': False} if pure else {}
    if '--tuned' in sys.argv:
        params.update(frontier_progress_timeout_sec=20., frontier_progress_epsilon_m=.03,
                      recent_path_memory_size=0)
    if '--reverse' in sys.argv:
        params['reverse_allowed'] = True
    names = [arg for arg in sys.argv[1:] if not arg.startswith('--')]
    for name in names or MAZES:
        print(json.dumps(simulate(name, known, params,
              limit=2500 if name == 'multi_branch' else LIMIT,
              heading=math.pi/2 if '--rotated' in sys.argv else 0.,
              noise='--noise' in sys.argv, home='--home' in sys.argv)), flush=True)
