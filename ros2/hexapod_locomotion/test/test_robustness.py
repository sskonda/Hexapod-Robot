# Author: Sanat Konda
# Date: 2026-12-25
# Purpose: Exercise the real control callbacks, sensor faults and planner using deterministic ROS/hardware doubles.
import importlib
import math
import random
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS

import pytest

from hexapod_locomotion import calibration_store as ik, gait_math as gait, yaw_control as yaw


class Time:
    def __init__(self, nanoseconds=0, clock_type=None):
        self.nanoseconds = nanoseconds

    @staticmethod
    def from_msg(stamp):
        return Time(stamp.sec * 10**9 + stamp.nanosec)

    def to_msg(self):
        return NS(sec=self.nanoseconds // 10**9, nanosec=self.nanoseconds % 10**9)

    def __sub__(self, other):
        return Time(self.nanoseconds - other.nanoseconds)


def vector(x=0., y=0., z=0.):
    return NS(x=x, y=y, z=z)


def quaternion(x=0., y=0., z=0., w=1.):
    return NS(x=x, y=y, z=z, w=w)


def header(stamp=0, frame='base_link'):
    return NS(stamp=Time(stamp).to_msg(), frame_id=frame)


def twist(x=0., y=0., z=0.):
    return NS(linear=vector(x, y), angular=vector(z=z))


class Twist(NS):
    def __init__(self):
        super().__init__(linear=vector(), angular=vector())


class Pub:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class Node:
    overrides = {}

    def __init__(self, name):
        self.params = {}
        self.ns = 10**9
        self.clock = NS(now=lambda: Time(self.ns), clock_type=None)
        self.logger = NS(**{name: lambda *args, **kwargs: None
                           for name in ('info', 'warn', 'warning', 'error', 'debug')})

    def declare_parameter(self, name, default, *args):
        self.params[name] = self.overrides.get(name, default)

    def get_parameter(self, name):
        return NS(value=self.params[name])

    def get_clock(self):
        return self.clock

    def get_logger(self):
        return self.logger

    def create_publisher(self, *_):
        return Pub()

    def create_timer(self, *_):
        return NS(cancel=lambda: None)

    def create_subscription(self, *_):
        return None

    create_service = add_on_set_parameters_callback = create_subscription

    def destroy_node(self):
        pass


class TransformException(Exception):
    pass


class Buffer:
    def __init__(self):
        self.fail = False
        self.pose = (0., 0., 0.)
        self.stamp = 10**9
        self.laser = quaternion()

    def lookup_transform(self, target, source, stamp):
        if self.fail:
            raise TransformException()
        x, y, angle = self.pose if target == 'map' else (0., 0., 0.)
        q = self.laser if source == 'laser' and target == 'base_link' else quaternion(*yaw.quaternion_from_euler(0, 0, angle))
        return NS(header=header(self.stamp), transform=NS(translation=vector(x, y), rotation=q))


def imu(stamp=10**9, q=(0, 0, 0, 1), gyro=0.0, cov=0.05, accel=None):
    return NS(header=header(stamp, 'imu_link'), linear_acceleration=accel or vector(z=9.80665),
              angular_velocity=vector(z=gyro), orientation=quaternion(*q),
              orientation_covariance=[cov if i % 4 == 0 else 0. for i in range(9)],
              angular_velocity_covariance=[0.]*9, linear_acceleration_covariance=[0.]*9)


def odom():
    return NS(header=header(), child_frame_id='', pose=NS(pose=NS(position=vector(), orientation=quaternion()), covariance=[0.]*36),
              twist=NS(twist=twist(), covariance=[0.]*36))


def joint():
    return NS(header=header(), name=[], position=[])


def scan(stamp=10**9, values=None, n=360):
    return NS(header=header(stamp, 'laser'), ranges=[math.inf]*n if values is None else values,
              angle_min=-math.pi, angle_max=math.pi-math.pi/180, angle_increment=math.pi/180,
              range_min=.15, range_max=8., time_increment=0., scan_time=.1)


def grid(w=50, h=50, res=.05, data=None, angle=0.):
    return NS(header=header(10**9, 'map'), info=NS(width=w, height=h, resolution=res,
              origin=NS(position=vector(), orientation=quaternion(*yaw.quaternion_from_euler(0,0,angle)))),
              data=[0]*(w*h) if data is None else data)


@pytest.fixture
def modules(monkeypatch):
    """Load production modules with minimal, explicit doubles, never real I2C or GPIO."""
    def module(name, **attributes):
        m = ModuleType(name)
        vars(m).update(attributes)
        monkeypatch.setitem(sys.modules, name, m)
    module('rclpy')
    module('rclpy.node', Node=Node)
    module('rclpy.time', Time=Time)
    module('rclpy.qos', QoSProfile=lambda **kw: NS(**kw), qos_profile_sensor_data=1,
           DurabilityPolicy=NS(TRANSIENT_LOCAL=1), ReliabilityPolicy=NS(RELIABLE=1))
    module('sensor_msgs.msg', Imu=lambda: imu(), JointState=joint, LaserScan=scan,
           MagneticField=lambda: NS(header=header(), magnetic_field=vector(), magnetic_field_covariance=[0.]*9),
           CameraInfo=NS, Image=NS)
    module('geometry_msgs.msg', Twist=Twist, Vector3=vector, Point=vector, PoseWithCovarianceStamped=NS,
           TransformStamped=lambda: NS(header=header(), child_frame_id='', transform=NS(translation=vector(), rotation=quaternion())))
    module('nav_msgs.msg', Odometry=odom, OccupancyGrid=grid)
    status = lambda: NS(values=[], level=0, message='', name='', hardware_id='')
    status.OK, status.WARN, status.ERROR = 0, 1, 2
    module('diagnostic_msgs.msg', DiagnosticArray=lambda: NS(header=header(), status=[]),
           DiagnosticStatus=status, KeyValue=NS)
    module('rcl_interfaces.msg', SetParametersResult=NS)
    module('tf2_ros', Buffer=Buffer, TransformException=TransformException,
           TransformListener=lambda *a: None, TransformBroadcaster=lambda *a: NS(sendTransform=lambda *a: None))
    module('visualization_msgs.msg', Marker=NS, MarkerArray=lambda: NS(markers=[]))
    module('std_msgs.msg', String=NS)
    module('std_srvs.srv', Trigger=NS)
    module('builtin_interfaces.msg', Duration=NS)
    module('ament_index_python.packages', get_package_share_directory=lambda _: str(Path(__file__).resolve().parents[1]))
    module('cv_bridge', CvBridge=NS)
    names = ('locomotion', 'servo_driver', 'lidar_open_space_explorer', 'bno055_publisher', 'qr_wall_marker', 'calibration')
    out = {}
    for name in names:
        fullname = 'hexapod_locomotion.' + name
        monkeypatch.delitem(sys.modules, fullname, raising=False)
        out[name] = importlib.import_module(fullname)
    Node.overrides = {}
    yield NS(**out)
    Node.overrides = {}
    for name in names:
        sys.modules.pop('hexapod_locomotion.' + name, None)


@pytest.mark.parametrize('angles', [(0,0,0), (.3,-.2,.8), (math.pi/2,0,0), (0,0,math.pi/2)])
def test_quaternion_rotation_roundtrip(angles):
    q = yaw.quaternion_from_euler(*angles)
    v = (1.,2.,3.)
    rotated = yaw.rotate_vector_by_quaternion(v, q)
    assert math.hypot(*rotated) == pytest.approx(math.hypot(*v))
    assert yaw.rotate_vector_by_quaternion(rotated, yaw.quaternion_conjugate(q)) == pytest.approx(v)


@pytest.mark.parametrize('coords', [(0,0,-230), (0,0,0), (float('nan'),0,0), (500,0,0)])
def test_unreachable_ik(coords):
    with pytest.raises(ValueError):
        ik.servo_angles_from_leg_coordinates(0, coords)


def test_ik_nominal_and_calibration():
    coords = ik.locomotion_default_leg_coordinates()
    for i, point in enumerate(coords):
        angles = ik.servo_angles_from_leg_coordinates(i, point)
        assert all(0 <= angle <= 180 for angle in angles.values())
    offsets = ik.load_offsets(str(Path(__file__).resolve().parents[1]/'config/servo_calibration.yaml'))
    normalized = ik.normalize_offsets_for_locomotion(offsets)
    assert all(math.isfinite(x) for x in normalized.values())


@pytest.mark.parametrize('gait_name', ['tripod', 'wave'])
@pytest.mark.parametrize('velocity', [(0,0,0), (.06,0,0), (-.03,0,0), (0,.05,0), (.025,-.025,.1), (0,0,.3)])
def test_control_loop_and_stop(modules, monkeypatch, gait_name, velocity):
    Node.overrides = {'gait': gait_name, 'use_imu': False, 'publish_yaw_hold_diagnostics': False}
    node = modules.locomotion.LocomotionNode()
    old = None
    for tick in range(250):
        node.ns += 20_000_000
        if tick < 150:
            node.cmd_vel_callback(twist(*velocity))
        node.control_loop()
        points = node.last_points
        if old is not None and points is not None:
            assert max(math.dist(a,b) for a,b in zip(old,points)) <= node.max_foot_speed_mm_s*.02 + 1e-7
        if points is not None:
            old = points
    assert len(node.target_publisher.messages) > 100
    assert node.gait_state is None
    assert all(
        math.dist(a,b) < 1e-7 for a,b in zip(node.last_points,node.calculate_stance_points()))
    assert node.odom_publisher.messages[-1].twist.twist.linear.x == 0.
    assert all(len(m.position)==18 and all(0 <= a <= math.pi for a in m.position)
               for m in node.target_publisher.messages)


def test_imu_mount_stale_and_replay(modules, monkeypatch):
    Node.overrides = {'use_imu': True, 'imu_yaw': math.pi/2, 'publish_yaw_hold_diagnostics': False}
    node = modules.locomotion.LocomotionNode()
    now = [0.]
    monkeypatch.setattr(modules.locomotion.time, 'monotonic', lambda: now[0])
    m = imu(q=yaw.quaternion_from_euler(0,0,math.pi/2))
    node.imu_callback(m)
    assert node.imu_yaw_rad == pytest.approx(0.)
    assert node._active_yaw_estimate()[0]
    now[0] = 1.
    node.imu_callback(m)  # duplicate timestamp cannot refresh the estimate
    assert not node._active_yaw_estimate()[0]
    node.imu_callback(imu(stamp=2*10**9, accel=vector(x=math.nan)))
    assert not node._active_yaw_estimate()[0]


def test_rejected_pose_does_not_integrate_motion(modules, monkeypatch):
    Node.overrides = {'publish_yaw_hold_diagnostics': False}
    node = modules.locomotion.LocomotionNode()
    monkeypatch.setattr(node, 'publish_points', lambda _: False)
    for _ in range(40):
        node.ns += 20_000_000
        node.cmd_vel_callback(twist(.03))
        node.control_loop()
    assert node.odom_x_m == 0 and node.odom_y_m == 0
    assert node.odom_publisher.messages[-1].pose.covariance[0] >= 1e3


def test_tripod_and_wave_stance_speed():
    for swing in (.5, 1/6):
        phase0, phase1, period, velocity = swing+.02, swing+.03, .8, 40.
        travel = velocity*period*(1-swing)
        a = gait.tripod_leg_pose([0,0,0], [travel,0], 40, phase0, 0, swing)
        b = gait.tripod_leg_pose([0,0,0], [travel,0], 40, phase1, 0, swing)
        assert (a[0]-b[0])/(period*(phase1-phase0)) == pytest.approx(velocity)


def test_servo_faults(modules, monkeypatch):
    writes = []
    class Hardware:
        def set_servo_angle(self, channel, angle):
            writes.append((channel,angle))
    Node.overrides = {'dry_run': False, 'enable_power_control': False, 'apply_offsets': False}
    monkeypatch.setattr(modules.servo_driver, 'ServoController', Hardware)
    now = [0.]
    monkeypatch.setattr(modules.servo_driver.time,'monotonic',lambda: now[0])
    node = modules.servo_driver.ServoDriver()
    def send(positions, names=ik.JOINT_NAMES, stamp=None):
        node.ns += 20_000_000
        node.target_callback(NS(header=header(node.ns if stamp is None else stamp), name=names, position=positions))
    valid = [math.pi/2]*18
    for bad in (valid[:-1], [math.nan]+valid[1:], [-1.]+valid[1:], [4.]+valid[1:]):
        send(bad)
    send(valid, [ik.JOINT_NAMES[0]]*18)
    send(valid, stamp=0)
    assert not writes
    send(valid)
    assert len(writes)==18
    send(valid)
    assert len(writes)==18  # unchanged frame avoids I2C traffic
    now[0]=1.
    node.watchdog()
    send([1.4]*18)
    assert node.fault and len(writes)==18
    assert node.reset_fault(None, NS()).success
    send([1.4]*18)
    assert len(writes)==36
    monkeypatch.setattr(node.servo, 'set_servo_angle', lambda *a: (_ for _ in ()).throw(OSError('I2C fault')))
    send([1.3]*18)
    assert node.fault


@pytest.mark.parametrize('condition,allowed', [('clear',True),('front',False),('stale',False),
    ('missing_tf',False),('invalid',False),('partial',False),('rear_turn',False),
    ('nan_cmd',False),('rotated_front',False)])
def test_scan_guard(modules, condition, allowed):
    node=modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    cmd=twist(.01)
    msg=scan()
    if condition=='front': msg.ranges[180]=.25
    elif condition=='stale': msg.header=header(0,'laser')
    elif condition=='missing_tf': node.tf_buffer.fail=True
    elif condition=='invalid': msg.ranges=[math.nan]*360
    elif condition=='partial': msg.ranges=msg.ranges[:60]
    elif condition=='rear_turn': msg.ranges[0]=.25; cmd=twist(z=.02)
    elif condition=='nan_cmd': cmd=twist(math.nan)
    elif condition=='rotated_front': node.tf_buffer.laser=quaternion(*yaw.quaternion_from_euler(0,0,math.pi/2)); msg.ranges[90]=.25
    node.scan_callback(msg)
    assert node.safe_motion(cmd)==allowed
    node.publish_motion(cmd)
    actual=node.cmd_pub.messages[-1]
    assert node.cmd_is_nonzero(actual)==allowed


def test_dijkstra_and_rotated_map(modules):
    node=modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    g=grid(5,5,1.,angle=math.pi/2)
    for x in range(5):
        for y in range(5):
            assert node.world_to_grid(g,*node.grid_to_world(g,x,y))==(x,y)
    assert node.world_to_grid(grid(5,5,1.),-.01,.5) is None
    cls=modules.lidar_open_space_explorer.PlannerGrid
    safety=bytearray([1,1,1,1,0,1,1,1,1])
    p=cls(3,3,1.,safety,bytearray(9),safety,safety,safety,[1.]*9)
    reachable,parent,cost=node.shortest_paths(p,0)
    assert cost[8]==pytest.approx(4.)
    assert not reachable[4]
    assert node.reconstruct_world_path(grid(3,3,1.),parent,0,8)
    rng=random.Random(2027)
    for _ in range(100):
        safe=bytearray(rng.random()>.3 for _ in range(36));safe[0]=1
        p=cls(6,6,1.,safe,bytearray(36),safe,safe,safe,[1.]*36)
        reached,parents,costs=node.shortest_paths(p,0)
        for i in range(1,36):
            if reached[i]:
                assert i in list(node.safe_neighbor_indices(parents[i],p))
                assert costs[i] > costs[parents[i]]


def test_frontier_suppression_and_map_updates(modules, monkeypatch):
    node=modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    node.tf_buffer.pose=(1.0,1.0,0.)
    g=grid(60,60)
    for y in range(60):
        for x in range(40,60):
            g.data[y*60+x]=-1
    node.map_callback(g)
    original = node.count_visible_unknown_cells
    calls = []
    def count(*args):
        calls.append(args[-1])
        return original(*args)
    monkeypatch.setattr(node, 'count_visible_unknown_cells', count)
    target=node.find_frontier_target()
    assert target is not None
    assert math.dist((target.x_m, target.y_m), node.tf_buffer.pose[:2]) > node.frontier_goal_tolerance_m
    assert 0 < len(calls) <= node.max_projection_attempts_per_frontier
    node.add_suppressed_frontier_area(target.x_m,target.y_m,node.now_sec()+60,'test')
    next_target=node.find_frontier_target()
    assert next_target is None or not node.frontier_is_suppressed(next_target.x_m,next_target.y_m)
    assert node.path_segment_safe((1.2,1.))
    g2=grid(60,60)
    for y in range(60):
        g2.data[y*60+23]=100
    node.map_callback(g2)
    assert not node.path_segment_safe((1.5,1.))


def test_spin_requires_measured_motion(modules):
    node=modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    node.qr_spin_enabled=True; node.qr_spin_active=True; node.mission_mode='qr_spin'; node.qr_spin_phase='spin'
    node.qr_spin_phase_started_sec=node.now_sec()
    node.last_gyro_stamp=Time(node.ns)
    node.qr_spin_step_duration_sec=.1
    node.qr_spin_accumulated_angle_rad=0.
    node.ns+=2_000_000_000
    node.last_gyro_stamp=Time(node.ns)
    assert node.update_qr_spin_maneuver().angular.z==0
    assert not node.qr_spin_active


def test_pca_burst_write(modules, monkeypatch):
    writes=[]
    fake=NS(write_byte_data=lambda *args: None,read_byte_data=lambda *args: 0,
            write_i2c_block_data=lambda *args: writes.append(args))
    monkeypatch.setitem(sys.modules,'smbus',NS(SMBus=lambda _:fake))
    p=modules.calibration.PCA9685()
    p.set_pwm(3,0,513)
    assert writes==[(0x40,0x06+12,[0,0,1,2])]
    with pytest.raises(ValueError):
        p.set_pwm(16,0,512)


def test_bno055_single_prediction_and_magnetic_rejection(modules, monkeypatch):
    module=modules.bno055_publisher
    Node.overrides={'mode':'AMG_MODE','imu_startup_still_time_sec':0.,
                    'show_imu_data':False}
    monkeypatch.setattr(module.BNO055UART,'__init__',lambda self,**kw: None)
    now=[0.]
    magnetic=[(50e-6,0.,0.)]
    monkeypatch.setattr(module.time,'monotonic',lambda: now[0])
    monkeypatch.setattr(module.BNO055UART,'read_imu_measurements',
                        lambda self: ((0.,0.,9.80665),magnetic[0],(0.,0.,.1)))
    monkeypatch.setattr(module.BNO055UART,'read_calibration_status',lambda self:(3,3,3,3))
    node=module.BNO055Publisher()
    calls={'predict':0,'update':0}
    for method in calls:
        function=getattr(node.yaw_filter,method)
        def wrapper(*args, method=method, function=function, **kwargs):
            calls[method]+=1
            return function(*args,**kwargs)
        monkeypatch.setattr(node.yaw_filter,method,wrapper)
    for tick in range(10):
        now[0]+=.02
        node.ns+=20_000_000
        before=sum(calls.values())
        node.publish_measurements()
        assert sum(calls.values())-before==1
    assert calls['update']>0
    magnetic[0]=(135e-6,0,0)
    now[0]+=.02
    node.publish_measurements()
    assert not node.last_yaw_trusted
    assert node.last_yaw_covariance==node.relative_yaw_covariance


def test_bno_uart_retry_and_decode(modules, monkeypatch):
    import struct
    driver=object.__new__(modules.bno055_publisher.BNO055UART)
    driver.port='test'; driver.read_retry_count=2; driver.retry_backoff_sec=0.
    data=struct.pack('<hhhhhhhhh',100,-200,981,160,320,-160,16,-32,48)
    responses=iter([bytes([0xEE,0x07]),bytes([0xBB,18]),data])
    requests=[]
    driver.serial=NS(reset_input_buffer=lambda:None,write=requests.append,flush=lambda:None,
                     read=lambda n:next(responses))
    accel,mag,gyro=driver.read_imu_measurements()
    assert len(requests)==2 and requests[0]==requests[1]
    assert accel==pytest.approx((1.,-2.,9.81))
    assert mag==pytest.approx((10e-6,20e-6,-10e-6))
    assert gyro==pytest.approx(tuple(math.radians(v) for v in (1,-2,3)))


def test_calibrated_off_axis_qr_projection(modules):
    marker=object.__new__(modules.qr_wall_marker.QrWallMarkerNode)
    marker.map_frame='map'; marker.front_search_half_width_rad=.05
    marker.observation_tolerance_sec=.15; marker.clock=NS(clock_type=None)
    marker.get_clock=lambda: marker.clock
    # Optical Z points 45 degrees left, not along the robot's front.
    cam_q=quaternion(*yaw.quaternion_from_euler(0,math.pi/2,math.pi/4))
    def lookup(target, source, stamp):
        q=cam_q if target=='laser' else quaternion()
        return NS(transform=NS(rotation=q,translation=vector()))
    marker.tf_buffer=NS(lookup_transform=lookup)
    msg=scan()
    msg.ranges[180]=1.; msg.ranges[225]=2.
    point=marker.project_observation(msg,'optical',Time(10**9),(0.,0.,1.))
    assert point==pytest.approx((math.sqrt(2),math.sqrt(2)))
    assert marker.project_observation(msg,'optical',Time(2*10**9),(0.,0.,1.)) is None


def test_spin_advances_on_measured_gyro(modules, monkeypatch):
    node=modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    node.qr_spin_enabled=True; node.qr_spin_active=True; node.mission_mode='qr_spin'
    node.qr_spin_phase='spin'; node.qr_spin_phase_started_sec=node.now_sec()
    node.qr_spin_step_angle_rad=.05; node.qr_spin_total_angle_rad=.1
    node.qr_spin_accumulated_angle_rad=0.; node.last_gyro_stamp=Time(node.ns)
    for _ in range(6):
        node.ns+=100_000_000
        node.gyro_callback(imu(stamp=node.ns,gyro=.1))
    assert node.qr_spin_accumulated_angle_rad==pytest.approx(.06)
    assert node.update_qr_spin_maneuver().angular.z==0
    assert node.qr_spin_phase=='pause'
    node.ns+=300_000_000
    node.update_qr_spin_maneuver()
    assert not node.qr_spin_active


def test_explorer_locomotion_servo_closed_callback_chain(modules, monkeypatch):
    Node.overrides={'exploration_mode':'reactive','publish_target_markers':False,
                    'publish_yaw_hold_diagnostics':False,'enable_power_control':False}
    explorer=modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    drive=modules.locomotion.LocomotionNode()
    servo=modules.servo_driver.ServoDriver()
    for method in ('publish_reactive_markers','clear_target_markers'):
        monkeypatch.setattr(explorer,method,lambda *args:None)
    # Real callbacks, deterministic clocks, physical devices mocked.
    start=10**9
    moving=0
    for i in range(160):
        now=start+(i+1)*20_000_000
        drive.ns=servo.ns=explorer.ns=now
        if i%5==0:
            msg=scan(now)
            if i>=100:
                msg.ranges=[.25]*360
            explorer.scan_callback(msg)
            explorer.control_loop()
            command=explorer.cmd_pub.messages[-1]
            moving+=explorer.cmd_is_nonzero(command)
            if i>=100: assert not explorer.cmd_is_nonzero(command)
            drive.cmd_vel_callback(command)
        drive.control_loop()
        if drive.target_publisher.messages:
            servo.target_callback(drive.target_publisher.messages[-1])
    assert moving>0
    assert drive.gait_state is None
    assert servo.last_angles and all(0<=v<=180 for v in servo.last_angles.values())
    assert not servo.fault


def test_real_opencv_qr_detection_and_stamped_observation(modules, monkeypatch):
    cv2=pytest.importorskip('cv2')
    pytest.importorskip('numpy')
    fullname='hexapod_locomotion.qr_code_detector'
    monkeypatch.delitem(sys.modules,fullname,raising=False)
    module=importlib.import_module(fullname)
    detector=module.QrCodeDetectorNode()
    encoded=cv2.QRCodeEncoder_create().encode('red')
    padded=cv2.copyMakeBorder(encoded,4,4,4,4,cv2.BORDER_CONSTANT,value=255)
    frame=cv2.resize(padded,None,fx=8,fy=8,interpolation=cv2.INTER_NEAREST)
    texts,polygons=detector._decode_qr_codes(cv2.cvtColor(frame,cv2.COLOR_GRAY2BGR))
    assert 'red' in texts
    height,width=frame.shape
    image=NS(header=header(10**9,'optical'),width=width,height=height)
    detector.camera_info=NS(header=header(10**9,'optical'),width=width,height=height,
                           k=[200.,0.,width/2,0.,200.,height/2,0.,0.,1.],
                           d=[0.]*5,distortion_model='plumb_bob')
    detector.publish_observation(image,'red',polygons[texts.index('red')])
    import json
    observation=json.loads(detector.observation_pub.messages[-1].data)
    assert observation['stamp_ns']==10**9 and observation['frame_id']=='optical'
    assert observation['ray'][2]==1.
    detector.camera_info.k[0]=0.
    detector.publish_observation(image,'red',polygons[texts.index('red')])
    assert len(detector.observation_pub.messages)==1
    sys.modules.pop(fullname,None)


@pytest.mark.parametrize('fault', [
    'zero', 'negative', 'below_min', 'negative_inf', 'all_nan', 'blind_sector', 'seam_gap',
    'partial_fov', 'zero_increment', 'nan_increment', 'invalid_angle_max', 'large_step',
    'range_min_inside_radius', 'range_max_too_short', 'future', 'old_receipt', 'old_header',
    'missing_tf', 'invalid_rotation', 'invalid_tf_translation', 'empty',
])
def test_navigation_rejects_bad_scan(modules, fault, monkeypatch):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    msg = scan()
    if fault == 'zero': msg.ranges[180] = 0.
    elif fault == 'negative': msg.ranges[180] = -.1
    elif fault == 'below_min': msg.ranges[180] = .1
    elif fault == 'negative_inf': msg.ranges[180] = -math.inf
    elif fault == 'all_nan': msg.ranges = [math.nan]*360
    elif fault == 'blind_sector': msg.ranges[100:115] = [math.nan]*15
    elif fault == 'seam_gap': msg.ranges[:6] = msg.ranges[-6:] = [math.nan]*6
    elif fault == 'partial_fov': msg.ranges = msg.ranges[:90]
    elif fault == 'zero_increment': msg.angle_increment = 0.
    elif fault == 'nan_increment': msg.angle_increment = math.nan
    elif fault == 'invalid_angle_max': msg.angle_max = math.nan
    elif fault == 'large_step': msg.angle_increment = .2
    elif fault == 'range_min_inside_radius': msg.range_min = .4
    elif fault == 'range_max_too_short': msg.range_max = .2
    elif fault == 'future': msg.header = header(node.ns+10**9,'laser')
    elif fault == 'old_header': msg.header = header(0,'laser')
    elif fault == 'missing_tf': node.tf_buffer.fail = True
    elif fault == 'invalid_rotation': node.tf_buffer.laser = quaternion(w=0.)
    elif fault == 'invalid_tf_translation':
        original = node.tf_buffer.lookup_transform
        def invalid(*args):
            tf = original(*args)
            tf.transform.translation.x = math.nan
            return tf
        monkeypatch.setattr(node.tf_buffer,'lookup_transform',invalid)
    elif fault == 'empty': msg.ranges = []
    node.scan_callback(msg)
    if fault == 'old_receipt':
        node.latest_scan_time = Time(0)
    assert node.scan_points() is None
    assert not node.safe_motion(twist(.01))
    node.publish_motion(twist(.01))
    assert not node.cmd_is_nonzero(node.cmd_pub.messages[-1])


@pytest.mark.parametrize('direction', range(16))
def test_collision_envelope_all_directions(modules, direction):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    node.scan_callback(scan())
    theta = direction*math.pi/8
    cmd = twist(.01*math.cos(theta),.01*math.sin(theta))
    assert node.safe_motion(cmd)
    # An obstacle at every bearing inside the modeled body must stop ANY motion.
    for beam in range(360):
        points = [(math.cos(beam*math.pi/180)*.25,math.sin(beam*math.pi/180)*.25)]
        assert not node.safe_motion(cmd,points)
    # In the inflated margin, a recovery may only move strictly away.
    toward = (.39*math.cos(theta),.39*math.sin(theta))
    away = (-toward[0],-toward[1])
    assert not node.safe_motion(cmd,[toward],retreat=True)
    assert not node.safe_motion(cmd,[away])
    assert node.safe_motion(cmd,[away],retreat=True)
    assert not node.safe_motion(twist(z=.02),[away],retreat=True)


def test_random_swept_motion_against_independent_samples(modules):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    node.scan_callback(scan())
    rng = random.Random(2027)
    horizon = node.scan_timeout_sec+.5+1/node.cmd_vel_rate_hz
    for _ in range(3000):
        vx,vy = rng.uniform(-.018,.018),rng.uniform(-.012,.012)
        angle,distance = rng.uniform(-math.pi,math.pi),rng.uniform(.25,.55)
        obstacle = (distance*math.cos(angle),distance*math.sin(angle))
        cmd = twist(vx,vy)
        # Independent dense time sampling; safety guard must never accept an intersecting footprint.
        intersect = any(math.dist(obstacle,(vx*horizon*i/256,vy*horizon*i/256)) <= .40
                        for i in range(257))
        assert not (intersect and node.safe_motion(cmd,[obstacle]))
        if distance > .40+math.hypot(vx,vy)*horizon:
            assert node.safe_motion(cmd,[obstacle])


@pytest.mark.parametrize('cmd', [twist(.019),twist(y=-.013),twist(z=.041),twist(math.nan),
                                 twist(y=math.inf),twist(z=-math.inf)])
def test_command_bounds(modules,cmd):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    node.scan_callback(scan())
    assert not node.safe_motion(cmd)


@pytest.mark.parametrize('condition', ['wrong_frame','bad_value','bad_origin','bad_rotation',
                                       'empty','negative_resolution','future','stale'])
def test_invalid_or_stale_map_fails_closed(modules, condition):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    msg = grid()
    if condition == 'wrong_frame': msg.header.frame_id = 'odom'
    elif condition == 'bad_value': msg.data[0] = 101
    elif condition == 'bad_origin': msg.info.origin.position.x = math.nan
    elif condition == 'bad_rotation': msg.info.origin.orientation.w = 0.
    elif condition == 'empty': msg.data = []
    elif condition == 'negative_resolution': msg.info.resolution = -.05
    elif condition == 'future': msg.header.stamp = Time(node.ns+10**9).to_msg()
    elif condition == 'stale': msg.header.stamp = Time(-10**10).to_msg()
    node.map_callback(msg)
    assert not node.map_is_fresh()


def recovery_node(modules, monkeypatch):
    Node.overrides = {'publish_target_markers':False,'scan_timeout_sec':2.0}
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    # Use a fixed, known-clear map and deliberately freeze or advance actual pose.
    g = grid(80,80,.1)
    node.tf_buffer.pose = (4.,4.,0.)
    monkeypatch.setattr(node,'frontier_control',lambda: twist(.018))
    monkeypatch.setattr(node,'clear_target_markers',lambda: None)
    monkeypatch.setattr(node,'publish_reactive_markers',lambda *_: None)
    def step(values=None, pose=None, map_fresh=True, tf_fresh=True, scan_fresh=True):
        node.ns += 10**9
        if pose is not None:
            node.tf_buffer.pose = pose
        if tf_fresh:
            node.tf_buffer.stamp = node.ns
        if map_fresh:
            g.header = header(node.ns,'map')
            node.map_callback(g)
        if scan_fresh:
            node.scan_callback(scan(node.ns,values))
        node.control_loop()
        return node.cmd_pub.messages[-1]
    return node,step


@pytest.mark.parametrize('jam',['temporary','permanent'])
def test_recovery_motion_feedback_and_retry_budget(modules,monkeypatch,jam):
    node,step = recovery_node(modules,monkeypatch)
    first_recovery = False
    for _ in range(70):
        command = step()
        if node.recovery is not None:
            first_recovery = True
            if jam == 'temporary':
                x,y,yaw = node.tf_buffer.pose
                node.tf_buffer.pose = (x+command.linear.x,y+command.linear.y,yaw+command.angular.z)
        elif jam == 'temporary' and first_recovery and not node.navigation_fault:
            x,y,yaw = node.tf_buffer.pose
            node.tf_buffer.pose = (x+command.linear.x,y+command.linear.y,yaw+command.angular.z)
    assert first_recovery
    if jam == 'permanent':
        assert node.navigation_fault and node.recovery_attempts == 2
        assert not node.cmd_is_nonzero(step())
    else:
        assert not node.navigation_fault and node.recovery is None
        assert node.recovery_attempts == 0 and node.tf_buffer.pose[0] > 4.2


def test_hard_collision_latches_until_clear_reset(modules,monkeypatch):
    node,step = recovery_node(modules,monkeypatch)
    assert node.cmd_is_nonzero(step())
    assert not node.cmd_is_nonzero(step([.25]*360))
    assert 'footprint' in node.navigation_fault and not node.reset_navigation_fault(None,NS()).success
    assert not node.cmd_is_nonzero(step())
    assert node.reset_navigation_fault(None,NS()).success
    assert node.cmd_is_nonzero(step())


def test_surrounded_stops_without_blind_recovery(modules,monkeypatch):
    node,step = recovery_node(modules,monkeypatch)
    for _ in range(10):
        assert not node.cmd_is_nonzero(step([.35]*360))
    assert node.navigation_fault and node.recovery_attempts == 0


@pytest.mark.parametrize('fault',['scan_loss','map_loss','tf_loss','pose_jump','contact','disabled'])
def test_recovery_interruptions(modules,monkeypatch,fault):
    node,step = recovery_node(modules,monkeypatch)
    for _ in range(16):
        step()
        if node.recovery is not None:
            break
    assert node.recovery is not None
    if fault == 'scan_loss':
        node.latest_scan_time = Time(0)
        cmd = step(scan_fresh=False)
    elif fault == 'map_loss':
        node.latest_map_time = Time(0)
        cmd = step(map_fresh=False)
    elif fault == 'tf_loss':
        node.tf_buffer.stamp = 0
        cmd = step(tf_fresh=False)
    elif fault == 'pose_jump':
        cmd = step(pose=(5.,4.,0.))
    elif fault == 'contact':
        cmd = step([.25]*360)
    else:
        node.enabled = False
        cmd = step()
    assert not node.cmd_is_nonzero(cmd) and node.navigation_fault and node.recovery is None


def test_pose_jump_and_stale_tf_stop_without_recovery(modules,monkeypatch):
    node,step = recovery_node(modules,monkeypatch)
    assert node.cmd_is_nonzero(step())
    assert not node.cmd_is_nonzero(step(pose=(5.,4.,0.)))
    assert not node.navigation_fault and node.recovery is None
    node.ns += 10**10
    node.tf_buffer.stamp = 0
    assert not node.cmd_is_nonzero(step(tf_fresh=False))
    assert node.recovery is None


def test_map_disallows_recovery_through_unknown_cells(modules,monkeypatch):
    node,step = recovery_node(modules,monkeypatch)
    step()
    node.latest_map.data = [-1]*len(node.latest_map.data)
    node.planner_cache = None
    node.start_recovery(node.robot_pose_in_map(),node.scan_points(),twist(.018))
    assert node.recovery is None and node.navigation_fault


@pytest.mark.parametrize('yaw_error',[.1,-.1,.4,-.4])
def test_map_heading_correction_has_correct_sign_and_is_bounded(modules,monkeypatch,yaw_error):
    node,step = recovery_node(modules,monkeypatch)
    step()
    cmd = step(pose=(4.,4.,yaw_error))
    assert math.copysign(1,cmd.angular.z) == -math.copysign(1,yaw_error)
    assert abs(cmd.angular.z) <= node.max_turn_rate_rad_s
    if abs(yaw_error) > .35:
        assert cmd.linear.x == cmd.linear.y == 0.
    else:
        assert cmd.linear.x > 0.


def test_external_heading_control_disables_hidden_gait_correction(modules,monkeypatch):
    Node.overrides = {'use_imu':True,'external_heading_control':True,'publish_yaw_hold_diagnostics':False}
    node = modules.locomotion.LocomotionNode()
    node.imu_callback(imu(gyro=.1))
    node.heading_hold_target_rad = -.3
    node.cmd_vel_callback(twist(.018))
    assert node.active_motion_command(.02) == (.018,0.,0.)
    node.cmd_vel_callback(twist(.018,z=-.03))
    assert node.active_motion_command(.02) == (.018,0.,-.03)


def test_scan_matched_pose_rejects_replays_invalid_covariance_and_wrong_frame(modules):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    def msg(stamp, x=4., frame='map', covariance=.02):
        cov = [covariance]*36
        return NS(header=header(stamp,frame),pose=NS(pose=NS(position=vector(x,4.),
                                                             orientation=quaternion()),covariance=cov))
    node.scan_pose_callback(msg(node.ns))
    assert node.scan_pose[0] == (4.,4.,0.)
    node.scan_pose_callback(msg(node.ns,9.))
    assert node.scan_pose[0][0] == 4.
    node.ns += 10**9
    node.scan_pose_callback(msg(node.ns,9.,frame='odom'))
    node.scan_pose_callback(msg(node.ns,9.,covariance=math.nan))
    node.scan_pose_callback(msg(node.ns,9.,covariance=-1.))
    assert node.scan_pose[0][0] == 4.
    node.scan_pose_callback(msg(node.ns,4.05))
    assert node.scan_pose[0][0] == 4.05
    node.require_scan_pose_feedback = True
    assert node.feedback_pose((5.,4.,0.)) == (4.05,4.,0.)
    node.ns += 11*10**9
    assert node.feedback_pose((5.,4.,0.),fresh=True) is None


def test_random_curved_swept_footprint(modules):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    node.scan_callback(scan())
    rng = random.Random(54321)
    horizon = node.scan_timeout_sec+.5+1/node.cmd_vel_rate_hz
    for _ in range(2000):
        vx,vy = rng.uniform(-.018,.018),rng.uniform(-.012,.012)
        wz = rng.choice((-1,1))*rng.uniform(.001,.04)
        angle,distance = rng.uniform(-math.pi,math.pi),rng.uniform(.35,.55)
        obstacle = (distance*math.cos(angle),distance*math.sin(angle))
        hit = False
        for i in range(257):
            theta = wz*horizon*i/256
            x = (vx*math.sin(theta)+vy*(math.cos(theta)-1))/wz
            y = (vx*(1-math.cos(theta))+vy*math.sin(theta))/wz
            if math.dist(obstacle,(x,y)) <= .4:
                hit = True
                break
        assert not (hit and node.safe_motion(twist(vx,vy,wz),[obstacle]))


def test_invalid_command_does_not_trigger_recovery(modules,monkeypatch):
    node,step = recovery_node(modules,monkeypatch)
    step()
    monkeypatch.setattr(node,'frontier_control',lambda: twist(.03,z=math.nan))
    for _ in range(20):
        assert not node.cmd_is_nonzero(step())
    assert node.recovery is None and not node.navigation_fault


def test_velocity_acceleration_limit_preserves_immediate_hazard_stop(modules):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    previous = (0.,0.,0.)
    for desired in [twist(.018)]*12 + [twist(y=.012,z=.04)]*12 + [twist(-.018,z=-.04)]*12:
        node.ns += 100_000_000
        node.scan_callback(scan(node.ns))
        node.publish_motion(desired)
        cmd = node.cmd_pub.messages[-1]
        actual = (cmd.linear.x,cmd.linear.y,cmd.angular.z)
        assert math.dist(previous[:2],actual[:2]) <= .0025+1e-9
        assert abs(previous[2]-actual[2]) <= .012+1e-9
        previous = actual
    assert actual[0] < -.015 and actual[2] < -.03
    # Hazard stopping takes precedence over acceleration/deceleration smoothing.
    node.ns += 100_000_000
    node.scan_callback(scan(node.ns,[.25]*360))
    node.publish_motion(twist(-.018))
    assert not node.cmd_is_nonzero(node.cmd_pub.messages[-1]) and node.navigation_fault


def test_smoothing_does_not_keep_old_velocity_after_stop(modules):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    node.scan_callback(scan(node.ns))
    node.publish_motion(twist(.018))
    assert node.cmd_is_nonzero(node.cmd_pub.messages[-1])
    node.publish_motion(twist())
    assert not node.cmd_is_nonzero(node.cmd_pub.messages[-1])
    node.ns += 100_000_000
    node.scan_callback(scan(node.ns))
    node.publish_motion(twist(-.018))
    assert node.cmd_pub.messages[-1].linear.x == pytest.approx(-.0025)


@pytest.mark.parametrize('scenario',['complete','occupied','frontier','suppressed'])
def test_navigation_completion_is_not_just_no_target(modules,monkeypatch,scenario):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    g = grid(40,40,.1)
    node.tf_buffer.pose = (2.,2.,0.)
    if scenario == 'occupied':
        g.data = [100]*len(g.data)
    if scenario == 'frontier':
        for y in range(40):
            for x in range(30,40):
                g.data[y*40+x] = -1
        monkeypatch.setattr(node,'project_frontier_component_to_goal',lambda *_: (None,'test'))
    node.map_callback(g)
    node.visited_cells = bytearray([1])*len(g.data)
    if scenario == 'suppressed':
        node.add_suppressed_frontier_area(2.5,2.,node.now_sec()+30,'blocked target')
    node.scan_callback(scan(node.ns))
    node.plan_frontier_target()
    assert node.current_frontier is None
    node.ns += 3*10**9
    g.header = header(node.ns,'map')
    node.map_callback(g)
    node.tf_buffer.stamp = node.ns
    node.scan_callback(scan(node.ns))
    node.send_motion(twist())
    assert node.navigation_state_pub.messages[-1].data == ('complete' if scenario == 'complete' else 'idle')
    # A changed map invalidates a previous exploration-complete indication.
    g2=grid(40,40,.1,data=list(g.data))
    g2.data[0] = -1 if g.data[0] != -1 else 0
    g2.header = header(node.ns,'map')
    node.map_callback(g2)
    node.send_motion(twist())
    assert node.navigation_state_pub.messages[-1].data == 'idle'


def test_navigation_led_status_motion_done_and_fault(modules):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    node.send_motion(twist())
    assert node.navigation_state_pub.messages[-1].data == 'idle'
    node.send_motion(twist(.018))
    assert node.navigation_state_pub.messages[-1].data == 'moving'
    node.mission_mode='done'
    node.send_motion(twist())
    assert node.navigation_state_pub.messages[-1].data == 'complete'
    node.latch_navigation_fault('test')
    node.send_motion(twist())
    assert node.navigation_state_pub.messages[-1].data == 'idle'


def test_explorer_rejects_unavailable_gyro_during_spin(modules):
    node = modules.lidar_open_space_explorer.LidarOpenSpaceExplorer()
    node.qr_spin_active = True
    node.mission_mode = 'qr_spin'
    node.last_gyro_stamp = Time(node.ns)
    msg = imu(stamp=node.ns,gyro=.03)
    msg.angular_velocity_covariance[0] = -1.
    node.gyro_callback(msg)
    assert not node.gyro_is_fresh() and not node.qr_spin_active
