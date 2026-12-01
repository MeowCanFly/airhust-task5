# -*- coding: utf-8 -*-
"""最小 ROS 桩：不装 ROS 也能测节点逻辑（契约 §9 mock 验证）。

只实现被 planning_avoidance 用到的 API。所有"发布"进 PUBLISHED 登记表，
所有订阅回调进 SUBSCRIBERS，测试手动触发；时间用可推进的假时钟 CLOCK。
若节点试图创建服务代理会记入 SERVICES —— 契约 §7 规定本包不得调用
mavros 服务，测试断言它恒为空。
"""

import sys
import types

PUBLISHED = {}      # topic -> [msg, ...]
SUBSCRIBERS = {}    # topic -> (msg_type, callback, queue_size)
TIMERS = []         # (period_sec, callback)
SERVICES = []       # 任何服务代理创建尝试（应为空）
PARAMS = {}
LOGS = []
CLOCK = [0.0]


def reset(params=None):
    PUBLISHED.clear()
    SUBSCRIBERS.clear()
    TIMERS[:] = []
    SERVICES[:] = []
    LOGS[:] = []
    PARAMS.clear()
    if params:
        PARAMS.update(params)
    CLOCK[0] = 0.0


def advance(dt):
    CLOCK[0] += dt


def published(topic):
    return PUBLISHED.get(topic, [])


def fire(topic, msg):
    """触发某 topic 的订阅回调。"""
    _msg_type, callback, _qs = SUBSCRIBERS[topic]
    callback(msg)


def tick_timers():
    for _period, callback in TIMERS:
        callback(None)


# ---------------------------------------------------------------- 消息桩

def _msg_module(name, classes):
    mod = types.ModuleType(name)
    for cls in classes:
        setattr(mod, cls.__name__, cls)
    return mod


class Header(object):
    def __init__(self):
        self.stamp = None
        self.frame_id = ""
        self.seq = 0


class Point(object):
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class Quaternion(object):
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x, self.y, self.z, self.w = x, y, z, w


class Pose(object):
    def __init__(self):
        self.position = Point()
        self.orientation = Quaternion()


class PoseStamped(object):
    def __init__(self):
        self.header = Header()
        self.pose = Pose()


class String(object):
    def __init__(self, data=""):
        self.data = data


class Vector3(object):
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class PositionTarget(object):
    FRAME_LOCAL_NED = 1
    FRAME_BODY_NED = 8
    IGNORE_PX, IGNORE_PY, IGNORE_PZ = 1, 2, 4
    IGNORE_VX, IGNORE_VY, IGNORE_VZ = 8, 16, 32
    IGNORE_AFX, IGNORE_AFY, IGNORE_AFZ = 64, 128, 256
    FORCE = 512
    IGNORE_YAW = 1024
    IGNORE_YAW_RATE = 2048

    def __init__(self):
        self.header = Header()
        self.coordinate_frame = 0
        self.type_mask = 0
        self.position = Point()
        self.velocity = Vector3()
        self.acceleration_or_force = Vector3()
        self.yaw = 0.0
        self.yaw_rate = 0.0


class State(object):
    def __init__(self):
        self.header = Header()
        self.connected = True
        self.armed = False
        self.guided = False
        self.mode = ""
        self.system_status = 0


class Obstacle(object):
    def __init__(self):
        self.center = Point()
        self.radius = 0.0
        self.height = 0.0


class ObstacleArray(object):
    def __init__(self):
        self.header = Header()
        self.valid = True
        self.obstacles = []


# ---------------------------------------------------------------- rospy 桩

class _Time(object):
    def __init__(self, secs=0.0):
        self._secs = float(secs)

    def to_sec(self):
        return self._secs

    def __sub__(self, other):
        return _Duration(self._secs - other._secs)

    @staticmethod
    def now():
        return _Time(CLOCK[0])


class _Duration(object):
    def __init__(self, secs=0.0):
        self._secs = float(secs)

    def to_sec(self):
        return self._secs


class _Publisher(object):
    def __init__(self, topic, msg_type, queue_size=1, latch=False):
        self.topic = topic
        self.msg_type = msg_type
        self.latch = latch
        PUBLISHED.setdefault(topic, [])

    def publish(self, msg):
        PUBLISHED.setdefault(self.topic, []).append(msg)

    def get_num_connections(self):
        return 1


class _Subscriber(object):
    def __init__(self, topic, msg_type, callback, queue_size=1):
        SUBSCRIBERS[topic] = (msg_type, callback, queue_size)


class _Timer(object):
    def __init__(self, period, callback, oneshot=False):
        TIMERS.append((period.to_sec(), callback))

    def shutdown(self):
        pass


class _Rate(object):
    def __init__(self, hz):
        self.hz = hz

    def sleep(self):
        advance(1.0 / self.hz)


def _log(level, msg, *args):
    LOGS.append((level, msg % args if args else msg))


def _make_rospy():
    rospy = types.ModuleType("rospy")
    rospy.Time = _Time
    rospy.Duration = _Duration
    rospy.Publisher = _Publisher
    rospy.Subscriber = _Subscriber
    rospy.Timer = _Timer
    rospy.Rate = _Rate
    rospy.init_node = lambda *a, **k: None
    rospy.get_param = lambda name, default=None: PARAMS.get(name, default)
    rospy.set_param = lambda name, value: PARAMS.__setitem__(name, value)
    rospy.is_shutdown = lambda: False
    rospy.spin = lambda: None
    rospy.signal_shutdown = lambda *a, **k: None

    def _sleep(d):
        advance(d.to_sec() if hasattr(d, "to_sec") else float(d))

    rospy.sleep = _sleep
    rospy.loginfo = lambda msg, *a: _log("info", msg, *a)
    rospy.logwarn = lambda msg, *a: _log("warn", msg, *a)
    rospy.logerr = lambda msg, *a: _log("err", msg, *a)
    rospy.logdebug = lambda msg, *a: _log("debug", msg, *a)
    rospy.loginfo_throttle = lambda period, msg, *a: _log("info", msg, *a)
    rospy.logwarn_throttle = lambda period, msg, *a: _log("warn", msg, *a)
    rospy.logerr_throttle = lambda period, msg, *a: _log("err", msg, *a)
    rospy.logfatal = lambda msg, *a: _log("fatal", msg, *a)

    def _service_proxy(*a, **k):
        SERVICES.append(a)
        raise AssertionError("契约 §7：本包不得创建 mavros 服务代理")

    rospy.ServiceProxy = _service_proxy
    rospy.wait_for_service = lambda *a, **k: None
    return rospy


def install():
    """把桩模块注入 sys.modules（在 import 节点之前调用）。"""
    rospy = _make_rospy()
    geometry_msgs = types.ModuleType("geometry_msgs")
    geometry_msgs.msg = _msg_module(
        "geometry_msgs.msg", [Header, Point, Quaternion, Pose, PoseStamped])
    mavros_msgs = types.ModuleType("mavros_msgs")
    mavros_msgs.msg = _msg_module("mavros_msgs.msg", [PositionTarget, State])
    std_msgs = types.ModuleType("std_msgs")
    std_msgs.msg = _msg_module("std_msgs.msg", [Header, String])
    mission_msgs = types.ModuleType("mission_msgs")
    mission_msgs.msg = _msg_module("mission_msgs.msg", [Obstacle, ObstacleArray])

    sys.modules.update({
        "rospy": rospy,
        "geometry_msgs": geometry_msgs,
        "geometry_msgs.msg": geometry_msgs.msg,
        "mavros_msgs": mavros_msgs,
        "mavros_msgs.msg": mavros_msgs.msg,
        "std_msgs": std_msgs,
        "std_msgs.msg": std_msgs.msg,
        "mission_msgs": mission_msgs,
        "mission_msgs.msg": mission_msgs.msg,
    })
    return rospy