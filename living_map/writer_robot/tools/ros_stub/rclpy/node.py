"""Node stand-in: an in-process topic bus + harness-driven clock and timers."""
from .time import Time

BUS = {}            # topic -> list of callbacks (every subscription; tests may call them directly)
SUBS = {}           # topic -> list of (callback, qos, node name), for QoS-checked delivery
PUBLISHED = {}      # topic -> list of messages (every publish, for tests)
TIMERS = []         # [period, next_due, callback]
PARAM_OVERRIDES = {}
CLOCK = {'t': 0.0}
LOG = []


class _Param:
    def __init__(self, value):
        self.value = value


def _qos_kind(qos):
    """(durability, reliability) of a QoS argument: a plain depth means RELIABLE + VOLATILE, as in rclpy."""
    if isinstance(qos, int) or qos is None:
        return ('VOLATILE', 'RELIABLE')
    d = getattr(qos, 'durability', None)
    r = getattr(qos, 'reliability', None)
    return (getattr(d, 'name', None) or 'VOLATILE', getattr(r, 'name', None) or 'RELIABLE')


def compatible(pub_qos, sub_qos):
    """Real ROS 2 (DDS) rule: a subscription cannot ask for more than the publisher offers.
    TRANSIENT_LOCAL subscription + VOLATILE publisher, or RELIABLE subscription + BEST_EFFORT publisher:
    no connection, nothing is delivered (rclpy logs 'offering incompatible QoS')."""
    if pub_qos is None:          # a test harness standing in for an outside publisher (Gazebo, slam_toolbox)
        return True
    pd, pr = _qos_kind(pub_qos)
    sd, sr = _qos_kind(sub_qos)
    return not (sd == 'TRANSIENT_LOCAL' and pd == 'VOLATILE') and not (sr == 'RELIABLE' and pr == 'BEST_EFFORT')


INCOMPATIBLE = []   # (topic, publisher node, subscriber node): checked by the tests


class _Publisher:
    def __init__(self, topic, qos=None, node=''):
        self.topic = topic
        self.qos = qos
        self.node = node

    def publish(self, msg):
        PUBLISHED.setdefault(self.topic, []).append(msg)
        for cb, sub_qos, sub_node in list(SUBS.get(self.topic, [])):
            if compatible(self.qos, sub_qos):
                cb(msg)
            elif (self.topic, self.node, sub_node) not in INCOMPATIBLE:
                INCOMPATIBLE.append((self.topic, self.node, sub_node))
                LOG.append((CLOCK['t'], sub_node, 'WARN', f'New publisher discovered on topic {self.topic!r}, offering '
                            'incompatible QoS. No messages will be received from it.'))


class _Clock:
    def now(self):
        return Time(seconds=CLOCK['t'])


class _Logger:
    def __init__(self, name):
        self.name = name

    def _log(self, lvl, msg, **kw):
        LOG.append((CLOCK['t'], self.name, lvl, str(msg)))

    def debug(self, msg, **kw):
        self._log('DEBUG', msg)

    def info(self, msg, **kw):
        self._log('INFO', msg)

    def warning(self, msg, **kw):
        self._log('WARN', msg)

    warn = warning

    def error(self, msg, **kw):
        self._log('ERROR', msg)


class Node:
    def __init__(self, name):
        self._name = name
        self._params = {}

    def declare_parameter(self, name, value=None, descriptor=None):
        v = PARAM_OVERRIDES.get(name, value)
        self._params[name] = _Param(v)
        return self._params[name]

    def get_parameter(self, name):
        return self._params[name]

    def create_subscription(self, msg_type, topic, cb, qos):
        BUS.setdefault(topic, []).append(cb)
        SUBS.setdefault(topic, []).append((cb, qos, self._name))

    def create_publisher(self, msg_type, topic, qos):
        return _Publisher(topic, qos, self._name)

    def create_timer(self, period, cb):
        TIMERS.append([period, CLOCK['t'] + period, cb])

    def get_clock(self):
        return _Clock()

    def get_logger(self):
        return _Logger(self._name)

    def destroy_node(self):
        pass


def reset():
    BUS.clear()
    SUBS.clear()
    INCOMPATIBLE.clear()
    PUBLISHED.clear()
    TIMERS.clear()
    PARAM_OVERRIDES.clear()
    LOG.clear()
    CLOCK['t'] = 0.0


def run_timers(now):
    """Advance the clock to `now` and fire every due timer."""
    CLOCK['t'] = now
    for tm in TIMERS:
        while tm[1] <= now + 1e-9:
            tm[1] += tm[0]
            tm[2]()
