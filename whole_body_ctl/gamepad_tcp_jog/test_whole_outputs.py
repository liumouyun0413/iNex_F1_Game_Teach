"""Exercise the production timer with real ROS messages and in-memory sinks. No ROS init."""
import time
import unittest
from collections import deque
from types import SimpleNamespace as NS
from unittest.mock import Mock

from whole_client import WholeClient, cfg, grip
from whole_input import Router


class Outputs(unittest.TestCase):
    def test_outputs(self):
        cfg.load_tcp_jog_config(); grip.load_gripper_config()
        n = object.__new__(WholeClient)
        n.echoes = deque(maxlen=128)
        n.router = Router(); n.manual = True; n.inhibit_until = 0.; n.check_mode = Mock()
        n.activity = {k: ('READY', time.monotonic()) for k in ('arm','waist')}
        n.gate = NS(state='OK'); n.targets = {}; n.feedback = {}
        n.get_clock = Mock(); n.get_clock.return_value.now.return_value.nanoseconds = 10**9
        from builtin_interfaces.msg import Time
        n.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=1)
        n.grippers = {k:Mock() for k in ('left','right')}
        n._pub = {k:Mock() for k in n.grippers}; n._was_active = dict.fromkeys(n.grippers,False)
        n.pose, n.waist, n.base, n.alive = (Mock() for _ in range(4))
        s = NS(connected=True, ts=time.time(), buttons=[0]*11, axes=[0.]*6, hats=[(0,0)])
        n._reader = Mock(); n._reader.get_state.return_value = s
        for side in n.grippers:
            n.on_feedback(side, NS(header=NS(stamp=Time(sec=1)),position=[53.]))
        n._on_timer(); s.axes[2]=1.; n._on_timer()
        for pub in n.grippers.values():
            self.assertLess(pub.publish.call_args.args[0].position,53.)
        s.axes[2]=0.; s.axes[5]=1.; n._on_timer()
        for pub in n.grippers.values():
            self.assertGreater(pub.publish.call_args.args[0].position,53.)
        s.axes[5]=0.; n._on_timer(); s.axes[1]=-1.; n._on_timer()
        self.assertEqual(n.base.publish.call_args.args[0].twist.linear.x,.3)
        s.buttons[4]=1; n._on_timer()
        for pub in n._pub.values(): self.assertEqual(pub.publish.call_args.args[0].linear.x,60.)
        self.assertEqual(n.base.publish.call_args.args[0].twist.linear.x,0.)
        s.buttons[4]=0; s.axes[1]=0.; n._on_timer(); s.hats=[(0,-1)]; n._on_timer(); n._on_timer()
        self.assertEqual(n.waist.publish.call_count,1)
        self.assertFalse(n.waist.publish.call_args.args[0].data)
        n.inhibit_until=0.; s.hats=[(0,0)]; n._on_timer(); s.buttons[0]=1; n._on_timer(); n._on_timer()
        self.assertEqual(n.pose.publish.call_count,1)
        self.assertEqual(n.pose.publish.call_args.args[0].data,1)

    def test_explicit_control(self):
        from chassis_preflight import SITE_WRITER, approved
        n = object.__new__(WholeClient)
        n.manual = n.base_fault = n.trigger_ready = False
        n.mode_future = None; n.router = Router(); n.mode = Mock(); n.next_request = 0.
        n.send_base = Mock(); n.get_logger = Mock(); n.echoes = deque()
        n.get_name = lambda: 'client'; n.get_namespace = lambda: '/'
        site = NS(endpoint_gid=SITE_WRITER, node_name='_NODE_NAME_UNKNOWN_', node_namespace='/')
        own = NS(endpoint_gid=b'x'*16, node_name='client', node_namespace='/')
        self.assertTrue(approved([site])); self.assertFalse(approved([own])); self.assertFalse(approved([own,site]))
        n.get_publishers_info_by_topic = lambda _: [own,site]
        s = NS(axes=[0.]*6, buttons=[0]*11, hats=[(0,0)])
        n.check_mode(1.,s,True); n.mode.call_async.assert_not_called()
        s.axes[4]=-1.; n.check_mode(2.,s,True)
        self.assertEqual(n.mode.call_async.call_args.args[0].mode,1); self.assertFalse(n.manual)
        future=n.mode_future; future.done.return_value=True; future.result.return_value.error_code=0
        n.check_mode(2.1,s,True); self.assertTrue(n.manual)
        s.axes[4]=1.; n.check_mode(2.2,s,True); self.assertFalse(n.manual)
        n.send_base.assert_called_once_with((0.,0.,0.))
        from geometry_msgs.msg import TwistStamped
        msg=TwistStamped(); n.echoes.append(n.base_key(msg)); n.on_base_sample(msg); self.assertFalse(n.base_fault)
        n.on_base_sample(msg); self.assertTrue(n.base_fault)


if __name__ == '__main__':
    unittest.main()