"""Execute the real controller class with ROS/clock/terminal dependencies mocked.

No ROS master, serial device, chassis, or battery is accessed. Extracting the
class avoids the module's terminal setup and the hardware-facing constructor.
"""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call

SOURCE = Path(__file__).resolve().parents[1] / (
    '02_Applications/ROS1/auto_recharge_ros/scripts/auto_recharger.py')


class ROSException(Exception):
    pass


class ServiceException(Exception):
    pass


class AutoRechargeServiceTests(unittest.TestCase):
    def setUp(self):
        self.ros = SimpleNamespace(
            wait_for_service=Mock(), is_shutdown=Mock(return_value=False),
            ROSException=ROSException, ServiceException=ServiceException,
            Time=SimpleNamespace(now=Mock(return_value=0)))
        self.sleep = Mock()
        self.output = Mock()
        tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
        controller = next(n for n in tree.body
                          if isinstance(n, ast.ClassDef) and n.name == 'AutoRecharger')
        namespace = dict(rospy=self.ros, time=SimpleNamespace(sleep=self.sleep),
                         print_and_fixRetract=self.output, RED='', RESET='',
                         Int8=SimpleNamespace)
        exec(compile(ast.Module(body=[controller], type_ignores=[]), str(SOURCE), 'exec'), namespace)
        self.node = namespace['AutoRecharger'].__new__(namespace['AutoRecharger'])
        # A finite response sequence catches runaway retries without hanging CI.
        self.node.set_charge = Mock(side_effect=[SimpleNamespace(name='false')] * 20)

    def test_default_false_responses_stop_after_ten_attempts(self):
        self.assertIsNone(self.node.set_charge_mode(1))
        self.assertEqual(self.node.set_charge.call_args_list, [call(x=1)] * 10)
        self.assertEqual(self.sleep.call_args_list, [call(0.1)] * 9)
        self.output.assert_called_once()
        self.ros.wait_for_service.assert_called_once_with('/set_charge', timeout=2)

    def test_service_exceptions_are_bounded(self):
        self.node.set_charge.side_effect = [ServiceException('offline')] * 20
        self.node.set_charge_mode(0)
        self.assertEqual(self.node.set_charge.call_count, 10)
        self.assertEqual(self.sleep.call_count, 9)
        self.output.assert_called_once()

    def test_success_on_first_attempt(self):
        self.node.set_charge.side_effect = [SimpleNamespace(name='true')]
        self.assertIsNone(self.node.set_charge_mode(2))
        self.node.set_charge.assert_called_once_with(x=2)
        self.sleep.assert_not_called()
        self.output.assert_not_called()

    def test_success_after_mixed_failures(self):
        self.node.set_charge.side_effect = [ServiceException(), SimpleNamespace(name='false'),
                                            SimpleNamespace(name='true')]
        self.node.set_charge_mode(1)
        self.assertEqual(self.node.set_charge.call_count, 3)
        self.assertEqual(self.sleep.call_count, 2)
        self.output.assert_not_called()

    def test_success_on_final_allowed_attempt(self):
        self.node.set_charge.side_effect = [SimpleNamespace(name='false')] * 9 + [SimpleNamespace(name='true')]
        self.node.set_charge_mode(1)
        self.assertEqual(self.node.set_charge.call_count, 10)
        self.output.assert_not_called()

    def test_custom_limits_include_values_above_ten(self):
        for limit in (1, 3, 11):
            with self.subTest(limit=limit):
                self.node.set_charge.reset_mock(side_effect=True)
                self.node.set_charge.side_effect = [SimpleNamespace(name='false')] * 20
                self.sleep.reset_mock()
                self.node.set_charge_mode(2, max_callcount=limit)
                self.assertEqual(self.node.set_charge.call_count, limit)
                self.assertEqual(self.sleep.call_count, limit - 1)

    def test_nonpositive_limits_make_no_service_calls(self):
        for limit in (0, -1):
            with self.subTest(limit=limit):
                self.node.set_charge_mode(0, max_callcount=limit)
        self.node.set_charge.assert_not_called()
        self.sleep.assert_not_called()

    def test_service_discovery_timeout_makes_no_call(self):
        self.ros.wait_for_service.side_effect = ROSException('timeout')
        self.assertIsNone(self.node.set_charge_mode(1))
        self.node.set_charge.assert_not_called()
        self.sleep.assert_not_called()
        self.output.assert_called_once()

    def test_shutdown_prevents_an_attempt(self):
        self.ros.is_shutdown.return_value = True
        self.node.set_charge_mode(0)
        self.node.set_charge.assert_not_called()

    def test_shutdown_between_attempts_stops_retries(self):
        self.ros.is_shutdown.side_effect = [False, True]
        self.node.set_charge_mode(1)
        self.node.set_charge.assert_called_once_with(x=1)
        self.assertEqual(self.sleep.call_count, 1)

    def test_p_key_reapplies_current_mode_without_missing_argument(self):
        self.node.robot = dict(Charging=0, Type='Plus', Voltage=24)
        self.node.last_time = SimpleNamespace()
        # Freeze periodic work without changing the production keyboard method.
        stamp = Mock()
        stamp.__sub__ = Mock(return_value=SimpleNamespace(secs=0))
        self.ros.Time.now.return_value = stamp
        self.node.charge_complete = 0
        self.node.last_charge_complete = 0
        self.node.Cmd_vel_pub = Mock()
        self.node.Pub_Charger_Position = Mock()
        self.node.Stop_Charge = Mock()
        for mode in (0, 1, 2):
            with self.subTest(mode=mode):
                self.node.chargeflag = mode
                self.node.set_charge.reset_mock(side_effect=True)
                self.node.set_charge.side_effect = [SimpleNamespace(name='true')]
                self.node.autoRecharger('p')
                self.node.set_charge.assert_called_once_with(x=mode)
                self.assertEqual(self.node.chargeflag, mode)
        self.node.Cmd_vel_pub.publish.assert_not_called()
        self.node.Pub_Charger_Position.assert_not_called()
        self.node.Stop_Charge.assert_not_called()

    def test_existing_flag_publisher_preserves_service_value_and_topic_payload(self):
        self.node.chargeflag = 2
        self.node.Recharger_Flag_pub = Mock()
        self.node.set_charge.side_effect = [SimpleNamespace(name='true')]
        self.node.Pub_Recharger_Flag(1)
        self.node.set_charge.assert_called_once_with(x=2)
        self.assertEqual(self.node.Recharger_Flag_pub.publish.call_count, 10)
        self.assertTrue(all(c.args[0].data == 2 for c in self.node.Recharger_Flag_pub.publish.call_args_list))


if __name__ == '__main__':
    unittest.main()
