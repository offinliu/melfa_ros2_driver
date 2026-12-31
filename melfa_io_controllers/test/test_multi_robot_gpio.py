# Copyright 2026 Mitsubishi Electric Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Multi-robot integration test for melfa_io_controllers/MelfaGPIOController.

Two mock robots run side by side, each with its own namespaced controller manager
(/rc1, /rc2), its own prefixed GPIO interfaces (rc1_*, rc2_*) and its own gpio_controller.
The mock hardware mirrors GPIO command values into the GPIO state values of the same name,
so a command written by a gpio_controller shows up on its ~/<io>_state topics.

Checks:
  a) both gpio_controllers become active;
  b) configure_gpio / gpio_command on one robot change only that robot's values;
  c) configure_mode on one robot does not affect the other;
  d) deactivate -> reactivate works and the services still answer afterwards.
"""

import os
import time
import unittest

from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
from melfa_msgs.msg import ControlMode, GpioCommand, GpioState
from melfa_msgs.srv import GpioConfigure, ModeConfigure
import pytest
import rclpy

ROBOTS = ('rc1', 'rc2')
TIMEOUT = 30.0

# R type controller: hand IO bits 764..907 (see config/io_limits.yaml)
HAND_BIT_RC1 = 900
HAND_BIT_RC2 = 800
# R type controller: PLC link IO bits 10000..11023
PLC_BIT = 10100


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(os.path.dirname(os.path.realpath(__file__)),
                               'multi_robot_gpio.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file),
                                 launch_arguments={'robots': ','.join(ROBOTS)}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestMultiRobotGpio(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_multi_robot_gpio')
        cls.latest = {}
        cls.clients = {}
        cls.cmd_pubs = {}
        for ns in ROBOTS:
            for topic, msg_type in (('hand_io_state', GpioState),
                                    ('plc_link_io_state', GpioState),
                                    ('io_control_mode', ControlMode)):
                key = (ns, topic)
                cls.node.create_subscription(
                    msg_type, f'/{ns}/gpio_controller/{topic}',
                    lambda msg, key=key: cls.latest.__setitem__(key, (time.monotonic(), msg)),
                    10)
            cls.clients[(ns, 'list')] = cls.node.create_client(
                ListControllers, f'/{ns}/controller_manager/list_controllers')
            cls.clients[(ns, 'switch')] = cls.node.create_client(
                SwitchController, f'/{ns}/controller_manager/switch_controller')
            cls.clients[(ns, 'gpio')] = cls.node.create_client(
                GpioConfigure, f'/{ns}/gpio_controller/configure_gpio')
            cls.clients[(ns, 'mode')] = cls.node.create_client(
                ModeConfigure, f'/{ns}/gpio_controller/configure_mode')
            cls.cmd_pubs[ns] = cls.node.create_publisher(
                GpioCommand, f'/{ns}/gpio_controller/gpio_command', 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    # ---------------------------------------------------------------- helpers

    def spin_until(self, predicate, timeout=TIMEOUT):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def spin_for(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def call(self, ns, kind, request, timeout=TIMEOUT):
        client = self.clients[(ns, kind)]
        self.assertTrue(client.wait_for_service(timeout_sec=timeout),
                        f'{client.srv_name} not available')
        future = client.call_async(request)
        self.assertTrue(self.spin_until(future.done, timeout), f'{client.srv_name} timed out')
        return future.result()

    def controller_state(self, ns):
        resp = self.call(ns, 'list', ListControllers.Request())
        for c in resp.controller:
            if c.name == 'gpio_controller':
                return c.state
        return None

    def wait_controller_state(self, ns, state, timeout=60.0):
        end = time.monotonic() + timeout
        last = None
        while time.monotonic() < end:
            if self.clients[(ns, 'list')].wait_for_service(timeout_sec=1.0):
                last = self.controller_state(ns)
                if last == state:
                    return
            self.spin_for(0.2)
        self.fail(f'/{ns}/gpio_controller is "{last}", expected "{state}"')

    def fresh(self, ns, topic, newer_than):
        entry = self.latest.get((ns, topic))
        if entry is None or entry[0] <= newer_than:
            return None
        return entry[1]

    def wait_msg(self, ns, topic, predicate=lambda m: True, timeout=TIMEOUT):
        """Wait for a message received after now that satisfies predicate; return it."""
        start = time.monotonic()
        result = []

        def check():
            msg = self.fresh(ns, topic, start)
            if msg is not None and predicate(msg):
                result.append(msg)
                return True
            return False

        ok = self.spin_until(check, timeout)
        last = self.latest.get((ns, topic))
        self.assertTrue(ok, f'/{ns}/gpio_controller/{topic}: condition not met, '
                            f'last message: {last[1] if last else None}')
        return result[0]

    def configure_gpio(self, ns, bitid, mode, bitdata, bitmask):
        req = GpioConfigure.Request()
        req.bitid = bitid
        req.mode = mode
        req.bitdata = bitdata
        req.bitmask = bitmask
        return self.call(ns, 'gpio', req)

    def configure_mode(self, ns, **flags):
        req = ModeConfigure.Request()
        for name in ('hand_io_interface', 'plc_link_io_interface', 'safety_io_interface',
                     'io_unit_interface', 'misc1_io_interface', 'misc2_io_interface',
                     'misc3_io_interface'):
            setattr(req, name, flags.get(name, True))
        return self.call(ns, 'mode', req)

    def switch(self, ns, activate=(), deactivate=()):
        req = SwitchController.Request()
        req.activate_controllers = list(activate)
        req.deactivate_controllers = list(deactivate)
        req.strictness = SwitchController.Request.STRICT
        req.timeout = Duration(sec=10)
        return self.call(ns, 'switch', req)

    @staticmethod
    def mode_tuple(msg):
        return (msg.hand_io_interface, msg.plc_link_io_interface, msg.safety_io_interface,
                msg.io_unit_interface, msg.misc1_io_interface, msg.misc2_io_interface,
                msg.misc3_io_interface)

    # ------------------------------------------------------------------ tests

    def test_a_both_controllers_active(self):
        for ns in ROBOTS:
            self.wait_controller_state(ns, 'active')
        for ns in ROBOTS:
            # Publishing from update() works and all IO groups start enabled (io_mode = 127)
            msg = self.wait_msg(ns, 'io_control_mode')
            self.assertEqual(self.mode_tuple(msg), (True,) * 7)
            msg = self.wait_msg(ns, 'hand_io_state')
            self.assertEqual(msg.bitid, 0)

    def test_b_gpio_commands_are_isolated(self):
        for ns in ROBOTS:
            self.wait_controller_state(ns, 'active')

        # configure_gpio on rc1 changes rc1 only
        resp = self.configure_gpio('rc1', HAND_BIT_RC1, GpioConfigure.Request.SET_WRITE_OUT,
                                   0x5, 0xFF)
        self.assertTrue(resp.success)
        msg = self.wait_msg('rc1', 'hand_io_state',
                            lambda m: m.bitid == HAND_BIT_RC1 and m.output_data == 0x5)
        self.assertEqual(msg.bitmask, 0xFF)
        self.assertEqual(msg.bit_send_type, 'MXT_IO_OUT')
        self.spin_for(0.5)
        msg = self.wait_msg('rc2', 'hand_io_state')
        self.assertEqual((msg.bitid, msg.bitmask, msg.output_data), (0, 0, 0),
                         'configure_gpio on /rc1 changed /rc2 state')

        # gpio_command on rc2 changes rc2 only
        cmd = GpioCommand()
        cmd.bitid = HAND_BIT_RC2
        cmd.bitmask = 0xFFFF
        cmd.bit_recv_type = 'MXT_IO_OUT'
        cmd.bit_send_type = 'MXT_IO_OUT'
        cmd.bitdata = 0xA
        self.cmd_pubs['rc2'].publish(cmd)
        msg = self.wait_msg('rc2', 'hand_io_state',
                            lambda m: m.bitid == HAND_BIT_RC2 and m.output_data == 0xA)
        self.assertEqual(msg.bitmask, 0xFFFF)
        self.spin_for(0.5)
        msg = self.wait_msg('rc1', 'hand_io_state')
        self.assertEqual((msg.bitid, msg.output_data), (HAND_BIT_RC1, 0x5),
                         'gpio_command on /rc2 changed /rc1 state')

        # configure_gpio on rc2 (PLC link IO) does not touch rc1's PLC link IO
        resp = self.configure_gpio('rc2', PLC_BIT, GpioConfigure.Request.SET_WRITE_OUT,
                                   0x3, 0xF)
        self.assertTrue(resp.success)
        self.wait_msg('rc2', 'plc_link_io_state',
                      lambda m: m.bitid == PLC_BIT and m.output_data == 0x3)
        self.spin_for(0.5)
        msg = self.wait_msg('rc1', 'plc_link_io_state')
        self.assertEqual((msg.bitid, msg.output_data), (0, 0),
                         'configure_gpio on /rc2 changed /rc1 state')

        # gpio_command on rc1 (PLC link IO) does not touch rc2's PLC link IO
        cmd = GpioCommand()
        cmd.bitid = PLC_BIT + 1
        cmd.bitmask = 0xFF
        cmd.bit_recv_type = 'MXT_IO_OUT'
        cmd.bit_send_type = 'MXT_IO_OUT'
        cmd.bitdata = 0x7
        self.cmd_pubs['rc1'].publish(cmd)
        self.wait_msg('rc1', 'plc_link_io_state',
                      lambda m: m.bitid == PLC_BIT + 1 and m.output_data == 0x7)
        self.spin_for(0.5)
        msg = self.wait_msg('rc2', 'plc_link_io_state')
        self.assertEqual((msg.bitid, msg.output_data), (PLC_BIT, 0x3),
                         'gpio_command on /rc1 changed /rc2 state')

    def test_c_configure_mode_is_isolated(self):
        for ns in ROBOTS:
            self.wait_controller_state(ns, 'active')

        # Only hand IO enabled on rc1
        resp = self.configure_mode('rc1', plc_link_io_interface=False, safety_io_interface=False,
                                   io_unit_interface=False, misc1_io_interface=False,
                                   misc2_io_interface=False, misc3_io_interface=False)
        self.assertTrue(resp.success)
        expected = (True, False, False, False, False, False, False)
        self.wait_msg('rc1', 'io_control_mode', lambda m: self.mode_tuple(m) == expected)
        # Disabled PLC link IO on rc1 is reset to 0
        self.wait_msg('rc1', 'plc_link_io_state', lambda m: m.bitid == 0 and m.output_data == 0)
        self.spin_for(0.5)
        msg = self.wait_msg('rc2', 'io_control_mode')
        self.assertEqual(self.mode_tuple(msg), (True,) * 7,
                         'configure_mode on /rc1 changed /rc2 mode')
        msg = self.wait_msg('rc2', 'plc_link_io_state')
        self.assertNotEqual(msg.bitid, 0, 'configure_mode on /rc1 reset /rc2 PLC link IO')

        # Reverse direction: disable hand IO on rc2, rc1 unchanged
        resp = self.configure_mode('rc2', hand_io_interface=False)
        self.assertTrue(resp.success)
        expected_rc2 = (False, True, True, True, True, True, True)
        self.wait_msg('rc2', 'io_control_mode', lambda m: self.mode_tuple(m) == expected_rc2)
        self.wait_msg('rc2', 'hand_io_state', lambda m: m.bitid == 0)
        self.spin_for(0.5)
        msg = self.wait_msg('rc1', 'io_control_mode')
        self.assertEqual(self.mode_tuple(msg), expected,
                         'configure_mode on /rc2 changed /rc1 mode')
        msg = self.wait_msg('rc1', 'hand_io_state')
        self.assertEqual(msg.bitid, HAND_BIT_RC1, 'configure_mode on /rc2 reset /rc1 hand IO')

        # Restore all IO interfaces on both robots
        for ns in ROBOTS:
            self.assertTrue(self.configure_mode(ns).success)
            self.wait_msg(ns, 'io_control_mode', lambda m: self.mode_tuple(m) == (True,) * 7)

    def test_d_deactivate_reactivate(self):
        for ns in ROBOTS:
            self.wait_controller_state(ns, 'active')

        resp = self.switch('rc1', deactivate=['gpio_controller'])
        self.assertTrue(resp.ok)
        self.wait_controller_state('rc1', 'inactive')
        self.assertEqual(self.controller_state('rc2'), 'active')

        # Services stay alive while inactive but reject requests
        resp = self.configure_gpio('rc1', HAND_BIT_RC1 - 1, GpioConfigure.Request.SET_WRITE_OUT,
                                   0x1, 0x1)
        self.assertFalse(resp.success)
        self.assertFalse(self.configure_mode('rc1').success)

        # rc2 keeps working while rc1 is inactive
        resp = self.configure_gpio('rc2', HAND_BIT_RC2 + 1, GpioConfigure.Request.SET_WRITE_OUT,
                                   0x9, 0xF)
        self.assertTrue(resp.success)
        self.wait_msg('rc2', 'hand_io_state',
                      lambda m: m.bitid == HAND_BIT_RC2 + 1 and m.output_data == 0x9)

        resp = self.switch('rc1', activate=['gpio_controller'])
        self.assertTrue(resp.ok)
        self.wait_controller_state('rc1', 'active')

        # Publishers survived the deactivate/activate cycle
        self.wait_msg('rc1', 'io_control_mode')
        # The request rejected while inactive was not applied after reactivation
        msg = self.wait_msg('rc1', 'hand_io_state')
        self.assertNotEqual(msg.bitid, HAND_BIT_RC1 - 1)

        # Services still answer and work after reactivation
        resp = self.configure_gpio('rc1', HAND_BIT_RC1 + 2, GpioConfigure.Request.SET_WRITE_OUT,
                                   0x2, 0x3)
        self.assertTrue(resp.success)
        self.wait_msg('rc1', 'hand_io_state',
                      lambda m: m.bitid == HAND_BIT_RC1 + 2 and m.output_data == 0x2)
        resp = self.configure_mode('rc1', misc3_io_interface=False)
        self.assertTrue(resp.success)
        self.wait_msg('rc1', 'io_control_mode', lambda m: not m.misc3_io_interface)
        self.assertTrue(self.configure_mode('rc1').success)

        # rc2 was not affected by any of this
        msg = self.wait_msg('rc2', 'hand_io_state')
        self.assertEqual((msg.bitid, msg.output_data), (HAND_BIT_RC2 + 1, 0x9))
        self.assertEqual(self.controller_state('rc2'), 'active')
