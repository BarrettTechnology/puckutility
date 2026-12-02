"""``puckutility <command>`` end to end over a fake session."""

import contextlib
import io
import json
import os
import sys
import unittest
from unittest import mock

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, ROOT)

from p4core import ops                                         # noqa: E402

from puckutility import cli                                    # noqa: E402
from puckutility.controllers import calibrate, system_config   # noqa: E402


class FakeSession:
    port = 'fake0'

    def __init__(self, found=(5,)):
        self.found_ids = list(found)
        self.node = None
        self.network = mock.Mock()
        self.nodes = {}

    def connect(self, port, fd=None):
        pass

    def scan(self):
        return self.found_ids

    def add_node(self, node_id, eds=None):
        node = self.nodes.setdefault(node_id, mock.MagicMock())
        node.id = node_id
        return node

    def disconnect(self):
        pass


class CliTest(unittest.TestCase):

    def run_cli(self, *argv, session=None):
        self.session = session or FakeSession()
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = cli.cli.main(cli.build_parser(), list(argv),
                                session_factory=lambda: self.session,
                                failures=(calibrate.CalibrationFailed,
                                          system_config.SystemConfigError))
        return code, out.getvalue(), err.getvalue()


INFO = dict(node_id=5, firmware='4.4.0', product_code=1, model='P4-42',
            serial=7, pwm_hz=60000, bus_voltage_v=24.0, temperature_c=30,
            flashloader='2.1.0')


class TestInfo(CliTest):

    def test_reads_the_flashloader_by_default(self):
        with mock.patch.object(ops, 'info', return_value=dict(INFO)) as info:
            code, out, _err = self.run_cli('info')
        self.assertEqual(code, 0)
        self.assertTrue(info.call_args.kwargs['flashloader'])
        self.assertIn('Flashloader:  2.1.0', out)
        self.assertIn('ADC settling', out)
        self.assertIn('Enc comp', out)

    def test_no_flashloader_and_json(self):
        with mock.patch.object(ops, 'info', return_value=dict(INFO)) as info:
            code, out, _err = self.run_cli('--json', 'info', '--no-flashloader')
        self.assertEqual(code, 0)
        self.assertFalse(info.call_args.kwargs['flashloader'])
        self.assertIn('settling_ns', json.loads(out))

    def test_all(self):
        with mock.patch.object(ops, 'info',
                               side_effect=lambda s, n, **kw: dict(INFO, node_id=n)):
            code, out, _err = self.run_cli('--json', 'info', '--all',
                                           session=FakeSession([1, 2]))
        self.assertEqual([r['node_id'] for r in json.loads(out)], [1, 2])


def _session(unsaved=False):
    return mock.Mock(unsaved=unsaved, results={})


class TestCalibrate(CliTest):

    def patch(self, ok=True, unsaved=False):
        p = mock.patch.object(calibrate, 'calibrate_actuator',
                              side_effect=lambda *a, **kw: (ok, _session(
                                  unsaved)))
        fn = p.start()
        self.addCleanup(p.stop)
        q = mock.patch.object(calibrate, 'summary_text', return_value='')
        q.start()
        self.addCleanup(q.stop)
        return fn

    def test_the_actuator_calibration(self):
        fn = self.patch()
        code, out, _err = self.run_cli('-y', 'calibrate')
        self.assertEqual(code, 0)
        self.assertIsNone(fn.call_args.kwargs['steps'])
        self.assertIs(fn.call_args.kwargs['network'], self.session.network)
        self.assertTrue(callable(fn.call_args.kwargs['reboot']))
        self.assertIn('saved to NV', out)
        self.assertIs(fn.call_args.kwargs['autosave'], True)

    def test_a_save_all_that_failed_is_reported(self):
        self.patch(ok=False, unsaved=True)
        code, out, err = self.run_cli('-y', 'calibrate')
        self.assertEqual(code, 1)
        self.assertIn('RAM only', out + err)

    def test_no_save_leaves_the_results_in_ram(self):
        fn = self.patch(unsaved=True)
        code, out, err = self.run_cli('-y', 'calibrate', '--no-save')
        self.assertEqual(code, 0)
        self.assertIs(fn.call_args.kwargs['autosave'], False)
        self.assertIn('RAM only (--no-save)', out + err)
        self.assertNotIn('saved to NV', out + err)

    def test_no_save_with_nothing_in_ram_does_not_claim_a_save(self):
        self.patch()
        _code, out, err = self.run_cli('-y', 'calibrate', '--no-save')
        self.assertNotIn('saved to NV', out + err)

    def test_the_old_save_flag_is_gone(self):
        fn = self.patch()
        with self.assertRaises(SystemExit) as caught:
            self.run_cli('-y', 'calibrate', '--save')
        self.assertEqual(caught.exception.code, 2)
        fn.assert_not_called()

    def test_steps(self):
        fn = self.patch()
        code, _out, _err = self.run_cli('-y', 'calibrate', 'slope', 'bias')
        self.assertEqual(code, 0)
        self.assertEqual(fn.call_args.kwargs['steps'], ['slope', 'bias'])

    def test_the_question_names_what_moves(self):
        self.patch()
        asked = []
        with mock.patch('p4core.reporter.ConsoleReporter.confirm', autospec=True,
                        side_effect=lambda rep, q, **kw: asked.append(q) or True):
            self.run_cli('calibrate', 'offsets')
            self.run_cli('calibrate', 'ab')
            self.run_cli('calibrate')
            self.run_cli('calibrate', '--extended')
        self.assertEqual(len(asked), 3)                 # bias alone: no question
        self.assertNotIn('cogging', asked[0])
        self.assertNotIn('cogging', asked[1])           # the default: 1-4
        self.assertIn('continuously for cogging', asked[2])

    def test_extended(self):
        fn = self.patch()
        code, _out, _err = self.run_cli('-y', 'calibrate', '--extended')
        self.assertEqual(code, 0)
        self.assertTrue(fn.call_args.kwargs['extended'])
        code, _out, _err = self.run_cli('-y', 'calibrate', '--extended',
                                        'fold')
        self.assertEqual(code, 1)

    def test_json_is_one_row_per_step(self):
        p = mock.patch.object(calibrate, 'calibrate_actuator', side_effect=lambda *a, **kw: (
            True, mock.Mock(unsaved=False, results={
                'bias': {'status': 'pass', 'detail': 'alpha 1991', 'seconds': 2.8}})))
        p.start()
        self.addCleanup(p.stop)
        code, out, _err = self.run_cli('-y', '--json', 'calibrate', 'offsets')
        self.assertEqual(code, 0)
        rows = json.loads(out[out.index('{'):])
        self.assertEqual(rows['5'], [{'step': 'bias', 'title': calibrate.STEPS['bias'],
                                      'status': 'pass', 'detail': 'alpha 1991',
                                      'seconds': 2.8}])

    def test_a_failure_is_exit_1(self):
        self.patch(ok=False)
        code, _out, _err = self.run_cli('-y', 'calibrate')
        self.assertEqual(code, 1)

    def test_batch_steps_and_old_options_are_usage_errors(self):
        """Refused by the parser, before the bus is opened."""
        fn = self.patch()
        for argv in (['settling'], ['latency'], ['bogus'], ['slope', 'r'],
                     ['--quick']):
            with mock.patch('sys.stderr'), \
                    self.assertRaises(SystemExit) as cm:
                self.run_cli('-y', 'calibrate', *argv,
                             session=mock.Mock(connect=mock.Mock(
                                 side_effect=AssertionError('no bus'))))
            self.assertEqual(cm.exception.code, 2, argv)
        fn.assert_not_called()
        err = io.StringIO()
        with contextlib.redirect_stderr(err), self.assertRaises(SystemExit):
            cli.build_parser().parse_args(['calibrate', 'settling'])
        self.assertIn('cogging', err.getvalue())   # the choices
        self.assertNotIn('refine', err.getvalue())  # pucktuner's
        self.assertIn('batch CSV', err.getvalue())

    def test_all(self):
        fn = self.patch()
        self.run_cli('-y', 'calibrate', '--all', session=FakeSession([3, 4]))
        self.assertEqual([c.args[0].id for c in fn.call_args_list], [3, 4])

    def test_the_reboot_is_the_sessions_reset(self):
        fn = self.patch()
        self.run_cli('-y', 'calibrate')
        self.session.reset_node = mock.Mock(return_value='node')
        self.assertEqual(fn.call_args.kwargs['reboot'](), 'node')
        self.session.reset_node.assert_called_once_with(5)


class TestOtherCommands(CliTest):

    def test_system_config(self):
        with mock.patch.object(system_config, 'apply',
                               return_value={1: 'configured', 2: 'missing'}):
            code, out, _err = self.run_cli('system-config', 's.ini')
        self.assertEqual(code, 0)
        self.assertIn('node 2: missing', out)

    def test_system_config_calibrates_the_actuator(self):
        hooks = []
        with mock.patch.object(system_config, 'apply',
                               side_effect=lambda s, ini, rep, calibrate:
                               hooks.append(calibrate) or {1: 'configured'}):
            self.run_cli('-y', 'system-config', 's.ini')
        session = _session()
        with mock.patch.object(calibrate, 'calibrate_actuator',
                               return_value=(True, session)), \
                mock.patch.object(calibrate, 'summary_text', return_value=''):
            self.assertTrue(hooks[0](1))
        with mock.patch.object(system_config, 'apply',
                               return_value={1: 'flash failed'}):
            self.assertEqual(self.run_cli('system-config', 's.ini')[0], 1)

    def test_flash_canable_needs_no_bus(self):
        from puckutility.controllers import canable
        with mock.patch.object(canable, 'flash_canable',
                               return_value=True) as flash:
            code, _out, _err = self.run_cli('flash-canable', session=mock.Mock(
                connect=mock.Mock(side_effect=AssertionError('no bus'))))
        self.assertEqual(code, 0)
        flash.assert_called_once_with(None, verbose=False, serial=None)

    def test_the_shared_commands_are_there(self):
        parser = cli.build_parser()
        text = parser.format_help()
        for command in ('scan', 'flash', 'config', 'set-id', 'serial', 'reset',
                        'info', 'calibrate', 'system-config', 'flash-canable'):
            self.assertIn(command, text)

    def test_serial_reads(self):
        with mock.patch.object(ops, 'serial', return_value=dict(
                node_id=5, serial=0xFFFFFFFF, serial_set=False,
                written=False)) as serial:
            code, out, _err = self.run_cli('--id', '5', 'serial')
        self.assertEqual(code, 0)
        self.assertIn('node 5: serial not set', out)
        self.assertIsNone(serial.call_args[0][2])

    def test_serial_set_and_json(self):
        with mock.patch.object(ops, 'serial', return_value=dict(
                node_id=5, serial=1234, serial_set=True,
                written=True)) as serial:
            code, out, _err = self.run_cli('--json', '-y', '--id', '5',
                                           'serial', '--set', '1234')
        self.assertEqual(code, 0)
        self.assertEqual(serial.call_args[0][2], 1234)
        self.assertEqual(json.loads(out)['serial'], 1234)


class TestSources(unittest.TestCase):

    def test_everything_compiles(self):
        for folder in ('puckutility', 'scripts', 'test'):
            for base, _dirs, files in os.walk(os.path.join(ROOT, folder)):
                for name in files:
                    if name.endswith('.py'):
                        path = os.path.join(base, name)
                        with open(path, encoding='utf-8') as f:
                            compile(f.read(), path, 'exec')

    def test_the_gui_imports(self):
        try:
            import wx  # noqa: F401
        except ImportError as exc:
            self.skipTest(str(exc))
        from puckutility.gui import app
        self.assertTrue(os.path.isfile(app.EDS))
        self.assertTrue(callable(app.main))

    def test_package_data_is_found(self):
        from puckutility import paths
        from puckutility.controllers import canable
        self.assertTrue(os.path.isfile(paths.image('Splash.png')))
        self.assertTrue(os.path.isfile(canable._BUNDLED_FW))


if __name__ == '__main__':
    unittest.main()
