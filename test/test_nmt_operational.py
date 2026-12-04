"""After any reboot the puck is NMT-started again.

The configuration CSVs boot the puck PRE-OPERATIONAL, and a pre-op puck
ignores RPDOs.  Velocity and Position send their targets and the new-set-point
bit only over RPDO1/RPDO2, so after Configure (which reboots the puck and then
runs configure_Puck) they silently did nothing while the drive read "enabled".
configure_Puck follows every reboot, so it has to end OPERATIONAL.
"""

import os
import sys
import unittest
from unittest import mock

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, ROOT)

try:
    import wx  # noqa: F401
    from puckutility.gui import app
except ImportError:          # the command-line-only install
    app = None


class _Nmt:
    def __init__(self):
        self.states = []

    @property
    def state(self):
        return self.states[-1] if self.states else 'PRE-OPERATIONAL'

    @state.setter
    def state(self, value):
        self.states.append(value)


def _frame():
    f = mock.MagicMock()
    f.node.sdo.upload.return_value = (1).to_bytes(4, 'little')
    f.node.nmt = _Nmt()
    f._go_operational = lambda: app.MyFrame._go_operational(f)
    return f


@unittest.skipIf(app is None, 'needs wxPython')
class TestNmtOperational(unittest.TestCase):

    def test_configure_puck_ends_operational(self):
        f = _frame()
        with mock.patch.object(app, 'apply_default_pdos') as pdos, \
                mock.patch.object(app, 'permille_base_ma', return_value=1000):
            app.MyFrame.configure_Puck(f)
        pdos.assert_called_once_with(f.node)
        self.assertEqual(f.node.nmt.states, ['OPERATIONAL'])

    def test_go_operational_survives_a_dead_bus(self):
        f = _frame()
        type(f.node).nmt = mock.PropertyMock(side_effect=OSError('bus down'))
        app.MyFrame._go_operational(f)      # prints, does not raise

    def test_configure_loads_then_reboots_through_configure_puck(self):
        # file_to_p4's last reboot is followed by configure_Puck, nothing else
        # NMT-starts the puck there.
        import inspect
        src = inspect.getsource(app.MyFrame.file_to_p4)
        tail = src[src.rindex('[0x81, int(node_id)]'):]
        self.assertIn('self.configure_Puck()', tail)


if __name__ == '__main__':
    unittest.main()
