"""Use an offscreen Qt window and a memory-only command sink."""

import os
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication, QMessageBox

from basic_xy_host.direct_controls import DirectControls
from basic_xy_host.protocol import CommandBuilder


class DirectControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.send = Mock(return_value=True)
        self.controls = c = DirectControls(self.send)
        self.addCleanup(c.close)
        c.resize(400, 350)
        c.show()
        self.app.processEvents()

    def frames(self):
        return [call.args[0] for call in self.send.call_args_list]

    def test_only_limit_and_motion_settings_are_available(self):
        c = self.controls
        self.assertEqual([c.selector.itemText(i) for i in range(c.selector.count())],
                         ["软限位与禁区 (09)", "运动参数 (0A)"])
        self.assertFalse(hasattr(c, "hold"))
        self.assertFalse(hasattr(c, "_timer"))
        self.assertTrue(c.apply_limits.isVisible())
        self.assertFalse(c.apply_limits.isEnabled())
        c.selector.setCurrentIndex(1)
        self.assertTrue(c.apply_motion.isVisible())
        self.assertFalse(c.apply_motion.isEnabled())
        c.set_permissions(True)
        self.assertTrue(c.apply_motion.isEnabled())
        c.selector.setCurrentIndex(0)
        self.assertTrue(c.outer_only.isEnabled())
        c.outer.setChecked(False)
        self.assertFalse(c.outer_only.isEnabled())
        self.assertTrue(c.apply_limits.isEnabled())
        self.send.assert_not_called()

    def test_invalid_limits_are_not_submitted_or_confirmed(self):
        c = self.controls
        c.set_permissions(True)
        c.bounds[1].setValue(0)
        with patch.object(QMessageBox, "warning") as warn, patch.object(QMessageBox, "question") as ask:
            c.apply_limits.click()
            warn.assert_called_once()
            ask.assert_not_called()
        self.send.assert_not_called()

    def test_config_requires_confirmation_and_continuous_permission(self):
        c = self.controls
        c.set_permissions(True)
        with patch.object(QMessageBox, "question", return_value=QMessageBox.No):
            c.apply_limits.click()
        self.send.assert_not_called()

        def reconnect(*args):
            c.set_permissions(False)
            c.set_permissions(True)
            return QMessageBox.Yes

        with patch.object(QMessageBox, "question", side_effect=reconnect):
            c.apply_limits.click()
        self.send.assert_not_called()
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            c.outer_only.click()
            c.keepout.setChecked(True)
            c.zone[1].setValue(110)
            c.zone[2].setValue(75)
            c.apply_limits.click()
            c.selector.setCurrentIndex(1)
            c.x_dir.setCurrentIndex(1)
            c.apply_motion.click()
        self.assertEqual(self.frames(), [
            CommandBuilder.set_outer_limit(0, 200, 0, 200),
            CommandBuilder.set_soft_limit(0, 200, 0, 200, keepout=(80, 75, 110, 120)),
            CommandBuilder.set_motion_cfg(60, 500, 0.1, 1, -1),
        ])
