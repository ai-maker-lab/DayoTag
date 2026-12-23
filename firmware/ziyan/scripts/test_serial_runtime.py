"""No-device regression for serial deadline boundaries."""
import unittest
from unittest.mock import patch

import serial_runtime


class SerialDeadlineTests(unittest.TestCase):
    def test_deadline_already_passed_does_not_select(self):
        with patch.object(serial_runtime.time, "monotonic", side_effect=[0, 2]), \
                patch.object(serial_runtime.select, "select") as select:
            self.assertEqual(serial_runtime.read_available(5, 1), b"")
            select.assert_not_called()

    def test_positive_snapshot_then_scheduler_delay(self):
        with patch.object(serial_runtime.time, "monotonic", side_effect=[0, .99, 2]), \
                patch.object(serial_runtime.select, "select", return_value=([], [], [])) as select:
            self.assertEqual(serial_runtime.read_available(5, 1), b"")
            self.assertGreater(select.call_args.args[-1], 0)
            self.assertLessEqual(select.call_args.args[-1], .25)

    def test_negative_input_is_empty_not_a_negative_select(self):
        with patch.object(serial_runtime.time, "monotonic", side_effect=[0, 0]), \
                patch.object(serial_runtime.select, "select") as select:
            self.assertEqual(serial_runtime.read_available(5, -.01), b"")
            select.assert_not_called()


if __name__ == "__main__":
    unittest.main()
