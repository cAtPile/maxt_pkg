"""Run with the catkin workspace environment loaded."""
import subprocess
import sys
import unittest


class PythonLoggerTest(unittest.TestCase):
    def test_output_and_throttle(self):
        result = subprocess.run([sys.executable, "-c", """
from maxt_pkg.t_logger import get_logger
log = get_logger("Test")
for i in range(3):
    log.info_throttle(60, "目标 %d", i)
    log.info_throttle(60, "other site")
log.warn_throttle(1, "distance %.2f", 1.234)
log.error(ValueError("bad input"))
log.succeed("done")
log.fatal("fatal message")
"""], capture_output=True, text=True, check=True)
        self.assertEqual(result.stderr.count("[INFO:SCRIPT:Test]"), 2)
        for message in ("目标 0", "other site", "distance 1.23", "bad input",
                        "done", "fatal message"):
            self.assertEqual(result.stderr.count(message), 1)


if __name__ == "__main__":
    unittest.main()
