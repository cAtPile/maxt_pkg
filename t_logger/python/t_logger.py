"""Python interface to the shared t_logger runtime."""
import ctypes
import sys

_write = ctypes.CDLL("libmaxt_logger_python.so").maxt_log
_write.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p,
                   ctypes.c_double, ctypes.c_char_p, ctypes.c_int]
_write.restype = ctypes.c_bool


class Logger:
    def __init__(self, module):
        self.module = module.encode()

    def _log(self, level, seconds, message, args):
        text = str(message) % args if args else str(message)
        file, line = b"", 0
        if seconds > 0:
            caller = sys._getframe(2)
            file, line = caller.f_code.co_filename.encode(), caller.f_lineno
        if not _write(self.module, level, text.encode(), seconds, file, line):
            print(text, file=sys.stderr)

    def info(self, message, *args):
        self._log(b"info", 0, message, args)

    def succeed(self, message, *args):
        self._log(b"succeed", 0, message, args)

    def warn(self, message, *args):
        self._log(b"warn", 0, message, args)

    def error(self, message, *args):
        self._log(b"error", 0, message, args)

    def fatal(self, message, *args):
        self._log(b"fatal", 0, message, args)

    def info_throttle(self, seconds, message, *args):
        self._log(b"info", seconds, message, args)

    def warn_throttle(self, seconds, message, *args):
        self._log(b"warn", seconds, message, args)

    def error_throttle(self, seconds, message, *args):
        self._log(b"error", seconds, message, args)


def get_logger(module):
    return Logger(module)
