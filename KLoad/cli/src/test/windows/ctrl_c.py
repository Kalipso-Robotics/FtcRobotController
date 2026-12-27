"""Runs a command in its own console and presses Ctrl-C there once a file appears.
Windows has no kill -INT, and Ctrl-C in a shared console would stop the tests too.
Usage: ctrl_c.py <file> <command...>"""
import ctypes
import os
import subprocess
import sys
import time

k = ctypes.windll.kernel32
k.SetConsoleCtrlHandler(None, False)  # A child inherits an ignored Ctrl-C.
info = subprocess.STARTUPINFO(dwFlags=subprocess.STARTF_USESHOWWINDOW, wShowWindow=0)
p = subprocess.Popen(sys.argv[2:], stdout=sys.stdout, stderr=sys.stdout, startupinfo=info,
                     creationflags=subprocess.CREATE_NEW_CONSOLE)
while p.poll() is None and not os.path.exists(sys.argv[1]):
    time.sleep(0.05)
if p.poll() is None:
    k.FreeConsole()
    if not k.AttachConsole(p.pid):
        sys.exit("can't reach the command's console")
    k.SetConsoleCtrlHandler(None, True)  # Not us.
    k.GenerateConsoleCtrlEvent(0, 0)
sys.exit(p.wait())
