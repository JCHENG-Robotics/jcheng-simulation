"""Nonblocking terminal and pipe input. One event between two state transitions."""
import os
import select
import sys
import termios
import tty

class KeyReader:
    def __init__(self,fd=None):
        self.fd=sys.stdin.fileno() if fd is None else fd
        self.old=None
        self.eof=False
    def __enter__(self):
        if os.isatty(self.fd):
            self.old=termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        return self
    def __exit__(self,*_):
        if self.old is not None:
            termios.tcsetattr(self.fd,termios.TCSADRAIN,self.old)
    def read(self,timeout=0.):
        if self.eof: return None
        if not select.select([self.fd],[],[],timeout)[0]: return None
        data=os.read(self.fd,1)
        if not data:
            self.eof=True
            return None
        return data.decode("ascii","ignore").lower()
    def wait(self,valid):
        while not self.eof:
            k=self.read(.10)
            if k in valid: return k
        return "q"
