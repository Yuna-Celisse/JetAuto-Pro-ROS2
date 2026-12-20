"""Latest direction only. Heartbeats acknowledge remote monotonic challenges."""
import os
import select
import time


class KeyLease:
    def __init__(self, key, joint):
        self.allowed = ('A','D') if joint else (key,)
        if not joint and key not in ('W','A','S','D','Up','Down','H','Trim'):
            raise ValueError('Invalid direction')
        self.pending = {}
        self.expires = 0
        self.next_ping = 0
        self.set_direction(key)

    def set_direction(self,key):
        if key not in self.allowed:
            raise ValueError('Invalid direction')
        self.key = key
        self.generation = getattr(self,'generation',0)+1

    def receive(self,line,now):
        fields = line.split()
        if len(fields)==2 and fields[0]=='PONG':
            sent = self.pending.pop(fields[1],None)
            if sent is not None and now-sent < .22:
                self.expires = max(self.expires,sent+.22)
        elif len(fields)==2 and fields[0]=='KEY':
            self.set_direction(fields[1])
        else:
            self.key = None

    def poll(self, reader):
        now = time.monotonic()
        if now >= self.next_ping:
            token = str(time.monotonic_ns())
            self.pending = {k:t for k,t in self.pending.items() if now-t<.22}
            self.pending[token] = now
            self.next_ping = now+.06
            print('@PING', token, flush=True)
        while self.key and select.select([reader],[],[],0)[0]:
            self.receive(reader.readline().decode(),time.monotonic())
        if not self.key:
            return False
        if self.expires and time.monotonic() >= self.expires:
            raise ValueError('Keyboard heartbeat expired')
        return True
