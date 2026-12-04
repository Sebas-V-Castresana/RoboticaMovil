"""Hardware dependency is optional only for simulation. Never silently fake hardware."""
try:
    from smbus2 import SMBus, i2c_msg
except ImportError:
    class SMBus:
        def __init__(self, *args):
            raise RuntimeError('Falta smbus2: instalar python3-smbus2 o pip smbus2')
    class _Msg(list):
        def __init__(self, addr, flags, data):
            super().__init__(data); self.addr=addr; self.flags=flags; self.len=len(data)
    class i2c_msg:
        @staticmethod
        def read(addr,n): return _Msg(addr,1,[0]*n)
        @staticmethod
        def write(addr,data): return _Msg(addr,0,data)
