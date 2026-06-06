import ctypes

import bindings.flight_logic_bindings as _lib

class AvionicsSim:
    def __init__(self):
        object.__setattr__(self, "_core", _lib.flight_logic_t())

        # logger callback
        def logger(msg):
            print(f"[{self._core.state.ut:04}] {msg}")
        object.__setattr__(self, "_cb", _lib.sim_log_callback_t(logger))
        _lib.flight_logic_set_sim_logger(self._cb)

    def init(self):
        _lib.flight_logic_init(ctypes.byref(self._core))

    def update(self, t):
        _lib.flight_logic_update(ctypes.byref(self._core))

    def set_sensors(self, ut, ax, ay, az, rx, ry, rz):
        self._core.state.ut = int(ut)
        self._core.state.accel.x = float(ax)
        self._core.state.accel.y = float(ay)
        self._core.state.accel.z = float(az)
        self._core.state.ang_vel.x = float(rx)
        self._core.state.ang_vel.y = float(ry)
        self._core.state.ang_vel.z = float(rz)

    def __getattr__(self, name):
        return getattr(self._core, name)

    def __setattr__(self, name:str, value):
        if name.startswith('-'):
            object.__setattr__(self, name, value)
        else:
            setattr(self._core, name, value)

    # get attrib
    def getattr(self, attr_str:str):
        _ = self._core
        attr_arr = attr_str.split(".")
        try:
            for attr in attr_arr:
                _ = getattr(_, attr)
        except AttributeError as e:
            print(f"Avionics Wrapper AttributeError: {e} | Raw attr: {attr_str}")
        return _

    # getters
    @property
    def phase(self): return self._core.state.phase
    @phase.setter
    def phase(self, value): self._core.state.phase = value

    @property
    def should_arm(self): return self._core.should_arm

    @property
    def trigger_shutdown(self): return self._core.trigger_shutdown

    @property
    def rotor_cmd(self): return self._core.state.rotor_cmd
