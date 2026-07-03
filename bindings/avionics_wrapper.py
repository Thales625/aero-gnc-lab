import ctypes
import numpy as np

import bindings.flight_logic_bindings as _lib

class AvionicsSim:
    def __init__(self, interval:float):
        object.__setattr__(self, "_core", _lib.flight_logic_t())

        # logger callback
        def logger(msg):
            print(f"[{self._core.state.ut:04}] {msg}")
        object.__setattr__(self, "_cb", _lib.sim_log_callback_t(logger))
        _lib.flight_logic_set_sim_logger(self._cb)

        # time
        self.delay = interval # sec
        self._last_t = 0.0

    def init(self):
        _lib.flight_logic_init(ctypes.byref(self._core))

    def update(self, t):
        if t - self._last_t >= self.delay:
            _lib.flight_logic_update(ctypes.byref(self._core))
            self._last_t = t

    def set_sensors(self, ut, accel_val:np.ndarray, gyro_val:np.ndarray, baro_val:float):
        self._core.state.ut = int(ut)
        self._core.state.accel.x = accel_val[0]
        self._core.state.accel.y = accel_val[1]
        self._core.state.accel.z = accel_val[2]
        self._core.state.ang_vel.x = gyro_val[0]
        self._core.state.ang_vel.y = gyro_val[1]
        self._core.state.ang_vel.z = gyro_val[2]
        self._core.state.altitude_baro = float(baro_val)

    def __getattr__(self, name):
        return getattr(self._core, name)

    def __setattr__(self, name:str, value):
        if name.startswith('-'):
            object.__setattr__(self, name, value)
        else:
            setattr(self._core, name, value)

    def list_attribs(self):
        attrs = {}

        def recurse(obj, prefix=""):
            if not hasattr(type(obj), "_fields_"):
                return

            for name, field_type in obj._fields_:
                full_name = f"{prefix}.{name}" if prefix else name

                if hasattr(field_type, "_fields_"):
                    recurse(getattr(obj, name), full_name)
                else:
                    attrs[full_name] = field_type

        recurse(self._core)

        return attrs

if __name__ == "__main__":
    avionics = AvionicsSim()

    print("---Avionics Attribs---")
    for attrib_name, attrib_type in avionics.list_attribs().items():
        print(f"\t{attrib_name}: <{attrib_type.__name__}>")
    print("----------------------")