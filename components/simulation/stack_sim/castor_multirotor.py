"""stack_sim's multirotor: Pegasus' Multirotor with the rotor timing of an aircraft, without patching the Pegasus fork.

Two things differ from Pegasus' own classes:

  command to rotor   Pegasus applies the rotor command it already holds and only then asks the backend for the next
                     one, and it reads the sensors after both. With PX4 in lockstep that puts three physics steps
                     between a measurement and the rotor force it causes (12 ms at 250 Hz). Here each step reads the
                     sensors first, then exchanges with PX4, then applies what PX4 answered: one step, which is the
                     lockstep protocol's own (PX4 answers the sensors of step k during step k + 1).
  motor lag          Pegasus' rotors follow their command instantly. LaggedThrustCurve gives them a first-order lag
                     (the vehicle file's propulsion.motor_time_constant).
  GNSS receiver      CastorGnss replaces Pegasus' GPS error with gnss.py's, whose fix can change while it runs.

Import after SimulationApp exists, as everything that needs Pegasus.
"""

import math

import numpy as np
from pegasus.simulator.logic.sensors import GPS, Sensor
from pegasus.simulator.logic.sensors.geo_mag_utils import reprojection
from pegasus.simulator.logic.thrusters import QuadraticThrustCurve
from pegasus.simulator.logic.vehicles.multirotor import Multirotor
from pegasus.simulator.logic.vehicles.vehicle import Vehicle


class LaggedThrustCurve(QuadraticThrustCurve):
    """QuadraticThrustCurve whose rotor speeds approach their command with time constant `time_constant` [s]."""

    def __init__(self, config, time_constant: float):
        super().__init__(config)
        self.time_constant = float(time_constant)
        self._lagged = [0.0] * self._num_rotors

    def update(self, state, dt: float):
        if self.time_constant > 0.0:
            keep = math.exp(-dt / self.time_constant)
            self._lagged = [keep * w + (1.0 - keep) * float(ref) for w, ref in zip(self._lagged, self._input_reference)]
            self._input_reference = list(self._lagged)
        return super().update(state, dt)


class CastorGnss(GPS):
    """Pegasus' GPS sensor with the error of receiver `index` in gnss.TeamGnss, and its fix, eph, epv and satellites.

    Two Pegasus defects are avoided without patching the fork. Its GPS scales white noise by sqrt(dt) where a noise
    density needs 1/sqrt(dt) (2e-5 m/sqrt(Hz) at 5 Hz gave 9 um, a perfect receiver), and decays its bias once per
    update instead of per second. Its PX4 backend sends int(eph) as HIL_GPS eph, which is in centimetres, so a receiver
    reporting 0.02 m reached PX4 as 0 and one reporting 1.5 m as 1 cm: this sensor gives it centimetres."""

    def __init__(self, team, index: int, update_rate: float):
        super().__init__({"update_rate": update_rate})
        self._team, self._index, self._t = team, index, 0.0

    @Sensor.update_at_rate
    def update(self, state, dt: float):
        self._t += dt
        err, vel_err, p = self._team.error(self._index, self._t, dt)
        lat0, lon0 = np.radians(self._origin_lat), np.radians(self._origin_lon)
        lat, lon = reprojection(state.position + err, lat0, lon0)
        lat_gt, lon_gt = reprojection(state.position, lat0, lon0)
        v = state.linear_velocity + vel_err  # ENU
        self._state = {
            "latitude": np.degrees(lat),
            "longitude": np.degrees(lon),
            "altitude": state.position[2] + err[2] + self._origin_alt,
            "eph": 100.0 * p["eph"],  # cm, see the class note
            "epv": 100.0 * p["epv"],
            "speed": float(np.linalg.norm(v[:2])),
            "velocity_north": v[1],
            "velocity_east": v[0],
            "velocity_down": -v[2],
            "fix_type": p["fix_type"],
            "cog": 0.0,  # as Pegasus: PX4's estimator does not use it
            "sattelites_visible": p["satellites"],  # Pegasus' spelling
            "latitude_gt": lat_gt,  # radians, as Pegasus leaves them
            "longitude_gt": lon_gt,
            "altitude_gt": state.position[2] + self._origin_alt,
        }
        return self._state


class CastorMultirotor(Multirotor):
    """Multirotor that reads its sensors, exchanges with its backends and applies the rotor forces in that order."""

    def update_sensors(self, dt: float):
        pass  # Pegasus' own physics callback, after update(): the sensors are read in update() instead

    def update(self, dt: float):
        Vehicle.update_sensors(self, dt)  # this step's state, before it goes to PX4
        for backend in self._backends:
            backend.update(dt)

        articulation = self.get_dc_interface().get_articulation(self._stage_prefix)
        if len(self._backends) != 0:
            desired_rotor_velocities = self._backends[0].input_reference()
        else:
            desired_rotor_velocities = [0.0 for i in range(self._thrusters._num_rotors)]
        self._thrusters.set_input_reference(desired_rotor_velocities)
        forces_z, _, rolling_moment = self._thrusters.update(self._state, dt)
        for i in range(4):
            self.apply_force([0.0, 0.0, forces_z[i]], body_part="/rotor" + str(i))
            self.handle_propeller_visual(i, forces_z[i], articulation)
        self.apply_torque([0.0, 0.0, rolling_moment], "/body")
        self.apply_force(self._drag.update(self._state, dt), body_part="/body")
