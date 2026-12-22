"""A tiny simulated D2 Max behind the fake ROS backend: its state snapshot, modes, docking and lights."""

import json
import time

import fake_ros
from fake_ros import Bag

from agibot_d2 import aimdk


class FakeD2(fake_ros.FakeRos):
    estop = aimdk.ESTOP_NONE
    charge_input = aimdk.CHARGE_NONE
    refusal = None  # (CommonState value, message) the robot answers a mode switch with
    switching = 0  # how many more mode queries say the robot is still in transition
    pmu = {
        "battery_pack_info": {
            "voltage_volts": 58.0,
            "current_amps": -5.0,
            "remaining_capacity_percent": 72,
            "remaining_capacity_mah": 21000,
            "temperature_celsius": 30.5,
        },
        "battery1": {"inplace": 1, "remaining_capacity_percent": 70, "voltage_millivolts": 57900, "current_milliamps": -2500},
    }

    def __init__(self):
        super().__init__()
        self.messages.clear()
        self.services.clear()
        self.mode = "stand"
        self.attempts = {}
        self.docking_requests = 0
        self.lights = {i: {"brightness_percent": 0, "frequency_hz": 10000, "red": 0, "green": 0, "blue": 0} for i in aimdk.LIGHTS.values()}
        self.service_types = {}
        self.serve(aimdk.SRV_GET_ACTION, self._get_action)
        self.serve(aimdk.SRV_SET_ACTION, self._set_action)
        self.serve(aimdk.SRV_DOCKING, self._dock)
        self.serve(aimdk.SRV_GET_LIGHT, self._get_light)
        self.serve(aimdk.SRV_SET_LIGHT, self._set_light)
        self._refresh()

    def serve(self, service, handler, name=None):
        self.services[name or service[0]] = handler
        self.service_types[name or service[0]] = service[1]

    # --- simulated robot ---

    def state(self):
        return {
            "timestamp_ns": str(time.time_ns()),
            "device_info": {"sn": "D2MAX0001", "series": "D2", "software_version": "test-v0.8", "wifi_mac": "aa:bb:cc:dd:ee:ff"},
            "mc_robot_status": {"mode": self.mode},
            "emergency_stop_state": self.estop,
            "control_center_status": {"control_source": "CONTROL_SOURCE_NONE"},
            "pmu_state": self.pmu,
            "pdu_charge_state": {"charge_input_state": self.charge_input},
            "wifi_state": {"network_ok": True, "ssid": "lab", "password": "hunter2", "signal_level_dbm": -51},
            "docking_status": {"state": "DOCKING_STATE_IDLE", "result": "DOCKING_RESULT_RUNNING"},
            "joint_states": {
                "joints": [
                    {"name": "fl_hip_joint", "coil_temp": 41, "motor_temp": 47},
                    {"name": "fl_knee_joint", "coil_temp": 39, "motor_temp": 44},
                ]
            },
            "frame_rate_statuses": [{"component": "COMPONENT_LIDAR_1", "actual_frame_rate_hz": 9.9, "expected_frame_rate_hz": 10.0}],
        }

    def _refresh(self):
        self.messages[aimdk.STATE_TOPIC] = Bag(data=json.dumps(self.state()))

    def refresh(self):
        with self.lock:
            self._refresh()

    def _get_action(self, req):
        status = 100
        if self.switching > 0:
            self.switching -= 1
            status = aimdk.TRANSITION
        return Bag(info=Bag(action_desc=self.mode, current_action=Bag(value=300), status=Bag(value=status)))

    def _set_action(self, req):
        if self.refusal is not None:
            value, message = self.refusal
            return Bag(response=Bag(header=Bag(code=7), status=Bag(value=value), message=message))
        self.set_mode(req.command.action_desc)
        return Bag(response=Bag(header=Bag(code=0), status=Bag(value=1), message=""))

    def _dock(self, req):
        self.docking_requests += 1
        return Bag(accepted=req.command == 1, message="docking started" if req.command == 1 else "unknown command")

    def _get_light(self, req):
        light = self.lights.get(req.component_id.value)
        if light is None:
            return Bag(header=Bag(status=Bag(value=2), message="no such light"))
        return Bag(header=Bag(status=Bag(value=1), message=""), **light)

    def _set_light(self, req):
        self.lights[req.component_id.value] = {
            "brightness_percent": req.brightness_percent,
            "frequency_hz": req.frequency_hz,
            "red": req.red,
            "green": req.green,
            "blue": req.blue,
        }
        return Bag(header=Bag(status=Bag(value=1), message=""))

    # --- backend interface ---

    def graph(self):
        topics = {t: ["fake"] for t in sorted(set(self.messages) | self.subscribed)}
        return {"topics": topics, "services": {s: [self.service_types.get(s, "fake")] for s in self.services}, "nodes": ["/fake"]}

    def call(self, service, type_name, request, attempts, attempt_timeout):
        self.attempts[service] = attempts
        return super().call(service, type_name, request, attempts, attempt_timeout)
