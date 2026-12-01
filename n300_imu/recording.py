"""Full-rate CSV, JSONL and exact received serial-byte recording."""

import base64
import csv
from datetime import datetime
import json
from pathlib import Path
import time
import uuid

VECTORS = {
    "acc_g": ("acc_x_g", "acc_y_g", "acc_z_g"),
    "acc_m_s2": ("acc_x_m_s2", "acc_y_m_s2", "acc_z_m_s2"),
    "gyro_deg_s": ("gyro_x_deg_s", "gyro_y_deg_s", "gyro_z_deg_s"),
    "gyro_rad_s": ("gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s"),
    "mag_ut": ("mag_x_ut", "mag_y_ut", "mag_z_ut"),
    "rpy_deg": ("eskf_roll_deg", "eskf_pitch_deg", "eskf_yaw_deg"),
    "device_rpy_deg": ("device_roll_deg", "device_pitch_deg", "device_yaw_deg"),
    "quat_wxyz": ("qw", "qx", "qy", "qz"),
    "bias_rad_s": ("bias_x_rad_s", "bias_y_rad_s", "bias_z_rad_s"),
    "acc_correction_rad": ("acc_delta_angle_x_rad", "acc_delta_angle_y_rad", "acc_delta_angle_z_rad"),
    "acc_bias_correction_rad_s": ("acc_delta_bias_x_rad_s", "acc_delta_bias_y_rad_s", "acc_delta_bias_z_rad_s"),
    "linear_acc_body_m_s2": ("linear_body_x_m_s2", "linear_body_y_m_s2", "linear_body_z_m_s2"),
    "linear_acc_world_m_s2": ("linear_world_x_m_s2", "linear_world_y_m_s2", "linear_world_z_m_s2"),
}
SCALARS = ["device_time_ms", "elapsed_s", "dt_s", "receive_monotonic_ns", "pc_receive_time_ns",
           "ready", "rate_hz", "temperature_c", "pressure_pa", "pps_sync_stamp",
           "acc_update", "acc_nis", "time_resets", "duplicates", "missing_samples",
           "receive_lag_relative_ms", "pc_receive_lag_relative_ms", "source_queue_lag_ms",
           "processing_us", "comparison_us", "algorithm_location", "experiment_phase", "eskf_revision",
           "acc_gravity_angle_component_rad", "acc_gravity_bias_component_rad_s"]

COMPARISON_FIELDS = [f"{name}_{key}_{axis}" for name in ("ahrs", "suh")
                     for key, axes in (("rpy_deg", ("roll", "pitch", "yaw")),
                                       ("bias_rad_s", ("x", "y", "z"))) for axis in axes]


class Recorder:
    def __init__(self, root):
        self.path = Path(root)/("run_"+datetime.now().strftime("%Y%m%d_%H%M%S")+"_"+uuid.uuid4().hex[:6])
        self.path.mkdir(parents=True, exist_ok=False)
        self.jsonl = (self.path/"samples.jsonl").open("w", encoding="utf-8")
        self.raw = (self.path/"serial.bin").open("wb")
        self.csvfile = (self.path/"samples.csv").open("w", encoding="utf-8", newline="")
        self.writer = csv.DictWriter(self.csvfile, fieldnames=SCALARS+[c for v in VECTORS.values() for c in v]+COMPARISON_FIELDS)
        self.writer.writeheader()
        self.last_flush = time.monotonic()
        self.count = 0
        self.phase = ""

    def write(self, event):
        if event["type"] == "raw":
            self.raw.write(base64.b64decode(event["data_b64"]))
        else:
            event = dict(event, pc_receive_time_ns=time.time_ns())
            if event["type"] == "marker":
                self.phase = event["phase"]
            if event["type"] == "sample":
                event["experiment_phase"] = self.phase
            self.jsonl.write(json.dumps(event, ensure_ascii=False, allow_nan=False)+"\n")
            if event["type"] == "sample":
                row = {k:event.get(k) for k in SCALARS}
                for name, cols in VECTORS.items():
                    row.update(zip(cols, event.get(name) or [None]*len(cols)))
                for name in ("ahrs", "suh"):
                    result = event.get("algorithms", {}).get(name, {})
                    for key, axes in (("rpy_deg", ("roll", "pitch", "yaw")), ("bias_rad_s", ("x", "y", "z"))):
                        row.update(zip((f"{name}_{key}_{axis}" for axis in axes), result.get(key, [None]*3)))
                self.writer.writerow(row)
                self.count += 1
        if time.monotonic()-self.last_flush>1:
            for f in (self.jsonl,self.raw,self.csvfile):
                f.flush()
            self.last_flush = time.monotonic()

    def close(self):
        for f in (self.jsonl,self.raw,self.csvfile):
            f.close()
