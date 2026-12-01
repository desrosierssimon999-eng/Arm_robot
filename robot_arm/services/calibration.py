"""Versioned, atomic persistence for the operator-captured DH zero."""

from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import tempfile

from ..kinematics.motor_mapping import joint_angles_from_motor_positions


@dataclass(frozen=True)
class CalibrationRecord:
    zero_offsets_degrees: tuple[float, ...]
    captured_at: str
    motor_direction_signs: tuple[int, ...]
    joint_gear_ratios: tuple[float, ...]


class CalibrationStore:
    SCHEMA_VERSION = 1

    def __init__(self, path):
        self.path = Path(path)

    def load(self):
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return None
        except (OSError, json.JSONDecodeError) as error:
            raise ValueError(f"Unable to read calibration file {self.path}: {error}") from error

        if not isinstance(data, dict):
            raise ValueError(f"Calibration file {self.path} must contain a JSON object")
        if data.get("schema_version") != self.SCHEMA_VERSION:
            raise ValueError(
                f"Unsupported calibration schema in {self.path}"
            )
        return CalibrationRecord(
            zero_offsets_degrees=self._six_finite(data, "zero_offsets_degrees"),
            captured_at=self._timestamp(data.get("captured_at")),
            motor_direction_signs=self._six_signs(data),
            joint_gear_ratios=self._six_positive(data, "joint_gear_ratios"),
        )

    def save(self, zero_offsets_degrees, motor_direction_signs, joint_gear_ratios):
        offsets = self._six_finite(
            {"zero_offsets_degrees": zero_offsets_degrees},
            "zero_offsets_degrees",
        )
        signs = self._six_signs({"motor_direction_signs": motor_direction_signs})
        ratios = self._six_positive(
            {"joint_gear_ratios": joint_gear_ratios},
            "joint_gear_ratios",
        )
        captured_at = datetime.now(timezone.utc).isoformat()
        payload = {
            "schema_version": self.SCHEMA_VERSION,
            "captured_at": captured_at,
            "zero_offsets_degrees": offsets,
            "motor_direction_signs": signs,
            "joint_gear_ratios": ratios,
        }

        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary_path = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                dir=self.path.parent,
                prefix=f".{self.path.name}.",
                delete=False,
            ) as temporary_file:
                temporary_path = Path(temporary_file.name)
                json.dump(payload, temporary_file, indent=2)
                temporary_file.write("\n")
                temporary_file.flush()
                os.fsync(temporary_file.fileno())
            os.replace(temporary_path, self.path)
        finally:
            if temporary_path is not None and temporary_path.exists():
                temporary_path.unlink()

        return CalibrationRecord(offsets, captured_at, signs, ratios)

    @classmethod
    def _six_finite(cls, data, key):
        values = data.get(key)
        if not isinstance(values, list | tuple) or len(values) != 6:
            raise ValueError(f"{key} must contain exactly six numbers")
        if any(isinstance(value, bool) for value in values):
            raise ValueError(f"{key} must contain finite numbers")
        try:
            result = tuple(float(value) for value in values)
        except (TypeError, ValueError) as error:
            raise ValueError(f"{key} must contain finite numbers") from error
        if not all(math.isfinite(value) for value in result):
            raise ValueError(f"{key} must contain finite numbers")
        return result

    @classmethod
    def _six_positive(cls, data, key):
        values = cls._six_finite(data, key)
        if any(value <= 0 for value in values):
            raise ValueError(f"{key} must contain positive numbers")
        return values

    @staticmethod
    def _six_signs(data):
        values = data.get("motor_direction_signs")
        if not isinstance(values, list | tuple) or len(values) != 6:
            raise ValueError("motor_direction_signs must contain exactly six signs")
        if any(type(sign) is not int or sign not in (-1, 1) for sign in values):
            raise ValueError("motor_direction_signs must contain only -1 or 1")
        return tuple(values)

    @staticmethod
    def _timestamp(value):
        if not isinstance(value, str) or not value:
            raise ValueError("captured_at must be a non-empty timestamp")
        return value


class CalibrationManager:
    def __init__(self, store, config):
        self.store = store
        self.config = config
        self.stored_record = store.load()
        self.active_offsets_degrees = None

    @property
    def requires_confirmation(self):
        return self.stored_record is not None and self.active_offsets_degrees is None

    def capture_from_motor_positions(self, motor_positions):
        raw_angles = joint_angles_from_motor_positions(
            motor_positions,
            gear_ratios=self.config.joint_gear_ratios,
            direction_signs=self.config.motor_direction_signs,
            zero_offsets_degrees=(0.0,) * 6,
        )
        offsets = tuple(-angle for angle in raw_angles)
        record = self.store.save(
            offsets,
            self.config.motor_direction_signs,
            self.config.joint_gear_ratios,
        )
        self.stored_record = record
        self.active_offsets_degrees = record.zero_offsets_degrees
        return self.active_offsets_degrees

    def confirm_stored_calibration(self):
        if self.stored_record is None:
            raise ValueError("No saved DH-zero calibration is available")
        if self.stored_record.motor_direction_signs != self.config.motor_direction_signs:
            raise ValueError("Saved calibration uses different motor direction signs")
        if self.stored_record.joint_gear_ratios != self.config.joint_gear_ratios:
            raise ValueError("Saved calibration uses different gear ratios")
        self.active_offsets_degrees = self.stored_record.zero_offsets_degrees
        return self.active_offsets_degrees

    def status(self):
        if self.active_offsets_degrees is not None:
            return {
                "state": "active",
                "zero_offsets_degrees": self.active_offsets_degrees,
                "captured_at": self.stored_record.captured_at,
            }
        if self.stored_record is not None:
            return {
                "state": "confirmation_required",
                "zero_offsets_degrees": self.stored_record.zero_offsets_degrees,
                "captured_at": self.stored_record.captured_at,
            }
        return {
            "state": "uncalibrated",
            "zero_offsets_degrees": None,
            "captured_at": None,
        }
