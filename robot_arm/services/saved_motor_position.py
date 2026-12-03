"""Atomic persistence for a saved six-motor position."""

from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import tempfile


@dataclass(frozen=True)
class SavedMotorPosition:
    motor_positions_units: tuple[float, ...]
    saved_at: str
    motor_direction_signs: tuple[int, ...]
    joint_gear_ratios: tuple[float, ...]


class SavedMotorPositionStore:
    SCHEMA_VERSION = 1

    def __init__(self, path):
        self.path = Path(path)

    def load(self):
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return None
        except (OSError, json.JSONDecodeError) as error:
            raise ValueError(
                f"Unable to read saved motor position file {self.path}: {error}"
            ) from error

        if not isinstance(data, dict):
            raise ValueError(
                f"Saved motor position file {self.path} must contain a JSON object"
            )
        if (
            type(data.get("schema_version")) is not int
            or data["schema_version"] != self.SCHEMA_VERSION
        ):
            raise ValueError(
                f"Unsupported saved motor position schema in {self.path}"
            )
        return SavedMotorPosition(
            motor_positions_units=self._six_finite(
                data, "motor_positions_units"
            ),
            saved_at=self._timestamp(data.get("saved_at")),
            motor_direction_signs=self._six_signs(data),
            joint_gear_ratios=self._six_positive(data, "joint_gear_ratios"),
        )

    def save(self, motor_positions_units, motor_direction_signs, joint_gear_ratios):
        positions = self._six_finite(
            {"motor_positions_units": motor_positions_units},
            "motor_positions_units",
        )
        signs = self._six_signs({"motor_direction_signs": motor_direction_signs})
        ratios = self._six_positive(
            {"joint_gear_ratios": joint_gear_ratios},
            "joint_gear_ratios",
        )
        saved_at = datetime.now(timezone.utc).isoformat()
        payload = {
            "schema_version": self.SCHEMA_VERSION,
            "saved_at": saved_at,
            "motor_positions_units": positions,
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

        return SavedMotorPosition(positions, saved_at, signs, ratios)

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
            raise ValueError("saved_at must be a non-empty timestamp")
        return value
