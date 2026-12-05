from pathlib import Path
from runpy import run_path

import pandas as pd


_script = run_path(
    str(Path(__file__).resolve().parents[1] / "camera" / "camera1_pos_training.py")
)
split_train_validation = _script["split_train_validation"]


def test_training_split_uses_manual_x_and_all_other_csv_features():
    dataframe = pd.DataFrame(
        {
            "id": range(25),
            "timestamp": [f"2026-01-01T00:00:{index:02d}" for index in range(25)],
            "approach_direction": [1] * 25,
            "previous_servo_angle": [30.0] * 25,
            "servo_angle": [40.0] * 25,
            "bbox_x_center": [320.0] * 25,
            "bbox_y_center": [160.0] * 25,
            "bbox_width": [80.0] * 25,
            "bbox_height": [300.0] * 25,
            "bbox_area": [24000.0] * 25,
            "manual_x": [float(index) for index in range(25)],
            "manual_y": [float(-index) for index in range(25)],
        }
    )

    X_train, X_validation, y_train, y_validation, feature_columns = (
        split_train_validation(dataframe)
    )

    assert len(X_train) == 20
    assert len(X_validation) == 5
    assert len(y_train) == 20
    assert len(y_validation) == 5
    assert "manual_x" not in feature_columns
    assert "id" not in feature_columns
    assert "timestamp" not in feature_columns
    assert "manual_y" in feature_columns
    assert set(feature_columns) == set(dataframe.columns) - {
        "id",
        "timestamp",
        "manual_x",
    }
    assert y_train.name == "manual_x"
    assert y_validation.name == "manual_x"