import argparse
from pathlib import Path
from typing import Any

import joblib
import pandas as pd


MODEL_DIR = Path(__file__).resolve().parent / "model"
MODEL_FILES = {
    "poly_ridge": "poly_ridge.joblib",
    "random_forest": "random_forest.joblib",
}


def load_models(model_dir: Path = MODEL_DIR) -> dict[str, dict[str, Any]]:
    models = {}
    for model_name, filename in MODEL_FILES.items():
        model_path = model_dir / filename
        if not model_path.is_file():
            raise FileNotFoundError(
                f"Model not found: {model_path}. Run camera1_pos_training.py first."
            )

        bundle = joblib.load(model_path)
        if (
            not isinstance(bundle, dict)
            or "model" not in bundle
            or not isinstance(bundle.get("feature_columns"), list)
        ):
            raise ValueError(f"Invalid model bundle: {model_path}")
        models[model_name] = bundle
    return models


def predict(input_data: pd.DataFrame, model_dir: Path = MODEL_DIR) -> pd.DataFrame:
    models = load_models(model_dir)
    predictions = input_data.copy()

    for model_name, bundle in models.items():
        feature_columns = bundle["feature_columns"]
        missing_columns = [
            column for column in feature_columns if column not in input_data.columns
        ]
        if missing_columns:
            raise ValueError(
                f"Input is missing required feature columns: {', '.join(missing_columns)}"
            )
        predictions[f"predicted_manual_x_{model_name}"] = (
            bundle["model"].predict(input_data[feature_columns])
        )

    return predictions


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Predict manual_x using both saved camera-position models."
    )
    parser.add_argument(
        "--input-csv",
        type=Path,
        required=True,
        help="CSV containing the model feature columns (one or more rows).",
    )
    args = parser.parse_args()

    if not args.input_csv.is_file():
        raise FileNotFoundError(f"Input CSV not found: {args.input_csv}")

    input_data = pd.read_csv(args.input_csv)
    if input_data.empty:
        raise ValueError(f"Input CSV has no rows: {args.input_csv}")

    predictions = predict(input_data)
    output_columns = [
        column for column in predictions.columns if column.startswith("predicted_manual_x_")
    ]
    print(predictions[output_columns].to_string(index=False))


if __name__ == "__main__":
    main()
