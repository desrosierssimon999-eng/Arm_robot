from pathlib import Path

import pandas as pd
from sklearn.metrics import mean_absolute_error
from sklearn.model_selection import train_test_split
from sklearn.preprocessing import PolynomialFeatures, StandardScaler
from sklearn.pipeline import make_pipeline
from sklearn.linear_model import Ridge
from sklearn.ensemble import RandomForestRegressor

CSV_PATH = Path(__file__).with_name("bottle_datapoints.csv")
TARGET_COLUMN = "manual_x"
NON_FEATURE_COLUMNS = {"id", "timestamp", TARGET_COLUMN}


def split_train_validation(dataframe, test_size=0.2, random_state=42):
    if TARGET_COLUMN not in dataframe.columns:
        raise ValueError(f"CSV must contain target column {TARGET_COLUMN!r}")

    feature_columns = [
        column
        for column in dataframe.columns
        if column not in NON_FEATURE_COLUMNS
    ]
    if not feature_columns:
        raise ValueError("CSV has no feature columns")

    features = dataframe[feature_columns]
    target = dataframe[TARGET_COLUMN]
    X_train, X_validation, y_train, y_validation = train_test_split(
        features,
        target,
        test_size=test_size,
        random_state=random_state,
    )
    return X_train, X_validation, y_train, y_validation, feature_columns


def main():
    dataframe = pd.read_csv(CSV_PATH)
    X_train, X_validation, y_train, y_validation, feature_columns = (
        split_train_validation(dataframe)
    )
    print(
        f"Dataset: {len(dataframe)} rows; "
        f"training: {len(X_train)} ({len(X_train) / len(dataframe):.0%}); "
        f"validation: {len(X_validation)} "
        f"({len(X_validation) / len(dataframe):.0%})"
    )
    print("Features:", ", ".join(feature_columns))

    polynomial_ridge = make_pipeline(
        StandardScaler(),
        PolynomialFeatures(degree=2),
        Ridge(alpha=1.0),
    )
    random_forest = RandomForestRegressor(
        n_estimators=200,
        max_depth=8,
        random_state=42,
    )

    for name, model in [
        ("Poly Ridge (deg=2)", polynomial_ridge),
        ("Random Forest", random_forest),
    ]:
        model.fit(X_train, y_train)
        predictions = model.predict(X_validation)
        validation_mae = mean_absolute_error(y_validation, predictions)
        print(f"{name:20s} -> Validation MAE: {validation_mae:.2f} cm")


if __name__ == "__main__":
    main()