#!/usr/bin/env python3

import os
import glob
import math
import pandas as pd
import numpy as np


LOG_DIR = os.path.expanduser(
    "~/kkr_ros2_ws/validation_logs"
)

SUMMARY_PATH = os.path.join(
    LOG_DIR,
    "validation_summary.csv"
)


# Detection thresholds
VELOCITY_THRESHOLD = 0.02
COMMAND_THRESHOLD = 0.02
STOP_SETTLE_TIME = 0.5


# ============================================================
# Payload
# ============================================================

def get_payload_mass(df):

    valid = df[df["payload_valid"] == True]

    if valid.empty:
        return np.nan

    return float(
        valid["payload_mass"].median()
    )


def get_total_mass(df):

    valid = df[df["payload_valid"] == True]

    if valid.empty:
        return np.nan

    return float(
        valid["total_mass"].median()
    )


# ============================================================
# Process one validation run
# ============================================================

def compute_metrics(csv_file):

    df = pd.read_csv(csv_file)

    required_columns = {
        "time",
        "payload_mass",
        "total_mass",
        "payload_valid",
        "velocity",
        "acceleration",
        "cmd_velocity",
        "odom_x",
        "odom_y",
        "odom_yaw"
    }

    missing = required_columns - set(df.columns)

    if missing:

        raise ValueError(
            f"Missing columns: {sorted(missing)}"
        )

    df = df.sort_values(
        "time"
    ).reset_index(drop=True)


    # --------------------------------------------------------
    # Payload
    # --------------------------------------------------------

    payload_mass = get_payload_mass(df)

    total_mass = get_total_mass(df)


    # --------------------------------------------------------
    # Velocity
    # --------------------------------------------------------

    max_velocity = float(
        df["velocity"].abs().max()
    )


    # --------------------------------------------------------
    # Acceleration
    # --------------------------------------------------------

    acceleration = (
        df["acceleration"]
        .replace([np.inf, -np.inf], np.nan)
        .dropna()
    )

    if acceleration.empty:

        max_acceleration = np.nan
        min_acceleration = np.nan

    else:

        max_acceleration = float(
            acceleration.max()
        )

        min_acceleration = float(
            acceleration.min()
        )


    # --------------------------------------------------------
    # Startup acceleration
    # --------------------------------------------------------

    startup = df[
        (df["cmd_velocity"] > COMMAND_THRESHOLD)
        &
        (df["velocity"] < df["cmd_velocity"])
    ]

    if startup.empty:

        startup_acceleration = np.nan

    else:

        startup_acceleration = float(
            startup["acceleration"].max()
        )


    # --------------------------------------------------------
    # Velocity tracking
    # --------------------------------------------------------

    df["velocity_error"] = (
        df["cmd_velocity"]
        - df["velocity"]
    )

    velocity_mae = float(
        df["velocity_error"]
        .abs()
        .mean()
    )

    velocity_rmse = float(
        np.sqrt(
            np.mean(
                df["velocity_error"] ** 2
            )
        )
    )

    max_velocity_error = float(
        df["velocity_error"]
        .abs()
        .max()
    )


    # --------------------------------------------------------
    # Tracking accuracy
    # --------------------------------------------------------

    commanded = df["cmd_velocity"].abs()

    nonzero = (
        commanded >
        COMMAND_THRESHOLD
    )

    if nonzero.any():

        relative_error = (
            df.loc[
                nonzero,
                "velocity_error"
            ].abs()
            /
            commanded[nonzero]
        )

        relative_error = relative_error.clip(
            lower=0,
            upper=1
        )

        tracking_accuracy = float(
            (
                1.0 -
                relative_error
            ).mean()
            * 100.0
        )

    else:

        tracking_accuracy = np.nan


    # --------------------------------------------------------
    # Travelled distance
    # --------------------------------------------------------

    dx = df["odom_x"].diff()
    dy = df["odom_y"].diff()

    incremental_distance = np.sqrt(
        dx ** 2 +
        dy ** 2
    )

    travelled_distance = float(
        incremental_distance
        .fillna(0)
        .sum()
    )


    # --------------------------------------------------------
    # Stopping distance
    # --------------------------------------------------------

    stopping_distance = np.nan
    stopping_time = np.nan

    moving_command = (
        df["cmd_velocity"].abs()
        >
        COMMAND_THRESHOLD
    )

    transitions = []

    for i in range(1, len(df)):

        previous_command = (
            moving_command.iloc[i - 1]
        )

        current_command = (
            moving_command.iloc[i]
        )

        if (
            previous_command
            and
            not current_command
        ):

            transitions.append(i)


    # Use the last stop event.
    if transitions:

        start_index = transitions[-1]

        stop_start_time = float(
            df.loc[
                start_index,
                "time"
            ]
        )

        for j in range(
            start_index,
            len(df)
        ):

            velocity = abs(
                float(
                    df.loc[
                        j,
                        "velocity"
                    ]
                )
            )

            if velocity <= VELOCITY_THRESHOLD:

                t0 = float(
                    df.loc[
                        j,
                        "time"
                    ]
                )

                k = j

                while (
                    k < len(df)
                    and
                    (
                        float(
                            df.loc[
                                k,
                                "time"
                            ]
                        )
                        -
                        t0
                    )
                    <
                    STOP_SETTLE_TIME
                ):

                    if (
                        abs(
                            float(
                                df.loc[
                                    k,
                                    "velocity"
                                ]
                            )
                        )
                        >
                        VELOCITY_THRESHOLD
                    ):

                        break

                    k += 1


                if (
                    k < len(df)
                    and
                    (
                        float(
                            df.loc[
                                k,
                                "time"
                            ]
                        )
                        -
                        t0
                    )
                    >=
                    STOP_SETTLE_TIME
                ):

                    x0 = float(
                        df.loc[
                            start_index,
                            "odom_x"
                        ]
                    )

                    y0 = float(
                        df.loc[
                            start_index,
                            "odom_y"
                        ]
                    )

                    x1 = float(
                        df.loc[
                            j,
                            "odom_x"
                        ]
                    )

                    y1 = float(
                        df.loc[
                            j,
                            "odom_y"
                        ]
                    )

                    stopping_distance = math.hypot(
                        x1 - x0,
                        y1 - y0
                    )

                    stopping_time = (
                        float(
                            df.loc[
                                j,
                                "time"
                            ]
                        )
                        -
                        stop_start_time
                    )

                    break


    # ========================================================
    # Return results
    # ========================================================

    return {

        "file":
            os.path.basename(csv_file),

        "payload_mass_kg":
            payload_mass,

        "total_mass_kg":
            total_mass,

        "max_velocity_mps":
            max_velocity,

        "max_acceleration_mps2":
            max_acceleration,

        "min_acceleration_mps2":
            min_acceleration,

        "startup_acceleration_mps2":
            startup_acceleration,

        "velocity_mae_mps":
            velocity_mae,

        "velocity_rmse_mps":
            velocity_rmse,

        "max_velocity_error_mps":
            max_velocity_error,

        "tracking_accuracy_percent":
            tracking_accuracy,

        "travelled_distance_m":
            travelled_distance,

        "stopping_distance_m":
            stopping_distance,

        "stopping_time_s":
            stopping_time
    }


# ============================================================
# Main
# ============================================================

def main():

    os.makedirs(
        LOG_DIR,
        exist_ok=True
    )

    csv_files = sorted(
        glob.glob(
            os.path.join(
                LOG_DIR,
                "validation_*.csv"
            )
        )
    )


    if not csv_files:

        print(
            "No validation CSV files found."
        )

        return 1


    results = []


    print()
    print(
        "=============================================="
    )

    print(
        "       PAYLOAD-AWARE VALIDATION ANALYSIS"
    )

    print(
        "=============================================="
    )

    print()


    for csv_file in csv_files:

        try:

            metrics = compute_metrics(
                csv_file
            )

            results.append(
                metrics
            )


            print(
                f"{os.path.basename(csv_file)}"
            )

            print(
                f"  Payload        : "
                f"{metrics['payload_mass_kg']:.2f} kg"
            )

            print(
                f"  Total mass     : "
                f"{metrics['total_mass_kg']:.2f} kg"
            )

            print(
                f"  Max velocity   : "
                f"{metrics['max_velocity_mps']:.3f} m/s"
            )

            print(
                f"  Max acceleration: "
                f"{metrics['max_acceleration_mps2']:.3f} m/s²"
            )

            print(
                f"  Tracking RMSE  : "
                f"{metrics['velocity_rmse_mps']:.3f} m/s"
            )

            print(
                f"  Stop distance  : "
                f"{metrics['stopping_distance_m']:.3f} m"
            )

            print()


        except Exception as error:

            print(
                f"ERROR processing "
                f"{os.path.basename(csv_file)}"
            )

            print(
                error
            )


    if not results:

        print(
            "No usable validation runs."
        )

        return 1


    summary = pd.DataFrame(
        results
    )


    summary = summary.sort_values(
        [
            "payload_mass_kg",
            "file"
        ],
        na_position="last"
    )


    summary.to_csv(
        SUMMARY_PATH,
        index=False
    )


    print(
        "=============================================="
    )

    print(
        "Summary saved:"
    )

    print(
        SUMMARY_PATH
    )

    print(
        "=============================================="
    )

    print()

    print(
        summary.to_string(
            index=False
        )
    )

    print()

    return 0


if __name__ == "__main__":

    raise SystemExit(
        main()
    )