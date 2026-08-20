#!/usr/bin/env python3

import os
import glob
import pandas as pd
import matplotlib.pyplot as plt


LOG_DIR = os.path.expanduser("~/kkr_ros2_ws/validation_logs")
PLOT_DIR = os.path.join(LOG_DIR, "plots")

os.makedirs(PLOT_DIR, exist_ok=True)


# ---------------------------------------------------------
# Find CSV files
# ---------------------------------------------------------

csv_files = sorted(
    glob.glob(os.path.join(LOG_DIR, "validation_*.csv"))
)

if not csv_files:
    print("No validation CSV files found.")
    exit(1)


print("\nValidation files found:")

for file in csv_files:
    print(" -", os.path.basename(file))


# ---------------------------------------------------------
# Plot every validation run
# ---------------------------------------------------------

for csv_file in csv_files:

    filename = os.path.basename(csv_file)
    run_name = os.path.splitext(filename)[0]

    print(f"\nProcessing: {filename}")

    df = pd.read_csv(csv_file)

    # Remove invalid payload measurements
    valid_df = df[df["payload_valid"] == True]

    # =====================================================
    # 1. Payload Force
    # =====================================================

    plt.figure()

    plt.plot(
        df["time"],
        df["payload_force"]
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Payload Force (N)")
    plt.title(f"Payload Force - {run_name}")
    plt.grid(True)

    plt.tight_layout()

    plt.savefig(
        os.path.join(
            PLOT_DIR,
            f"{run_name}_payload_force.png"
        )
    )

    plt.close()


    # =====================================================
    # 2. Payload Mass
    # =====================================================

    plt.figure()

    plt.plot(
        df["time"],
        df["payload_mass"]
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Payload Mass (kg)")
    plt.title(f"Payload Mass - {run_name}")
    plt.grid(True)

    plt.tight_layout()

    plt.savefig(
        os.path.join(
            PLOT_DIR,
            f"{run_name}_payload_mass.png"
        )
    )

    plt.close()


    # =====================================================
    # 3. Total Robot Mass
    # =====================================================

    plt.figure()

    plt.plot(
        df["time"],
        df["total_mass"]
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Total Mass (kg)")
    plt.title(f"Total Robot Mass - {run_name}")
    plt.grid(True)

    plt.tight_layout()

    plt.savefig(
        os.path.join(
            PLOT_DIR,
            f"{run_name}_total_mass.png"
        )
    )

    plt.close()


    # =====================================================
    # 4. Commanded vs Actual Velocity
    # =====================================================

    plt.figure()

    plt.plot(
        df["time"],
        df["cmd_velocity"],
        label="Commanded Velocity"
    )

    plt.plot(
        df["time"],
        df["velocity"],
        label="Actual Velocity"
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Velocity (m/s)")
    plt.title(f"Commanded vs Actual Velocity - {run_name}")

    plt.legend()
    plt.grid(True)

    plt.tight_layout()

    plt.savefig(
        os.path.join(
            PLOT_DIR,
            f"{run_name}_velocity.png"
        )
    )

    plt.close()


    # =====================================================
    # 5. Acceleration
    # =====================================================

    plt.figure()

    plt.plot(
        df["time"],
        df["acceleration"]
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Acceleration (m/s²)")
    plt.title(f"Acceleration - {run_name}")
    plt.grid(True)

    plt.tight_layout()

    plt.savefig(
        os.path.join(
            PLOT_DIR,
            f"{run_name}_acceleration.png"
        )
    )

    plt.close()


    # =====================================================
    # 6. Yaw Rate
    # =====================================================

    plt.figure()

    plt.plot(
        df["time"],
        df["yaw_rate"]
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Yaw Rate (rad/s)")
    plt.title(f"Yaw Rate - {run_name}")
    plt.grid(True)

    plt.tight_layout()

    plt.savefig(
        os.path.join(
            PLOT_DIR,
            f"{run_name}_yaw_rate.png"
        )
    )

    plt.close()


    # =====================================================
    # 7. Commanded Angular Velocity
    # =====================================================

    plt.figure()

    plt.plot(
        df["time"],
        df["cmd_angular"]
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Angular Velocity (rad/s)")
    plt.title(f"Commanded Angular Velocity - {run_name}")
    plt.grid(True)

    plt.tight_layout()

    plt.savefig(
        os.path.join(
            PLOT_DIR,
            f"{run_name}_angular.png"
        )
    )

    plt.close()


print("\n========================================")
print("Plot generation completed.")
print("Plots saved to:")
print(PLOT_DIR)
print("========================================\n")
