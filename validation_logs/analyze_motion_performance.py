#!/usr/bin/env python3
"""Evaluate velocity tracking and stopping distance from validation CSV logs.

No third-party package is required. The script supports the original logger
format and the enhanced format that includes ``reference_velocity``. Results
are written as a per-run summary and a per-stop-event report.
"""

from __future__ import annotations

import argparse
import csv
import glob
import math
from pathlib import Path
from statistics import fmean, median


VELOCITY_THRESHOLD = 0.02       # m/s; stationary below this speed
COMMAND_THRESHOLD = 0.02        # m/s; a motion command above this value
STOP_SETTLE_TIME = 0.50         # s; low speed must persist this long


def _number(row: dict[str, str], key: str, default: float = math.nan) -> float:
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def read_log(path: Path) -> list[dict[str, float | bool]]:
    required = {'time', 'velocity', 'cmd_velocity', 'odom_x', 'odom_y'}
    with path.open(newline='') as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            raise ValueError('CSV has no header.')
        missing = required - set(reader.fieldnames)
        if missing:
            raise ValueError(f'Missing columns: {sorted(missing)}')
        rows = []
        for raw in reader:
            row = {key: _number(raw, key) for key in required | {'acceleration', 'payload_mass', 'total_mass'}}
            if any(not math.isfinite(row[key]) for key in required):
                continue
            row['payload_valid'] = raw.get('payload_valid', '').strip().lower() == 'true'
            reference = _number(raw, 'reference_velocity', row['cmd_velocity'])
            row['reference_velocity'] = row['cmd_velocity'] if not math.isfinite(reference) else reference
            rows.append(row)
    rows.sort(key=lambda row: float(row['time']))
    # A stable order plus no duplicate timestamps makes integration unambiguous.
    unique = {float(row['time']): row for row in rows}
    rows = [unique[time] for time in sorted(unique)]
    if len(rows) < 2:
        raise ValueError('At least two valid samples are required.')
    if any(float(right['time']) <= float(left['time']) for left, right in zip(rows, rows[1:])):
        raise ValueError('Time values must be strictly increasing.')

    path_distance = 0.0
    for index, row in enumerate(rows):
        row['sample_dt_s'] = float(row['time']) - float(rows[index - 1]['time']) if index else float(rows[1]['time']) - float(row['time'])
        if index:
            previous = rows[index - 1]
            path_distance += math.hypot(float(row['odom_x']) - float(previous['odom_x']), float(row['odom_y']) - float(previous['odom_y']))
        row['path_distance_m'] = path_distance
    return rows


def weighted_error(rows: list[dict[str, float | bool]], command_key: str) -> tuple[float, float, float]:
    errors = [float(row[command_key]) - float(row['velocity']) for row in rows]
    weights = [max(0.0, float(row['sample_dt_s'])) for row in rows]
    total = sum(weights) or float(len(rows))
    if not sum(weights):
        weights = [1.0] * len(rows)
    mae = sum(weight * abs(error) for weight, error in zip(weights, errors)) / total
    rmse = math.sqrt(sum(weight * error * error for weight, error in zip(weights, errors)) / total)
    return mae, rmse, max(map(abs, errors))


def settling_index(rows: list[dict[str, float | bool]], start: int) -> int | None:
    for candidate in range(start, len(rows)):
        if abs(float(rows[candidate]['velocity'])) > VELOCITY_THRESHOLD:
            continue
        target_time = float(rows[candidate]['time']) + STOP_SETTLE_TIME
        index = candidate
        while index < len(rows) and float(rows[index]['time']) < target_time:
            if abs(float(rows[index]['velocity'])) > VELOCITY_THRESHOLD:
                break
            index += 1
        if index < len(rows) and abs(float(rows[index]['velocity'])) <= VELOCITY_THRESHOLD:
            return candidate
    return None


def stop_events(rows: list[dict[str, float | bool]], filename: str) -> list[dict[str, object]]:
    """Measure every moving-reference to zero-reference stop request."""
    events = []
    was_moving = abs(float(rows[0]['reference_velocity'])) > COMMAND_THRESHOLD
    for index in range(1, len(rows)):
        moving = abs(float(rows[index]['reference_velocity'])) > COMMAND_THRESHOLD
        if was_moving and not moving:
            settled = settling_index(rows, index)
            event = {
                'file': filename,
                'stop_event': len(events) + 1,
                'stop_request_time_s': float(rows[index]['time']),
                'initial_speed_mps': abs(float(rows[index]['velocity'])),
                'settled': settled is not None,
                'settle_time_s': math.nan,
                'stopping_distance_m': math.nan,
            }
            if settled is not None:
                event['settle_time_s'] = float(rows[settled]['time']) - float(rows[index]['time'])
                event['stopping_distance_m'] = float(rows[settled]['path_distance_m']) - float(rows[index]['path_distance_m'])
            events.append(event)
        was_moving = moving
    return events


def _payload_median(rows: list[dict[str, float | bool]], key: str) -> float:
    values = [float(row[key]) for row in rows if bool(row['payload_valid']) and math.isfinite(float(row[key]))]
    return float(median(values)) if values else math.nan


def compute_metrics(path: str | Path) -> tuple[dict[str, object], list[dict[str, object]], list[dict[str, float | bool]]]:
    file_path = Path(path)
    rows = read_log(file_path)
    mae, rmse, max_error = weighted_error(rows, 'cmd_velocity')
    ref_mae, ref_rmse, _ = weighted_error(rows, 'reference_velocity')
    tracking_errors = [
        abs(float(row['cmd_velocity']) - float(row['velocity'])) / abs(float(row['cmd_velocity']))
        for row in rows if abs(float(row['cmd_velocity'])) > COMMAND_THRESHOLD
    ]
    events = stop_events(rows, file_path.name)
    settled = [event for event in events if bool(event['settled'])]
    distances = [float(event['stopping_distance_m']) for event in settled]
    times = [float(event['settle_time_s']) for event in settled]
    accelerations = [float(row['acceleration']) for row in rows if math.isfinite(float(row['acceleration']))]
    summary = {
        'file': file_path.name,
        'payload_mass_kg': _payload_median(rows, 'payload_mass'),
        'total_mass_kg': _payload_median(rows, 'total_mass'),
        'duration_s': float(rows[-1]['time']) - float(rows[0]['time']),
        'travelled_distance_m': float(rows[-1]['path_distance_m']),
        'max_velocity_mps': max(abs(float(row['velocity'])) for row in rows),
        'max_acceleration_mps2': max(accelerations) if accelerations else math.nan,
        'min_acceleration_mps2': min(accelerations) if accelerations else math.nan,
        'applied_velocity_mae_mps': mae,
        'applied_velocity_rmse_mps': rmse,
        'max_applied_velocity_error_mps': max_error,
        'applied_tracking_accuracy_percent': (1.0 - fmean(min(1.0, value) for value in tracking_errors)) * 100.0 if tracking_errors else math.nan,
        'reference_velocity_mae_mps': ref_mae,
        'reference_velocity_rmse_mps': ref_rmse,
        'stop_events_detected': len(events),
        'stop_events_settled': len(settled),
        'mean_stopping_distance_m': fmean(distances) if distances else math.nan,
        'max_stopping_distance_m': max(distances) if distances else math.nan,
        'mean_stopping_time_s': fmean(times) if times else math.nan,
        'max_stopping_time_s': max(times) if times else math.nan,
    }
    return summary, events, rows


def make_plots(logs: list[tuple[str, list[dict[str, float | bool]]]], output_dir: Path) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print('Plots skipped: matplotlib is not installed.')
        return
    output_dir.mkdir(parents=True, exist_ok=True)
    for name, rows in logs:
        time = [float(row['time']) for row in rows]
        fig, axes = plt.subplots(2, 1, sharex=True, figsize=(10, 6), constrained_layout=True)
        axes[0].plot(time, [float(row['reference_velocity']) for row in rows], '--', label='reference velocity')
        axes[0].plot(time, [float(row['cmd_velocity']) for row in rows], label='applied command')
        axes[0].plot(time, [float(row['velocity']) for row in rows], label='measured velocity')
        axes[0].set(title=name, ylabel='velocity (m/s)')
        axes[0].grid(True, alpha=0.3)
        axes[0].legend()
        axes[1].plot(time, [float(row['cmd_velocity']) - float(row['velocity']) for row in rows])
        axes[1].set(xlabel='time (s)', ylabel='applied tracking error (m/s)')
        axes[1].grid(True, alpha=0.3)
        fig.savefig(output_dir / f'{Path(name).stem}_tracking.png', dpi=150)
        plt.close(fig)


def write_csv(path: Path, rows: list[dict[str, object]], fields: list[str]) -> None:
    with path.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='*', help='CSV logs; defaults to validation_*.csv beside this script')
    parser.add_argument('--output-dir', default=None, help='Directory for reports and plots')
    parser.add_argument('--no-plots', action='store_true', help='Do not create PNG plots')
    args = parser.parse_args()
    base = Path(__file__).resolve().parent
    files = [Path(item) for item in args.logs] if args.logs else [Path(item) for item in sorted(glob.glob(str(base / 'validation_*.csv')))]
    files = [item for item in files if item.name != 'validation_summary.csv']
    if not files:
        print('No validation CSV files found.')
        return 1
    summaries, events, logs = [], [], []
    for file in files:
        try:
            summary, run_events, rows = compute_metrics(file)
            summaries.append(summary)
            events.extend(run_events)
            logs.append((file.name, rows))
            print(f"{file.name}: RMSE={summary['applied_velocity_rmse_mps']:.4f} m/s, max stop={summary['max_stopping_distance_m']:.4f} m, settled={summary['stop_events_settled']}/{summary['stop_events_detected']}")
        except (OSError, ValueError) as error:
            print(f'ERROR processing {file.name}: {error}')
    if not summaries:
        return 1
    output_dir = Path(args.output_dir) if args.output_dir else base / 'evaluation_results'
    output_dir.mkdir(parents=True, exist_ok=True)
    summary_fields = list(summaries[0])
    summaries.sort(key=lambda item: (math.inf if not math.isfinite(float(item['payload_mass_kg'])) else float(item['payload_mass_kg']), str(item['file'])))
    write_csv(output_dir / 'validation_summary.csv', summaries, summary_fields)
    write_csv(output_dir / 'stop_events.csv', events, ['file', 'stop_event', 'stop_request_time_s', 'initial_speed_mps', 'settled', 'settle_time_s', 'stopping_distance_m'])
    if not args.no_plots:
        make_plots(logs, output_dir / 'plots')
    print(f'Reports saved to: {output_dir}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
