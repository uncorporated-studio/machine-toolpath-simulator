"""Simple local CSV telemetry; records metadata and timing, never passwords."""
import csv
import datetime
import pathlib
import threading

FIELDS = [
    'wall_utc','event','elapsed_s','event_ms','interval_ms','sim_elapsed_s',
    'machine_lag_s','submitted_ahead_s','unsent_samples','samples_generated',
    'commands_submitted','http_requests','batching_enabled','last_batch_size','sim_progress_mm','submitted_progress_mm','machine_progress_mm',
    'machine_x','machine_y','machine_z','machine_status','speed_factor',
    'sample_hz','sim_speed_mm_s','feed_mm_min','note','playback_factor','source_time_s',
    'bridge_mode','movement_submissions','requested_speed_mm_s','top_speed_mm_s',
    'resample_tolerance_mm','first_frame','source_frames','planned_points','lookahead_s',
]

class RunLog:
    def __init__(self, directory):
        directory = pathlib.Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
        self.path = directory / f'run_{stamp}.csv'
        self._file = self.path.open('w', newline='', encoding='utf-8')
        self._writer = csv.DictWriter(self._file, fieldnames=FIELDS)
        self._writer.writeheader()
        self._file.flush()
        self.lock = threading.Lock()

    def add(self, data):
        with self.lock:
            if self._file.closed:
                return
            row = {k: data.get(k, '') for k in FIELDS}
            row['wall_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='milliseconds')
            self._writer.writerow(row)
            self._file.flush()  # Preserve evidence if Python exits or the user E-stops.

    def close(self):
        with self.lock:
            if not self._file.closed:
                self._file.flush()
                self._file.close()

    def __del__(self):
        try:
            self.close()
        except (AttributeError, OSError):
            pass
