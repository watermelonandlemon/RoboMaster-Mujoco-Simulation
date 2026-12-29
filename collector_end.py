"""One-way end marker for the recorder. No controller or transport state."""
import json


def _unique(pairs):
    out = {}
    for key, value in pairs:
        if key in out:
            raise ValueError(f"duplicate shutdown field {key}")
        out[key] = value
    return out


class CollectorEnd:
    def __init__(self, path):
        self.path = path
        self.processed = None
        self.wanted = None
        self.deadline = None
        self.scenario = None

    def consumed(self, frame_id, scenario):
        # An IMU reset or scenario change can clear the duplicate filter at any time.
        self.processed = (frame_id, scenario)

    def poll(self, clock):
        if self.wanted is None:
            if not self.path.is_file():
                return None
            marker = json.loads(self.path.read_text(encoding="utf-8"), object_pairs_hook=_unique)
            if not isinstance(marker, dict):
                raise ValueError("shutdown marker must be an object")
            code, final = marker.get("simulator_return_code"), marker.get("final_frame_id")
            if type(code) is not int or code != 0:
                raise RuntimeError("collector shutdown requested after simulator failure or invalid exit code")
            if type(final) is not int or final < 0:
                raise ValueError("collector shutdown marker missing or invalid final_frame_id")
            if "status" in marker and marker["status"] != "simulator_complete":
                raise ValueError("invalid collector shutdown status")
            if "scenario_id" in marker:
                self.scenario = marker["scenario_id"]
                if not isinstance(self.scenario, str) or not self.scenario.strip():
                    raise ValueError("invalid collector shutdown scenario_id")
            self.wanted = final
            # Leaves room for log closure before the collector's 15 second outer timeout.
            self.deadline = clock() + 10.0
        if self.processed is not None:
            frame, scenario = self.processed
            if type(frame) is not int or frame > self.wanted:
                raise RuntimeError(f"expected final frame {self.wanted}, observed {frame!r}")
            if frame == self.wanted:
                if self.scenario is not None and scenario != self.scenario:
                    raise RuntimeError("final frame scenario_id differs from shutdown marker")
                return frame
        if clock() >= self.deadline:
            raise TimeoutError(f"shutdown marker received but final frame {self.wanted} missing")
        return None
