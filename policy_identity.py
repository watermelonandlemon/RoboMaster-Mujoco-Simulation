"""Configuration receipt for v4.4 augmented proportional navigation. No model files are read."""

from hashlib import sha256
import json

SCHEMA = "rm01-policy-identity-v1"
BUILD = "RM01-v4.4"


def fingerprint(value):
    content = json.dumps(
        value, sort_keys=True, allow_nan=False, ensure_ascii=False, separators=(",", ":")
    )
    return sha256(content.encode("utf-8")).hexdigest()


class LoadTrace:
    """Keep the common receipt fields for log readers, with explicit absence of a model."""

    def __init__(self, run_id, algorithm, cfg):
        self.run_id = run_id
        self.config_sha256 = fingerprint(cfg)
        self.status = "zero_control" if cfg is None else "not_applicable"
        self.events = 0

    def observe(self, audit):
        if audit["predict_called"] or audit["output_valid"]:
            raise ValueError("Classic controller cannot report a model prediction")
        self.events += 1

    def receipt(self):
        return {
            "schema": SCHEMA,
            "run_id": self.run_id,
            "config_sha256": self.config_sha256,
            "requested": None,
            "status": self.status,
            "load": None,
            "completed_ticks": self.events,
            "predict_calls": 0,
            "valid_outputs": 0,
            "first_predict_sequence": None,
            "last_predict_sequence": None,
        }
