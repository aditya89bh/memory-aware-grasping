# Copyright 2026 Aditya Bhatia
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""
Record the development trials once (or load them from a cache).

    python benchmarks/adaptive_sensing/record.py --cache /tmp/adaptive_sensing_series.json.gz

The recording is deterministic; the cache only saves time. The analyses
(velocity.py, contact.py, slip.py, retention.py) read it.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import gzip
import json
from pathlib import Path

from grasping_simulation.experimental_scenarios import load_scenarios, V2_FILE
import series as recording

REPOSITORY = Path(__file__).resolve().parents[2]
DEFAULT_CACHE = Path('/tmp/adaptive_sensing_series.json.gz')


def load_or_record(cache: Path, refresh: bool = False) -> list[recording.Series]:
    """Return every recorded trial, recording them if the cache is missing."""
    if cache.exists() and not refresh:
        with gzip.open(cache, 'rt', encoding='utf-8') as stream:
            return [recording.Series.from_json(json.loads(line)) for line in stream]
    scenarios = load_scenarios(V2_FILE)
    records = recording.record_all(scenarios, tuple(scenarios.grippers))
    cache.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(cache, 'wt', encoding='utf-8') as stream:
        for record in records:
            stream.write(json.dumps(record.to_json()) + '\n')
    return records


def check_classifications(records: Sequence[recording.Series], reference: Path) -> list[str]:
    """Return the trials whose criterion v2 class differs from ``reference`` (headless_v2)."""
    expected = {}
    with reference.open(encoding='utf-8') as stream:
        for line in stream:
            data = json.loads(line)
            expected[data['trial_id']] = data['classification']
    return [
        record.trial_id
        for record in records
        if record.kind == 'scenario' and expected.get(record.trial_id) != record.classification
    ]


def main(argv: Sequence[str] | None = None) -> int:
    """Record (or refresh) the cache and check the classifications."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--cache', type=Path, default=DEFAULT_CACHE)
    parser.add_argument('--refresh', action='store_true')
    args = parser.parse_args(argv)
    records = load_or_record(args.cache, args.refresh)
    reference = REPOSITORY / 'results/ros_retention/v2_development_validation/headless_v2.jsonl'
    differing = check_classifications(records, reference)
    print(f'{len(records)} trials; classifications differing from headless_v2: {differing}')
    return 1 if differing else 0


if __name__ == '__main__':
    raise SystemExit(main())
