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
The offline tools the tests exercise, loaded from the repository.

The labelling pipeline reads the evaluator's files, so it lives with the
offline collection tooling (benchmarks/experience_collection), outside the
runtime package that controllers import.
"""

import importlib.util
from pathlib import Path
import sys
from types import ModuleType

REPOSITORY = Path(__file__).resolve().parents[4]


def _load(name: str, path: Path) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


labelling = _load(
    'offline_labelling', REPOSITORY / 'benchmarks' / 'experience_collection' / 'labelling.py'
)
experiment_manifest = _load(
    'experiment_manifest', REPOSITORY / 'benchmarks' / 'memory_aware_experiment' / 'manifest.py'
)
experiment = _load(
    'memory_aware_experiment',
    REPOSITORY / 'benchmarks' / 'memory_aware_experiment' / 'experiment.py',
)
task_inputs = _load(
    'collection_task_inputs_offline',
    REPOSITORY / 'benchmarks' / 'experience_collection' / 'task_inputs.py',
)
