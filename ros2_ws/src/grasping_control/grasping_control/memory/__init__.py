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
Experience memory foundation (04C): records of past grasp trials.

An *experience* is what the application knew about one finished trial:
its declared and measured context, the parameters it used, what it
observed, what it changed, how its commands ended and what its own
outcome classification concluded, with the provenance of every value.
It is built from the application's trial record only; evaluator
measurements and simulator ground truth are never part of it.

This package stores, filters and retrieves experiences. It does **not**
make or influence grasp decisions: no controller reads it, retrieval
returns past experiences with explanations and never a recommendation,
and experiences never cross from one gripper to another.

Modules: ``context`` (C25), ``evidence`` (C26), ``experience`` (C24),
``conversion`` (C27), ``store`` (C28, C33), ``sqlite_store`` (C29-C31),
``similarity`` (C34-C36), ``recording`` (C37).
"""
