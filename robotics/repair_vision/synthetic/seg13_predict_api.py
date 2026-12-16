"""Compatibility alias for the shared runtime inference implementation."""

import sys

from repair_vision.core import inference_engine

sys.modules[__name__] = inference_engine
