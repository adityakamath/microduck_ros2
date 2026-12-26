import subprocess
import sys

import pytest


def test_gstreamer_loads_in_a_fresh_interpreter():
    """A fresh process has no GStreamer library loaded yet, as when the bridge starts."""
    pytest.importorskip('gi')
    code = 'from microduck_bridge_node.webrtc import load_gstreamer; load_gstreamer()'
    result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr[-2000:]
