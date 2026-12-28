#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# ENGMODEL-OWNER-UNIT: FU-SIM-POLICY
"""Say how much sound each WAV file (PCM) holds: its frames and the peak of every channel.

    scripts/wav-level.py FILE.wav...

Exit status 1 when a file has no frames or only zeros: two such files are equal without
saying anything about the runs that wrote them.
"""

import sys
import wave


# TRLC-LINKS: REQ-SIM-020
def peaks(data, width, channels):
    """The largest magnitude of each channel, full scale = 1 (8-bit WAV is unsigned)."""
    top = [0] * channels
    zero = 128 if width == 1 else 0
    for i in range(0, len(data) - width + 1, width):
        raw = data[i : i + width]
        value = abs(int.from_bytes(raw, "little", signed=width > 1) - zero)
        channel = i // width % channels
        top[channel] = max(top[channel], value)
    return [t / (1 << (8 * width - 1)) for t in top]


# TRLC-LINKS: REQ-SIM-020
def has_sound(path):
    """Print the level of the file; whether it holds any sample that is not zero."""
    with wave.open(path) as w:
        frames, channels, width = w.getnframes(), w.getnchannels(), w.getsampwidth()
        level = peaks(w.readframes(frames), width, channels)
    print(f"{path}: {frames} frames, peak {' '.join(f'{p:.6f}' for p in level)}")
    return any(level)


if __name__ == "__main__":
    silent = [p for p in sys.argv[1:] if not has_sound(p)]
    for p in silent:
        print(f"NO SOUND {p}")
    sys.exit(bool(silent))
