"""The control clips: CMU Graphics Lab Motion Capture Database (mocap.cs.cmu.edu), original ASF/AMC at 120 Hz.
Descriptions are CMU's own trial labels. `trim` = (first, last+1) frame at 120 Hz, applied only to long stand clips
(fixed before any metric was computed). Flat ground only: no stairs, chairs or props."""

CLIPS = [
    # walks (normal speed unless stated)
    {"id": "02_01", "kind": "walk", "desc": "walk"},
    {"id": "07_01", "kind": "walk", "desc": "walk"},
    {"id": "07_12", "kind": "walk", "desc": "brisk walk"},
    {"id": "08_01", "kind": "walk", "desc": "walk"},
    {"id": "08_04", "kind": "walk", "desc": "slow walk"},
    {"id": "16_15", "kind": "walk", "desc": "walk"},
    {"id": "16_21", "kind": "walk", "desc": "walk"},
    {"id": "35_01", "kind": "walk", "desc": "walk"},
    {"id": "35_02", "kind": "walk", "desc": "walk"},
    # walk with turn
    {"id": "16_17", "kind": "turn", "desc": "walk, 90-degree left turn"},
    {"id": "69_20", "kind": "turn", "desc": "walk forward 90 degree right turn"},
    # jumps
    {"id": "16_01", "kind": "jump", "desc": "jump"},
    {"id": "16_05", "kind": "jump", "desc": "forward jump"},
    {"id": "118_10", "kind": "jump", "desc": "Jump"},
    {"id": "91_39", "kind": "jump", "desc": "JumpForward"},
    # stand / idle
    {"id": "113_21", "kind": "stand", "desc": "Standing Still"},
    {"id": "140_06", "kind": "stand", "desc": "Idle", "trim": [0, 1200]},
    {"id": "140_07", "kind": "stand", "desc": "Idle"},
    # runs
    {"id": "16_35", "kind": "run", "desc": "run/jog"},
    {"id": "35_17", "kind": "run", "desc": "run/jog"},
]

BASE_URL = "http://mocap.cs.cmu.edu/subjects"
