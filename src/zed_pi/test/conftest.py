"""
Run from src/zed_pi:  python3 -m pytest test
test_people.py and test_messages.py need nothing extra; test_stereo.py needs
numpy and OpenCV (skipped without them). Nothing here needs the ZED or MediaPipe.
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE = os.path.dirname(HERE)
REPO = os.path.normpath(os.path.join(PACKAGE, '..', '..'))

for path in (PACKAGE,
             os.path.join(REPO, 'docs', 'jetson-deployment', 'Scripts'),    # Ethan's follow_sender.py: test_legacy_match.py only
             os.path.join(REPO, 'src', 'ros2', 'lucia_web')):               # the page's JetsonFeed
    if path not in sys.path:
        sys.path.insert(0, path)
