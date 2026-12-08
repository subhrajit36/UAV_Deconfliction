"""Allows ``python -m uav_deconfliction``."""

import sys

from .cli import main

sys.exit(main())
