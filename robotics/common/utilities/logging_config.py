"""Logging configuration for the robotics modules.

Usage::

    from robotics.common.utilities.logging_config import get_logger
    log = get_logger("navigation")
    log.info("replanning")
"""
from __future__ import annotations

import logging

_FMT = "%(asctime)s %(levelname)-7s %(name)s: %(message)s"
_configured = False


def setup_logging(level=logging.INFO, log_file=None):
    """Configure the 'thunders' logger hierarchy once (idempotent)."""
    global _configured
    root = logging.getLogger("thunders")
    if _configured:
        root.setLevel(level)
        return root
    root.setLevel(level)
    handler = logging.StreamHandler()
    handler.setFormatter(logging.Formatter(_FMT))
    root.addHandler(handler)
    if log_file is not None:
        fh = logging.FileHandler(log_file)
        fh.setFormatter(logging.Formatter(_FMT))
        root.addHandler(fh)
    root.propagate = False
    _configured = True
    return root


def get_logger(name="core"):
    """Return a namespaced logger, configuring defaults on first use."""
    if not _configured:
        setup_logging()
    return logging.getLogger(f"thunders.{name}")
