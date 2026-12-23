"""Lightweight BluePilot logger shim for the device (delegates to cloudlog)."""
from openpilot.common.swaglog import cloudlog


def debug(message: str, *args, console_output: bool = False) -> None:
  if console_output:
    print(message)
  cloudlog.debug(message)


def info(message: str, *args, console_output: bool = False) -> None:
  if console_output:
    print(message)
  cloudlog.info(message)


def warning(message: str, *args, console_output: bool = False) -> None:
  if console_output:
    print(message)
  cloudlog.warning(message)


def error(message: str, *args, console_output: bool = False) -> None:
  if console_output:
    print(message)
  cloudlog.error(message)


def critical(message: str, *args, console_output: bool = False) -> None:
  if console_output:
    print(message)
  cloudlog.error(f"CRITICAL: {message}")
