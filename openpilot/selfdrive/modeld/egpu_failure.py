"""Classify an eGPU failure the way the egpucp branch does.

Three classes, and they are not interchangeable:

  transient         a live USB transport hiccup. Retrying is free and usually works: the card is
                    still there, only one transfer failed. Never blacklist the artifact for it.
  restart_required  the link error word is latched (`AMD failed with -7`) or the driver declared a
                    hang. A retry hits the same latched word and a register reset goes over the
                    same dead link, so the only thing that clears it is a new boot / power cycle.
                    Keep the artifact, do not retry this ignition, tell the driver.
  artifact          anything else: integrity, shape, non-finite output, unknown driver error. This
                    is the only class that may quarantine the model file.

Before this, `_EGPU_LINK_DEAD` and `_EGPU_STICKY_TIMEOUT = ('failed with -', ...)` matched on
substrings, so -1 (transfer error) and -7 (latched timeout) landed in the same bucket and every
`-7` burned an in-process retry that could not work: 2026-12-14 14:21:36 and 14:27:02 both failed
with -7, retried, failed again, and the card stayed unusable for the rest of each drive.
"""

import re

TRANSIENT = "transient"
RESTART_REQUIRED = "restart_required"
ARTIFACT = "artifact"

# Checked first: -7 must never fall through to the generic "failed with -" transient pattern.
_RESTART = (
  re.compile(r"AMD(?::\d+)? failed with -7\b"),
  re.compile(r"Device hang detected", re.IGNORECASE),
)

_TRANSIENT = (
  re.compile(r"AMD(?::\d+)? failed with -1\b"),
  re.compile(r"libusb_(?:control|bulk|interrupt)_transfer"),
  re.compile(r"libusb_(?:open|claim_interface|set_configuration)"),
  re.compile(r"bulk (?:IN|OUT) 0x[0-9a-f]+ failed", re.IGNORECASE),
  re.compile(r"no pcie\b", re.IGNORECASE),
  re.compile(r"pcie link not up", re.IGNORECASE),
  re.compile(r"read\(0xb450"),
  re.compile(r"No interface for AMD"),
  re.compile(r"Resource busy"),
  re.compile(r"Operation timed out"),
  re.compile(r"Input/Output Error", re.IGNORECASE),
  re.compile(r"No such device"),
  re.compile(r"Pipe error"),
  re.compile(r"System call interrupted"),
  re.compile(r"BL not ready"),
  re.compile(r"flush_tlb timeout"),
  re.compile(r"previous eGPU worker is still exiting"),
  # Our own synthetic raises in load_big_model._load(). They carry no driver text, so without
  # these they fell through to `artifact` and a link death was logged as a bad model file.
  re.compile(r"egpu link dead", re.IGNORECASE),
  re.compile(r"did not enumerate", re.IGNORECASE),
)


def _text(err) -> str:
  if err is None:
    return ""
  if isinstance(err, str):
    return err
  parts = [f"{type(err).__name__}: {err}"]
  # ExceptionGroup hides the useful leaf, so walk it. tinygrad raises one when KFD, native PCIe
  # and USB PCIe all fail together, and the leaf is what says which of them it was.
  pending, seen = [err], set()
  while pending:
    cur = pending.pop()
    if id(cur) in seen:
      continue
    seen.add(id(cur))
    for sub in getattr(cur, "exceptions", ()) or ():
      parts.append(f"{type(sub).__name__}: {sub}")
      pending.append(sub)
  return "\n".join(parts)


def classify(err) -> str:
  text = _text(err)
  if not text:
    return TRANSIENT
  if any(p.search(text) for p in _RESTART):
    return RESTART_REQUIRED
  if any(p.search(text) for p in _TRANSIENT):
    return TRANSIENT
  return ARTIFACT


def describe(err) -> str:
  """One line for the event log: class plus the leaf message, never a traceback."""
  text = _text(err).strip().splitlines()
  leaf = text[-1][:160] if text else "unknown"
  return f"{classify(err)}: {leaf}"
