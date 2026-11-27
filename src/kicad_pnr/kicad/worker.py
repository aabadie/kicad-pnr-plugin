"""Runs a pcbnew step in a child process (design 6.4).

pcbnew leaks memory and can crash when the interpreter exits, so every step that loads a board runs in a spawned
child: the child sends its result back through a queue and ends with os._exit(0), skipping the teardown. A crash or a
timeout of the child becomes a KicadStepError in the parent, never a hang.
"""
import multiprocessing
import os
import queue
import time
import traceback
from collections.abc import Callable
from typing import Any, TypeVar

T = TypeVar("T")


class KicadStepError(RuntimeError):
    """A pcbnew step failed, crashed or timed out in its child process."""


def _child(out: Any, func: Callable[..., Any], args: tuple[object, ...]) -> None:
    try:
        out.put(("ok", func(*args)))
    except BaseException:
        out.put(("err", traceback.format_exc()))
    finally:
        out.close()
        out.join_thread()
        os._exit(0)


def run_in_kicad(func: Callable[..., T], *args: object, timeout_s: float = 900.0) -> T:
    """Calls func(*args) in a spawned child process and returns its result. func must be a module-level function and
    its arguments and result picklable. Raises KicadStepError with the child's traceback on failure."""
    ctx = multiprocessing.get_context("spawn")
    out = ctx.Queue()
    proc = ctx.Process(target=_child, args=(out, func, args), daemon=True)
    proc.start()
    name = getattr(func, "__qualname__", repr(func))
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            status, payload = out.get(timeout=0.5)
            break
        except queue.Empty:
            if not proc.is_alive():
                try:
                    status, payload = out.get(timeout=1.0)
                    break
                except queue.Empty:
                    raise KicadStepError(f"{name}: the KiCad child exited with code {proc.exitcode} "
                                         f"without a result") from None
            if time.monotonic() > deadline:
                proc.kill()
                proc.join()
                raise KicadStepError(f"{name}: no result within {timeout_s:.0f} s, the KiCad child was killed")
    proc.join(timeout=30)
    if proc.is_alive():
        proc.kill()
        proc.join()
    if status == "err":
        raise KicadStepError(f"{name} failed in the KiCad child:\n{payload}")
    return payload
