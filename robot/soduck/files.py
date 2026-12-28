"""A small file that has to outlive a cut of the power, on the Duck's card or on the PC."""

import os
from pathlib import Path


def stored(path, text, sync=True):
    """Written whole and then put in its place: a full disk or a cut power leaves the file of before, or this one. sync: once this returns it is
    this one also after a hard cut, its folder's entry with it. That can take a card a second: not while the legs or the arm are on their way."""
    path = Path(path)
    draft = path.with_name(path.name + ".new")
    try:
        draft.write_text(text, encoding="utf-8")
        if sync:
            with open(draft, "r+b") as stream:
                os.fsync(stream.fileno())
        draft.replace(path)
    except OSError:
        try:
            draft.unlink()
        except OSError:
            pass
        raise
    if sync and hasattr(os, "O_DIRECTORY"):              # Windows has none, and keeps the entry itself
        folder = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(folder)
        finally:
            os.close(folder)
