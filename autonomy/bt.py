"""Minimal reactive behavior tree.

Only what TERN's Mission Autonomy needs: Sequence, Fallback, Condition and Action
nodes, plus Guard (a named Condition -> Action pair). Trees are *reactive*: every
tick re-evaluates from the root, so a higher-priority branch preempts a lower one
as soon as its condition becomes true. That reactivity is the reason a behavior
tree was chosen over a state machine (trade study TS-1 in sar-uas-mbse).
"""
from __future__ import annotations

from enum import Enum
from typing import Any, Callable

Blackboard = Any


class Status(Enum):
    SUCCESS = "SUCCESS"
    FAILURE = "FAILURE"
    RUNNING = "RUNNING"


class Node:
    def __init__(self, name: str):
        self.name = name

    def tick(self, bb: Blackboard) -> Status:  # pragma: no cover - abstract
        raise NotImplementedError

    def children(self) -> list["Node"]:
        return []

    def describe(self, indent: int = 0) -> str:
        lines = ["  " * indent + f"{type(self).__name__}({self.name})"]
        for c in self.children():
            lines.append(c.describe(indent + 1))
        return "\n".join(lines)


class Condition(Node):
    def __init__(self, name: str, fn: Callable[[Blackboard], bool]):
        super().__init__(name)
        self.fn = fn

    def tick(self, bb):
        return Status.SUCCESS if self.fn(bb) else Status.FAILURE


class Action(Node):
    def __init__(self, name: str, fn: Callable[[Blackboard], Status]):
        super().__init__(name)
        self.fn = fn

    def tick(self, bb):
        return self.fn(bb)


class Sequence(Node):
    """Ticks children in order; stops at the first that does not succeed."""

    def __init__(self, name: str, children: list[Node]):
        super().__init__(name)
        self._children = children

    def children(self):
        return self._children

    def tick(self, bb):
        for c in self._children:
            s = c.tick(bb)
            if s is not Status.SUCCESS:
                return s
        return Status.SUCCESS


class Fallback(Node):
    """Priority selector: ticks children in order; returns the first that does not fail.

    ``active`` names the child that ran on the last tick, which is how the
    executive knows which behavior currently owns the aircraft.
    """

    def __init__(self, name: str, children: list[Node]):
        super().__init__(name)
        self._children = children
        self.active: str | None = None

    def children(self):
        return self._children

    def tick(self, bb):
        for c in self._children:
            s = c.tick(bb)
            if s is not Status.FAILURE:
                self.active = c.name
                return s
        self.active = None
        return Status.FAILURE


class Guard(Sequence):
    """A behavior: run ``action`` only while ``condition`` holds."""

    def __init__(self, name: str, condition: Callable[[Blackboard], bool], action: Callable[[Blackboard], Status]):
        super().__init__(name, [Condition(f"{name}?", condition), Action(f"{name}!", action)])
