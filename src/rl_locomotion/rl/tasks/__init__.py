"""Task registry shared by the command line and the training backends."""

from .diagnostic import DiagnosticEnv

GYM_TASKS = {"diagnostic": DiagnosticEnv}
RUNNERS = {**dict.fromkeys(GYM_TASKS, "sb3"), "getup": "rsl_rl"}
