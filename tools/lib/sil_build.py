"""Names and build locations shared by the simulator, CLI and verification tools."""
from enum import Enum
from pathlib import Path

_BUILD = Path(__file__).resolve().parents[2] / "build"


class ControllerMode(Enum):
    STANDARD = "standard"
    DAMPED = "damped"
    PARITY = "parity"

    @property
    def parity(self):
        return self is ControllerMode.PARITY

    @property
    def damped(self):
        return self is ControllerMode.DAMPED

    def directory(self, *, arm=False):
        stem = "sil_arm" if arm else "sil"
        suffix = "" if self is ControllerMode.STANDARD else "_" + self.value
        return _BUILD / (stem + suffix)

    @property
    def library(self):
        return self.directory() / "libwhole_body_sil.so"

    @property
    def image(self):
        return self.directory(arm=True) / "g474re_sil.elf"
