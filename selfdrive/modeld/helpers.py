import os
import sys
from pathlib import Path

from openpilot.system.hardware import TICI

MODELS_DIR = Path(__file__).resolve().parent / 'models'


def modeld_pkl_path(chestnut: bool = False) -> Path:
  prefix = 'big_' if chestnut else ''
  return MODELS_DIR / f'{prefix}driving_tinygrad.pkl'


def default_tinygrad_device() -> str:
  if dev := os.environ.get('TINYGRAD_DEV'):
    return dev
  if TICI:
    return 'QCOM'
  return 'METAL' if sys.platform == 'darwin' else 'CPU:LLVM'


def load_oob(path: Path | str, chestnut: bool = False):
  from tinygrad import Context
  device = 'USB+AMD:LLVM' if chestnut else default_tinygrad_device()
  with Context(DEV=device):
    from tinygrad_repo.examples.openpilot.helpers import load_pickle
    return load_pickle(path, out_of_band=True)


def chestnut_compiled() -> bool:
  return False
