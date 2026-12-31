"""Unit tests for VisualCircuit backend synthesis."""

import sys
import types
import zipfile
from pathlib import Path

# Allow importing synthesis.py without initializing Django's full project settings.
BACKEND_DIR = Path(__file__).resolve().parents[1]
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

if "django" not in sys.modules:
    django_mod = types.ModuleType("django")
    contrib_mod = types.ModuleType("django.contrib")
    staticfiles_mod = types.ModuleType("django.contrib.staticfiles")
    storage_mod = types.ModuleType("django.contrib.staticfiles.storage")
    storage_mod.staticfiles_storage = None
    utils_mod = types.ModuleType("django.contrib.staticfiles.utils")
    utils_mod.get_files = lambda *args, **kwargs: []
    sys.modules["django"] = django_mod
    sys.modules["django.contrib"] = contrib_mod
    sys.modules["django.contrib.staticfiles"] = staticfiles_mod
    sys.modules["django.contrib.staticfiles.storage"] = storage_mod
    sys.modules["django.contrib.staticfiles.utils"] = utils_mod

from synthesis.file_utils import InMemoryZip
from synthesis.synthesis import get_number_or_default, syntheize_modules


def test_in_memory_zip_writes_central_directory():
    archive = InMemoryZip()
    archive.append("hello.txt", "world")
    buf = archive.get_zip()

    with zipfile.ZipFile(buf, "r") as zf:
        assert zf.namelist() == ["hello.txt"]
        assert zf.read("hello.txt") == b"world"


def test_get_number_or_default_handles_none_and_invalid():
    assert get_number_or_default(None, 30) == 30
    assert get_number_or_default("invalid", 30) == 30
    assert get_number_or_default("15", 30) == 15.0


def test_syntheize_modules_collects_multi_alias_and_skips_relative_imports():
    data = {
        "dependencies": {
            "dep-1": {
                "package": {"name": "CustomBlock", "version": "1.0.0"},
                "design": {
                    "graph": {
                        "blocks": [
                            {
                                "id": "b1",
                                "type": "basic.code",
                                "data": {
                                    "code": (
                                        "import os, numpy as np, cv2\n"
                                        "from .local_helper import helper\n"
                                        "from yaml import safe_load\n"
                                    ),
                                    "frequency": None,
                                },
                            }
                        ],
                        "wires": [],
                    }
                },
            }
        },
        "design": {
            "graph": {
                "blocks": [
                    {
                        "id": "b2",
                        "type": "basic.code",
                        "data": {"code": "import scipy\n", "frequency": "20"},
                    }
                ],
                "wires": [],
            }
        },
    }

    archive, _optional_files, deps = syntheize_modules(data, InMemoryZip())
    assert deps == {"numpy", "opencv-python", "pyyaml", "scipy"}
    assert "local_helper" not in deps
    assert "os" not in deps

    buf = archive.get_zip()
    with zipfile.ZipFile(buf, "r") as zf:
        assert "modules/CustomBlock1001.py" in zf.namelist()
        assert "modules/Code_1.py" in zf.namelist()
