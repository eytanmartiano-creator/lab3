#
#  ISC License
#
#  Copyright (c) 2025, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
#  Permission to use, copy, modify, and/or distribute this software for any
#  purpose with or without fee is hereby granted, provided that the above
#  copyright notice and this permission notice appear in all copies.
#
#  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
#  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
#  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
#  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
#  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
#  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
#  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
#

"""
Unit tests for Basilisk supportData fetching (Pooch + local fallback).
"""

import pytest
from pathlib import Path
from unittest.mock import patch

from Basilisk.utilities.supportData.dataFetcher import (
    DataFile,
    get_path,
    relpath,
    REGISTRY,
    select_base_url,
    DATA_VERSION,
)


@pytest.fixture
def fake_fetch(monkeypatch, tmp_path):
    """Patch POOCH.fetch to always return a small dummy file."""
    dummy = tmp_path / "dummy.dat"
    dummy.write_text("test")

    monkeypatch.setattr(
        "Basilisk.utilities.supportData.dataFetcher.POOCH.fetch",
        lambda key: str(dummy),
    )

    return dummy


def test_all_enum_entries_are_in_registry():
    """Every DataFile enum value must correspond to a key in REGISTRY."""
    missing = []

    for category in DataFile.__dict__.values():
        if isinstance(category, type) and hasattr(category, "__members__"):
            for enum_value in category:
                key = relpath(enum_value)
                if key not in REGISTRY:
                    missing.append(key)

    assert not missing, f"Registry missing entries: {missing}"


def test_get_path_uses_pooch_when_not_local(fake_fetch):
    """get_path() must return a Path backed by mocked Pooch."""
    path = get_path(DataFile.MagneticFieldData.WMM)

    assert isinstance(path, Path)
    assert path.exists(), "get_path() should return an existing dummy file"


def test_select_base_url_uses_tag_if_exists():
    """If the Git tag exists (HEAD=200), use the tag URL."""
    from Basilisk.utilities.supportData import dataFetcher

    dataFetcher.tag_exists.cache_clear()

    with patch("Basilisk.utilities.supportData.dataFetcher.requests.head") as mock:
        mock.return_value.status_code = 200

        url = select_base_url()

    assert DATA_VERSION != "v0.0.0"
    assert DATA_VERSION in url
    assert "develop" not in url


def test_select_base_url_falls_back_to_develop_if_missing():
    """If tag does not exist (HEAD!=200), fall back to /develop/."""
    from Basilisk.utilities.supportData import dataFetcher

    dataFetcher.tag_exists.cache_clear()

    with patch("Basilisk.utilities.supportData.dataFetcher.requests.head") as mock:
        mock.return_value.status_code = 404

        url = select_base_url()

    assert url.endswith("/develop/")


def test_select_base_url_zero_version_uses_develop():
    """Editable installs produce version 0.0.0 → always use develop."""
    with patch("Basilisk.utilities.supportData.dataFetcher.DATA_VERSION", "v0.0.0"):
        url = select_base_url()

    assert url.endswith("/develop/")
