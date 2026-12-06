"""Shared test setup."""

import pytest

from backend.games import wallet


@pytest.fixture(autouse=True)
def _wallet_in_tmp(tmp_path, monkeypatch):
    """🪙 No test touches the real data/wallet.json (the live sim pays coins for stars and collected coins)."""
    path = tmp_path / "wallet.json"
    monkeypatch.setattr(wallet, "WALLET_FILE", path)
    return path
