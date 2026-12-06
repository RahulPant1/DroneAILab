"""🪙 The wallet and the 🏪 hangar shop: coins you earn by playing buy looks for the toy drone.

Coins come from:
  - open-world coins (+1 each; they come back when the world is loaded again, like coins in a game) and
    landmark stars (+10, paid once per landmark, ever);
  - every new ⭐ on the world map (+STAR_COINS), paid once.

Everything in the shop is a LOOK (paint, hat, trail, lights): nothing changes the physics, so the flying stays real.
Kept in data/wallet.json (gitignored); tests monkeypatch WALLET_FILE. The sim thread (coins) and the API threads
(buying) both write it, so every change happens under one lock.
"""

from __future__ import annotations

import json
import threading
from dataclasses import asdict, dataclass
from pathlib import Path
from backend.games.saves import SAVE_DIR

WALLET_FILE = SAVE_DIR / "wallet.json"
STAR_COINS = 10  # 🪙 for each new ⭐ on the world map


@dataclass(frozen=True)
class Item:
    id: str
    slot: str  # paint | hat | trail | lights
    icon: str
    title: str
    price: int  # 0 = everyone has it (the slot's default)
    tip: str = ""


SLOTS = ("paint", "hat", "trail", "lights")
SLOT_TITLES = {"paint": "🎨 Paint", "hat": "🎩 Hats", "trail": "🌈 Trails", "lights": "💡 Lights"}

ITEMS: tuple[Item, ...] = (
    Item("paint_classic", "paint", "⬜", "Classic white", 0),
    Item("paint_sky", "paint", "🟦", "Sky blue", 15),
    Item("paint_sunset", "paint", "🟧", "Sunset orange", 15),
    Item("paint_mint", "paint", "🟩", "Mint green", 15),
    Item("paint_berry", "paint", "🟪", "Berry purple", 25),
    Item("paint_gold", "paint", "🟨", "Shiny gold", 60, "For champions"),
    Item("hat_none", "hat", "➖", "No hat", 0),
    Item("hat_cap", "hat", "🧢", "Baseball cap", 20),
    Item("hat_party", "hat", "🥳", "Party hat", 30),
    Item("hat_propeller", "hat", "🌀", "Propeller beanie", 50, "A hat with its own little propeller"),
    Item("hat_wizard", "hat", "🧙", "Wizard hat", 70),
    Item("hat_crown", "hat", "👑", "Crown", 120, "The best pilots wear one"),
    Item("trail_none", "trail", "➖", "No trail", 0),
    Item("trail_smoke", "trail", "💨", "Smoke puffs", 30),
    Item("trail_sparkle", "trail", "✨", "Sparkles", 45),
    Item("trail_rainbow", "trail", "🌈", "Rainbow ribbon", 100),
    Item("lights_classic", "lights", "🚥", "Red left, green right", 0, "Like real aircraft"),
    Item("lights_neon", "lights", "🔵", "Neon glow underneath", 35),
    Item("lights_disco", "lights", "🪩", "Disco (all the colours)", 60),
)
BY_ID = {i.id: i for i in ITEMS}
DEFAULT_WEAR = {slot: next(i.id for i in ITEMS if i.slot == slot and i.price == 0) for slot in SLOTS}

_lock = threading.RLock()


def _blank() -> dict:
    return {"coins": 0, "owned": [], "wear": dict(DEFAULT_WEAR), "stars_paid": 0, "stars_found": [], "licences": []}


def load(path: Path | None = None) -> dict:
    """The wallet, cleaned up (unknown items dropped, missing keys filled in)."""
    path = path or WALLET_FILE
    w = _blank()
    try:
        d = json.loads(path.read_text())
    except (OSError, ValueError):
        return w
    try:
        w["coins"] = max(0, int(d.get("coins", 0)))
        w["owned"] = [i for i in d.get("owned", []) if i in BY_ID and BY_ID[i].price > 0]
        w["stars_paid"] = max(0, int(d.get("stars_paid", 0)))
        w["stars_found"] = [str(s) for s in d.get("stars_found", [])]
        w["licences"] = [str(s) for s in d.get("licences", [])]
        for slot, item in dict(d.get("wear", {})).items():
            if slot in SLOTS and item in BY_ID and BY_ID[item].slot == slot and (BY_ID[item].price == 0 or item in w["owned"]):
                w["wear"][slot] = item
    except (TypeError, ValueError, AttributeError):
        return _blank()
    return w


def _save(w: dict, path: Path | None = None) -> None:
    path = path or WALLET_FILE
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(w, indent=1))
    except OSError:
        pass  # can't save: the coins still count for this session's numbers


def collect(coin_id: str, value: int) -> int:
    """🪙 An open-world coin or ⭐ was flown through: add it. Returns the coins added (0 = a landmark star paid before)."""
    with _lock:
        w = load()
        if coin_id.startswith("star_"):
            if coin_id in w["stars_found"]:
                return 0
            w["stars_found"].append(coin_id)
        w["coins"] += int(value)
        _save(w)
        return int(value)


def pay_stars(total_stars: int) -> int:
    """New ⭐ on the world map since last time -> STAR_COINS each. Returns the coins added."""
    with _lock:
        w = load()
        new = int(total_stars) - w["stars_paid"]
        if new <= 0:
            return 0
        w["stars_paid"] = int(total_stars)
        w["coins"] += new * STAR_COINS
        _save(w)
        return new * STAR_COINS


def new_licences(earned: list[str]) -> list[str]:
    """🪪 Licences earned that haven't been celebrated yet (remembered, so each one is announced once)."""
    with _lock:
        w = load()
        new = [i for i in earned if i not in w["licences"]]
        if new:
            w["licences"] += new
            _save(w)
        return new


def coins() -> int:
    return load()["coins"]


def shop() -> dict:
    """Everything for the 🏪 hangar: the items by slot, which you own, what the drone wears, and your coins."""
    w = load()
    owned = set(w["owned"])
    return {
        "coins": w["coins"],
        "wear": w["wear"],
        "slots": [{"id": s, "title": SLOT_TITLES[s]} for s in SLOTS],
        "items": [asdict(i) | {"owned": i.price == 0 or i.id in owned, "worn": w["wear"][i.slot] == i.id} for i in ITEMS],
        "star_coins": STAR_COINS,
    }


def buy(item_id: str) -> dict:
    """Spend coins on an item and put it on. Raises ValueError (unknown, already yours, not enough coins)."""
    with _lock:
        item = BY_ID.get(item_id)
        if item is None:
            raise ValueError("There's no such thing in the shop.")
        w = load()
        if item.price == 0 or item.id in w["owned"]:
            raise ValueError(f"You already have the {item.title}.")
        if w["coins"] < item.price:
            raise ValueError(f"The {item.title} costs {item.price} 🪙: you have {w['coins']}. "
                             f"Collect coins in the 🌍 open world, or win ⭐ on the world map ({STAR_COINS} 🪙 each).")
        w["coins"] -= item.price
        w["owned"].append(item.id)
        w["wear"][item.slot] = item.id
        _save(w)
    return shop()


def wear(item_id: str) -> dict:
    """Put on something you own (or a free default). Raises ValueError otherwise."""
    with _lock:
        item = BY_ID.get(item_id)
        if item is None:
            raise ValueError("There's no such thing in the shop.")
        w = load()
        if item.price > 0 and item.id not in w["owned"]:
            raise ValueError(f"Buy the {item.title} first ({item.price} 🪙).")
        w["wear"][item.slot] = item.id
        _save(w)
    return shop()
