// 🗺 The world map (in the 🎬 Scenes picker) and 🏪 the hangar shop (a panel on the left), for 🎮 Play.
// The map: worlds in order, each level a round button with its stars; stars open the next world.
// The hangar: spend 🪙 on looks for the toy drone (try them on first: the drone in the 3D view changes).

import { useEffect, useState } from 'react';
import { playApi, setPreview, setShowroom, useLooks, type Licence, type MapData, type MapLevel, type ShopData, type ShopItem, type Slot } from './looks';
import { sim } from './sim';

const starRow = (n: number) => (
  <span className="wmap-starrow" aria-label={`${n} of 3 stars`}>
    {[0, 1, 2].map((k) => <span key={k} className={k < n ? 'got' : ''}>★</span>)}
  </span>
);

export function startLevel(lv: MapLevel): void {
  const { cmd, ...args } = lv.start;
  sim.send(cmd, args);
}

/** The worlds, left to right, joined by a dotted path. The first level without a star pulses: "play me next". */
export function WorldMap({ disabled, onPlay }: { disabled: boolean; onPlay: () => void }) {
  const [map, setMap] = useState<MapData | null>(null);
  const [error, setError] = useState('');
  const [hover, setHover] = useState<MapLevel | null>(null);
  const [cards, setCards] = useState(false); // 🪪 the licence cards
  useEffect(() => { playApi.map().then(setMap).catch((e) => setError(String(e.message ?? e))); }, []);
  if (!map) return <p className="muted small">{error || 'Loading the map…'}</p>;
  const next = map.worlds.filter((w) => w.open).flatMap((w) => w.levels).find((lv) => lv.stars === 0 && !lv.locked);
  const info = hover ?? next;
  return (
    <div className="wmap">
      <div className="wmap-worlds">
        {map.worlds.map((w) => (
          <div key={w.id} className={`wmap-world ${w.open ? '' : 'locked'} ${w.stars === w.max ? 'complete' : ''}`}>
            <div className="wmap-world-head">
              <span className="wmap-num">World {w.number}</span>
              <b>{w.icon} {w.title}</b>
              <span className="wmap-count">★ {w.stars}/{w.max}</span>
            </div>
            {w.open ? (
              <div className="wmap-levels">
                {w.levels.map((lv, i) => (
                  <button key={lv.id} className={`wmap-level ${lv.stars === 3 ? 'gold' : ''} ${lv === next ? 'next' : ''}`}
                    disabled={disabled || lv.locked} title={`${lv.title}: ${lv.best}. ${lv.how}`}
                    onMouseEnter={() => setHover(lv)} onMouseLeave={() => setHover(null)} onFocus={() => setHover(lv)}
                    onClick={() => { startLevel(lv); onPlay(); }}>
                    <span className="wmap-level-icon">{lv.locked ? '🔒' : lv.icon}</span>
                    <span className="wmap-level-n">{w.number}-{i + 1}</span>
                    {starRow(lv.stars)}
                  </button>
                ))}
              </div>
            ) : (
              <div className="wmap-lock">🔒<span>Needs <b>{w.need} ★</b></span><span className="muted">you have {map.stars}</span></div>
            )}
          </div>
        ))}
      </div>
      <div className="wmap-info">
        {info ? (
          <>
            <b>{info === next && !hover ? '▶ Next: ' : ''}{info.icon} {info.title}</b> · {info.best}
            <span className="muted"> · {info.how}</span>
          </>
        ) : <b>🏆 Every level has a star! Now go for ★★★ everywhere.</b>}
      </div>
      <div className="wmap-foot">
        <span className="wmap-licences" title="Pilot licences: every level of their worlds with a ★">
          {map.licences.map((l) => (
            <button key={l.id} className={`play-small lic-chip ${l.earned ? 'earned' : ''}`} onClick={() => setCards(true)}>
              {l.earned ? l.icon : '🪪'} {l.title} <span className="muted">{l.levels}/{l.of}</span>
            </button>
          ))}
        </span>
        <span>★ <b>{map.stars}</b> of {map.max}</span>
        {map.next_world && <span className="muted">· World {map.next_world.number} opens at {map.next_world.need} ★</span>}
        <span className="muted">· every new ★ = {map.star_coins} 🪙</span>
      </div>
      {cards && <LicenceCards licences={map.licences} onClose={() => setCards(false)} />}
    </div>
  );
}

const NAME_KEY = 'dronelab.pilotName'; // only in this browser: never sent to the server

/** 🪪 The four licences as cards: earned ones are shiny and carry your name (print them!). */
export function LicenceCards({ licences, onClose }: { licences: Licence[]; onClose: () => void }) {
  const [name, setName] = useState(() => localStorage.getItem(NAME_KEY) ?? '');
  return (
    <div className="play-modal" onClick={onClose}>
      <div className="lic-modal" onClick={(e) => e.stopPropagation()}>
        <div className="hangar-head">
          <b>🪪 Pilot licences</b>
          <input className="lic-name" placeholder="Your pilot name" value={name} maxLength={24}
            onChange={(e) => { setName(e.target.value); localStorage.setItem(NAME_KEY, e.target.value); }} />
          <button className="play-small" onClick={onClose}>✕</button>
        </div>
        <div className="lic-grid">
          {licences.map((l) => (
            <div key={l.id} className={`lic-card ${l.earned ? 'earned' : ''}`}>
              <div className="lic-top"><span className="lic-icon">{l.earned ? l.icon : '🔒'}</span>
                <span><span className="wmap-num">DroneLab licence</span><b>{l.title}</b></span></div>
              {l.earned && name && <div className="lic-holder">Holder: <b>{name}</b></div>}
              <p className="small">{l.blurb}</p>
              <div className="path-bar"><span style={{ width: `${(100 * l.levels) / l.of}%` }} /></div>
              <p className="small muted">{l.levels} of {l.of} levels with a ★ · {l.worlds.join(' + ')}</p>
              <p className="small lic-grownup" title="In 🔧 Engineer mode → 🧭 Learn">
                🧭 Grown-ups: stage {l.stage.number} · {l.stage.icon} {l.stage.title}
              </p>
            </div>
          ))}
        </div>
      </div>
    </div>
  );
}

/** 🏪 The hangar: looks for the toy drone. Click to try one on; buy it with 🪙; wear anything you own. */
export function Hangar({ onClose }: { onClose: () => void }) {
  const [shop, setShop] = useState<ShopData | null>(null);
  const [slot, setSlot] = useState<Slot>('hat');
  const [picked, setPicked] = useState<ShopItem | null>(null);
  const [msg, setMsg] = useState('');
  const worn = useLooks();
  useEffect(() => { playApi.shop().then(setShop).catch((e) => setMsg(String(e.message ?? e))); }, []);
  useEffect(() => {
    setShowroom(true); // 🎥 look at the drone from the front while shopping
    return () => { setPreview({}); setShowroom(false); }; // closing takes off anything only being tried on
  }, []);
  if (!shop) return <div className="card hangar"><p className="muted small">{msg || 'Opening the hangar…'}</p></div>;
  const items = shop.items.filter((i) => i.slot === slot);
  const pick = (i: ShopItem) => { setPicked(i); setMsg(''); setPreview(i.owned ? {} : { [i.slot]: i.id }); if (i.owned) wear(i); };
  const done = (s: ShopData, text: string) => { setShop(s); setPicked(s.items.find((x) => x.id === picked?.id) ?? null); setPreview({}); setMsg(text); };
  const wear = (i: ShopItem) => playApi.wear(i.id).then((s) => done(s, `${i.icon} Wearing the ${i.title}.`)).catch((e) => setMsg(e.message));
  const buy = (i: ShopItem) => playApi.buy(i.id).then((s) => done(s, `🎉 The ${i.title} is yours!`)).catch((e) => setMsg(e.message));
  const short = picked && !picked.owned ? picked.price - shop.coins : 0;
  return (
    <div className="card hangar">
      <div className="hangar-head">
        <b>🏪 Hangar</b>
        <span className="hangar-coins">🪙 {shop.coins}</span>
        <button className="play-small" onClick={onClose} title="Close">✕</button>
      </div>
      <div className="hangar-tabs">
        {shop.slots.map((s) => (
          <button key={s.id} className={`play-small ${slot === s.id ? 'on' : ''}`} onClick={() => { setSlot(s.id); setPicked(null); setPreview({}); }}>{s.title}</button>
        ))}
      </div>
      <div className="hangar-items">
        {items.map((i) => (
          <button key={i.id} className={`hangar-item ${picked?.id === i.id ? 'picked' : ''} ${worn[i.slot] === i.id ? 'worn' : ''}`}
            title={i.tip || i.title} onClick={() => pick(i)}>
            <span className="hangar-icon">{i.icon}</span>
            <span className="hangar-title">{i.title}</span>
            <span className="hangar-price">{i.worn ? '✔ wearing' : i.owned ? 'yours' : `🪙 ${i.price}`}</span>
          </button>
        ))}
      </div>
      {picked && !picked.owned && (
        <div className="hangar-buy">
          <span>Trying on: <b>{picked.icon} {picked.title}</b></span>
          <button className="primary" disabled={short > 0} onClick={() => buy(picked)}>
            {short > 0 ? `Need ${short} more 🪙` : `Buy for ${picked.price} 🪙`}
          </button>
        </div>
      )}
      {msg && <p className="hangar-msg">{msg}</p>}
      <p className="muted small hangar-earn">
        Earn 🪙: coins in the 🌍 open world (+1), a landmark's ⭐ (+10, once each), every new ★ on the 🗺 world map
        (+{shop.star_coins}). Looks only: the drone flies exactly the same.
      </p>
    </div>
  );
}
