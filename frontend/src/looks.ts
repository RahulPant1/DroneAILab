// 🗺 The Play world map and 🏪 the hangar shop: data from the server (/api/play/...), and what the toy drone wears.
// "Try it on" previews a look before you buy it (only in this browser, until you close the shop).

import { useEffect, useState } from 'react';

export type Slot = 'paint' | 'hat' | 'trail' | 'lights';
export type Wear = Record<Slot, string>;
export const DEFAULT_WEAR: Wear = { paint: 'paint_classic', hat: 'hat_none', trail: 'trail_none', lights: 'lights_classic' };

/** Body colours (the drone's box), by item id. */
export const PAINT: Record<string, { color: string; metal?: number }> = {
  paint_classic: { color: '#d8dee9' },
  paint_sky: { color: '#4cc9f0' },
  paint_sunset: { color: '#f4845f' },
  paint_mint: { color: '#7bed9f' },
  paint_berry: { color: '#b5179e' },
  paint_gold: { color: '#ffc43d', metal: 0.7 },
};

export interface ShopItem { id: string; slot: Slot; icon: string; title: string; price: number; tip: string; owned: boolean; worn: boolean }
export interface ShopData { coins: number; wear: Wear; slots: { id: Slot; title: string }[]; items: ShopItem[]; star_coins: number }

export interface MapLevel { id: string; icon: string; title: string; start: { cmd: string } & Record<string, unknown>; stars: number; how: string; best: string; locked: boolean }
export interface MapWorld { id: string; number: number; icon: string; title: string; need: number; open: boolean; stars: number; max: number; levels: MapLevel[] }
export interface Licence {
  id: string; icon: string; title: string; blurb: string; earned: boolean; levels: number; of: number; worlds: string[];
  stage: { id: string; number: number; icon: string; title: string };
}
export interface MapData { licences: Licence[]; worlds: MapWorld[]; stars: number; max: number; next_world: { title: string; need: number; number: number } | null; coins: number; star_coins: number }

async function call<T>(url: string, body?: unknown): Promise<T> {
  const r = await fetch(url, body === undefined ? undefined : { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
  const d = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error((d as { detail?: string }).detail ?? `HTTP ${r.status}`);
  return d as T;
}

export const playApi = {
  map: () => call<MapData>('/api/play/map'),
  shop: () => call<ShopData>('/api/play/shop').then((s) => { setWear(s.wear); return s; }),
  buy: (item: string) => call<ShopData>('/api/play/shop/buy', { item }).then((s) => { setWear(s.wear); return s; }),
  wear: (item: string) => call<ShopData>('/api/play/shop/wear', { item }).then((s) => { setWear(s.wear); return s; }),
};

// ---- what the drone wears (+ a preview while trying things on) ----
let wear: Wear = DEFAULT_WEAR;
let preview: Partial<Wear> = {};
let loaded = false;
const listeners = new Set<() => void>();
const changed = () => listeners.forEach((f) => f());

export function setWear(w: Wear): void { wear = { ...DEFAULT_WEAR, ...w }; changed(); }
export function setPreview(p: Partial<Wear>): void { preview = p; changed(); }

/** The looks to draw: what it wears, with anything being tried on instead. Loads the wallet once. */
export function useLooks(): Wear {
  const [, tick] = useState(0);
  useEffect(() => {
    const f = () => tick((n) => n + 1);
    listeners.add(f);
    if (!loaded) { loaded = true; playApi.shop().catch(() => { loaded = false; }); }
    return () => { listeners.delete(f); };
  }, []);
  return { ...wear, ...preview };
}

// ---- 🏪 showroom camera: while the hangar is open, the 3D view looks at the drone's face from close by ----
export const showroom = { on: false, version: 0 };
export function setShowroom(on: boolean): void { showroom.on = on; showroom.version++; }
