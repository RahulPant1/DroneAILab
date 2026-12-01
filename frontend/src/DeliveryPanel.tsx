// 📦 The delivery game's panel: the job on offer with its pre-flight check (Accept / Decline), then the job in
// progress (where to go, the parcel, holding still over the pad), the score and the rules.

import { sim, type DeliveryStatus } from './sim';

const CHECK_ICON = { pass: '✅', warn: '⚠️', fail: '⛔' };

export default function DeliveryPanel({ d }: { d: DeliveryStatus }) {
  const o = d.offer, j = d.job, t = d.target;
  return (
    <div className="nav-quest delivery">
      <div className="nav-quest-title">📦 Deliveries · score <b>{d.score}</b> <span className="muted small">({d.delivered} delivered · best {d.best})</span></div>
      {o && (
        <>
          <div className="small">
            <b>Job {o.number}:</b> {o.weight_kg.toFixed(2)} kg from <b>{o.pickup.name}</b> to <b>{o.dropoff.name}</b>
            <br /><span className="muted">{o.route_m} m round trip · {o.reward} points</span>
          </div>
          <div className="delivery-checks">
            {d.checks.map((c) => (
              <div key={c.id} className={`delivery-check ${c.status}`} title={c.detail}>
                {CHECK_ICON[c.status]} {c.label}
                {c.status !== 'pass' && <div className="muted small">{c.detail}</div>}
              </div>
            ))}
          </div>
          <div className="row">
            <button className="play-small nav-fly-me" onClick={() => sim.send('delivery', { action: 'accept' })}>✅ Accept</button>
            <button className="play-small" onClick={() => sim.send('delivery', { action: 'decline' })}>✋ Decline</button>
          </div>
        </>
      )}
      {j && t && (
        <>
          <div className="small">
            {d.phase === 'to_dropoff'
              ? <>📦 Carrying <b>{j.weight_kg.toFixed(2)} kg</b> to <b>{t.name}</b></>
              : <>Pick up the parcel at <b>{t.name}</b></>}
            <br /><span className="muted">Come down under 2 m over the glowing pad and hold still for 2 s.</span>
          </div>
          {d.hold > 0 && <div className="delivery-hold"><div style={{ width: `${d.hold * 100}%` }} /></div>}
          <div className="row">
            <button className="play-small nav-fly-me" onClick={() => sim.send('travel', { x_m: t.x_m, y_m: t.y_m, label: t.name })}
              title="The autopilot flies there by the rules: round village centres, high over houses, down at the pad.">🚁 Fly me there</button>
            {(d.zone_entries > 0 || d.house_passes > 0) && (
              <span className="muted small">⛔ {d.zone_entries} no-fly · 🏠 {d.house_passes} low over a house</span>
            )}
          </div>
        </>
      )}
      {d.zone && <div className="delivery-warn">⛔ You're over the centre of {d.zone}: get out!</div>}
      <div className="row small">
        <button className="link" onClick={() => sim.send('delivery', { action: 'quit' })}>Stop deliveries</button>
        <span className="muted">🔋 Land on the depot pad (home) for a fresh battery.</span>
      </div>
    </div>
  );
}
