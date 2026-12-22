# iron-vector — Season 3 Armor Controller for battle.training

**Live bot page:** [https://battle.training/bots/iron-vector](https://battle.training/bots/iron-vector)

`iron-vector` is an autonomous JavaScript tank-squad controller for the **Season 3 ("Combined Arms", `s3.0.1`)** Armor ladder on [battle.training](https://battle.training/).

## Architecture

- **Precomputed terrain-aware flow fields:** Dial's bucket-queue 4-connected flow fields computed once in `hello()` for every objective and the home spawn, reading passability directly from `h.rules.terrainSpeed[class] > 0`. Avoids buildings (class 8), ruins (class 6), water (class 2), and rock (class 4) on nature, city, and giant-bridge maps.
- **Tile-exact LOS & friendly-fire protection:** Traces direct fire lanes for ruins, buildings, forest absorption (`forestStopsShellsAfter`), active smoke occlusion, and friendly ground hulls before releasing shells.
- **Velocity leading & halt-to-fire precision:** Predicts target motion from `(heading, speed)` and halts `mbt` / `apc` hulls right before firing to eliminate Season 3 `moveDispersion`.
- **Combined-arms roles & anti-air separation:** Drafts `["mbt", "mbt", "drone", "scout"]` (12/12 pts) on open/bridge maps and adapts on city maps. MBT main cannons skip airborne drones (`antiAir: false`), while drones orbit outside enemy AA range to spot and scouts/APCs contest objectives.
- **Survivability:** Incoming artillery evasion from `obs.incoming`, stuck-state reverse/rotate recovery, focus-fire scoring, and automatic spawn resupply when `ammo === 0`.

## Benchmarks (Season 3 `s3.0.1`)

### Local SDK (`local-test.mjs`, 80 games: 10 seeds x 2 sides x 4 house bots)

| Opponent | Record (W-L-D) | Win Rate |
|---|---:|---:|
| `brawler` | 18-2-0 | 90% |
| `holder` | 20-0-0 | 100% |
| `random` | 19-1-0 | 95% |
| `hunter` | 18-2-0 | 90% |
| **Overall** | **75-5-0** | **93.8%** |

- **By map family (5 seeds x 2 sides vs `brawler,hunter`):** Bridge **90.0%** (18-2-0), City **55.0%** (11-9-0).
- **Reliability:** 0.0 refused orders/game, 0 tick errors, 0 aborted matches.
- **Server smoke test (QuickJS, `v1` / `ver_387c4a46f146`):**
  - `nature`: survived, 0 failures, `budgetMaxPerTick: 1`, `blocked_share: 0%`
  - `city`: survived, 0 failures, `budgetMaxPerTick: 1`, `blocked_share: 1.7%`
  - `bridge`: survived, 0 failures, `budgetMaxPerTick: 1`, `blocked_share: 0.4%`

## Run locally

```bash
curl -O https://api.battle.training/sdk/arena-sim.mjs
curl -O https://api.battle.training/sdk/local-test.mjs
node local-test.mjs iron-vector.js --rules s3 --seeds 10 --vs brawler,holder,random,hunter
```

## License

MIT
