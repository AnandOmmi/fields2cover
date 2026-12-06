# @anandommi/fields2cover

[![CI](https://github.com/AnandOmmi/fields2cover/actions/workflows/ci.yml/badge.svg)](https://github.com/AnandOmmi/fields2cover/actions/workflows/ci.yml)
[![npm](https://img.shields.io/npm/v/@anandommi/fields2cover)](https://www.npmjs.com/package/@anandommi/fields2cover)

Pure-JavaScript coverage path planner for robotic mowers, following the
[Fields2Cover](https://github.com/Fields2Cover/Fields2Cover) v2 pipeline.
No native build — runs anywhere Node runs, on plain GeoJSON `[lng, lat]` coordinates.

| stage | file | what it does |
|---|---|---|
| headland | `lib/headland.js` | constant-width headland around boundary and obstacles |
| decomposition | `lib/decomposition.js` | boustrophedon cells, so rows never straddle an obstacle |
| swaths | `lib/swaths.js` | parallel swaths along the reference line |
| headland laps | `lib/headlandLaps.js` | laps that mow the headland band itself |
| route order | `lib/routeOrder.js` | leapfrog row order per cell + greedy cell order |
| path planning | `lib/pathPlanner.js` | min-radius Dubins turns, transit around obstacles |

Differences from Fields2Cover: the swath angle comes from a user reference
line (no angle search), cells are ordered greedily instead of with OR-tools,
and every turn/transit is validated against the real drive area.

## Install

```sh
npm install @anandommi/fields2cover
```

## Usage

```js
const { computeF2cMowerPath } = require('@anandommi/fields2cover');

const out = computeF2cMowerPath({
  polygonCoords: [[0, 0], [0.0009, 0], [0.0009, 0.00054], [0, 0.00054], [0, 0]],
  referenceLineCoords: [[0, 0], [0.0009, 0]], // rows run parallel to this
  offsetDistance: 3,     // headland width, m
  spacing: 1,            // row spacing, m
  turningRadius: 2,      // minimum turning radius, m
  crissCross: false,     // add a second pass at 90°
  obstacleAvoid: true,
  obstaclePolygons: [],  // array of [lng, lat] rings
  joinStartAndEnd: false // close the path back to its start
});

if (out.status === 200) {
  console.log(out.result); // GeoJSON FeatureCollection with one LineString
} else {
  console.error(out.status, out.error);
}
```

`computeF2cMowerPath` never throws: it returns `{ status, result }` on success
or `{ status, error }` on failure. The lower-level
`planCoverage({ polygonCoords, obstacleRings, referenceLineCoords, headlandWidth, spacing, turningRadius, crissCross })`
returns raw coordinates and stats, and throws on bad input.

For large fields, run it inside a `worker_threads` worker so it does not block the event loop.

## Inputs

| input | required | unit | meaning |
|---|---|---|---|
| `polygonCoords` | yes | `[lng, lat]` ring | field boundary, closed (first point = last point), at least 4 positions |
| `referenceLineCoords` | yes | `[lng, lat]` × 2+ | rows are laid out parallel to this line; its two end points must differ |
| `offsetDistance` | yes | m, > 0 | headland width: the band along the boundary (and around obstacles) where every turn happens; it is also mowed with headland laps |
| `spacing` | yes | m, > 0 | distance between neighbouring rows (normally the mower's cutting width) |
| `turningRadius` | yes | m, > 0 | the vehicle's minimum turning radius |
| `obstacleAvoid` | no | boolean | plan rows and turns around `obstaclePolygons` |
| `obstaclePolygons` | no | `[lng, lat]` rings | trees, sheds, ponds; self-intersecting outlines are repaired |
| `crissCross` | no | boolean | add a second pass at 90° (grid pattern) |
| `joinStartAndEnd` | no | boolean | close the path back to its start point |

## Choosing values for full coverage

**Rule: `offsetDistance` ≥ `turningRadius` + 1.5 m.**

Every turn has to fit inside the headland. A turn needs about one turning radius
of space past the end of the row. The planner also keeps a 0.3 m gap from the
boundary and a 1.0 m gap from obstacles. If the headland is too narrow, those
turns do not fit and **the rows are left out of the path without any error or
warning**. The call still returns `status: 200`, but parts of the field are not
mowed. Slanted boundary edges need extra room, because the turn swings toward
the edge. The 1.5 m margin covers both.

| `turningRadius` | minimum `offsetDistance` |
|---|---|
| 1 m | 2.5 m |
| 1.5 m | 3 m |
| 2 m | 3.5 m |
| 3 m | 4.5 m |
| 4 m | 5.5 m |

Measured coverage with these values on a 2.3 ha test field (six sides, two
slanted edges, a round obstacle and a rectangular obstacle). Coverage is the
share of the field outside obstacles that the cutting width passes over:

| spacing | R = 1 m | R = 2 m | R = 3 m | R = 4 m |
|---|---|---|---|---|
| 0.5 m | 100 % | 99.75 % | 99.93 % | 99.87 % |
| 1 m | 99.78 % | 99.99 % | 99.93 % | 99.89 % |
| 1 m, grid pattern | 100 % | 100 % | 99.96 % | 99.95 % |
| 2 m | 99.57 % | 99.98 % | 99.97 % | 99.90 % |
| 3 m | 99.97 % | 100 % | 99.98 % | 99.91 % |

Spacing 1 m, `offsetDistance` 4 m and `turningRadius` 1.5 m gave 99.98–100 % in
every case tested: plain field, edited boundary, grid pattern and
`joinStartAndEnd`.

What happens when the headland is too narrow (spacing 1 m, same field, with obstacles):

| `offsetDistance` | `turningRadius` | coverage | rows left out | planning time |
|---|---|---|---|---|
| 2 m | 2 m | 31 % | 123 | 11 s |
| 3 m | 3 m | 35 % | 122 | 18 s |
| 3.5 m | 3 m | 81 % | 47 | 38 s |
| 3.5 m | 2 m | 99.99 % | 0 | 4 s |

Notes:

- The original Fields2Cover does not enforce a headland-vs-turning-radius rule
  either. Its tutorials use 3 × the robot width. A common rule of thumb is
  headland ≥ 2 × turning radius. This package pairs rows that are far apart
  instead of turning into the next row, so it needs less: about one radius plus
  the clearance.
- Even with these values, an obstacle that leaves a small pocket can sometimes
  leave 1 row out (the 99.6–99.8 % cells above). If that row matters, add 0.5 m
  to `offsetDistance`.
- Planning slows down sharply when the headland is too narrow, as in the table
  above. A long planning time is a sign to increase `offsetDistance`.
- Tracked in [#2](https://github.com/AnandOmmi/fields2cover/issues/2).

## Releasing

1. Bump `version` in `package.json` and add a `CHANGELOG.md` entry.
2. Commit, tag `vX.Y.Z`, push the tag.
3. The `Publish to npm` workflow tests and publishes (needs repo secret `NPM_TOKEN`).

Manual alternative: `npm login` then `npm publish` (runs tests first via `prepublishOnly`).

## License

BSD-3-Clause
