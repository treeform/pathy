# Layered terrain paths

Import `pathy/terrains` for a grid whose height and edge connections matter.
Each `TerrainLayer` has its own dimensions and global tile origin. Overlapping
floors are separate nodes, so a bridge does not connect to the ground below it.

A `TerrainTile` stores four corner heights in eighths of a tile. Set
`TileExists` for a surface, `TileConnectedEast` and `TileConnectedSouth` for
connected seams, and `TileImpassable` for blocked terrain. Water and slopes over
55 degrees are not walkable. Neighbouring surfaces connect only when both
corners of the shared edge match. This also joins ramps between layers.

```nim
import pathy/terrains

var floor = TerrainLayer(
  originX: 0, originZ: 0, width: 12, depth: 12,
  tiles: newSeq[TerrainTile](12 * 12)
)
for tile in floor.tiles.mitems:
  tile.flags = TileExists or TileConnectedEast or TileConnectedSouth

let space = newTerrainSpace([floor])
var cells: seq[PathTile]
let result = space.fillTilePath(PathQuery(
  startX: 1, startZ: 1,
  finishX: 10, finishZ: 10,
  acceleration: LandmarkSearch
), cells)
var waypoints: seq[PathTile]
space.fillSmoothPath(cells, waypoints)
doAssert result.complete
```

`EdgeNeighbors` searches four connected edges and supports cross-layer ramps.
Its default cost is 32 plus the change in cell-center height, using exact
1/32-tile units. `EightNeighbors` searches one floor with cardinal and diagonal
costs. Its diagonal steps respect the same seams and cliffs.

`walkable` restricts terrain with current building occupancy. `enterCost` adds
nonnegative per-cell costs. `clearance` checks precise obstacles such as narrow
fences. Callbacks use `nimcall`, so they do not require allocating closures.
`maxExpansions` and `partial` support budgeted searches.

With `cutCorners` and `clearance`, the exact obstacle check decides whether
a diagonal fits between props in the neighbouring cells. Smoothing with a
clearance callback uses the same precise check instead of treating a narrow
prop as a solid tile. Heights, missing surfaces, water, and disconnected seams
still block both search edges and shortcuts. Pass a terrain-only `walkable`
filter when the clearance callback owns prop collision checks.

Smoothing checks the entire segment, requires both routes through an exact
corner, and preserves ramp entrances and exits. It uses the same `walkable`
filter as searching. The exact-origin overload accepts global integer
coordinates and their units per tile, so actors do not need to return to the
center of their starting tile.

`LandmarkSearch` precomputes eight terrain-distance fields on first use. These
provide admissible lower bounds even when live buildings restrict the map.
Changing building occupancy does not rebuild them. Searches prefer greater
progress when estimated total costs tie, so their equally short route may
differ from `DirectSearch`. Custom cardinal costs and eight-neighbour searches
use direct geometric estimates. Standard JPS+ is still available in `pathy`
for uniform grids; this module does not apply its pruning to weighted ramps.

Use `update` after changing terrain heights, seams, or dimensions. It discards
landmarks and reconstructs the topology. A space owns its heap, stamped search
arrays, and point/smoothing scratch. `fillTilePath`, `fillPathPoints`, and
`fillSmoothPath` reuse output capacities. Supply separate input and output
buffers to smoothing. Use one space per concurrent search worker.
