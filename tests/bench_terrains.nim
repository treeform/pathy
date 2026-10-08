import
  std/random,
  benchy,
  pathy/terrains

const
  Size = 116
  Queries = 512

var
  rng = initRand(2026)
  layer = TerrainLayer(
    width: Size, depth: Size, tiles: newSeq[TerrainTile](Size * Size)
  )
  queries: array[Queries, PathQuery]
  tiles: seq[PathTile]
for z in 0 ..< Size:
  for x in 0 ..< Size:
    layer.tiles[z * Size + x].flags =
      TileExists or TileConnectedEast or TileConnectedSouth
    if x mod 12 != 0 and z mod 12 != 0 and rng.rand(5) == 0:
      layer.tiles[z * Size + x].flags =
        layer.tiles[z * Size + x].flags or TileImpassable
var space = newTerrainSpace([layer])
for query in queries.mitems:
  query = PathQuery(
    startX: rng.rand(Size div 12 - 1) * 12,
    startZ: rng.rand(Size div 12 - 1) * 12,
    finishX: rng.rand(Size div 12 - 1) * 12,
    finishZ: rng.rand(Size div 12 - 1) * 12
  )
timeIt "prepare layered terrain landmarks", 5:
  space.prepareLandmarks()
for acceleration in PathAcceleration:
  for query in queries.mitems:
    query.acceleration = acceleration
  for query in queries:
    doAssert space.fillTilePath(query, tiles).complete
  timeIt "search layered terrain " & $acceleration, 20:
    for query in queries:
      doAssert space.fillTilePath(query, tiles).complete
