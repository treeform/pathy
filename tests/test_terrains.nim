import
  std/random,
  pathy/terrains

proc flatLayer(
    originX, originZ, width, depth: int, height = 0'i16
): TerrainLayer =
  ## Builds connected flat cells for focused terrain tests.
  result = TerrainLayer(
    originX: originX, originZ: originZ, width: width, depth: depth,
    tiles: newSeq[TerrainTile](width * depth)
  )
  for tile in result.tiles.mitems:
    tile = TerrainTile(
      tops: [height, height, height, height],
      flags: TileExists or TileConnectedEast or TileConnectedSouth
    )

proc cell(x, z: int, layer = 0): PathTile =
  ## Creates one layer-local path cell.
  PathTile(layer: int32(layer), x: int32(x), z: int32(z))

proc cost(space: TerrainSpace, tiles: seq[PathTile]): int64 =
  ## Independently totals the default cardinal terrain costs.
  for i in 1 ..< tiles.len:
    let
      a = tiles[i - 1]
      b = tiles[i]
      first = space.pathPoint(int(a.layer), int(a.x), int(a.z))
      last = space.pathPoint(int(b.layer), int(b.x), int(b.z))
    doAssert abs(first.x - last.x) + abs(first.z - last.z) ==
      PathUnitsPerTile
    doAssert space.lineClear(a, b)
    result += int64(PathUnitsPerTile) + abs(int64(first.y) - last.y)

var
  blocked: seq[bool]
  activeWidth: int

proc occupancy(layer, x, z: int): bool {.nimcall.} =
  ## Restricts the first floor with a mutable building occupancy mask.
  layer != 0 or not blocked[z * activeWidth + x]

proc negativeCost(layer, x, z: int): int32 {.nimcall.} =
  ## Supplies an invalid entry surcharge for API validation.
  -1

proc diagonalClearance(first, last: PathTile): bool {.nimcall.} =
  ## Models a narrow diagonal corridor between two corner obstacles.
  first.layer == last.layer and
    first.x == first.z and last.x == last.z

echo "Testing terrain cliffs and disconnected seams"
block:
  var layer = flatLayer(-3, -2, 4, 3)
  for z in 0 ..< layer.depth:
    layer.tiles[z * layer.width + 1].flags =
      layer.tiles[z * layer.width + 1].flags and not TileConnectedEast
  let space = newTerrainSpace([layer])
  for neighbours in [EdgeNeighbors, EightNeighbors]:
    let route = space.findTilePath(PathQuery(
      startX: 0, startZ: 1, finishX: 3, finishZ: 1,
      neighbors: neighbours
    ))
    doAssert not route.complete
    doAssert route.tiles.len == 0
  doAssert not space.lineClear(cell(0, 1), cell(3, 1))
  doAssert space.pathPoint(0, 0, 0).x == -80
  doAssert space.pathPoint(0, 0, 0).z == -48
  for z in 0 ..< layer.depth:
    layer.tiles[z * layer.width + 1].flags =
      layer.tiles[z * layer.width + 1].flags or TileConnectedEast
    for x in 2 ..< layer.width:
      layer.tiles[z * layer.width + x].tops = [16'i16, 16, 16, 16]
  space.update([layer])
  doAssert space.findTilePath(0, 0, 1, 0, 3, 1).len == 0

echo "Testing layers, ramps, smoothing, and water"
block:
  let
    lower = flatLayer(0, 0, 3, 3)
    upper = flatLayer(5, 0, 3, 3, 16)
  var ramp = flatLayer(3, 1, 2, 1)
  ramp.tiles[0].tops = [0'i16, 8, 0, 8]
  ramp.tiles[1].tops = [8'i16, 16, 8, 16]
  var water = flatLayer(0, 0, 8, 3)
  water.water = true
  let space = newTerrainSpace([lower, ramp, upper, water])
  let query = PathQuery(
    startLayer: 0, startX: 0, startZ: 1,
    finishLayer: 2, finishX: 2, finishZ: 1,
    acceleration: LandmarkSearch
  )
  let raw = space.findTilePath(query)
  doAssert raw.complete
  doAssert raw.tiles.len == 8
  doAssert space.lineClear(cell(0, 1), cell(2, 1, 2))
  doAssert not space.isWalkable(3, 0, 0)
  let smoothed = space.smoothPathTiles(raw.tiles)
  doAssert smoothed == @[
    cell(0, 1), cell(2, 1), cell(0, 0, 1),
    cell(1, 0, 1), cell(0, 1, 2), cell(2, 1, 2)
  ]
  for i in 1 ..< smoothed.len:
    doAssert space.lineClear(smoothed[i - 1], smoothed[i])
  doAssert space.pathPoint(1, 0, 0).y == 16
  var points: seq[PathPoint]
  discard space.fillPathPoints(query, points, smooth = true)
  doAssert points.len == smoothed.len
  doAssert points[^1].y == 64

echo "Testing overlapping floors do not turn into teleports"
block:
  let space = newTerrainSpace([
    flatLayer(0, 0, 5, 5), flatLayer(0, 0, 5, 5, 32)
  ])
  for acceleration in [DirectSearch, LandmarkSearch]:
    doAssert not space.findTilePath(PathQuery(
      startX: 0, startZ: 0, finishLayer: 1, finishX: 4, finishZ: 4,
      acceleration: acceleration
    )).complete
  doAssert not space.lineClear(cell(0, 0), cell(0, 0, 1))

echo "Testing diagonal smoothing with buildings and fractional origins"
block:
  let space = newTerrainSpace([flatLayer(0, 0, 5, 5)])
  activeWidth = 5
  blocked = newSeq[bool](25)
  blocked[1 * 5 + 1] = true
  var query = PathQuery(
    startX: 0, startZ: 0, finishX: 4, finishZ: 4,
    walkable: occupancy, acceleration: LandmarkSearch
  )
  let raw = space.findTilePath(query)
  doAssert raw.complete
  var pulled: seq[PathTile]
  space.fillSmoothPath(raw.tiles, (1'i64, 31'i64), 32, pulled, occupancy)
  doAssert pulled.len > 2
  doAssert not space.lineClear(cell(0, 0), cell(4, 4), occupancy)
  blocked[1 * 5 + 1] = false
  let open = space.findTilePath(query)
  space.fillSmoothPath(open.tiles, pulled, occupancy)
  doAssert pulled == @[cell(0, 0), cell(4, 4)]
  blocked[1] = true
  blocked[5] = true
  query.neighbors = EightNeighbors
  doAssert not space.findTilePath(query).complete
  doAssert not space.lineClear(cell(0, 0), cell(1, 1), occupancy)

echo "Testing precise corner obstacles still respect cliffs and breaks"
block:
  var layer = flatLayer(0, 0, 2, 2)
  layer.tiles[1].flags = layer.tiles[1].flags or TileImpassable
  layer.tiles[2].flags = layer.tiles[2].flags or TileImpassable
  let space = newTerrainSpace([layer])
  var query = PathQuery(
    finishX: 1, finishZ: 1, neighbors: EightNeighbors,
    cutCorners: true, clearance: diagonalClearance
  )
  let route = space.findTilePath(query)
  doAssert route.complete
  doAssert route.tiles == @[cell(0, 0), cell(1, 1)]
  doAssert space.smoothPathTiles(
    route.tiles, clearance = diagonalClearance
  ) == route.tiles
  activeWidth = 2
  blocked = @[false, true, false, false]
  doAssert space.smoothPathTiles(
    route.tiles, occupancy, diagonalClearance
  ).len == 0
  doAssert not space.lineClear(cell(0, 0), cell(1, 1))
  query.clearance = nil
  doAssert not space.findTilePath(query).complete
  query.clearance = diagonalClearance
  layer.tiles[0].flags = layer.tiles[0].flags and not TileConnectedEast
  space.update([layer])
  doAssert not space.findTilePath(query).complete
  doAssert space.smoothPathTiles(
    route.tiles, clearance = diagonalClearance
  ).len == 0
  layer.tiles[0].flags = layer.tiles[0].flags or TileConnectedEast
  layer.tiles[3].tops = [16'i16, 16, 16, 16]
  space.update([layer])
  doAssert not space.findTilePath(query).complete
  doAssert space.smoothPathTiles(
    route.tiles, clearance = diagonalClearance
  ).len == 0

echo "Testing landmarks preserve shortest costs through random breaks"
block:
  var random = initRand(6721)
  for trial in 0 ..< 8:
    var layer = flatLayer(0, 0, 18, 18)
    for tile in layer.tiles.mitems:
      if random.rand(9) == 0:
        tile.flags = tile.flags or TileImpassable
      if random.rand(11) == 0:
        tile.flags = tile.flags and not TileConnectedEast
      if random.rand(11) == 0:
        tile.flags = tile.flags and not TileConnectedSouth
    let space = newTerrainSpace([layer])
    activeWidth = 18
    blocked = newSeq[bool](18 * 18)
    space.prepareLandmarks()
    for sample in 0 ..< 80:
      var query = PathQuery(
        startX: random.rand(17), startZ: random.rand(17),
        finishX: random.rand(17), finishZ: random.rand(17),
        walkable: occupancy
      )
      let reference = space.findTilePath(query)
      query.acceleration = LandmarkSearch
      let accelerated = space.findTilePath(query)
      doAssert accelerated.complete == reference.complete
      doAssert space.cost(accelerated.tiles) == space.cost(reference.tiles)
      if sample mod 10 == 0:
        blocked[random.rand(blocked.high)] = true

echo "Testing invalid input and independent reusable buffers"
block:
  let
    first = newTerrainSpace([flatLayer(0, 0, 5, 5)])
    second = newTerrainSpace([flatLayer(0, 0, 3, 3)])
  var tiles: seq[PathTile]
  let query = PathQuery(finishX: 4, finishZ: 4)
  discard first.fillTilePath(query, tiles)
  let address = cast[pointer](addr tiles[0])
  for i in 0 ..< 100:
    discard second.findTilePath(0, 0, 0, 0, 2, 2)
    discard first.fillTilePath(query, tiles)
    doAssert cast[pointer](addr tiles[0]) == address
    doAssert tiles[^1] == cell(4, 4)
  doAssert first.findTilePath(PathQuery(startX: -1)).tiles.len == 0
  doAssert first.findTilePath(PathQuery(finishLayer: 1)).tiles.len == 0
  var raised = false
  try:
    discard first.findTilePath(PathQuery(finishX: 4, enterCost: negativeCost))
  except PathyError:
    raised = true
  doAssert raised
  raised = false
  try:
    discard newTerrainSpace([TerrainLayer(width: -1, depth: 3)])
  except PathyError:
    raised = true
  doAssert raised

echo "Testing budgeted routes retain safe progress"
block:
  let space = newTerrainSpace([flatLayer(0, 0, 8, 8)])
  for neighbors in PathNeighbors:
    for acceleration in PathAcceleration:
      var query = PathQuery(
        finishX: 7, finishZ: 7, neighbors: neighbors,
        acceleration: acceleration, maxExpansions: 2
      )
      doAssert not space.findTilePath(query).complete
      doAssert space.findTilePath(query).tiles.len == 0
      query.partial = true
      let route = space.findTilePath(query)
      doAssert not route.complete
      doAssert route.expansions == 2
      doAssert route.tiles.len > 1
      doAssert route.tiles[0] == cell(0, 0)
      for i in 1 ..< route.tiles.len:
        doAssert space.lineClear(route.tiles[i - 1], route.tiles[i])

echo "Testing large costs, malformed coordinates, and copied inputs"
block:
  var layer = flatLayer(0, 0, 3, 3)
  let space = newTerrainSpace([layer])
  layer.tiles[0].flags = TileImpassable
  doAssert space.isWalkable(0, 0, 0)
  let route = space.findTilePath(PathQuery(
    finishX: 2, finishZ: 2, neighbors: EightNeighbors,
    orthogonalCost: int32.high, diagonalCost: int32.high
  ))
  doAssert route.complete and route.tiles.len == 3
  doAssert not space.lineClear(cell(0, 0), cell(0, 0),
    (99'i64, 99'i64), (99'i64, 99'i64), 32)
  doAssert not space.lineClear(cell(-1, 0), cell(1, 1))
  var raised = false
  try:
    discard newTerrainSpace([flatLayer(int.high, 0, 1, 1)])
  except PathyError:
    raised = true
  doAssert raised

echo "Terrain tests passed"

echo "Testing flat path grids against callbacks"
block:
  let
    width = 17
    height = 14
    cells = width * height
  var
    layer = flatLayer(3, -4, width, height)
    passable = newSeq[uint8](cells)
    blockers, holders: seq[int32]
    tiles: seq[PathTile]
    rng = initRand(572)
  blockers.setLen(cells)
  holders.setLen(cells)
  activeWidth = width
  blocked.setLen(cells)
  for i in 0 ..< cells:
    layer.tiles[i].flags =
      if rand(rng, 16) == 0: TileExists
      else: TileExists or TileConnectedEast or TileConnectedSouth
  let space = newTerrainSpace([layer])
  proc extra(layer, x, z: int): int32 {.nimcall.} =
    let holder = holders[z * activeWidth + x]
    if holder != 0 and holder != 5: 256 else: 0
  for revision in 0 ..< 4:
    for i in 0 ..< cells:
      passable[i] = if rand(rng, 16) == 0: 0 else: 1
      blockers[i] = if rand(rng, 16) == 0: 2 else: 0
      holders[i] = if rand(rng, 10) == 0: rand(rng, 1 .. 8).int32 else: 0
      blocked[i] = passable[i] != 1 or blockers[i] != 0
    for ties in PathTieOrder:
      for cutCorners in [false, true]:
        for budget in [1, 13, 0]:
          var query = PathQuery(
            startX: rand(rng, 0 .. width - 1),
            startZ: rand(rng, 0 .. height - 1),
            finishX: rand(rng, 0 .. width - 1),
            finishZ: rand(rng, 0 .. height - 1),
            neighbors: EightNeighbors, partial: true,
            orthogonalCost: 128, diagonalCost: 181,
            maxExpansions: budget, tieOrder: ties, cutCorners: cutCorners)
          let direct = space.fillFlatTilePath(query, passable, blockers,
            holders, 5, 256, tiles)
          query.walkable = occupancy
          query.enterCost = extra
          let callbacks = space.findTilePath(query)
          doAssert direct.complete == callbacks.complete
          doAssert direct.expansions == callbacks.expansions
          doAssert tiles == callbacks.tiles
