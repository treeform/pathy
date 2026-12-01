## Integer pathfinding over layered quad grids, cliffs, ramps, and blockers.

# Copyright (c) 2026 Softmax.
# Distributed under the MIT license.

import ../pathy

export PathyError

const
  PathUnitsPerTile* = 32'i32
  HeightUnitsPerTile* = 8'i32
  TileExists* = 1'u32
  TileConnectedEast* = 2'u32
  TileConnectedSouth* = 4'u32
  TileImpassable* = 8'u32
  MaximumSlopeTangentSquaredNumerator = 2_039_606'i64
  MaximumSlopeTangentSquaredDenominator = 1_000_000'i64
  EightOffsets = [
    (0, -1), (1, -1), (1, 0), (1, 1),
    (0, 1), (-1, 1), (-1, 0), (-1, -1)
  ]
    ## Clockwise from north, matching the eight-neighbour scan games use
    ## for movement so equal-cost ties break the same way.

type
  TerrainTile* = object
    ## Corner heights use eighths of a tile, ordered NW, NE, SW, SE.
    tops*: array[4, int16]
    flags*: uint32

  TerrainLayer* = object
    ## Coordinates are global tile positions; overlapping floors stay distinct.
    originX*, originZ*, width*, depth*: int
    water*: bool
    tiles*: seq[TerrainTile]

  EdgeLink* = object
    open*: bool
    layer*, x*, z*: int  # Target tile when open.

  PathPoint* = object
    ## Stores one path center in exact 1/32-tile units.
    x*, y*, z*: int32

  PathTile* = object
    ## One layer-local cell along an adjacent path or a smoothed shortcut.
    layer*, x*, z*: int32

  PathNeighbors* = enum
    EdgeNeighbors ## Four edge-linked neighbours, including ramps.
    EightNeighbors ## Eight same-layer offsets, clockwise from north.

  PathTieOrder* = enum
    IndexedTies ## Orders equal-cost nodes by their storage index.
    ForwardTies ## Orders equal-cost nodes by cardinal discovery order.
    ReverseTies ## Rotates cardinal discovery order by 180 degrees.

  PathWalkable* = proc (layer, x, z: int): bool {.nimcall.}
    ## Returns whether a tile may be entered. Games pass trees and
    ## structures here; the search never reads occupancy itself.

  PathEnterCost* = proc (layer, x, z: int): int32 {.nimcall.}
    ## Extra cost added when stepping onto a tile. Nil means zero. Used
    ## to prefer empty ground without treating other units as walls.

  PathClearance* = proc (first, last: PathTile): bool {.nimcall.}
    ## Checks a center-to-center segment against obstacles between tiles.

  PathAcceleration* = enum
    DirectSearch ## Uses geometric lower bounds with no preprocessing.
    LandmarkSearch ## Uses exact terrain distances to tighten lower bounds.

  PathQuery* = object
    ## Parameters for one A* search. Zeroed fields select the default
    ## four-neighbour terrain walk used by `findTilePath`.
    startLayer*, startX*, startZ*: int
    finishLayer*, finishX*, finishZ*: int
    neighbors*: PathNeighbors
    tieOrder*: PathTieOrder
    acceleration*: PathAcceleration
    walkable*: PathWalkable
    enterCost*: PathEnterCost
    clearance*: PathClearance
    cutCorners*: bool
      ## Allows diagonal links when a clearance callback checks the full sweep.
    maxExpansions*: int
    orthogonalCost*, diagonalCost*: int32
    partial*: bool

  PathSearch* = object
    ## Tiles from the standing tile to the finish, or a prefix of that
    ## route when `partial` is set and the goal was not reached.
    tiles*: seq[PathTile]
    complete*: bool
    expansions*: int

  PathKeys = object
    complete: bool
    expansions: int

  FrontierNode = object
    priority, cost, rank: int64
    order, key: int

  TerrainSpace* = ref object
    ## Immutable terrain topology and reusable search buffers for one map.
    layers*: seq[TerrainLayer]
    layerWalkable*: seq[seq[bool]]
    surfaceWalkable: seq[seq[bool]]
    layerNodeOffsets: seq[int]
    nodeLayers, nodeXs, nodeZs: seq[int]
    nodePathXs, nodePathYs, nodePathZs: seq[int32]
    edgeKeys: seq[array[4, int32]]
    adjacentMasks: seq[uint16]
    packedFrontier, packedPriorities: seq[uint64]
    landmarkCosts: seq[seq[int64]]
    pathCosts: seq[int64]
    pathCameFrom: seq[int]
    pathSeen: seq[uint32]
    pathGeneration: uint32
    pathResultKeys: seq[int]
    frontier: seq[FrontierNode]
    pointTiles, smoothTiles: seq[PathTile]

proc exists(tile: TerrainTile): bool {.inline.} =
  ## Returns whether a cell has a terrain surface.
  (tile.flags and TileExists) != 0

proc impassable(tile: TerrainTile): bool {.inline.} =
  ## Returns whether a cell is explicitly blocked.
  (tile.flags and TileImpassable) != 0

proc connectedEast(tile: TerrainTile): bool {.inline.} =
  ## Returns whether an eastward terrain seam is connected.
  (tile.flags and TileConnectedEast) != 0

proc connectedSouth(tile: TerrainTile): bool {.inline.} =
  ## Returns whether a southward terrain seam is connected.
  (tile.flags and TileConnectedSouth) != 0

proc before(a, b: FrontierNode): bool {.inline.} =
  ## Orders searches deterministically by cost and the requested tie order.
  if a.priority != b.priority:
    return a.priority < b.priority
  if a.rank != b.rank:
    return a.rank < b.rank
  if a.order != b.order:
    return a.order < b.order
  a.key < b.key

proc before(a, b: uint64): bool {.inline.} =
  a < b

proc push[T](frontier: var seq[T], node: T) =
  ## Adds a frontier node while retaining the heap buffer across searches.
  var index = frontier.len
  frontier.add node
  while index > 0:
    let parent = (index - 1) div 2
    if not before(node, frontier[parent]):
      break
    frontier[index] = frontier[parent]
    index = parent
  frontier[index] = node

proc pop[T](frontier: var seq[T]): T =
  ## Removes the least frontier node without allocating.
  result = frontier[0]
  let node = frontier[^1]
  frontier.setLen(frontier.len - 1)
  if frontier.len == 0:
    return
  var index = 0
  while index * 2 + 1 < frontier.len:
    var child = index * 2 + 1
    if child + 1 < frontier.len and
        before(frontier[child + 1], frontier[child]):
      inc child
    if not before(frontier[child], node):
      break
    frontier[index] = frontier[child]
    index = child
  frontier[index] = node

proc push(space: TerrainSpace, node: FrontierNode) {.inline.} =
  space.frontier.push(node)

proc pop(space: TerrainSpace): FrontierNode {.inline.} =
  space.frontier.pop()

proc isSteep(firstDelta, secondDelta: int64): bool {.inline.} =
  ## Tests the fixed 55-degree limit for one eight-step tile triangle.
  (firstDelta * firstDelta + secondDelta * secondDelta) *
    MaximumSlopeTangentSquaredDenominator >
    64'i64 * MaximumSlopeTangentSquaredNumerator

proc computeWalkable(layer: TerrainLayer, ignoreProps = false): seq[bool] =
  ## A tile is walkable when it exists, isn't force-marked impassable, and
  ## neither of its top triangles exceeds the slope limit.
  result = newSeq[bool](layer.tiles.len)
  if layer.water:
    return  # Water never links to another layer.
  for i, t in layer.tiles:
    if not t.exists or (not ignoreProps and t.impassable):
      continue
    let
      h = t.tops
      steep = isSteep(
        int64(h[1]) - int64(h[0]),
        int64(h[2]) - int64(h[0])
      ) or isSteep(
        int64(h[3]) - int64(h[2]),
        int64(h[3]) - int64(h[1])
      )
    result[i] = not steep

proc nodeIndex(space: TerrainSpace, layerIndex, x, z: int): int {.inline.} =
  ## Returns the flat node index for one layer-local tile.
  space.layerNodeOffsets[layerIndex] + z * space.layers[layerIndex].width + x

proc computeWalkable(space: TerrainSpace) =
  ## Refills walkability and flat pathfinding caches after layer edits.
  space.layerWalkable = newSeq[seq[bool]](space.layers.len)
  space.surfaceWalkable = newSeq[seq[bool]](space.layers.len)
  space.layerNodeOffsets = newSeq[int](space.layers.len + 1)
  var totalNodes = 0
  for i, layer in space.layers:
    space.layerWalkable[i] = computeWalkable(layer)
    space.surfaceWalkable[i] = computeWalkable(layer, ignoreProps = true)
    space.layerNodeOffsets[i] = totalNodes
    totalNodes += layer.tiles.len
  space.layerNodeOffsets[space.layers.len] = totalNodes

  space.nodeLayers = newSeq[int](totalNodes)
  space.nodeXs = newSeq[int](totalNodes)
  space.nodeZs = newSeq[int](totalNodes)
  space.nodePathXs = newSeq[int32](totalNodes)
  space.nodePathYs = newSeq[int32](totalNodes)
  space.nodePathZs = newSeq[int32](totalNodes)
  space.edgeKeys = newSeq[array[4, int32]](totalNodes)
  space.adjacentMasks.setLen(0)
  space.packedPriorities.setLen(0)
  for keys in space.edgeKeys.mitems:
    keys = [-2'i32, -2, -2, -2]
  space.pathCosts = newSeq[int64](totalNodes)
  space.pathCameFrom = newSeq[int](totalNodes)
  space.pathSeen = newSeq[uint32](totalNodes)
  space.pathGeneration = 0

  for layerIndex, layer in space.layers:
    for z in 0 ..< layer.depth:
      for x in 0 ..< layer.width:
        let
          index = nodeIndex(space, layerIndex, x, z)
          h = layer.tiles[z * layer.width + x].tops
        space.nodeLayers[index] = layerIndex
        space.nodeXs[index] = x
        space.nodeZs[index] = z
        space.nodePathXs[index] =
          int32(layer.originX + x) *
          PathUnitsPerTile + PathUnitsPerTile div 2
        space.nodePathYs[index] =
          int32(h[0]) + int32(h[1]) + int32(h[2]) + int32(h[3])
        space.nodePathZs[index] =
          int32(layer.originZ + z) *
          PathUnitsPerTile + PathUnitsPerTile div 2

proc update*(space: TerrainSpace, layers: openArray[TerrainLayer]) =
  ## Replaces terrain after height or seam edits and discards distance caches.
  var copy: seq[TerrainLayer]
  for layer in layers:
    if layer.width <= 0 or layer.depth <= 0 or
        layer.width > int.high div layer.depth or
        layer.tiles.len != layer.width * layer.depth:
      raise newException(PathyError, "Terrain layer dimensions are invalid.")
    const
      MinimumOrigin = int(int32.low div PathUnitsPerTile)
      MaximumEnd = int(int32.high div PathUnitsPerTile)
    if layer.originX < MinimumOrigin or layer.originZ < MinimumOrigin or
        layer.originX > MaximumEnd or layer.originZ > MaximumEnd or
        layer.width > MaximumEnd - layer.originX or
        layer.depth > MaximumEnd - layer.originZ:
      raise newException(PathyError, "Terrain coordinates exceed path units.")
    var stored = layer
    stored.tiles = newSeq[TerrainTile](layer.tiles.len)
    for i, tile in layer.tiles:
      stored.tiles[i] = tile
    copy.add stored
  space.layers = copy
  space.landmarkCosts.setLen(0)
  space.frontier.setLen(0)
  space.pathResultKeys.setLen(0)
  space.computeWalkable()

proc newTerrainSpace*(layers: openArray[TerrainLayer]): TerrainSpace =
  ## Copies a layered map and prepares reusable integer search buffers.
  new(result)
  result.update(layers)

proc inLayer(space: TerrainSpace, layerIndex, x, z: int): bool {.inline.} =
  ## Returns whether a layer-local tile coordinate exists.
  layerIndex >= 0 and layerIndex < space.layers.len and
    x >= 0 and x < space.layers[layerIndex].width and
    z >= 0 and z < space.layers[layerIndex].depth

proc isWalkable*(space: TerrainSpace, layerIndex, x, z: int): bool =
  ## Safely queries the cached walkability of a layer-local tile.
  inLayer(space, layerIndex, x, z) and
    space.layerWalkable[layerIndex][z * space.layers[layerIndex].width + x]

proc computeEdgeLink(
    space: TerrainSpace, layerIndex, x, z, direction: int,
    precise = false
): EdgeLink =
  ## Computes one uncached walkable connection between tile edges.
  let
    layer = space.layers[layerIndex]
    h = layer.tiles[z * layer.width + x].tops
  var
    myA, myB: int16
    indexA, indexB, dx, dz: int
  case direction
  of 0:
    myA = h[1]
    myB = h[3]
    indexA = 0
    indexB = 2
    dx = 1
  of 1:
    myA = h[2]
    myB = h[3]
    indexA = 0
    indexB = 1
    dz = 1
  of 2:
    myA = h[0]
    myB = h[2]
    indexA = 1
    indexB = 3
    dx = -1
  else:
    myA = h[0]
    myB = h[1]
    indexA = 2
    indexB = 3
    dz = -1

  let
    nx = x + dx
    nz = z + dz
  if nx >= 0 and nx < layer.width and nz >= 0 and nz < layer.depth:
    let
      i = z * layer.width + x
      ni = nz * layer.width + nx
      connected = case direction
        of 0: layer.tiles[i].connectedEast
        of 1: layer.tiles[i].connectedSouth
        of 2: layer.tiles[ni].connectedEast
        else: layer.tiles[ni].connectedSouth
    let open =
      if precise: space.surfaceWalkable[layerIndex][ni]
      else: space.layerWalkable[layerIndex][ni]
    if open and connected and
        myA == layer.tiles[ni].tops[indexA] and
        myB == layer.tiles[ni].tops[indexB]:
      return EdgeLink(open: true, layer: layerIndex, x: nx, z: nz)

  let
    worldX = layer.originX + x + dx
    worldZ = layer.originZ + z + dz
  for li in 0 ..< space.layers.len:
    if li == layerIndex:
      continue
    let
      other = space.layers[li]
      lx = worldX - other.originX
      lz = worldZ - other.originZ
    if lx < 0 or lx >= other.width or lz < 0 or lz >= other.depth:
      continue
    let i = lz * other.width + lx
    let open =
      if precise: space.surfaceWalkable[li][i]
      else: space.layerWalkable[li][i]
    if open and
        myA == other.tiles[i].tops[indexA] and
        myB == other.tiles[i].tops[indexB]:
      return EdgeLink(open: true, layer: li, x: lx, z: lz)
  EdgeLink(open: false)

proc edgeLink*(
    space: TerrainSpace, layerIndex, x, z, direction: int
): EdgeLink =
  ## Returns one cached walkable tile-edge connection.
  if layerIndex < 0 or layerIndex >= space.layers.len or
      direction < 0 or direction > 3 or
      x < 0 or x >= space.layers[layerIndex].width or
      z < 0 or z >= space.layers[layerIndex].depth:
    return EdgeLink(open: false)
  let index = space.nodeIndex(layerIndex, x, z)
  var key = space.edgeKeys[index][direction]
  if key == -2:
    let link = space.computeEdgeLink(layerIndex, x, z, direction)
    key =
      if link.open: int32(space.nodeIndex(link.layer, link.x, link.z))
      else: -1'i32
    space.edgeKeys[index][direction] = key
  if key >= 0:
    result = EdgeLink(
      open: true, layer: space.nodeLayers[key],
      x: space.nodeXs[key], z: space.nodeZs[key]
    )

proc edgeKey(space: TerrainSpace, key, direction: int): int =
  ## Returns a compact neighbour key without constructing a public edge object.
  result = space.edgeKeys[key][direction]
  if result == -2:
    discard space.edgeLink(
      space.nodeLayers[key], space.nodeXs[key], space.nodeZs[key], direction
    )
    result = space.edgeKeys[key][direction]

proc edgeMask*(
    space: TerrainSpace,
    layerIndex, x, z: int,
    blockers: openArray[seq[int32]] = [],
    walkable: PathWalkable = nil
): uint8 =
  ## Returns open edge bits, east to north, including optional layer blockers.
  ## Nonzero blockers close both sides without changing cached terrain links.
  if not isWalkable(space, layerIndex, x, z):
    return
  if walkable != nil and not walkable(layerIndex, x, z):
    return
  if layerIndex < blockers.len and blockers[layerIndex].len > 0:
    doAssert blockers[layerIndex].len == space.layers[layerIndex].tiles.len
    if blockers[layerIndex][z * space.layers[layerIndex].width + x] != 0:
      return
  for direction in 0 .. 3:
    let link = edgeLink(space, layerIndex, x, z, direction)
    if not link.open:
      continue
    if walkable != nil and not walkable(link.layer, link.x, link.z):
      continue
    if link.layer < blockers.len and blockers[link.layer].len > 0:
      doAssert blockers[link.layer].len == space.layers[link.layer].tiles.len
      let index = link.z * space.layers[link.layer].width + link.x
      if blockers[link.layer][index] != 0:
        continue
    result = result or uint8(1 shl direction)

proc pathPoint*(space: TerrainSpace, layerIndex, x, z: int): PathPoint =
  ## Returns one exact integer tile center for authoritative game setup.
  if not space.inLayer(layerIndex, x, z):
    raise newException(PathyError, "Path point is outside the terrain grid.")
  let index = nodeIndex(space, layerIndex, x, z)
  PathPoint(
    x: space.nodePathXs[index],
    y: space.nodePathYs[index],
    z: space.nodePathZs[index]
  )

proc octileCost(
    dx, dz, orthogonalCost, diagonalCost: int64
): int64 {.inline.} =
  ## Returns the eight-neighbour distance in the caller's cost units.
  let
    ax = abs(dx)
    az = abs(dz)
  diagonalCost * min(ax, az) +
    orthogonalCost * (max(ax, az) - min(ax, az))

proc beginSearch(space: TerrainSpace) =
  ## Advances the generation stamp so a new search can reuse scratch.
  if space.pathGeneration == uint32.high:
    for stamp in space.pathSeen.mitems:
      stamp = 0
    space.pathGeneration = 1
  else:
    inc space.pathGeneration

proc reconstruct(space: TerrainSpace, startKey, finishKey: int) =
  ## Writes node keys from start to finish into reused scratch.
  space.pathResultKeys.setLen(0)
  var key = finishKey
  while true:
    space.pathResultKeys.add key
    if key == startKey:
      break
    key = space.pathCameFrom[key]
  var i = 0
  var j = space.pathResultKeys.high
  while i < j:
    swap(space.pathResultKeys[i], space.pathResultKeys[j])
    inc i
    dec j

proc prepareLandmarks*(space: TerrainSpace, anchors: openArray[PathTile]) =
  ## Caches terrain distance lower bounds; occupancy changes need no rebuild.
  let count = space.nodeLayers.len
  var
    starts: seq[int]
    offsets = newSeq[int](count + 1)
  for anchor in anchors:
    if space.isWalkable(int(anchor.layer), int(anchor.x), int(anchor.z)):
      let key = space.nodeIndex(int(anchor.layer), int(anchor.x), int(anchor.z))
      if key notin starts:
        starts.add key
  for key in 0 ..< count:
    if not space.isWalkable(
      space.nodeLayers[key], space.nodeXs[key], space.nodeZs[key]
    ):
      continue
    for direction in 0 .. 3:
      let next = space.edgeKey(key, direction)
      if next >= 0:
        inc offsets[key + 1]
        inc offsets[next + 1]
  for key in 1 .. count:
    offsets[key] += offsets[key - 1]
  var
    neighbours = newSeq[int32](offsets[^1])
    cursors = newSeq[int](count)
  for key in 0 ..< count:
    cursors[key] = offsets[key]
  for key in 0 ..< count:
    if not space.isWalkable(
      space.nodeLayers[key], space.nodeXs[key], space.nodeZs[key]
    ):
      continue
    for direction in 0 .. 3:
      let next = space.edgeKey(key, direction)
      if next >= 0:
        neighbours[cursors[key]] = int32(next)
        inc cursors[key]
        neighbours[cursors[next]] = int32(key)
        inc cursors[next]
  space.landmarkCosts.setLen(0)
  for start in starts:
    var costs = newSeq[int64](count)
    for cost in costs.mitems:
      cost = int64.high
    costs[start] = 0
    space.frontier.setLen(0)
    space.push(FrontierNode(key: start))
    while space.frontier.len > 0:
      let current = space.pop()
      if current.cost != costs[current.key]:
        continue
      for i in offsets[current.key] ..< offsets[current.key + 1]:
        let
          next = int(neighbours[i])
          cost = current.cost + int64(PathUnitsPerTile) +
            abs(int64(space.nodePathYs[current.key]) -
              int64(space.nodePathYs[next]))
        if cost < costs[next]:
          costs[next] = cost
          space.push(FrontierNode(priority: cost, cost: cost, key: next))
    space.landmarkCosts.add costs

proc prepareLandmarks*(space: TerrainSpace) =
  ## Chooses eight boundary anchors in opposite pairs for mirrored maps.
  var
    minimumX, minimumZ = int32.high
    maximumX, maximumZ = int32.low
  for key in 0 ..< space.nodeLayers.len:
    if space.isWalkable(
      space.nodeLayers[key], space.nodeXs[key], space.nodeZs[key]
    ):
      minimumX = min(minimumX, space.nodePathXs[key])
      maximumX = max(maximumX, space.nodePathXs[key])
      minimumZ = min(minimumZ, space.nodePathZs[key])
      maximumZ = max(maximumZ, space.nodePathZs[key])
  if minimumX > maximumX:
    return
  let
    middleX = (int64(minimumX) + int64(maximumX)) div 2
    middleZ = (int64(minimumZ) + int64(maximumZ)) div 2
    targets = [
      (int64(minimumX), int64(minimumZ)),
      (int64(maximumX), int64(maximumZ)),
      (int64(maximumX), int64(minimumZ)),
      (int64(minimumX), int64(maximumZ)),
      (middleX, int64(minimumZ)), (middleX, int64(maximumZ)),
      (int64(minimumX), middleZ), (int64(maximumX), middleZ)
    ]
  var anchors: seq[PathTile]
  for i, target in targets:
    var
      best = -1
      bestDistance = int64.high
    for key in 0 ..< space.nodeLayers.len:
      if not space.isWalkable(
        space.nodeLayers[key], space.nodeXs[key], space.nodeZs[key]
      ):
        continue
      let
        dx = int64(space.nodePathXs[key]) - target[0]
        dz = int64(space.nodePathZs[key]) - target[1]
        distance = dx * dx + dz * dz
      if distance < bestDistance or
          (distance == bestDistance and i mod 2 == 1):
        best = key
        bestDistance = distance
    if best >= 0:
      anchors.add PathTile(
        layer: int32(space.nodeLayers[best]),
        x: int32(space.nodeXs[best]), z: int32(space.nodeZs[best])
      )
  space.prepareLandmarks(anchors)

proc searchEdges(space: TerrainSpace, query: PathQuery): PathKeys =
  ## Four-neighbour A* over cached edge links, including ramps.
  let customWalk = not query.walkable.isNil
  if not space.isWalkable(
      query.startLayer, query.startX, query.startZ
    ) or not space.isWalkable(
      query.finishLayer, query.finishX, query.finishZ
    ):
    space.pathResultKeys.setLen(0)
    return
  let
    startKey = nodeIndex(space, query.startLayer, query.startX, query.startZ)
    goalKey = nodeIndex(space,
      query.finishLayer, query.finishX, query.finishZ
    )
    goalPathX = int64(space.nodePathXs[goalKey])
    goalPathY = int64(space.nodePathYs[goalKey])
    goalPathZ = int64(space.nodePathZs[goalKey])
  template distanceToGoal(node: int): int64 =
    block:
      let
        key = node
        planar = abs(int64(space.nodePathXs[key]) - goalPathX) +
          abs(int64(space.nodePathZs[key]) - goalPathZ)
      if query.orthogonalCost > 0:
        planar div int64(PathUnitsPerTile) * int64(query.orthogonalCost)
      else:
        planar + abs(int64(space.nodePathYs[key]) - goalPathY)
  let accelerated = query.acceleration == LandmarkSearch and
    query.orthogonalCost == 0
  if accelerated and space.landmarkCosts.len == 0:
    space.prepareLandmarks()
  template lowerBound(node: int): int64 =
    block:
      let key = node
      var estimate = distanceToGoal(key)
      if accelerated:
        for costs in space.landmarkCosts:
          if costs[key] != int64.high and costs[goalKey] != int64.high:
            estimate = max(estimate, abs(costs[key] - costs[goalKey]))
      estimate
  beginSearch(space)
  let generation = space.pathGeneration
  space.frontier.setLen(0)
  var
    expansions = 0
    discovery = 0
    found = false
    bestKey = startKey
    bestHeuristic = lowerBound(startKey)
  space.push(FrontierNode(key: startKey))
  space.pathSeen[startKey] = generation
  space.pathCosts[startKey] = 0
  space.pathCameFrom[startKey] = -1
  while space.frontier.len > 0:
    if query.maxExpansions > 0 and expansions >= query.maxExpansions:
      break
    let popped = space.pop()
    let key = popped.key
    let poppedCost = popped.cost
    if space.pathSeen[key] != generation or poppedCost != space.pathCosts[key]:
      continue
    inc expansions
    if key == goalKey:
      found = true
      break
    let
      li = space.nodeLayers[key]
      x = space.nodeXs[key]
      z = space.nodeZs[key]
      currentCost = space.pathCosts[key]
      currentPathY = int64(space.nodePathYs[key])
    for offset in 0 .. 3:
      let direction =
        if query.tieOrder == ReverseTies: (offset + 2) mod 4
        else: offset
      let nextKey = space.edgeKey(key, direction)
      if nextKey < 0:
        continue
      let
        nextLayer = space.nodeLayers[nextKey]
        nextX = space.nodeXs[nextKey]
        nextZ = space.nodeZs[nextKey]
      if customWalk and not query.walkable(nextLayer, nextX, nextZ):
        continue
      if query.clearance != nil and not query.clearance(
        PathTile(layer: li.int32, x: x.int32, z: z.int32),
        PathTile(layer: nextLayer.int32, x: nextX.int32, z: nextZ.int32)
      ):
        continue
      let
        stepCost =
          if query.orthogonalCost > 0:
            int64(query.orthogonalCost)
          else:
            # Every edge crosses one world tile; only height varies.
            int64(PathUnitsPerTile) +
              abs(currentPathY - int64(space.nodePathYs[nextKey]))
        extra =
          if query.enterCost.isNil: 0'i64
          else: int64(query.enterCost(nextLayer, nextX, nextZ))
      if extra < 0:
        raise newException(
          PathyError, "Terrain entry costs cannot be negative."
        )
      let newCost = currentCost + stepCost + extra
      if space.pathSeen[nextKey] == generation and
          newCost >= space.pathCosts[nextKey]:
        continue
      space.pathSeen[nextKey] = generation
      space.pathCosts[nextKey] = newCost
      space.pathCameFrom[nextKey] = key
      let guess = lowerBound(nextKey)
      if query.partial and (
          guess < bestHeuristic or
          (guess == bestHeuristic and query.tieOrder == IndexedTies and
            nextKey < bestKey)):
        bestHeuristic = guess
        bestKey = nextKey
      inc discovery
      let order = if query.tieOrder == IndexedTies: nextKey else: discovery
      space.push(FrontierNode(
        priority: newCost + guess, cost: newCost,
        rank: (if accelerated: -newCost else: newCost),
        order: order, key: nextKey
      ))
  result.expansions = expansions
  result.complete = found
  if not found and not query.partial:
    space.pathResultKeys.setLen(0)
    return
  reconstruct(space, startKey, if found: goalKey else: bestKey)

proc preciseLineClear(space: TerrainSpace, a, b: PathTile): bool
  ## Checks terrain seams while a caller validates exact obstacle shapes.

proc lineClear*(
    space: TerrainSpace, a, b: PathTile, walkable: PathWalkable = nil
): bool
  ## Checks cell centers against terrain seams and runtime tile blockers.

proc adjacentConnected(space: TerrainSpace, first, last, dx, dz: int): bool =
  ## Traverses the cached seams for an adjacent center-to-center step.
  let
    dirX = if dx > 0: 0 else: 2
    dirZ = if dz > 0: 1 else: 3
  if dx == 0: return space.edgeKey(first, dirZ) == last
  if dz == 0: return space.edgeKey(first, dirX) == last
  let
    viaX = space.edgeKey(first, dirX)
    viaZ = space.edgeKey(first, dirZ)
  viaX >= 0 and viaZ >= 0 and space.edgeKey(viaX, dirZ) == last and
    space.edgeKey(viaZ, dirX) == last

proc adjacentMask(space: TerrainSpace, index, width, height: int): uint16 =
  ## Caches the traversable center-to-center directions for a single floor.
  result = space.adjacentMasks[index]
  if result != 0: return
  result = 256
  let
    x = space.nodeXs[index]
    z = space.nodeZs[index]
  for direction, offset in EightOffsets:
    let
      (dx, dz) = offset
      nextX = x + dx
      nextZ = z + dz
    if nextX >= 0 and nextX < width and nextZ >= 0 and nextZ < height and
        space.adjacentConnected(index, index + dz * width + dx, dx, dz):
      result = result or (1'u16 shl direction)
  space.adjacentMasks[index] = result

proc searchEight(
    space: TerrainSpace, query: PathQuery,
    passable: openArray[uint8], blockers, occupants: openArray[int32],
    ignoreOccupant, occupiedCost: int32, flat: static bool
): PathKeys =
  ## Searches eight neighbours on one layer with caller-defined costs.
  let customWalk = not query.walkable.isNil
  let
    startKey = nodeIndex(space, query.startLayer, query.startX, query.startZ)
    goalKey = nodeIndex(space,
      query.finishLayer, query.finishX, query.finishZ
    )
    li = query.startLayer
    orthogonalCost =
      if query.orthogonalCost > 0: query.orthogonalCost
      else: PathUnitsPerTile
    diagonalCost =
      if query.diagonalCost > 0: query.diagonalCost
      else: int32((int64(orthogonalCost) * 181) div 128)
  template allowed(x, z: int): bool =
    space.isWalkable(li, x, z) and
      (not customWalk or query.walkable(li, x, z))
  template octile(node: int): int64 =
    octileCost(
      int64(space.nodeXs[node] - space.nodeXs[goalKey]),
      int64(space.nodeZs[node] - space.nodeZs[goalKey]),
      int64(orthogonalCost),
      min(int64(diagonalCost), 2 * int64(orthogonalCost))
    )
  when flat:
    let
      width = space.layers[0].width
      height = space.layers[0].depth
      offsets = [-width, 1 - width, 1, width + 1, width, width - 1, -1,
        -width - 1]
      packed = query.tieOrder == IndexedTies and
        space.nodeXs.len.int64 + width.int64 + height.int64 <=
        uint32.high.int64 div (diagonalCost.int64 + occupiedCost.int64)
    template tileOpen(key: int): bool =
      passable[key] == 1 and blockers[key] == 0
    let startOpen = space.layerWalkable[0][startKey] and tileOpen(startKey)
    if space.adjacentMasks.len == 0:
      space.adjacentMasks.setLen(width * height)
    if packed and space.packedPriorities.len == 0:
      space.packedPriorities.setLen(width * height)
    template enqueue(key: int, priority: int64) =
      # Compare the ordinary (priority, tile key) order in one machine word.
      let entry = (priority.uint64 shl 32) or key.uint64
      space.packedPriorities[key] = entry
      space.packedFrontier.push(entry)
  else:
    let startOpen = allowed(query.startX, query.startZ)
  if not startOpen:
    space.pathResultKeys.setLen(0)
    return
  beginSearch(space)
  let generation = space.pathGeneration
  if startKey == goalKey:
    result.complete = true
    space.pathResultKeys.setLen(1)
    space.pathResultKeys[0] = startKey
    return
  space.frontier.setLen(0)
  var
    expansions = 0
    discovery = 0
    found = false
    bestKey = startKey
    bestHeuristic = octile(startKey)
  template startHeap() =
    space.push(FrontierNode(priority: bestHeuristic, key: startKey))
  when flat:
    if packed:
      space.packedFrontier.setLen(0)
      enqueue(startKey, bestHeuristic)
    else: startHeap()
    template pending(): bool =
      if packed: space.packedFrontier.len > 0 else: space.frontier.len > 0
  else:
    startHeap()
    template pending(): bool = space.frontier.len > 0
  space.pathSeen[startKey] = generation
  space.pathCosts[startKey] = 0
  space.pathCameFrom[startKey] = -1
  while pending() and
      (query.maxExpansions == 0 or expansions < query.maxExpansions):
    var index: int
    template popHeap() =
      let popped = space.pop()
      index = popped.key
      if space.pathSeen[index] != generation or
          popped.cost != space.pathCosts[index]:
        continue
    when flat:
      if packed:
        let entry = space.packedFrontier.pop()
        index = int(uint32(entry and 0xffffffff'u64))
        if entry != space.packedPriorities[index]:
          continue
      else: popHeap()
    else: popHeap()
    inc expansions
    if index == goalKey:
      found = true
      break
    let
      x = space.nodeXs[index]
      z = space.nodeZs[index]
    when flat:
      let
        seams = space.adjacentMask(index, width, height)
        currentCost = space.pathCosts[index]
    for offset in 0 ..< EightOffsets.len:
      let
        direction =
          if query.tieOrder == ReverseTies: (offset + 4) mod 8
          else: offset
        (dx, dz) = EightOffsets[direction]
        diagonal = dx != 0 and dz != 0
        stepCost = if diagonal: diagonalCost else: orthogonalCost
      when flat:
        if (seams and (1'u16 shl direction)) == 0:
          continue
        let
          nextKey = index + offsets[direction]
          seen = space.pathSeen[nextKey] == generation
          baseCost = currentCost + int64(stepCost)
        # Occupancy only adds cost, so a dominated step needs no grid reads.
        if seen and space.pathCosts[nextKey] <= baseCost:
          continue
        if not tileOpen(nextKey) or (not query.cutCorners and diagonal and
            (not tileOpen(index + dx) or not tileOpen(index + dz * width))):
          continue
        let occupant = occupants[nextKey]
        var nextCost = baseCost
        if occupant != 0 and occupant != ignoreOccupant:
          nextCost += occupiedCost
          if seen and space.pathCosts[nextKey] <= nextCost:
            continue
      else:
        let
          nextX = x + dx
          nextZ = z + dz
        if not allowed(nextX, nextZ):
          continue
        if not query.cutCorners and diagonal and
            (not allowed(x + dx, z) or not allowed(x, z + dz)):
          continue
        let nextKey = nodeIndex(space, li, nextX, nextZ)
        if query.clearance != nil:
          let
            first = PathTile(layer: li.int32, x: x.int32, z: z.int32)
            last = PathTile(layer: li.int32, x: nextX.int32, z: nextZ.int32)
            connected =
              if query.cutCorners: space.preciseLineClear(first, last)
              else: space.adjacentConnected(index, nextKey, dx, dz)
          if not connected or not query.clearance(first, last):
            continue
        elif not space.adjacentConnected(index, nextKey, dx, dz):
          continue
        let extra = if query.enterCost.isNil: 0'i32
          else: query.enterCost(li, nextX, nextZ)
        if extra < 0:
          raise newException(
            PathyError, "Terrain entry costs cannot be negative."
          )
        let nextCost = space.pathCosts[index] + int64(stepCost) + int64(extra)
        if space.pathSeen[nextKey] == generation and
            space.pathCosts[nextKey] <= nextCost:
          continue
      space.pathSeen[nextKey] = generation
      space.pathCosts[nextKey] = int64(nextCost)
      space.pathCameFrom[nextKey] = index
      let guess = octile(nextKey)
      if query.partial and (
          guess < bestHeuristic or
          (guess == bestHeuristic and query.tieOrder == IndexedTies and
            nextKey < bestKey)):
        bestHeuristic = guess
        bestKey = nextKey
      template pushHeap() =
        inc discovery
        let order = if query.tieOrder == IndexedTies: nextKey else: discovery
        space.push(FrontierNode(
          priority: nextCost + guess, cost: nextCost, order: order, key: nextKey
        ))
      when flat:
        if packed: enqueue(nextKey, nextCost + guess)
        else: pushHeap()
      else: pushHeap()
  result.expansions = expansions
  result.complete = found
  if not found and not query.partial:
    space.pathResultKeys.setLen(0)
    return
  reconstruct(space, startKey, if found: goalKey else: bestKey)

proc validateCosts(query: PathQuery) =
  ## Rejects costs or budgets that are incompatible with the search.
  if query.orthogonalCost < 0 or query.diagonalCost < 0 or
      query.maxExpansions < 0:
    raise newException(PathyError, "Path costs and budgets cannot be negative.")
  let cardinalCost =
    if query.orthogonalCost > 0: query.orthogonalCost
    else: PathUnitsPerTile
  if query.diagonalCost > 0 and query.diagonalCost < cardinalCost:
    raise newException(PathyError, "Diagonal cost must cover a cardinal step.")

proc searchPath(space: TerrainSpace, query: PathQuery): PathKeys =
  ## Runs A* for the requested neighbour set using shared scratch.
  validateCosts(query)
  if not inLayer(space, query.startLayer, query.startX, query.startZ) or
      not inLayer(space, query.finishLayer, query.finishX, query.finishZ):
    space.pathResultKeys.setLen(0)
    return
  case query.neighbors
  of EdgeNeighbors:
    searchEdges(space, query)
  of EightNeighbors:
    if query.startLayer != query.finishLayer:
      space.pathResultKeys.setLen(0)
      return
    searchEight(space, query, [], [], [], 0, 0, false)

proc worldPathTile(
    space: TerrainSpace, tile: PathTile
): tuple[x, z: int] {.inline.} =
  ## Returns one tile in world tile coordinates.
  (
    space.layers[tile.layer].originX + int(tile.x),
    space.layers[tile.layer].originZ + int(tile.z)
  )

proc stepPathTile(
    space: TerrainSpace,
    tile: PathTile,
    direction: int,
    precise = false
): tuple[open: bool, next: PathTile] =
  ## One edge crossing, possibly onto another layer.
  let link =
    if precise:
      space.computeEdgeLink(
        int(tile.layer), int(tile.x), int(tile.z), direction, precise = true
      )
    else:
      space.edgeLink(int(tile.layer), int(tile.x), int(tile.z), direction)
  if link.open:
    (true, PathTile(
      layer: int32(link.layer),
      x: int32(link.x),
      z: int32(link.z)
    ))
  else:
    (false, tile)

proc pathOpen(
    space: TerrainSpace, tile: PathTile, walkable: PathWalkable,
    precise = false
): bool {.inline.} =
  ## Applies the optional runtime occupancy filter without a closure.
  let
    layer = int(tile.layer)
    x = int(tile.x)
    z = int(tile.z)
  if not space.inLayer(layer, x, z):
    return false
  let open =
    if precise: space.surfaceWalkable[layer][z * space.layers[layer].width + x]
    else: space.layerWalkable[layer][z * space.layers[layer].width + x]
  open and (walkable == nil or walkable(layer, x, z))

proc traceLine(
    space: TerrainSpace,
    a, b: PathTile,
    start, finish: tuple[x, z: int64],
    unitsPerTile: int64,
    walkable: PathWalkable,
    precise: bool
): bool =
  ## Traces exact positions in global tile space through terrain and occupancy.
  ## Layer changes follow edges; exact corners require both crossing routes.
  if unitsPerTile <= 0:
    raise newException(PathyError, "Line coordinates need positive tile units.")
  if not pathOpen(space, a, walkable, precise) or
      not pathOpen(space, b, walkable, precise):
    return false
  var node = a
  let
    tileA = worldPathTile(space, a)
    tileB = worldPathTile(space, b)
    dx = finish.x - start.x
    dz = finish.z - start.z
  if start.x < int64(tileA.x) * unitsPerTile or
      start.x > int64(tileA.x + 1) * unitsPerTile or
      start.z < int64(tileA.z) * unitsPerTile or
      start.z > int64(tileA.z + 1) * unitsPerTile or
      finish.x < int64(tileB.x) * unitsPerTile or
      finish.x > int64(tileB.x + 1) * unitsPerTile or
      finish.z < int64(tileB.z) * unitsPerTile or
      finish.z > int64(tileB.z + 1) * unitsPerTile:
    return false
  if tileA == tileB:
    return a == b
  let
    stepX = cmp(dx, 0)
    stepZ = cmp(dz, 0)
    adx = abs(dx)
    adz = abs(dz)
    dirX =
      if stepX > 0: 0
      else: 2
    dirZ =
      if stepZ > 0: 1
      else: 3
  var
    tileX = tileA.x
    tileZ = tileA.z
    nextX =
      if stepX > 0: int64(tileX + 1) * unitsPerTile - start.x
      else: start.x - int64(tileX) * unitsPerTile
    nextZ =
      if stepZ > 0: int64(tileZ + 1) * unitsPerTile - start.z
      else: start.z - int64(tileZ) * unitsPerTile
    guard = 0
  while tileX != tileB.x or tileZ != tileB.z:
    inc guard
    if guard > abs(tileB.x - tileA.x) + abs(tileB.z - tileA.z):
      return false
    let
      left = nextX * adz
      right = nextZ * adx
      corner = stepX != 0 and stepZ != 0 and left == right
      takeX =
        if stepX == 0: false
        elif stepZ == 0 or corner: true
        else: left < right
      takeZ =
        if stepZ == 0: false
        elif stepX == 0 or corner: true
        else: left > right
    if corner:
      let
        viaX = stepPathTile(space, node, dirX, precise)
        viaXZ =
          if viaX.open: stepPathTile(space, viaX.next, dirZ, precise)
          else: viaX
        viaZ = stepPathTile(space, node, dirZ, precise)
        viaZX =
          if viaZ.open: stepPathTile(space, viaZ.next, dirX, precise)
          else: viaZ
      if not (
        viaX.open and viaXZ.open and viaZ.open and viaZX.open
      ):
        return false
      if not pathOpen(space, viaX.next, walkable, precise) or
          not pathOpen(space, viaZ.next, walkable, precise):
        return false
      if not pathOpen(space, viaXZ.next, walkable, precise) or
          not pathOpen(space, viaZX.next, walkable, precise):
        return false
      if viaXZ.next != viaZX.next:
        return false
      node = viaXZ.next
      tileX += stepX
      tileZ += stepZ
      nextX += unitsPerTile
      nextZ += unitsPerTile
    elif takeX:
      let crossing = stepPathTile(space, node, dirX, precise)
      if not crossing.open or
          not pathOpen(space, crossing.next, walkable, precise):
        return false
      node = crossing.next
      tileX += stepX
      nextX += unitsPerTile
    elif takeZ:
      let crossing = stepPathTile(space, node, dirZ, precise)
      if not crossing.open or
          not pathOpen(space, crossing.next, walkable, precise):
        return false
      node = crossing.next
      tileZ += stepZ
      nextZ += unitsPerTile
    else:
      return false
  node == b

proc lineClear*(
    space: TerrainSpace,
    a, b: PathTile,
    start, finish: tuple[x, z: int64],
    unitsPerTile: int64,
    walkable: PathWalkable = nil
): bool =
  ## Checks an exact segment against terrain and current tile blockers.
  space.traceLine(a, b, start, finish, unitsPerTile, walkable, false)

proc preciseLineClear(space: TerrainSpace, a, b: PathTile): bool =
  ## Checks seams at corners while a caller validates exact prop shapes.
  if not pathOpen(space, a, nil, true) or not pathOpen(space, b, nil, true):
    return false
  let
    first = space.worldPathTile(a)
    last = space.worldPathTile(b)
  space.traceLine(
    a, b,
    (int64(first.x) * 2 + 1, int64(first.z) * 2 + 1),
    (int64(last.x) * 2 + 1, int64(last.z) * 2 + 1),
    2, nil, true
  )

proc lineClear*(
    space: TerrainSpace, a, b: PathTile, walkable: PathWalkable = nil
): bool =
  ## Checks a center-to-center segment with the same exact edge traversal.
  if not pathOpen(space, a, walkable) or not pathOpen(space, b, walkable):
    return false
  let
    first = worldPathTile(space, a)
    last = worldPathTile(space, b)
  lineClear(space,
    a,
    b,
    (int64(first.x) * 2 + 1, int64(first.z) * 2 + 1),
    (int64(last.x) * 2 + 1, int64(last.z) * 2 + 1),
    2,
    walkable
  )

proc writeTiles(
    space: TerrainSpace, found: PathKeys, tiles: var seq[PathTile]
): PathSearch =
  ## Projects the reusable search result to caller-owned tile storage.
  result.complete = found.complete
  result.expansions = found.expansions
  tiles.setLen(space.pathResultKeys.len)
  for i, key in space.pathResultKeys:
    tiles[i] = PathTile(
      layer: int32(space.nodeLayers[key]),
      x: int32(space.nodeXs[key]),
      z: int32(space.nodeZs[key])
    )

proc fillTilePath*(
    space: TerrainSpace, query: PathQuery, tiles: var seq[PathTile]
): PathSearch =
  ## Fills tiles for a search. Reuses `tiles` capacity.
  space.writeTiles(searchPath(space, query), tiles)

proc fillFlatTilePath*(
    space: TerrainSpace, query: PathQuery,
    passable: openArray[uint8], blockers, occupants: openArray[int32],
    ignoreOccupant, occupiedCost: int32, tiles: var seq[PathTile]
): PathSearch =
  ## Runs the same eight-neighbour search over one floor's tile grids.
  ## A passable byte of 1 and zero blocker allow entry. Nonzero occupants
  ## other than ignoreOccupant only add the supplied cost.
  validateCosts(query)
  if space.layers.len != 1 or query.startLayer != 0 or query.finishLayer != 0 or
      query.neighbors != EightNeighbors or query.walkable != nil or
      query.enterCost != nil or query.clearance != nil or occupiedCost < 0:
    raise newException(PathyError, "Flat search requires one layer and tile grids.")
  let cells = space.layers[0].tiles.len
  if passable.len != cells or blockers.len != cells or occupants.len != cells:
    raise newException(PathyError, "Flat search grids must match the layer.")
  if not inLayer(space, 0, query.startX, query.startZ) or
      not inLayer(space, 0, query.finishX, query.finishZ):
    tiles.setLen(0)
    return
  let found = searchEight(space, query, passable, blockers, occupants,
    ignoreOccupant, occupiedCost, true)
  space.writeTiles(found, tiles)

proc findTilePath*(space: TerrainSpace, query: PathQuery): PathSearch =
  ## Runs A* with the given neighbour set, walkability, and budget.
  let stats = fillTilePath(space, query, result.tiles)
  result.complete = stats.complete
  result.expansions = stats.expansions

proc findTilePath*(
    space: TerrainSpace,
    startLayer, startX, startZ, finishLayer, finishX, finishZ: int
): seq[PathTile] =
  ## Runs deterministic integer A* and returns the tiles to walk through,
  ## starting with the tile you are already on. Consecutive entries are
  ## always edge-linked neighbors, so a tile-stepping actor can follow them
  ## one step at a time, including where a ramp crosses to another layer.
  discard fillTilePath(space, PathQuery(
    startLayer: startLayer,
    startX: startX,
    startZ: startZ,
    finishLayer: finishLayer,
    finishX: finishX,
    finishZ: finishZ
  ), result)

proc fillSmoothPath*(
    space: TerrainSpace,
    tiles: openArray[PathTile],
    start: tuple[x, z: int64],
    unitsPerTile: int64,
    output: var seq[PathTile],
    walkable: PathWalkable = nil,
    clearance: PathClearance = nil
) =
  ## Fills safe shortcuts from an exact origin, retaining layer transitions.
  if unitsPerTile <= 0:
    raise newException(PathyError, "Smoothing needs positive tile units.")
  output.setLen(0)
  if tiles.len == 0:
    return
  output.add tiles[0]
  var
    anchor = 0
    position = start
  while anchor < tiles.high:
    var last = anchor
    while last < tiles.high and tiles[last + 1].layer == tiles[anchor].layer:
      inc last
    last = max(last, anchor + 1)
    var reach = -1
    var destination: tuple[x, z: int64]
    for candidate in countdown(last, anchor + 1):
      let
        cell = space.worldPathTile(tiles[candidate])
        point = (
          int64(cell.x) * unitsPerTile + unitsPerTile div 2,
          int64(cell.z) * unitsPerTile + unitsPerTile div 2
        )
      if space.traceLine(
        tiles[anchor], tiles[candidate], position, point,
        unitsPerTile, walkable, clearance != nil
      ) and (clearance == nil or clearance(tiles[anchor], tiles[candidate])):
        reach = candidate
        destination = point
        break
    if reach < 0:
      output.setLen(0)
      return
    output.add tiles[reach]
    position = destination
    anchor = reach

proc fillSmoothPath*(
    space: TerrainSpace,
    tiles: openArray[PathTile],
    output: var seq[PathTile],
    walkable: PathWalkable = nil,
    clearance: PathClearance = nil
) =
  ## Fills diagonal shortcuts from a cell center using reusable output.
  if tiles.len == 0:
    output.setLen(0)
    return
  let first = space.worldPathTile(tiles[0])
  space.fillSmoothPath(
    tiles,
    (int64(first.x) * 2 + 1, int64(first.z) * 2 + 1),
    2, output, walkable, clearance
  )

proc fillPathPoints*(
    space: TerrainSpace,
    query: PathQuery,
    points: var seq[PathPoint],
    smooth = false
): PathSearch =
  ## Fills exact cell centers, optionally with obstacle-aware shortcuts.
  result = space.fillTilePath(query, space.pointTiles)
  if smooth:
    space.fillSmoothPath(
      space.pointTiles, space.smoothTiles, query.walkable, query.clearance
    )
    points.setLen(space.smoothTiles.len)
    for i, tile in space.smoothTiles:
      points[i] = space.pathPoint(int(tile.layer), int(tile.x), int(tile.z))
  else:
    points.setLen(space.pointTiles.len)
    for i, tile in space.pointTiles:
      points[i] = space.pathPoint(int(tile.layer), int(tile.x), int(tile.z))

proc smoothPathTiles*(
    space: TerrainSpace,
    tiles: seq[PathTile],
    walkable: PathWalkable = nil,
    clearance: PathClearance = nil
): seq[PathTile] =
  ## Returns obstacle-aware diagonal shortcuts, preserving layer transitions.
  space.fillSmoothPath(tiles, result, walkable, clearance)
