--!strict

export type TrackPathEffect = {
  context: Context?,
  trackList: PropertyList?,
  roundCornerProp: Property<number>?,
  revProp: Property<number>?,
  lastRev: number,
  needsRebuild: boolean,
  updateCount: number,
  lastLoggedLen: number,
  lastLen: number,
  lastRoundCorner: number,
  lastCoordsSig: string,
  lastPath: Path?,
}

local STRAIGHT_ANGLE_THRESHOLD_DEG = 20

local function dist(a: Vector, b: Vector): number
  local dx = b.x - a.x
  local dy = b.y - a.y
  return math.sqrt(dx * dx + dy * dy)
end

local function lerpVec(a: Vector, b: Vector, t: number): Vector
  return Vector.xy(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)
end

local function cornerFillets(
  prevPt: Vector,
  cornerPt: Vector,
  nextPt: Vector,
  roundCornerPx: number
): (Vector, Vector)
  if roundCornerPx <= 0.0001 then
    return cornerPt, cornerPt
  end

  local v1x = prevPt.x - cornerPt.x
  local v1y = prevPt.y - cornerPt.y
  local v2x = nextPt.x - cornerPt.x
  local v2y = nextPt.y - cornerPt.y

  local d1 = math.sqrt(v1x * v1x + v1y * v1y)
  local d2 = math.sqrt(v2x * v2x + v2y * v2y)
  if d1 <= 0.0001 or d2 <= 0.0001 then
    return cornerPt, cornerPt
  end

  local dot = math.clamp((v1x * v2x + v1y * v2y) / (d1 * d2), -1.0, 1.0)
  local angle = math.acos(dot)
  local thresholdRad = math.rad(STRAIGHT_ANGLE_THRESHOLD_DEG)

  if angle <= thresholdRad or (math.pi - angle) <= thresholdRad then
    return cornerPt, cornerPt
  end

  local maxCut = math.min(d1, d2) * 0.45
  local cut = math.min(maxCut, math.max(0, roundCornerPx))
  if cut <= 0.0001 then
    return cornerPt, cornerPt
  end

  local entryPt = Vector.xy(
    cornerPt.x - (cornerPt.x - prevPt.x) / d1 * cut,
    cornerPt.y - (cornerPt.y - prevPt.y) / d1 * cut
  )
  local exitPt = Vector.xy(
    cornerPt.x + (nextPt.x - cornerPt.x) / d2 * cut,
    cornerPt.y + (nextPt.y - cornerPt.y) / d2 * cut
  )
  return entryPt, exitPt
end

local function bindViewModel(self: TrackPathEffect, vm: ViewModel)
  local list = vm:getList('trkpts')
  self.trackList = list
  self.roundCornerProp = vm:getNumber('roundCorner')
  self.revProp = vm:getNumber('trkptsRev')

  if list then
    list:addListener(function()
      print('[PathEffect] trkpts changed | length = ' .. tostring(list.length))
      self.needsRebuild = true
      if self.context then
        self.context:markNeedsUpdate()
      end
    end)
  end

  if self.roundCornerProp then
    self.lastRoundCorner = math.max(0, self.roundCornerProp.value)
  end
end

function init(self: TrackPathEffect, context: Context): boolean
  self.context = context
  self.needsRebuild = true
  self.updateCount = 0
  self.lastLoggedLen = -1
  self.lastLen = -1
  self.lastRoundCorner = -1
  self.lastRev = -1
  self.lastCoordsSig = ''
  self.lastPath = nil

  local vm = context:viewModel()
  if vm then
    bindViewModel(self, vm)
  end

  return true
end

function update(
  self: TrackPathEffect,
  pathData: PathData,
  node: NodeReadData
): PathData | Path
  self.updateCount += 1

  if not self.trackList and not self.revProp and self.context then
    local vm = self.context:viewModel()
    if vm then
      bindViewModel(self, vm)
    end
  end

  local list = self.trackList
  local rawLen = if list then list.length else 0
  local roundCorner = if self.roundCornerProp
    then math.max(0, self.roundCornerProp.value)
    else 0
  local revProp = self.revProp
  local rev = if revProp then revProp.value else self.lastRev

  local sigParts: { string } = { tostring(rawLen) }
  if list and rawLen > 0 then
    for i = 1, rawLen do
      local item = list[i]
      if item then
        local xProp = item:getNumber('x')
        local yProp = item:getNumber('y')
        local xVal = if xProp then xProp.value else 0
        local yVal = if yProp then yProp.value else 0
        table.insert(sigParts, string.format('%.1f,%.1f', xVal, yVal))
      end
    end
  end
  local coordsSig = table.concat(sigParts, ';')

  local dataChanged = self.needsRebuild
    or (rev ~= self.lastRev)
    or (rawLen ~= self.lastLen)
    or (coordsSig ~= self.lastCoordsSig)
    or (math.abs(roundCorner - self.lastRoundCorner) > 0.0001)

  if rawLen ~= self.lastLoggedLen or (rawLen > 0 and self.updateCount % 60 == 1) then
    self.lastLoggedLen = rawLen
    print(
      '[PathEffect] update #'
        .. tostring(self.updateCount)
        .. ' | trkpts.length = '
        .. tostring(rawLen)
        .. ' | rev = '
        .. tostring(rev)
    )
  end

  if not dataChanged then
    return self.lastPath or pathData
  end

  self.needsRebuild = false
  self.lastRev = rev
  self.lastLen = rawLen
  self.lastRoundCorner = roundCorner
  self.lastCoordsSig = coordsSig

  if not list or rawLen < 2 then
    local emptyPath = Path.new()
    self.lastPath = emptyPath
    return emptyPath
  end

  local points: { Vector } = {}
  for i = 1, rawLen do
    local item = list[i]
    if item then
      local xProp = item:getNumber('x')
      local yProp = item:getNumber('y')
      if xProp and yProp then
        table.insert(points, Vector.xy(xProp.value, yProp.value))
      end
    end
  end

  local count = #points
  if count < 2 then
    local emptyPath = Path.new()
    self.lastPath = emptyPath
    return emptyPath
  end

  local outPath = Path.new()
  outPath:moveTo(points[1])

  local prevExit = points[1]
  for i = 2, count do
    local pStart = points[i - 1]
    local pEnd = points[i]
    local segEntry = if i == 2 then pStart else prevExit
    local segEnd = pEnd
    local nextEntry = pEnd
    local nextExit = pEnd

    if i < count and roundCorner > 0.0001 then
      local afterEnd = points[i + 1]
      local cIn, cOut = cornerFillets(pStart, pEnd, afterEnd, roundCorner)
      segEnd = cIn
      nextEntry = cIn
      nextExit = cOut
    end

    if dist(segEntry, segEnd) > 0.0001 then
      outPath:lineTo(segEnd)
    end

    if i < count and dist(nextEntry, nextExit) > 0.0001 then
      local cp1 = lerpVec(nextEntry, pEnd, 2.0 / 3.0)
      local cp2 = lerpVec(nextExit, pEnd, 2.0 / 3.0)
      outPath:cubicTo(cp1, cp2, nextExit)
      prevExit = nextExit
    else
      prevExit = segEnd
    end
  end

  self.lastPath = outPath
  return outPath
end

return function(): PathEffect<TrackPathEffect>
  return {
    init = init,
    update = update,
    advance = function(self: TrackPathEffect, seconds: number): boolean
      local len = if self.trackList then self.trackList.length else 0
      if len ~= self.lastLen then
        self.needsRebuild = true
        if self.context then
          self.context:markNeedsUpdate()
        end
      end
      return true
    end,
    context = nil,
    trackList = nil,
    roundCornerProp = nil,
    revProp = nil,
    lastRev = -1,
    needsRebuild = true,
    updateCount = 0,
    lastLoggedLen = -1,
    lastLen = -1,
    lastRoundCorner = -1,
    lastCoordsSig = '',
    lastPath = nil,
  }
end